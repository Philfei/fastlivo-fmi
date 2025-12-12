// LIDAR Point Cloud Visualization
class LidarVisualizer {
    constructor() {
        this.scene = null;
        this.camera = null;
        this.renderer = null;
        this.controls = null;
        this.pointCloud = null;
        this.accumulatedClouds = [];
        this.accumulatedCloudsDownsampled = [];  // Store downsampled accumulated clouds
        this.originalAccumulatedData = [];  // Store original unfiltered data
        this.originalAccumulatedDataDownsampled = [];  // Store original unfiltered data for downsampled clouds
        this.trajectoryLine = null;
        this.currentPositionMarker = null;
        this.orientationAxes = null;  // New: orientation axes visualization
        this.backendGraphGroup = null;  // New: backend graph visualization group
        this.isPlaying = true;
        this.updateInterval = null;
        this.lastUpdateTime = 0;
        this.frameRate = 0;
        this.needsColorUpdate = false;
        this.lastPointCloudData = null;
        
        // Camera following variables
        this.cameraFollowTarget = null;
        this.cameraTargetPosition = new THREE.Vector3();
        
        // Visualization settings
        this.settings = {
            pointSize: 0.05,
            pointOpacity: 0.4,
            colorMode: 'height',
            minHeight: -5.0,  // New: minimum height for color mapping
            maxHeight: 5.0,   // New: maximum height for color mapping
            minIntensity: 10.0,  // New: minimum intensity for point filtering
            showOutOfRangePoints: true,  // New: show points outside height range
            showTrajectory: true,
            trajectoryColor: 0xFFFFFF,
            trajectoryThickness: 4,  // New: trajectory line thickness
            accumulateClouds: true,
            maxClouds: 100,
            showLastScan: true,
            showDownsampledClouds: true,  // Show downsampled clouds for large-scale mapping
            maxCloudsDownsampled: 5000,  // Higher limit for downsampled clouds
            // New settings for orientation visualization
            showOrientation: true,
            orientationSize: 2.0,
            orientationOpacity: 1.0,
            // Camera following settings
            cameraFollowEnabled: true,
            cameraFollowSmoothing: 0.1,
            // Backend graph visualization settings
            showBackendGraph: false,
            graphVertexColor: 0x00ff00,
            graphEdgeColor: 0xff0000,
            graphVertexSize: 0.2,
            graphEdgeThickness: 2
        };
        
        this.init();
        this.setupControls();
        this.setupMobileInterface();
        this.startUpdates();
        this.startStatusUpdates();
        this.enableCameraFollowing();
        this.updateColorModeVisibility(); // Initialize color mode visibility
    }
    
    init() {
        // Set Z-up coordinate system for all Three.js objects
        THREE.Object3D.DEFAULT_UP = new THREE.Vector3(0, 0, 1);
        
        // Create scene
        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x0a0a0a);
        
        // Create camera with Z-up coordinate system
        this.camera = new THREE.PerspectiveCamera(75, window.innerWidth / window.innerHeight, 0.1, 1000);
        this.camera.up.set(0, 0, 1); // Set camera up vector to Z-axis
        this.camera.position.set(10, 10, 10);
        this.camera.lookAt(0, 0, 0);
        
        // Create renderer
        this.renderer = new THREE.WebGLRenderer({ antialias: true });
        this.renderer.setSize(window.innerWidth, window.innerHeight);
        this.renderer.setPixelRatio(window.devicePixelRatio);
        document.getElementById('renderer').appendChild(this.renderer.domElement);
        
        // Create controls
        this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
        this.controls.enableDamping = true;
        this.controls.dampingFactor = 0.05;
        this.controls.enableZoom = true;
        
        // Add coordinate axes
        const axesHelper = new THREE.AxesHelper(1);
        this.scene.add(axesHelper);
        
        
        // Add lighting
        const ambientLight = new THREE.AmbientLight(0x404040, 0.6);
        this.scene.add(ambientLight);
        
        const directionalLight = new THREE.DirectionalLight(0xffffff, 0.8);
        directionalLight.position.set(10, 10, 5);
        this.scene.add(directionalLight);
        
        // Handle window resize
        window.addEventListener('resize', () => this.onWindowResize(), false);
        
        // Start render loop
        this.animate();
    }
    
    setupControls() {
        // Reset view button (updated for Z-up coordinate system)
        document.getElementById('reset').addEventListener('click', () => {
            // If camera following is enabled, disable it first
            if (this.settings.cameraFollowEnabled) {
                this.disableCameraFollowing();
            }
            this.camera.position.set(10, 10, 10); // Isometric view
            this.camera.lookAt(0, 0, 0);
            this.controls.reset();
        });
        
        // Point size control
        const pointSizeSlider = document.getElementById('pointSize');
        pointSizeSlider.addEventListener('input', (e) => {
            this.settings.pointSize = parseFloat(e.target.value);
            document.getElementById('pointSizeValue').textContent = this.settings.pointSize;
            this.updatePointSize();
        });
        
        // Point opacity control
        const pointOpacitySlider = document.getElementById('pointOpacity');
        pointOpacitySlider.addEventListener('input', (e) => {
            this.settings.pointOpacity = parseFloat(e.target.value);
            document.getElementById('pointOpacityValue').textContent = this.settings.pointOpacity;
            this.updatePointOpacity();
        });
        
        // Color mode control
        document.getElementById('colorMode').addEventListener('change', (e) => {
            this.settings.colorMode = e.target.value;
            this.refilterAccumulatedClouds();
            this.updateColorModeVisibility();
        });
        
        // Min intensity control
        const minIntensitySlider = document.getElementById('minIntensity');
        minIntensitySlider.addEventListener('input', (e) => {
            const newMinIntensity = parseFloat(e.target.value);
            this.settings.minIntensity = newMinIntensity;
            document.getElementById('minIntensityValue').textContent = this.settings.minIntensity;
            // Re-filter accumulated clouds based on new intensity threshold
            this.refilterAccumulatedClouds();
        });
        
        // Min height control
        const minHeightSlider = document.getElementById('minHeight');
        minHeightSlider.addEventListener('input', (e) => {
            const newMinHeight = parseFloat(e.target.value);
            // Ensure min height doesn't exceed max height
            if (newMinHeight >= this.settings.maxHeight) {
                this.settings.maxHeight = newMinHeight + 1.0;
                maxHeightSlider.value = this.settings.maxHeight;
                document.getElementById('maxHeightValue').textContent = this.settings.maxHeight;
            }
            this.settings.minHeight = newMinHeight;
            document.getElementById('minHeightValue').textContent = this.settings.minHeight;
            this.refilterAccumulatedClouds();
        });
        
        // Max height control
        const maxHeightSlider = document.getElementById('maxHeight');
        maxHeightSlider.addEventListener('input', (e) => {
            const newMaxHeight = parseFloat(e.target.value);
            // Ensure max height doesn't go below min height
            if (newMaxHeight <= this.settings.minHeight) {
                this.settings.minHeight = newMaxHeight - 1.0;
                minHeightSlider.value = this.settings.minHeight;
                document.getElementById('minHeightValue').textContent = this.settings.minHeight;
            }
            this.settings.maxHeight = newMaxHeight;
            document.getElementById('maxHeightValue').textContent = this.settings.maxHeight;
            this.refilterAccumulatedClouds();
        });
        
        // Show out of range points control
        document.getElementById('showOutOfRangePoints').addEventListener('change', (e) => {
            this.settings.showOutOfRangePoints = e.target.checked;
            this.refilterAccumulatedClouds();
        });
        
        // Trajectory controls
        document.getElementById('showTrajectory').addEventListener('change', (e) => {
            this.settings.showTrajectory = e.target.checked;
            this.updateTrajectoryVisibility();
        });
        
        document.getElementById('trajectoryColor').addEventListener('change', (e) => {
            this.settings.trajectoryColor = parseInt(e.target.value.replace('#', '0x'));
            this.updateTrajectoryColor();
        });
        
        document.getElementById('trajectoryThickness').addEventListener('input', (e) => {
            this.settings.trajectoryThickness = parseInt(e.target.value);
            document.getElementById('trajectoryThicknessValue').textContent = this.settings.trajectoryThickness;
            this.updateTrajectoryThickness();
        });
        
        // Point cloud accumulation controls
        document.getElementById('accumulateClouds').addEventListener('change', (e) => {
            this.settings.accumulateClouds = e.target.checked;
            if (!this.settings.accumulateClouds) {
                this.clearAccumulatedClouds();
            }
        });
        
        document.getElementById('maxClouds').addEventListener('input', (e) => {
            this.settings.maxClouds = parseInt(e.target.value);
            document.getElementById('maxCloudsValue').textContent = this.settings.maxClouds;
            this.limitAccumulatedClouds();
        });

        document.getElementById('maxCloudsDownsampled').addEventListener('input', (e) => {
            this.settings.maxCloudsDownsampled = parseInt(e.target.value);
            document.getElementById('maxCloudsDownsampledValue').textContent = this.settings.maxCloudsDownsampled;
            this.limitAccumulatedClouds();
        });


        document.getElementById('showDownsampledClouds').addEventListener('change', (e) => {
            this.settings.showDownsampledClouds = e.target.checked;
            this.updateColorModeVisibility();
            // Update UI to reflect new point count with downsampled clouds
            this.updateUI(this.lastPointCloudData, this.getTotalPointCount());
        });
        
        // Latest scan controls
        document.getElementById('showLastScan').addEventListener('change', (e) => {
            this.settings.showLastScan = e.target.checked;
            this.updateCurrentCloudOnly(this.lastPointCloudData);
        });
        
        // Camera following controls
        document.getElementById('cameraFollowToggle').addEventListener('click', () => {
            this.toggleCameraFollowing();
        });
        
        // Backend graph controls
        document.getElementById('showBackendGraph').addEventListener('change', (e) => {
            this.settings.showBackendGraph = e.target.checked;
            this.updateBackendGraphVisibility();
        });
        
        document.getElementById('graphVertexColor').addEventListener('change', (e) => {
            this.settings.graphVertexColor = parseInt(e.target.value.replace('#', '0x'));
            this.updateBackendGraphColors();
        });
        
        document.getElementById('graphEdgeColor').addEventListener('change', (e) => {
            this.settings.graphEdgeColor = parseInt(e.target.value.replace('#', '0x'));
            this.updateBackendGraphColors();
        });
        
        document.getElementById('graphVertexSize').addEventListener('input', (e) => {
            this.settings.graphVertexSize = parseFloat(e.target.value);
            document.getElementById('graphVertexSizeValue').textContent = this.settings.graphVertexSize;
            this.updateBackendGraphVertexSize();
        });
        
        document.getElementById('graphEdgeThickness').addEventListener('input', (e) => {
            this.settings.graphEdgeThickness = parseInt(e.target.value);
            document.getElementById('graphEdgeThicknessValue').textContent = this.settings.graphEdgeThickness;
            this.updateBackendGraphEdgeThickness();
        });
    }
    
    async fetchPointCloudData() {
        try {
            const response = await fetch('/api/processed');
            if (!response.ok) {
                throw new Error(`HTTP error! status: ${response.status}`);
            }
            const data = await response.json();
            return data;
        } catch (error) {
            console.error('Error fetching processed data:', error);
            this.updateConnectionStatus(false);
            return null;
        }
    }
    
    async fetchBackendGraphData() {
        try {
            const response = await fetch('/api/graph');
            if (!response.ok) {
                throw new Error(`HTTP error! status: ${response.status}`);
            }
            const data = await response.json();
            return data;
        } catch (error) {
            console.error('Error fetching backend graph data:', error);
            return null;
        }
    }
    
    updatePointCloud(data) {
        if (!data || !data.points) return;
        
        // Store data for potential color updates
        this.lastPointCloudData = data;
        
        // Check if we need to rebuild due to color mode change or new data
        const needsRebuild = !this.pointCloud || this.needsColorUpdate || 
                           (this.lastFrameCount !== data.frame);
        if (this.lastFrameCount == data.frame) return;
        
        if (!needsRebuild) return;
        
        this.lastFrameCount = data.frame;
        this.needsColorUpdate = false;
        
        // Update trajectory and orientation
        this.updateTrajectory(data.trajectory, data.currentPosition, data.currentOrientation);
        
        if (this.settings.accumulateClouds) {
            this.updateAccumulatedClouds(data);
        }
        this.updateCurrentCloudOnly(data);
    }
    
    updateCurrentCloudOnly(data) {        
        // Remove existing point cloud
        if (this.pointCloud) {
            this.scene.remove(this.pointCloud);
            this.pointCloud.geometry.dispose();
            this.pointCloud.material.dispose();
        }

        if (!this.settings.showLastScan) return;
        
        const {positions, colors, intensities, validPointCount} = this.processPointCloudData(data.points);
        this.pointCloud = this.createCurrentCloudMesh(positions, validPointCount);
        this.scene.add(this.pointCloud);
    }

    updateAccumulatedClouds(data) {
        // Process new dense point cloud data (with filtering)
        const {positions, colors, intensities, validPointCount} = this.processPointCloudData(data.points);

        // Store original unfiltered data
        const originalData = this.processPointCloudDataUnfiltered(data.points);
        this.originalAccumulatedData.push(originalData);

        if (validPointCount > 0) {
            // Add new dense cloud to accumulation
            const newCloud = this.createPointCloudMesh(positions, colors, intensities);
            newCloud.visible = true;
            this.accumulatedClouds.push(newCloud);
            this.scene.add(newCloud);
        }

        // Process downsampled point cloud data if available
        if (data.pointsDownsampled && data.pointsDownsampled.length > 0) {
            // Store original unfiltered data for downsampled clouds
            const originalDownsampledData = this.processPointCloudDataUnfiltered(data.pointsDownsampled);
            this.originalAccumulatedDataDownsampled.push(originalDownsampledData);

            const {positions: downsampledPositions, colors: downsampledColors, intensities: downsampledIntensities, validPointCount: downsampledValidPointCount} = this.processPointCloudData(data.pointsDownsampled);

            if (downsampledValidPointCount > 0) {
                // Add new downsampled cloud to accumulation
                const newDownsampledCloud = this.createPointCloudMesh(downsampledPositions, downsampledColors, downsampledIntensities);
                newDownsampledCloud.visible = this.settings.showDownsampledClouds;
                this.accumulatedCloudsDownsampled.push(newDownsampledCloud);
                this.scene.add(newDownsampledCloud);
            }
        }

        // Limit number of accumulated clouds
        this.limitAccumulatedClouds();

        // Update UI with total points
        this.updateUI(data, this.getTotalPointCount());
    }
    
    processPointCloudData(points) {
        const positions = [];
        const colors = [];
        const intensities = [];  // Store intensity values for later recalculation
        
        // Single pass: filter and color in one loop
        for (let i = 0; i < points.length; i++) {
            const [x, y, z, intensity] = points[i];
            const distance = Math.sqrt(x*x + y*y + z*z);
            
            // Filter by minimum intensity
            if (intensity < this.settings.minIntensity) {
                continue;
            }
            
            // Filter by height range if showOutOfRangePoints is false
            if (!this.settings.showOutOfRangePoints) {
                if (z < this.settings.minHeight || z > this.settings.maxHeight) {
                    continue;
                }
            }
            
            // Add position
            positions.push(x, y, z);
            
            // Store intensity for later recalculation
            intensities.push(intensity);
            
            // Calculate and add color
            const color = this.getPointColor(x, y, z, intensity, distance);
            colors.push(color.r, color.g, color.b);
        }
        
        return {
            positions: new Float32Array(positions),
            colors: new Float32Array(colors),
            intensities: new Float32Array(intensities),
            validPointCount: positions.length / 3
        };
    }
    
    processPointCloudDataUnfiltered(points) {
        const positions = [];
        const colors = [];
        const intensities = [];  // Store intensity values for later recalculation
        
        // Single pass: process all points without filtering
        for (let i = 0; i < points.length; i++) {
            const [x, y, z, intensity] = points[i];
            const distance = Math.sqrt(x*x + y*y + z*z);
            
            // if (distance <= this.settings.maxRange) {
                // Add position
                positions.push(x, y, z);
                
                // Store intensity for later recalculation
                intensities.push(intensity);
                
                // Calculate and add color
                const color = this.getPointColor(x, y, z, intensity, distance);
                colors.push(color.r, color.g, color.b);
            // }
        }
        
        return {
            positions: new Float32Array(positions),
            colors: new Float32Array(colors),
            intensities: new Float32Array(intensities),
            validPointCount: positions.length / 3
        };
    }
    
    createPointCloudMesh(positions, colors, intensities = null) {
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
        
        // Store intensity data if provided for later recalculation
        if (intensities) {
            geometry.setAttribute('intensity', new THREE.BufferAttribute(intensities, 1));
        }
        
        const material = new THREE.PointsMaterial({
            size: this.settings.pointSize,
            vertexColors: true,
            transparent: true,
            opacity: this.settings.pointOpacity
        });
        
        return new THREE.Points(geometry, material);
    }
    
    createCurrentCloudMesh(positions, validPointCount) {
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        
        // Create red colors for all points
        const redColors = new Float32Array(validPointCount * 3);
        for (let i = 0; i < validPointCount; i++) {
            redColors[i * 3] = 1.0;     // Red
            redColors[i * 3 + 1] = 0.0; // Green
            redColors[i * 3 + 2] = 0.0; // Blue
        }
        geometry.setAttribute('color', new THREE.BufferAttribute(redColors, 3));
        
        const material = new THREE.PointsMaterial({
            size: this.settings.pointSize * 3, // 3x bigger size for current cloud
            vertexColors: true,
            transparent: true,
            opacity: 0.8 // Slightly more opaque for better visibility
        });
        
        return new THREE.Points(geometry, material);
    }
    
    limitAccumulatedClouds() {
        while (this.accumulatedClouds.length > this.settings.maxClouds) {
            const oldCloud = this.accumulatedClouds.shift();
            this.scene.remove(oldCloud);
            oldCloud.geometry.dispose();
            oldCloud.material.dispose();

            // Also remove corresponding original data
            this.originalAccumulatedData.shift();
        }

        // Limit downsampled clouds
        while (this.accumulatedCloudsDownsampled.length > this.settings.maxCloudsDownsampled) {
            const oldDownsampledCloud = this.accumulatedCloudsDownsampled.shift();
            this.scene.remove(oldDownsampledCloud);
            oldDownsampledCloud.geometry.dispose();
            oldDownsampledCloud.material.dispose();

            // Also remove corresponding original downsampled data
            if (this.originalAccumulatedDataDownsampled.length > 0) {
                this.originalAccumulatedDataDownsampled.shift();
            }
        }

    }
    
    clearAccumulatedClouds() {
        // Remove all accumulated clouds from scene
        this.accumulatedClouds.forEach(cloud => {
            this.scene.remove(cloud);
            cloud.geometry.dispose();
            cloud.material.dispose();
        });
        this.accumulatedClouds = [];
        this.originalAccumulatedData = [];  // Clear original data as well

        // Remove all accumulated downsampled clouds from scene
        this.accumulatedCloudsDownsampled.forEach(cloud => {
            this.scene.remove(cloud);
            cloud.geometry.dispose();
            cloud.material.dispose();
        });
        this.accumulatedCloudsDownsampled = [];
        this.originalAccumulatedDataDownsampled = [];  // Clear original downsampled data as well

        // Also clear current point cloud
        if (this.pointCloud) {
            this.scene.remove(this.pointCloud);
            this.pointCloud.geometry.dispose();
            this.pointCloud.material.dispose();
            this.pointCloud = null;
        }
        

        
        // Clear trajectory and position marker
        this.clearTrajectory();
    }
    
    refilterAccumulatedClouds() {
        // Re-filter all accumulated clouds based on current intensity threshold using original data
        const filteredClouds = [];
        
        // Remove all existing accumulated clouds from scene
        this.accumulatedClouds.forEach(cloud => {
            this.scene.remove(cloud);
            cloud.geometry.dispose();
            cloud.material.dispose();
        });
        
        // Recreate clouds from original data with current filtering
        this.originalAccumulatedData.forEach(originalData => {
            const positions = originalData.positions;
            const intensities = originalData.intensities;
            
            const filteredPositions = [];
            const filteredColors = [];
            const filteredIntensities = [];
            
            // Filter points based on intensity threshold and height range
            for (let i = 0; i < positions.length; i += 3) {
                const intensity = intensities[i / 3];
                const z = positions[i + 2];
                
                // Check intensity threshold
                if (intensity >= this.settings.minIntensity) {
                    // Check height range if showOutOfRangePoints is false
                    if (this.settings.showOutOfRangePoints || (z >= this.settings.minHeight && z <= this.settings.maxHeight)) {
                        // Keep this point
                        filteredPositions.push(positions[i], positions[i + 1], positions[i + 2]);
                        filteredIntensities.push(intensity);
                        
                        // Get color for this point
                        const x = positions[i];
                        const y = positions[i + 1];
                        const distance = Math.sqrt(x*x + y*y + z*z);
                        const color = this.getPointColor(x, y, z, intensity, distance);
                        filteredColors.push(color.r, color.g, color.b);
                    }
                }
            }
            
            if (filteredPositions.length > 0) {
                // Create new filtered cloud
                const newGeometry = new THREE.BufferGeometry();
                newGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(filteredPositions), 3));
                newGeometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(filteredColors), 3));
                newGeometry.setAttribute('intensity', new THREE.BufferAttribute(new Float32Array(filteredIntensities), 1));
                
                const newMaterial = new THREE.PointsMaterial({
                    size: this.settings.pointSize,
                    vertexColors: true,
                    transparent: true,
                    opacity: this.settings.pointOpacity
                });
                
                const newCloud = new THREE.Points(newGeometry, newMaterial);
                filteredClouds.push(newCloud);
                this.scene.add(newCloud);
            }
        });
        
        // Replace accumulated clouds with filtered ones
        this.accumulatedClouds = filteredClouds;

        // Re-filter downsampled clouds using original downsampled data
        const filteredDownsampledClouds = [];
        this.accumulatedCloudsDownsampled.forEach(cloud => {
            this.scene.remove(cloud);
            cloud.geometry.dispose();
            cloud.material.dispose();
        });

        // Recreate downsampled clouds from original data with current filtering
        this.originalAccumulatedDataDownsampled.forEach(originalData => {
            const positions = originalData.positions;
            const intensities = originalData.intensities;

            const filteredPositions = [];
            const filteredColors = [];
            const filteredIntensities = [];

            // Filter points based on intensity threshold and height range
            for (let i = 0; i < positions.length; i += 3) {
                const intensity = intensities[i / 3];
                const z = positions[i + 2];

                // Check intensity threshold
                if (intensity >= this.settings.minIntensity) {
                    // Check height range if showOutOfRangePoints is false
                    if (this.settings.showOutOfRangePoints || (z >= this.settings.minHeight && z <= this.settings.maxHeight)) {
                        // Keep this point
                        filteredPositions.push(positions[i], positions[i + 1], positions[i + 2]);
                        filteredIntensities.push(intensity);

                        // Get color for this point
                        const x = positions[i];
                        const y = positions[i + 1];
                        const distance = Math.sqrt(x*x + y*y + z*z);
                        const color = this.getPointColor(x, y, z, intensity, distance);
                        filteredColors.push(color.r, color.g, color.b);
                    }
                }
            }

            if (filteredPositions.length > 0) {
                // Create new filtered downsampled cloud
                const newGeometry = new THREE.BufferGeometry();
                newGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(filteredPositions), 3));
                newGeometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(filteredColors), 3));
                newGeometry.setAttribute('intensity', new THREE.BufferAttribute(new Float32Array(filteredIntensities), 1));

                const newMaterial = new THREE.PointsMaterial({
                    size: this.settings.pointSize,
                    vertexColors: true,
                    transparent: true,
                    opacity: this.settings.pointOpacity
                });

                const newCloud = new THREE.Points(newGeometry, newMaterial);
                filteredDownsampledClouds.push(newCloud);
                this.scene.add(newCloud);
            }
        });

        // Replace accumulated downsampled clouds with filtered ones
        this.accumulatedCloudsDownsampled = filteredDownsampledClouds;

        // Update visibility to match current settings
        this.updateColorModeVisibility();
    }
    
    clearTrajectory() {
        // Remove existing trajectory
        if (this.trajectoryLine) {
            this.scene.remove(this.trajectoryLine);
            this.trajectoryLine.geometry.dispose();
            this.trajectoryLine.material.dispose();
            this.trajectoryLine = null;
        }
        
        // Remove existing position marker
        if (this.currentPositionMarker) {
            this.scene.remove(this.currentPositionMarker);
            this.currentPositionMarker.geometry.dispose();
            this.currentPositionMarker.material.dispose();
            this.currentPositionMarker = null;
        }
        
        // Remove existing orientation axes
        if (this.orientationAxes) {
            this.scene.remove(this.orientationAxes);
            this.orientationAxes.children.forEach(child => {
                child.geometry.dispose();
                child.material.dispose();
            });
            this.orientationAxes = null;
        }
    }
    
    getPointColor(x, y, z, intensity, distance) {
        const color = new THREE.Color();
        
        switch (this.settings.colorMode) {
            case 'height':
                // Color by height (Z coordinate in Z-up system) using configurable min/max
                const heightRange = this.settings.maxHeight - this.settings.minHeight;
                const heightNorm = heightRange > 0 ? 
                    Math.max(0, Math.min(1, (z - this.settings.minHeight) / heightRange)) : 0.5;
                color.setHSL(0.7 - heightNorm * 0.7, 1.0, 0.5); // Blue to red
                break;
                
            case 'intensity':
                // Color by intensity with high contrast color bar (dark blue to bright red)
                const intensityNorm = Math.max(0, Math.min(1, (intensity - this.settings.minIntensity) / 50)); // Normalize to 0-1
                color.setHSL(0.7 - intensityNorm * 0.7, 1.0, 0.5); // Blue to red
                break;
                
            default:
                color.setRGB(1, 1, 1);
        }
        
        return color;
    }
    
    updatePointSize() {
        // Update current point cloud
        if (this.pointCloud && this.pointCloud.material) {
            this.pointCloud.material.size = this.settings.pointSize;
        }

        // Update all accumulated clouds
        this.accumulatedClouds.forEach(cloud => {
            if (cloud.material) {
                cloud.material.size = this.settings.pointSize;
            }
        });

        // Update all accumulated downsampled clouds
        this.accumulatedCloudsDownsampled.forEach(cloud => {
            if (cloud.material) {
                cloud.material.size = this.settings.pointSize;
            }
        });

    }
    
    updatePointOpacity() {
        // Update current point cloud
        if (this.pointCloud && this.pointCloud.material) {
            this.pointCloud.material.opacity = this.settings.pointOpacity;
        }

        // Update all accumulated clouds
        this.accumulatedClouds.forEach(cloud => {
            if (cloud.material) {
                cloud.material.opacity = this.settings.pointOpacity;
            }
        });

        // Update all accumulated downsampled clouds
        this.accumulatedCloudsDownsampled.forEach(cloud => {
            if (cloud.material) {
                cloud.material.opacity = this.settings.pointOpacity;
            }
        });

    }

    createOrientationAxes() {
        const axes = new THREE.Group();
        const axesLength = this.settings.orientationSize;

        // X-axis (Red)
        const xGeometry = new THREE.BufferGeometry();
        xGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array([0, 0, 0, axesLength, 0, 0]), 3));
        const xMaterial = new THREE.LineBasicMaterial({ 
            color: 0xff0000, 
            linewidth: 3
        });
        const xLine = new THREE.Line(xGeometry, xMaterial);
        axes.add(xLine);

        // Y-axis (Green)
        const yGeometry = new THREE.BufferGeometry();
        yGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array([0, 0, 0, 0, axesLength, 0]), 3));
        const yMaterial = new THREE.LineBasicMaterial({ 
            color: 0x00ff00, 
            linewidth: 3
        });
        const yLine = new THREE.Line(yGeometry, yMaterial);
        axes.add(yLine);

        // Z-axis (Blue)
        const zGeometry = new THREE.BufferGeometry();
        zGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array([0, 0, 0, 0, 0, axesLength]), 3));
        const zMaterial = new THREE.LineBasicMaterial({ 
            color: 0x0000ff, 
            linewidth: 3
        });
        const zLine = new THREE.Line(zGeometry, zMaterial);
        axes.add(zLine);

        this.orientationAxes = axes;
        this.scene.add(this.orientationAxes);
    }

    updateOrientationAxes(position, orientationMatrix) {
        if (!this.orientationAxes) {
            this.createOrientationAxes();
        }

        const axesLength = this.settings.orientationSize;
        
        // Extract the rotation matrix (3x3 matrix)
        const R = orientationMatrix;
        
        // Create the three axis vectors from the rotation matrix
        // Each column of the rotation matrix represents the direction of the corresponding axis
        const xAxis = new THREE.Vector3(R[0][0], R[1][0], R[2][0]).multiplyScalar(axesLength);
        const yAxis = new THREE.Vector3(R[0][1], R[1][1], R[2][1]).multiplyScalar(axesLength);
        const zAxis = new THREE.Vector3(R[0][2], R[1][2], R[2][2]).multiplyScalar(axesLength);

        // Update X-axis (Red)
        const xLine = this.orientationAxes.children[0];
        xLine.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array([
            0, 0, 0, xAxis.x, xAxis.y, xAxis.z
        ]), 3));
        xLine.geometry.attributes.position.needsUpdate = true;

        // Update Y-axis (Green)
        const yLine = this.orientationAxes.children[1];
        yLine.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array([
            0, 0, 0, yAxis.x, yAxis.y, yAxis.z
        ]), 3));
        yLine.geometry.attributes.position.needsUpdate = true;

        // Update Z-axis (Blue)
        const zLine = this.orientationAxes.children[2];
        zLine.geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array([
            0, 0, 0, zAxis.x, zAxis.y, zAxis.z
        ]), 3));
        zLine.geometry.attributes.position.needsUpdate = true;

        // Position the axes at the current position
        this.orientationAxes.position.set(position[0], position[1], position[2]);
    }
    
    updateTrajectory(trajectoryPoints, currentPosition, currentOrientation) {
        // Remove existing trajectory
        if (this.trajectoryLine) {
            this.scene.remove(this.trajectoryLine);
            this.trajectoryLine.geometry.dispose();
            this.trajectoryLine.material.dispose();
        }
        
        // Remove existing position marker
        if (this.currentPositionMarker) {
            this.scene.remove(this.currentPositionMarker);
            this.currentPositionMarker.geometry.dispose();
            this.currentPositionMarker.material.dispose();
        }

        // Remove existing orientation axes
        if (this.orientationAxes) {
            this.scene.remove(this.orientationAxes);
            this.orientationAxes.children.forEach(child => {
                child.geometry.dispose();
                child.material.dispose();
            });
            this.orientationAxes = null;
        }

        if (!this.settings.showTrajectory || !trajectoryPoints || trajectoryPoints.length < 2) {
            return;
        }
        
        // Create trajectory line
        const points = trajectoryPoints.map(pos => new THREE.Vector3(pos[0], pos[1], pos[2]));
        const geometry = new THREE.BufferGeometry().setFromPoints(points);
        const material = new THREE.LineBasicMaterial({ 
            color: this.settings.trajectoryColor,
            linewidth: this.settings.trajectoryThickness
        });
        
        this.trajectoryLine = new THREE.Line(geometry, material);
        this.scene.add(this.trajectoryLine);
        
        // Create current position marker
        if (currentPosition && currentPosition.length >= 3) {
            const markerGeometry = new THREE.SphereGeometry(0.2, 16, 16);
            const markerMaterial = new THREE.MeshBasicMaterial({ 
                color: this.settings.trajectoryColor,
                transparent: true,
                opacity: 0.8
            });
            this.currentPositionMarker = new THREE.Mesh(markerGeometry, markerMaterial);
            this.currentPositionMarker.position.set(currentPosition[0], currentPosition[1], currentPosition[2]);
            this.scene.add(this.currentPositionMarker);
            
            // Create and update orientation axes at current position
            if (this.settings.showOrientation && currentOrientation) {
                this.createOrientationAxes();
                this.updateOrientationAxes(currentPosition, currentOrientation);
            }
            
            // Update camera follow target if following is enabled
            if (this.settings.cameraFollowEnabled) {
                this.updateCameraFollowTarget(currentPosition, currentOrientation);
            }
        }
    }
    
    updateTrajectoryVisibility() {
        if (this.trajectoryLine) {
            this.trajectoryLine.visible = this.settings.showTrajectory;
        }
        if (this.currentPositionMarker) {
            this.currentPositionMarker.visible = this.settings.showTrajectory;
        }
    }
    
    updateTrajectoryColor() {
        if (this.trajectoryLine) {
            this.trajectoryLine.material.color.setHex(this.settings.trajectoryColor);
        }
        if (this.currentPositionMarker) {
            this.currentPositionMarker.material.color.setHex(this.settings.trajectoryColor);
        }
    }
    
    updateTrajectoryThickness() {
        if (this.trajectoryLine) {
            this.trajectoryLine.material.linewidth = this.settings.trajectoryThickness;
        }
    }
    
    getTotalPointCount() {
        let totalPoints = this.accumulatedClouds.reduce((total, cloud) => {
            return total + (cloud.geometry.attributes.position.count || 0);
        }, 0);

        // Add downsampled points to total if they're visible
        if (this.settings.showDownsampledClouds) {
            totalPoints += this.accumulatedCloudsDownsampled.reduce((total, cloud) => {
                return total + (cloud.geometry.attributes.position.count || 0);
            }, 0);
        }

        return totalPoints;
    }

    updateUI(data, filteredPointCount) {
        document.getElementById('frameNumber').textContent = data.frame || '-';
        let pointCountText = `${filteredPointCount}`;
        pointCountText += ` / ${data.pointCount || 0}`;
        document.getElementById('pointCount').textContent = pointCountText;
        document.getElementById('timestamp').textContent = data.timestamp ? data.timestamp.toFixed(3) : '-';
        document.getElementById('duration').textContent = data.duration ? `${(data.duration * 1000).toFixed(1)}ms` : '-';
        
        // Update trajectory info
        document.getElementById('trajectoryLength').textContent = 
            (data.trajectory && data.trajectory.length) ? `${data.trajectory.length} points` : '-';
        
        // Update cloud count info
        if (this.settings.accumulateClouds) {
            let cloudCountText = `${this.accumulatedClouds.length}`;
            if (this.settings.showDownsampledClouds && this.accumulatedCloudsDownsampled.length > 0) {
                cloudCountText += ` / ${this.accumulatedCloudsDownsampled.length}`;
            }
            document.getElementById('cloudCount').textContent = cloudCountText;
        } else {
            document.getElementById('cloudCount').textContent = 'Live only';
        }
        
        // Calculate and display frame rate
        const now = Date.now();
        if (this.lastUpdateTime > 0) {
            const deltaTime = (now - this.lastUpdateTime) / 1000;
            this.frameRate = 1 / deltaTime;
            document.getElementById('updateRate').textContent = `${this.frameRate.toFixed(1)} Hz`;
        }
        this.lastUpdateTime = now;
        
        this.updateConnectionStatus(true);
    }
    
    updateConnectionStatus(connected) {
        const statusElement = document.getElementById('connectionStatus');
        statusElement.className = `status ${connected ? 'connected' : 'disconnected'}`;
    }

    formatBytesPerSecond(bytesPerSecond) {
        if (!Number.isFinite(bytesPerSecond) || bytesPerSecond < 0) {
            return '-';
        }
        const units = ['B/s', 'KB/s', 'MB/s', 'GB/s', 'TB/s'];
        let value = bytesPerSecond;
        let unitIndex = 0;
        while (value >= 1024 && unitIndex < units.length - 1) {
            value /= 1024;
            unitIndex++;
        }
        const decimals = unitIndex === 0 ? 0 : 1;
        return `${value.toFixed(decimals)} ${units[unitIndex]}`;
    }
    
    startUpdates() {
        if (this.updateInterval) return;
        
        this.updateInterval = setInterval(async () => {
            if (this.isPlaying) {
                const data = await this.fetchPointCloudData();
                if (data) {
                    this.updatePointCloud(data);
                }
            }
        }, 100); // Update every 100ms (10 Hz)
    }
    
    async fetchSystemStatus() {
        try {
            const response = await fetch('/api/status');
            if (!response.ok) {
                throw new Error(`HTTP error! status: ${response.status}`);
            }
            const data = await response.json();
            this.updateGnssStatusUI(data.gnssStatus);
            return data;
        } catch (error) {
            console.error('Error fetching system status:', error);
            this.updateGnssStatusUI(null);
            return null;
        }
    }
    
    async fetchSystemResources() {
        try {
            const response = await fetch('/api/system');
            if (!response.ok) {
                throw new Error(`HTTP error! status: ${response.status}`);
            }
            const data = await response.json();
            this.updateSystemResourcesUI(data);
            return data;
        } catch (error) {
            console.error('Error fetching system resources:', error);
            this.updateSystemResourcesUI(null);
            return null;
        }
    }
    
    async updateBackendGraph() {
        try {
            const data = await this.fetchBackendGraphData();
            if (data) {
                this.updateBackendGraphVisualization(data);
                this.updateBackendGraphUI(data);
            }
        } catch (error) {
            console.error('Error updating backend graph:', error);
        }
    }
    
    updateBackendGraphUI(data) {
        if (data && data.statistics) {
            const stats = data.statistics;
            document.getElementById('graphVertices').textContent = stats.numVertices || 0;
            document.getElementById('graphEdges').textContent = 
                (stats.numOdometryEdges || 0) + (stats.numGnssEdges || 0) + (stats.numLoopClosureEdges || 0);
            document.getElementById('lastChi2').textContent = stats.lastChi2 ? stats.lastChi2.toFixed(3) : '-';
        }
    }
    
    updateSystemResourcesUI(data) {
        if (data) {
            // Update CPU usage
            if (data.cpuUsage !== undefined) {
                document.getElementById('cpuUsage').textContent = `${data.cpuUsage.toFixed(1)}%`;
            } else {
                document.getElementById('cpuUsage').textContent = '-';
            }

            if (data.cpuStats && typeof data.cpuStats.average === 'number' && typeof data.cpuStats.max === 'number') {
                document.getElementById('cpuUsageAvg').textContent = `${data.cpuStats.average.toFixed(1)}%`;
                document.getElementById('cpuUsageMax').textContent = `${data.cpuStats.max.toFixed(1)}%`;
            } else {
                document.getElementById('cpuUsageAvg').textContent = '-';
                document.getElementById('cpuUsageMax').textContent = '-';
            }
            
            // Update memory usage
            if (data.memoryUsage !== undefined) {
                const memoryPercent = (data.memoryUsage.used / data.memoryUsage.total * 100).toFixed(1);
                const memoryUsedGB = (data.memoryUsage.used / (1024 * 1024 * 1024)).toFixed(1);
                const memoryTotalGB = (data.memoryUsage.total / (1024 * 1024 * 1024)).toFixed(1);
                document.getElementById('memoryUsage').textContent = `${memoryPercent}% (${memoryUsedGB}/${memoryTotalGB} GB)`;
            } else {
                document.getElementById('memoryUsage').textContent = '-';
            }

            if (data.memoryStats && data.memoryUsage && data.memoryUsage.total) {
                const avgPercent = (data.memoryStats.averageUsed / data.memoryUsage.total * 100).toFixed(1);
                const avgGB = (data.memoryStats.averageUsed / (1024 * 1024 * 1024)).toFixed(1);
                const maxPercent = (data.memoryStats.maxUsed / data.memoryUsage.total * 100).toFixed(1);
                const maxGB = (data.memoryStats.maxUsed / (1024 * 1024 * 1024)).toFixed(1);
                document.getElementById('memoryUsageAvg').textContent = `${avgPercent}% (${avgGB} GB)`;
                document.getElementById('memoryUsageMax').textContent = `${maxPercent}% (${maxGB} GB)`;
            } else {
                document.getElementById('memoryUsageAvg').textContent = '-';
                document.getElementById('memoryUsageMax').textContent = '-';
            }

            if (data.ioUsage) {
                if (typeof data.ioUsage.readBps === 'number') {
                    document.getElementById('ioReadSpeed').textContent = this.formatBytesPerSecond(data.ioUsage.readBps);
                } else {
                    document.getElementById('ioReadSpeed').textContent = '-';
                }
                if (typeof data.ioUsage.writeBps === 'number') {
                    document.getElementById('ioWriteSpeed').textContent = this.formatBytesPerSecond(data.ioUsage.writeBps);
                } else {
                    document.getElementById('ioWriteSpeed').textContent = '-';
                }
            } else {
                document.getElementById('ioReadSpeed').textContent = '-';
                document.getElementById('ioWriteSpeed').textContent = '-';
            }

            if (data.ioStats) {
                if (typeof data.ioStats.averageReadBps === 'number') {
                    document.getElementById('ioReadAvg').textContent = this.formatBytesPerSecond(data.ioStats.averageReadBps);
                } else {
                    document.getElementById('ioReadAvg').textContent = '-';
                }
                if (typeof data.ioStats.maxReadBps === 'number') {
                    document.getElementById('ioReadMax').textContent = this.formatBytesPerSecond(data.ioStats.maxReadBps);
                } else {
                    document.getElementById('ioReadMax').textContent = '-';
                }
                if (typeof data.ioStats.averageWriteBps === 'number') {
                    document.getElementById('ioWriteAvg').textContent = this.formatBytesPerSecond(data.ioStats.averageWriteBps);
                } else {
                    document.getElementById('ioWriteAvg').textContent = '-';
                }
                if (typeof data.ioStats.maxWriteBps === 'number') {
                    document.getElementById('ioWriteMax').textContent = this.formatBytesPerSecond(data.ioStats.maxWriteBps);
                } else {
                    document.getElementById('ioWriteMax').textContent = '-';
                }
            } else {
                document.getElementById('ioReadAvg').textContent = '-';
                document.getElementById('ioReadMax').textContent = '-';
                document.getElementById('ioWriteAvg').textContent = '-';
                document.getElementById('ioWriteMax').textContent = '-';
            }

            if (data.memoryInteraction) {
                document.getElementById('memoryInteractionScope').textContent = data.memoryInteraction.processScope ? 'proc' : 'system';
                if (typeof data.memoryInteraction.rate === 'number') {
                    document.getElementById('memoryInteractionRate').textContent = this.formatBytesPerSecond(data.memoryInteraction.rate);
                } else {
                    document.getElementById('memoryInteractionRate').textContent = '-';
                }
            } else {
                document.getElementById('memoryInteractionScope').textContent = '-';
                document.getElementById('memoryInteractionRate').textContent = '-';
            }

            if (data.memoryInteractionStats) {
                document.getElementById('memoryInteractionStatsScope').textContent = data.memoryInteractionStats.processScope ? 'proc' : 'system';
                if (typeof data.memoryInteractionStats.average === 'number') {
                    document.getElementById('memoryInteractionAvg').textContent = this.formatBytesPerSecond(data.memoryInteractionStats.average);
                } else {
                    document.getElementById('memoryInteractionAvg').textContent = '-';
                }
                if (typeof data.memoryInteractionStats.max === 'number') {
                    document.getElementById('memoryInteractionMax').textContent = this.formatBytesPerSecond(data.memoryInteractionStats.max);
                } else {
                    document.getElementById('memoryInteractionMax').textContent = '-';
                }
            } else {
                document.getElementById('memoryInteractionStatsScope').textContent = '-';
                document.getElementById('memoryInteractionAvg').textContent = '-';
                document.getElementById('memoryInteractionMax').textContent = '-';
            }
            
            // Update session duration
            if (data.sessionDuration !== undefined) {
                const duration = data.sessionDuration;
                if (duration > 0) {
                    const hours = Math.floor(duration / 3600);
                    const minutes = Math.floor((duration % 3600) / 60);
                    const seconds = Math.floor(duration % 60);
                    if (hours > 0) {
                        document.getElementById('sessionDuration').textContent = `${hours}h ${minutes}m ${seconds}s`;
                    } else if (minutes > 0) {
                        document.getElementById('sessionDuration').textContent = `${minutes}m ${seconds}s`;
                    } else {
                        document.getElementById('sessionDuration').textContent = `${seconds}s`;
                    }
                } else {
                    document.getElementById('sessionDuration').textContent = '-';
                }
            } else {
                document.getElementById('sessionDuration').textContent = '-';
            }
            
            // Update trajectory length
            if (data.trajectoryLength !== undefined) {
                const distance = data.trajectoryLength;
                if (distance > 0) {
                    if (distance >= 1000) {
                        document.getElementById('trajectoryLengthSystem').textContent = `${(distance/1000).toFixed(1)} km`;
                    } else {
                        document.getElementById('trajectoryLengthSystem').textContent = `${distance.toFixed(1)} m`;
                    }
                } else {
                    document.getElementById('trajectoryLengthSystem').textContent = '0.0 m';
                }
            } else {
                document.getElementById('trajectoryLengthSystem').textContent = '-';
            }
            
            // 添加时间信息更新
            if (data.timing !== undefined) {
                // 更新当前耗时信息
                if (data.timing.current !== undefined) {
                    document.getElementById('cur_time_consu').textContent = 
                        `${(data.timing.current * 1000).toFixed(1)}ms`;
                }
                
                if (data.timing.icp !== undefined) {
                    document.getElementById('cur_time_icp').textContent = 
                        `${(data.timing.icp * 1000).toFixed(1)}ms`;
                }
                
                if (data.timing.mapIncrement !== undefined) {
                    document.getElementById('cur_time_map_incre').textContent = 
                        `${(data.timing.mapIncrement * 1000).toFixed(1)}ms`;
                }
            }
        } else {
            // Error state - show dashes
            document.getElementById('cpuUsage').textContent = '-';
            document.getElementById('cpuUsageAvg').textContent = '-';
            document.getElementById('cpuUsageMax').textContent = '-';
            document.getElementById('memoryUsage').textContent = '-';
            document.getElementById('memoryUsageAvg').textContent = '-';
            document.getElementById('memoryUsageMax').textContent = '-';
            document.getElementById('ioReadSpeed').textContent = '-';
            document.getElementById('ioWriteSpeed').textContent = '-';
            document.getElementById('ioReadAvg').textContent = '-';
            document.getElementById('ioReadMax').textContent = '-';
            document.getElementById('ioWriteAvg').textContent = '-';
            document.getElementById('ioWriteMax').textContent = '-';
            document.getElementById('memoryInteractionScope').textContent = '-';
            document.getElementById('memoryInteractionRate').textContent = '-';
            document.getElementById('memoryInteractionStatsScope').textContent = '-';
            document.getElementById('memoryInteractionAvg').textContent = '-';
            document.getElementById('memoryInteractionMax').textContent = '-';
            document.getElementById('sessionDuration').textContent = '-';
            document.getElementById('trajectoryLengthSystem').textContent = '-';
            // 添加时间信息的错误状态
            document.getElementById('cur_time_consu').textContent = '-';
            document.getElementById('cur_time_icp').textContent = '-';
            document.getElementById('cur_time_map_incre').textContent = '-';
        }
    }

    updateGnssStatusUI(gnssData) {
        if (gnssData) {
            // Update GNSS satellites
            if (gnssData.satellites !== undefined) {
                document.getElementById('gnssSatellites').textContent = gnssData.satellites;
            } else {
                document.getElementById('gnssSatellites').textContent = '-';
            }

            // Update GNSS fix status based on pos_type
            let fixStatus = 'Not available or invalid';
            const posType = gnssData.posType || 0;

            switch (posType) {
                case 0:
                    fixStatus = 'Invalid';
                    break;
                case 1:
                    fixStatus = 'Single point';
                    break;
                case 2:
                    fixStatus = 'DGNSS';
                    break;
                case 4:
                    fixStatus = 'RTK Fixed';
                    break;
                case 5:
                    fixStatus = 'RTK Float';
                    break;
                case 6:
                    fixStatus = 'Dead Reckoning';
                    break;
                default:
                    fixStatus = 'Unknown (' + posType + ')';
                    break;
            }
            document.getElementById('gnssFixStatus').textContent = fixStatus;

            // Update GNSS RMS (horizontal/vertical)
            if (gnssData.hrms !== undefined && gnssData.vrms !== undefined) {
                document.getElementById('gnssRms').textContent =
                    `${gnssData.hrms.toFixed(2)}m / ${gnssData.vrms.toFixed(2)}m`;
            } else {
                document.getElementById('gnssRms').textContent = '-';
            }

            // Update GNSS DOP (horizontal/vertical)
            if (gnssData.hdop !== undefined && gnssData.vdop !== undefined) {
                document.getElementById('gnssDop').textContent =
                    `${gnssData.hdop.toFixed(1)} / ${gnssData.vdop.toFixed(1)}`;
            } else {
                document.getElementById('gnssDop').textContent = '-';
            }
        } else {
            // Error state - show dashes
            document.getElementById('gnssSatellites').textContent = '-';
            document.getElementById('gnssFixStatus').textContent = '-';
            document.getElementById('gnssRms').textContent = '-';
            document.getElementById('gnssDop').textContent = '-';
        }
    }
    
    startStatusUpdates() {
        // Update status every 500ms for faster response
        setInterval(async () => {
            await this.fetchSystemStatus();
        }, 500);
        
        // Update system resources every 1 seconds (less frequent to reduce load)
        setInterval(async () => {
            await this.fetchSystemResources();
        }, 1000);
        
        // Update backend graph data every 2 seconds (less frequent to reduce load)
        setInterval(async () => {
            if (this.settings.showBackendGraph) {
                await this.updateBackendGraph();
            }
        }, 2000);
        
        // Initial status and resource checks
        this.fetchSystemStatus();
        this.fetchSystemResources();
    }
    
    stopUpdates() {
        if (this.updateInterval) {
            clearInterval(this.updateInterval);
            this.updateInterval = null;
        }
    }
    
    animate() {
        requestAnimationFrame(() => this.animate());
        
        if (this.controls) {
            this.controls.update();
        }
        
        if (this.settings.cameraFollowEnabled && this.cameraFollowTarget) {
            this.updateCameraFollowing();
        }
        
        this.renderer.render(this.scene, this.camera);
    }
    
    // Camera following methods
    updateCameraFollowing() {
        if (!this.cameraFollowTarget) return;
        
        // Smoothly interpolate camera position
        this.cameraTargetPosition.lerp(this.cameraFollowTarget.position, this.settings.cameraFollowSmoothing);
        
        // Update controls target to follow the moving target
        if (this.controls) {
            this.controls.target.copy(this.cameraTargetPosition);
        }
    }
    
    createCameraFollowTarget() {
        // Create an invisible object to follow
        const geometry = new THREE.BoxGeometry(0.1, 0.1, 0.1);
        const material = new THREE.MeshBasicMaterial({ 
            transparent: true, 
            opacity: 0.0 
        });
        this.cameraFollowTarget = new THREE.Mesh(geometry, material);
        this.scene.add(this.cameraFollowTarget);
    }
    
    updateCameraFollowTarget(position, orientation) {
        if (!this.cameraFollowTarget) {
            this.createCameraFollowTarget();
        }
        
        if (position && position.length >= 3) {
            this.cameraFollowTarget.position.set(position[0], position[1], position[2]);
        }
        
        if (orientation) {
            // Convert orientation matrix to Three.js matrix
            const matrix = new THREE.Matrix4();
            matrix.set(
                orientation[0][0], orientation[0][1], orientation[0][2], 0,
                orientation[1][0], orientation[1][1], orientation[1][2], 0,
                orientation[2][0], orientation[2][1], orientation[2][2], 0,
                0, 0, 0, 1
            );
            this.cameraFollowTarget.setRotationFromMatrix(matrix);
        }
    }
    
    enableCameraFollowing() {
        this.settings.cameraFollowEnabled = true;
        // Keep all controls enabled - user can still control view
        this.controls.enablePan = true;
        this.controls.enableRotate = true;
        this.controls.enableZoom = true;
        document.getElementById('cameraFollowToggle').textContent = 'Disable Following';
    }
    
    disableCameraFollowing() {
        this.settings.cameraFollowEnabled = false;
        // Re-enable all controls
        this.controls.enablePan = true;
        this.controls.enableRotate = true;
        this.controls.enableZoom = true;
        document.getElementById('cameraFollowToggle').textContent = 'Enable Following';
    }
    
    toggleCameraFollowing() {
        if (this.settings.cameraFollowEnabled) {
            this.disableCameraFollowing();
        } else {
            this.enableCameraFollowing();
        }
    }
    
    setupMobileInterface() {
        // Mobile controls toggle
        const mobileToggle = document.getElementById('mobileToggle');
        const infoToggle = document.getElementById('infoToggle');
        const controls = document.getElementById('controls');
        const info = document.getElementById('info');
        let controlsExpanded = false;
        let infoExpanded = false;

        // Controls toggle functionality
        mobileToggle.addEventListener('click', () => {
            controlsExpanded = !controlsExpanded;
            if (controlsExpanded) {
                controls.classList.add('expanded');
                mobileToggle.textContent = '✕ Controls';
                mobileToggle.style.background = 'rgba(244, 67, 54, 0.8)'; // Red when expanded
            } else {
                controls.classList.remove('expanded');
                mobileToggle.textContent = 'Controls';
                mobileToggle.style.background = 'rgba(0, 0, 0, 0.8)'; // Back to black
            }
        });

        // Info toggle functionality
        infoToggle.addEventListener('click', () => {
            infoExpanded = !infoExpanded;
            if (infoExpanded) {
                info.classList.add('expanded');
                infoToggle.textContent = '✕ Live Data';
                infoToggle.style.background = 'rgba(244, 67, 54, 0.8)'; // Red when expanded
            } else {
                info.classList.remove('expanded');
                infoToggle.textContent = 'Live Data';
                infoToggle.style.background = 'rgba(0, 0, 0, 0.8)'; // Back to black
            }
        });

        // Auto-hide panels on mobile when interacting with 3D scene
        this.renderer.domElement.addEventListener('touchstart', () => {
            if (window.innerWidth <= 768) {
                if (controlsExpanded) {
                    controls.classList.remove('expanded');
                    controlsExpanded = false;
                    mobileToggle.textContent = 'Controls';
                    mobileToggle.style.background = 'rgba(0, 0, 0, 0.8)';
                }
                if (infoExpanded) {
                    info.classList.remove('expanded');
                    infoExpanded = false;
                    infoToggle.textContent = 'Live Data';
                    infoToggle.style.background = 'rgba(0, 0, 0, 0.8)';
                }
            }
        });

        // Initial state for mobile
        if (window.innerWidth <= 768) {
            mobileToggle.textContent = 'Controls';
            infoToggle.textContent = 'Live Data';
        }
    }

    onWindowResize() {
        this.camera.aspect = window.innerWidth / window.innerHeight;
        this.camera.updateProjectionMatrix();
        this.renderer.setSize(window.innerWidth, window.innerHeight);
        
        // Reset mobile interface state on resize
        const controls = document.getElementById('controls');
        const info = document.getElementById('info');
        const mobileToggle = document.getElementById('mobileToggle');
        const infoToggle = document.getElementById('infoToggle');
        
        if (window.innerWidth <= 768) {
            controls.classList.remove('expanded');
            info.classList.remove('expanded');
            mobileToggle.textContent = 'Controls';
            infoToggle.textContent = 'Live Data';
            mobileToggle.style.background = 'rgba(0, 0, 0, 0.8)';
            infoToggle.style.background = 'rgba(0, 0, 0, 0.8)';
        } else {
            controls.classList.remove('expanded');
            info.classList.remove('expanded');
        }
    }
    
    // Backend graph visualization methods
    updateBackendGraphVisualization(data) {
        if (!this.settings.showBackendGraph) {
            this.clearBackendGraph();
            return;
        }
        
        // Create or update the graph group
        if (!this.backendGraphGroup) {
            this.backendGraphGroup = new THREE.Group();
            this.scene.add(this.backendGraphGroup);
        }
        
        // Clear existing graph elements
        while (this.backendGraphGroup.children.length > 0) {
            this.backendGraphGroup.remove(this.backendGraphGroup.children[0]);
        }
        
        // Add vertices (poses)
        if (data.vertices && data.vertices.length > 0) {
            this.addGraphVertices(data.vertices);
        }
        
        // Add edges
        if (data.odometryEdges && data.odometryEdges.length > 0) {
            this.addGraphEdges(data.odometryEdges, data.vertices, 0x00ff00); // Green for odometry
        }
        
        if (data.gnssEdges && data.gnssEdges.length > 0) {
            this.addGraphGnssEdges(data.gnssEdges, data.vertices, 0x0000ff); // Blue for GNSS
        }
        
        if (data.loopClosureEdges && data.loopClosureEdges.length > 0) {
            this.addGraphEdges(data.loopClosureEdges, data.vertices, 0xff0000); // Red for loop closure
        }
    }
    
    addGraphVertices(vertices) {
        const geometry = new THREE.SphereGeometry(this.settings.graphVertexSize, 8, 6);
        const material = new THREE.MeshBasicMaterial({ 
            color: this.settings.graphVertexColor,
            transparent: true,
            opacity: 0.8
        });
        
        vertices.forEach((vertex, index) => {
            if (vertex.position && vertex.position.length >= 3) {
                const mesh = new THREE.Mesh(geometry, material);
                mesh.position.set(vertex.position[0], vertex.position[1], vertex.position[2]);
                this.backendGraphGroup.add(mesh);
            }
        });
    }
    
    addGraphEdges(edges, vertices, color) {
        if (!vertices || vertices.length === 0) return;
        
        const material = new THREE.LineBasicMaterial({ 
            color: color,
            transparent: true,
            opacity: 0.6,
            linewidth: this.settings.graphEdgeThickness
        });
        
        edges.forEach(edge => {
            if (edge.from !== undefined && edge.to !== undefined && 
                vertices[edge.from] && vertices[edge.to]) {
                
                const fromVertex = vertices[edge.from];
                const toVertex = vertices[edge.to];
                
                if (fromVertex.position && toVertex.position && 
                    fromVertex.position.length >= 3 && toVertex.position.length >= 3) {
                    
                    const geometry = new THREE.BufferGeometry().setFromPoints([
                        new THREE.Vector3(fromVertex.position[0], fromVertex.position[1], fromVertex.position[2]),
                        new THREE.Vector3(toVertex.position[0], toVertex.position[1], toVertex.position[2])
                    ]);
                    
                    const line = new THREE.Line(geometry, material);
                    this.backendGraphGroup.add(line);
                }
            }
        });
    }
    
    addGraphGnssEdges(gnssEdges, vertices, color) {
        if (!vertices || vertices.length === 0) return;
        
        const material = new THREE.LineBasicMaterial({ 
            color: color,
            transparent: true,
            opacity: 0.6,
            linewidth: this.settings.graphEdgeThickness
        });
        
        gnssEdges.forEach(edge => {
            if (edge.vertexId !== undefined && edge.gnssPosition && 
                vertices[edge.vertexId]) {
                
                const vertex = vertices[edge.vertexId];
                
                if (vertex.position && vertex.position.length >= 3 && 
                    edge.gnssPosition.length >= 3) {
                    
                    const geometry = new THREE.BufferGeometry().setFromPoints([
                        new THREE.Vector3(vertex.position[0], vertex.position[1], vertex.position[2]),
                        new THREE.Vector3(edge.gnssPosition[0], edge.gnssPosition[1], edge.gnssPosition[2])
                    ]);
                    
                    const line = new THREE.Line(geometry, material);
                    this.backendGraphGroup.add(line);
                }
            }
        });
    }
    
    clearBackendGraph() {
        if (this.backendGraphGroup) {
            this.scene.remove(this.backendGraphGroup);
            this.backendGraphGroup = null;
        }
    }
    
    updateColorModeVisibility() {
        this.accumulatedClouds.forEach(cloud => {
            cloud.visible = true;
        });
        this.accumulatedCloudsDownsampled.forEach(cloud => {
            cloud.visible = this.settings.showDownsampledClouds;
        });
    }
    
    updateBackendGraphVisibility() {
        if (this.settings.showBackendGraph) {
            // Trigger an update to fetch and display the graph
            this.updateBackendGraph();
        } else {
            this.clearBackendGraph();
        }
    }
    
    updateBackendGraphColors() {
        if (this.backendGraphGroup && this.settings.showBackendGraph) {
            // Update vertex colors
            this.backendGraphGroup.children.forEach(child => {
                if (child instanceof THREE.Mesh) {
                    child.material.color.setHex(this.settings.graphVertexColor);
                }
            });
        }
    }
    
    updateBackendGraphVertexSize() {
        if (this.backendGraphGroup && this.settings.showBackendGraph) {
            // Recreate vertices with new size
            this.updateBackendGraph();
        }
    }
    
    updateBackendGraphEdgeThickness() {
        if (this.backendGraphGroup && this.settings.showBackendGraph) {
            // Recreate edges with new thickness
            this.updateBackendGraph();
        }
    }
    
}

// Initialize the visualizer when the page loads
document.addEventListener('DOMContentLoaded', () => {
    new LidarVisualizer();
}); 
