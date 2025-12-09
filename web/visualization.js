// LIDAR Point Cloud Visualization
class LidarVisualizer {
    constructor() {
        this.scene = null;
        this.camera = null;
        this.renderer = null;
        this.controls = null;
        this.pointCloud = null;
        this.accumulatedClouds = [];
        this.trajectoryLine = null;
        this.currentPositionMarker = null;
        this.isPlaying = true;
        this.updateInterval = null;
        this.lastUpdateTime = 0;
        this.frameRate = 0;
        this.lioProcessRunning = false;
        this.needsColorUpdate = false;
        this.lastPointCloudData = null;
        
        // Visualization settings
        this.settings = {
            pointSize: 0.05,
            pointOpacity: 0.1,
            colorMode: 'height',
            uniformColor: 0x00ff88,
            maxRange: 50,
            showTrajectory: true,
            trajectoryColor: 0xff0000,
            accumulateClouds: true,
            maxClouds: 200
        };
        
        this.init();
        this.setupControls();
        this.setupMobileInterface();
        this.startUpdates();
        this.startStatusUpdates();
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
        const axesHelper = new THREE.AxesHelper(5);
        this.scene.add(axesHelper);
        
        // Add grid (rotate to XY plane for Z-up coordinate system)
        const gridHelper = new THREE.GridHelper(20, 20, 0x444444, 0x222222);
        gridHelper.rotateX(Math.PI / 2); // Rotate grid to lie in XY plane instead of XZ
        this.scene.add(gridHelper);
        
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
        // LIO toggle button
        document.getElementById('lioToggle').addEventListener('click', () => {
            this.toggleLioProcess();
        });
        
        // Play/Pause button
        document.getElementById('playPause').addEventListener('click', () => {
            this.isPlaying = !this.isPlaying;
            document.getElementById('playPause').textContent = this.isPlaying ? 'Pause' : 'Play';
            
            if (this.isPlaying) {
                this.startUpdates();
            } else {
                this.stopUpdates();
            }
        });
        
        // Reset view button (updated for Z-up coordinate system)
        document.getElementById('reset').addEventListener('click', () => {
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
            this.updatePointCloudColors();
            // Trigger immediate update with last data
            if (this.lastPointCloudData) {
                this.updatePointCloud(this.lastPointCloudData);
            }
        });
        
        // Uniform color control
        document.getElementById('uniformColor').addEventListener('change', (e) => {
            this.settings.uniformColor = parseInt(e.target.value.replace('#', '0x'));
            if (this.settings.colorMode === 'uniform') {
                this.updatePointCloudColors();
                // Trigger immediate update with last data
                if (this.lastPointCloudData) {
                    this.updatePointCloud(this.lastPointCloudData);
                }
            }
        });
        
        // Max range control
        const maxRangeSlider = document.getElementById('maxRange');
        maxRangeSlider.addEventListener('input', (e) => {
            this.settings.maxRange = parseInt(e.target.value);
            document.getElementById('maxRangeValue').textContent = this.settings.maxRange;
            // Trigger immediate update to refilter points
            if (this.lastPointCloudData) {
                this.updatePointCloud(this.lastPointCloudData);
            }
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
        
        document.getElementById('clearClouds').addEventListener('click', () => {
            this.clearAccumulatedClouds();
        });
        
        // Camera preset buttons (updated for Z-up coordinate system)
        document.getElementById('topView').addEventListener('click', () => {
            this.camera.position.set(0, 0, 30); // Top view: looking down Z-axis
            this.camera.lookAt(0, 0, 0);
        });
        
        document.getElementById('sideView').addEventListener('click', () => {
            this.camera.position.set(0, 30, 5); // Side view: looking along Y-axis
            this.camera.lookAt(0, 0, 0);
        });
        
        document.getElementById('frontView').addEventListener('click', () => {
            this.camera.position.set(30, 0, 5); // Front view: looking along X-axis
            this.camera.lookAt(0, 0, 0);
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
    
    updatePointCloud(data) {
        if (!data || !data.points) return;
        
        // Store data for potential color updates
        this.lastPointCloudData = data;
        
        // Check if we need to rebuild due to color mode change or new data
        const needsRebuild = !this.pointCloud || this.needsColorUpdate || 
                           (this.lastFrameCount !== data.frame);
        
        if (!needsRebuild) return;
        
        this.lastFrameCount = data.frame;
        this.needsColorUpdate = false;
        
        // Update trajectory
        this.updateTrajectory(data.trajectory, data.currentPosition);
        
        if (this.settings.accumulateClouds) {
            this.updateAccumulatedClouds(data);
        } else {
            this.updateCurrentCloudOnly(data);
        }
    }
    
    updateCurrentCloudOnly(data) {
        // Remove existing point cloud
        if (this.pointCloud) {
            this.scene.remove(this.pointCloud);
            this.pointCloud.geometry.dispose();
            this.pointCloud.material.dispose();
        }
        
        const {positions, colors, validPointCount} = this.processPointCloudData(data.points);
        
        // Create and add new point cloud
        this.pointCloud = this.createPointCloudMesh(positions, colors);
        this.scene.add(this.pointCloud);
        
        // Update UI
        this.updateUI(data, validPointCount);
    }
    
    updateAccumulatedClouds(data) {
        // Process new point cloud data
        const {positions, colors, validPointCount} = this.processPointCloudData(data.points);
        
        if (validPointCount > 0) {
            // Add new cloud to accumulation
            const newCloud = this.createPointCloudMesh(positions, colors);
            this.accumulatedClouds.push(newCloud);
            this.scene.add(newCloud);
            
            // Limit number of accumulated clouds
            this.limitAccumulatedClouds();
        }
        
        // Update UI with total accumulated points
        const totalPoints = this.accumulatedClouds.reduce((total, cloud) => {
            return total + (cloud.geometry.attributes.position.count || 0);
        }, 0);
        
        this.updateUI(data, totalPoints);
    }
    
    processPointCloudData(points) {
        const positions = [];
        const colors = [];
        
        // Single pass: filter and color in one loop
        for (let i = 0; i < points.length; i++) {
            const [x, y, z, intensity] = points[i];
            const distance = Math.sqrt(x*x + y*y + z*z);
            
            if (distance <= this.settings.maxRange) {
                // Add position
                positions.push(x, y, z);
                
                // Calculate and add color
                const color = this.getPointColor(x, y, z, intensity, distance);
                colors.push(color.r, color.g, color.b);
            }
        }
        
        return {
            positions: new Float32Array(positions),
            colors: new Float32Array(colors),
            validPointCount: positions.length / 3
        };
    }
    
    createPointCloudMesh(positions, colors) {
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
        
        const material = new THREE.PointsMaterial({
            size: this.settings.pointSize,
            vertexColors: true,
            transparent: true,
            opacity: this.settings.pointOpacity
        });
        
        return new THREE.Points(geometry, material);
    }
    
    limitAccumulatedClouds() {
        while (this.accumulatedClouds.length > this.settings.maxClouds) {
            const oldCloud = this.accumulatedClouds.shift();
            this.scene.remove(oldCloud);
            oldCloud.geometry.dispose();
            oldCloud.material.dispose();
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
    }
    
    getPointColor(x, y, z, intensity, distance) {
        const color = new THREE.Color();
        
        switch (this.settings.colorMode) {
            case 'height':
                // Color by height (Z coordinate in Z-up system)
                const heightNorm = Math.max(0, Math.min(1, (z + 5) / 10)); // Normalize to 0-1
                color.setHSL(0.7 - heightNorm * 0.7, 1.0, 0.5); // Blue to red
                break;
                
            case 'intensity':
                // Color by intensity
                const intensityNorm = Math.max(0, Math.min(1, intensity / 255));
                color.setHSL(0, 0, intensityNorm); // Grayscale
                break;
                
            case 'distance':
                // Color by distance
                const distanceNorm = Math.max(0, Math.min(1, distance / this.settings.maxRange));
                color.setHSL(0.3 - distanceNorm * 0.3, 1.0, 0.5); // Green to red
                break;
                
            case 'uniform':
                // Uniform color
                color.setHex(this.settings.uniformColor);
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
    }
    
    updatePointCloudColors() {
        // Instead of expensive per-point recalculation, just set a flag
        // to regenerate colors on next point cloud update
        this.needsColorUpdate = true;
    }
    
    updateTrajectory(trajectoryPoints, currentPosition) {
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
        
        if (!this.settings.showTrajectory || !trajectoryPoints || trajectoryPoints.length < 2) {
            return;
        }
        
        // Create trajectory line
        const points = trajectoryPoints.map(pos => new THREE.Vector3(pos[0], pos[1], pos[2]));
        const geometry = new THREE.BufferGeometry().setFromPoints(points);
        const material = new THREE.LineBasicMaterial({ 
            color: this.settings.trajectoryColor,
            linewidth: 3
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
    
    updateUI(data, filteredPointCount) {
        document.getElementById('frameNumber').textContent = data.frame || '-';
        document.getElementById('pointCount').textContent = `${filteredPointCount} / ${data.pointCount || 0}`;
        document.getElementById('timestamp').textContent = data.timestamp ? data.timestamp.toFixed(3) : '-';
        document.getElementById('duration').textContent = data.duration ? `${(data.duration * 1000).toFixed(1)}ms` : '-';
        document.getElementById('imuCount').textContent = (data.imuData && data.imuData.length) || '-';
        
        // Update position and trajectory info
        if (data.currentPosition) {
            const pos = data.currentPosition;
            document.getElementById('currentPosition').textContent = 
                `[${pos[0].toFixed(2)}, ${pos[1].toFixed(2)}, ${pos[2].toFixed(2)}]`;
        }
        document.getElementById('trajectoryLength').textContent = 
            (data.trajectory && data.trajectory.length) ? `${data.trajectory.length} points` : '-';
        
        // Update cloud count info
        if (this.settings.accumulateClouds) {
            document.getElementById('cloudCount').textContent = `${this.accumulatedClouds.length} accumulated`;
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
    
    startUpdates() {
        if (this.updateInterval) return;
        
        this.updateInterval = setInterval(async () => {
            if (this.isPlaying && this.lioProcessRunning) {
                const data = await this.fetchPointCloudData();
                if (data) {
                    this.updatePointCloud(data);
                }
            }
        }, 100); // Update every 100ms (10 Hz)
    }
    
    async toggleLioProcess() {
        try {
            // Clear visualization regardless of current state for fresh start
            this.clearAccumulatedClouds();
            
            // Immediately stop fetching if we're stopping the process
            if (this.lioProcessRunning) {
                this.lioProcessRunning = false;
            }
            
            const response = await fetch('/api/toggle');
            const result = await response.json();
            console.log('LIO process toggled:', result);
            this.updateLioStatus(result.running);
        } catch (error) {
            console.error('Error toggling LIO process:', error);
        }
    }
    
    async fetchSystemStatus() {
        try {
            const response = await fetch('/api/status');
            if (!response.ok) {
                throw new Error(`HTTP error! status: ${response.status}`);
            }
            const data = await response.json();
            this.updateLioStatus(data.lioProcessing);
            return data;
        } catch (error) {
            console.error('Error fetching system status:', error);
            return null;
        }
    }
    
    updateLioStatus(isRunning) {
        const statusElement = document.getElementById('lioStatus');
        const toggleButton = document.getElementById('lioToggle');
        
        this.lioProcessRunning = isRunning;
        
        if (isRunning) {
            statusElement.textContent = 'LIO Process: Running';
            statusElement.className = 'lio-status running';
            toggleButton.textContent = 'Stop LIO';
            toggleButton.className = 'lio-btn lio-stop';
        } else {
            statusElement.textContent = 'LIO Process: Stopped';
            statusElement.className = 'lio-status stopped';
            toggleButton.textContent = 'Start LIO';
            toggleButton.className = 'lio-btn lio-start';
            
            // Note: clearing is now handled in toggleLioProcess for both start and stop
        }
    }
    
    startStatusUpdates() {
        // Update status every 500ms for faster response
        setInterval(async () => {
            await this.fetchSystemStatus();
        }, 500);
        
        // Initial status check
        this.fetchSystemStatus();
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
        
        this.renderer.render(this.scene, this.camera);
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
}

// Initialize the visualizer when the page loads
document.addEventListener('DOMContentLoaded', () => {
    new LidarVisualizer();
}); 