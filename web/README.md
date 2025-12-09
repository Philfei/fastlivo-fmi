# LIDAR Point Cloud Web Visualization

This directory contains the web-based visualization system for real-time LIDAR point cloud data.

## Features

- **Real-time 3D Point Cloud Visualization**: View processed LIDAR point clouds (feats_down_world) in world coordinates
- **Trajectory Visualization**: Real-time trajectory plotting of estimated position (state.pos_end)
- **Fresh Data Processing**: Each start begins with fresh data collection (no accumulated buffers)
- **Complete Process Control**: True start/stop of both data collection and processing
- **Interactive Controls**: Adjust point size, colors, and viewing angles
- **Multiple Color Modes**: 
  - Height-based coloring (blue to red gradient)
  - Intensity-based coloring (grayscale)
  - Distance-based coloring (green to red gradient)
  - Uniform color
- **Trajectory Controls**: Show/hide trajectory and customize trajectory color
- **Live Data Display**: Shows frame count, point count, current position, trajectory length, and IMU data
- **Camera Presets**: Quick access to top, side, and front views
- **Range Filtering**: Filter points by maximum distance

## Usage

1. **Start the Application**: Run your LIDAR-IMU odometry application
2. **Open Browser**: Navigate to `http://localhost:8080`
3. **Control System**: Use the Start/Stop buttons to control LIDAR processing
4. **View Point Cloud**: The visualization updates in real-time when LIDAR is running

## Controls

### System Controls
- **Start LIO**: Begin fresh LIDAR data collection and LIO processing
- **Stop LIO**: Completely stop LIO process and data collection (clears all buffers)
- **System Status**: Shows current LIO processing state

### Visualization Controls
- **Pause/Resume Updates**: Control visualization refresh (LIDAR processing continues)
- **Reset View**: Return camera to default position
- **Point Size**: Adjust the size of rendered points (1-10)
- **Color Mode**: Choose how points are colored
- **Max Range**: Filter points beyond specified distance (10-200m)

### Camera Controls
- **Mouse**: 
  - Left click + drag: Rotate view
  - Right click + drag: Pan view
  - Scroll wheel: Zoom in/out
- **Preset Views**:
  - Top View: Bird's eye view from above
  - Side View: Profile view from the side
  - Front View: Forward-facing view

### Color Modes
- **Height**: Colors points based on Z-coordinate (blue=low, red=high)
- **Intensity**: Uses LIDAR intensity values (grayscale)
- **Distance**: Colors by distance from origin (green=near, red=far)
- **Uniform**: Single color for all points

## Technical Details

- **Frontend**: HTML5 + Three.js for 3D rendering
- **Backend**: C++ HTTP server serving JSON data
- **Update Rate**: ~10 Hz (configurable)
- **Data Format**: JSON with XYZ coordinates and intensity values
- **Coordinate System**: Standard robotics Z-up convention (X=forward, Y=left, Z=up)

## API Endpoints

- `GET /`: Main visualization page
- `GET /api/processed`: JSON endpoint returning processed point cloud and trajectory data
- `GET /api/status`: JSON endpoint returning system status
- `GET /api/start`: Start LIDAR processing
- `GET /api/stop`: Stop LIDAR processing
- `GET /api/pointcloud`: JSON endpoint returning raw point cloud data (legacy)

## Troubleshooting

1. **No Data Appearing**: 
   - Check that the LIDAR device is connected and streaming data
   - Verify the web server started successfully (check console logs)

2. **Slow Performance**:
   - Reduce point cloud size by decreasing max range
   - Adjust point size to smaller values
   - Close other browser tabs using WebGL

3. **Connection Issues**:
   - Ensure port 8080 is not blocked by firewall
   - Check network connectivity to localhost

## Mobile Support

The visualization is fully responsive and optimized for mobile devices:

- **Adaptive Layout**: Controls and info panels automatically resize and reposition for smaller screens
- **Toggle Controls**: On mobile, controls are hidden by default with a toggle button to show/hide them
- **Touch-Friendly**: All buttons and sliders are sized appropriately for touch interaction
- **Auto-Hide**: Controls automatically hide when interacting with the 3D scene on mobile
- **Landscape Support**: Special optimizations for landscape orientation on mobile devices

### Mobile Interaction
- **Tap "Controls"** button (top-left) to show/hide visualization settings
- **Tap "Live Data"** button (top-right) to show/hide real-time statistics
- **Touch and drag** to rotate the 3D view
- **Pinch to zoom** in and out
- **Two-finger drag** to pan the view
- **Both panels** automatically hide when you start interacting with the point cloud
- **Visual feedback**: Toggle buttons turn red when panels are open

## Browser Compatibility

- Chrome/Chromium (recommended)
- Firefox
- Safari
- Edge
- Mobile browsers (iOS Safari, Chrome Mobile, Samsung Internet)

Requires WebGL support for 3D rendering. 