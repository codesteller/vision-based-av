# Vision-Based Autonomous Vehicle Stack

A complete ROS2 Humble autonomous driving stack using vision-based perception with OAK-D camera.

## Overview

This project implements a modular autonomous vehicle stack with:

- **Perception**: OAK-D camera driver, YOLO object detection, semantic segmentation
- **Mapping**: Occupancy grid generation from depth and perception data
- **Planning**: RRT* path planner with kinematic constraints
- **Control**: Pure Pursuit lateral control + PID longitudinal control
- **Interface**: Drive-by-Wire ECU bridge with CAN support

## Architecture

```
┌─────────────────────────────────────────────────────────────────────────┐
│                           av_bringup                                     │
│                    (Launch files & Configuration)                        │
└─────────────────────────────────────────────────────────────────────────┘
                                    │
        ┌───────────────────────────┼───────────────────────────┐
        ▼                           ▼                           ▼
┌───────────────┐           ┌───────────────┐           ┌───────────────┐
│  av_perception│           │  av_mapping   │           │  av_planning  │
├───────────────┤           ├───────────────┤           ├───────────────┤
│oak_camera_drv │           │occupancy_grid │           │ rrt_planner   │
│yolo_detector  │──────────▶│               │──────────▶│               │
│segmentation   │           │               │           │               │
└───────────────┘           └───────────────┘           └───────────────┘
                                                                │
                                                                ▼
                                                        ┌───────────────┐
                                                        │  av_control   │
                                                        ├───────────────┤
                                                        │waypoint_ctrl  │
                                                        │dbw_interface  │
                                                        └───────────────┘
                                                                │
                                                                ▼
                                                        ┌───────────────┐
                                                        │ Vehicle ECU   │
                                                        │   (CAN Bus)   │
                                                        └───────────────┘
```

## Packages

### Perception (`src/av_perception/`)

| Package | Description |
|---------|-------------|
| `oak_camera_driver` | OAK-D camera interface with RGB, depth, and stereo |
| `yolo_detector` | YOLOv8/v11 object detection with ONNX runtime |
| `segmentation` | Semantic segmentation for drivable area detection |

### Mapping (`src/av_mapping/`)

| Package | Description |
|---------|-------------|
| `occupancy_grid` | 2D occupancy grid from depth and perception data |

### Planning (`src/av_planning/`)

| Package | Description |
|---------|-------------|
| `rrt_planner` | RRT* path planner with informed sampling |

### Control (`src/av_control/`)

| Package | Description |
|---------|-------------|
| `waypoint_controller` | Pure Pursuit + PID path following |
| `dbw_interface` | Drive-by-Wire ECU communication bridge |

### Interfaces (`src/adas_interfaces/`)

Custom ROS2 message definitions for detection, control commands, and vehicle feedback.

## Prerequisites

- Ubuntu 22.04
- ROS2 Humble
- Python 3.10+
- OAK-D camera (for real hardware)

## Installation

```bash
# Create workspace
mkdir -p ~/av_ws/src
cd ~/av_ws/src

# Clone repository
git clone https://github.com/codesteller/vision-based-av.git

# Install dependencies
cd ~/av_ws
rosdep install --from-paths src --ignore-src -r -y

# Install Python dependencies
pip3 install depthai opencv-python ultralytics onnxruntime-gpu

# Build
colcon build --symlink-install

# Source
source install/setup.bash
```

## Usage

### Full Stack (Simulation)
```bash
ros2 launch av_bringup simulation.launch.py
```

### Full Stack (Real Hardware)
```bash
ros2 launch av_bringup bringup.launch.py use_sim:=false
```

### Perception Only
```bash
ros2 launch av_bringup perception.launch.py
```

### Individual Packages
```bash
# Camera only
ros2 launch oak_camera_driver camera.launch.py

# Detection
ros2 launch yolo_detector detector.launch.py

# Path planning
ros2 launch rrt_planner planner.launch.py
```

## Topics

### Perception
| Topic | Type | Description |
|-------|------|-------------|
| `/camera/rgb/image_raw` | sensor_msgs/Image | RGB image |
| `/camera/depth/image_raw` | sensor_msgs/Image | Depth image |
| `/detection/detections` | adas_interfaces/DetectionArray | Object detections |
| `/segmentation/drivable` | sensor_msgs/Image | Drivable area mask |

### Mapping
| Topic | Type | Description |
|-------|------|-------------|
| `/occupancy_grid` | nav_msgs/OccupancyGrid | 2D occupancy grid |

### Planning
| Topic | Type | Description |
|-------|------|-------------|
| `/planned_path` | nav_msgs/Path | Planned path waypoints |
| `/goal_pose` | geometry_msgs/PoseStamped | Goal pose input |

### Control
| Topic | Type | Description |
|-------|------|-------------|
| `/dbw/steering_cmd` | adas_interfaces/SteeringCommand | Steering command |
| `/dbw/throttle_cmd` | adas_interfaces/ThrottleCommand | Throttle command |
| `/dbw/brake_cmd` | adas_interfaces/BrakeCommand | Brake command |
| `/odom` | nav_msgs/Odometry | Vehicle odometry |

## Configuration

Configuration files are located in each package's `config/` directory:

- `oak_camera_driver/config/camera_params.yaml` - Camera settings
- `yolo_detector/config/detector_params.yaml` - Detection model settings
- `rrt_planner/config/planner_params.yaml` - Planner parameters
- `waypoint_controller/config/controller_params.yaml` - Control gains
- `dbw_interface/config/dbw_params.yaml` - DBW settings

## Build Instructions

### Quick Start Commands

```bash
# Source the workspace
source /opt/ros/humble/setup.bash
source install/setup.bash

# Run simulation (with DBW emulator)
ros2 launch av_bringup simulation.launch.py

# Run perception only
ros2 launch av_bringup perception.launch.py

# Run full stack (real hardware)
ros2 launch av_bringup bringup.launch.py
```

### Next Steps

1. **Download YOLO model**: Place YOLOv8/v11 weights in `yolo_detector/models/`
2. **Configure segmentation model**: Add DeepLabV3 ONNX model
3. **Test with OAK-D camera**: Connect camera and run perception stack
4. **Tune parameters**: Adjust configs in each package's `config/` directory

## License

MIT License - see LICENSE file for details.

## Authors

- codesteller
