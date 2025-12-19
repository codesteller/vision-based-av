# Vision-Based AV Stack - Implementation Plan

## Project Overview

This document outlines the implementation plan for a vision-based autonomous vehicle (AV) stack that integrates:
- **OAK-D Lite Camera**: Forward-facing stereo camera for RGB images and depth maps
- **IMU**: Inertial Measurement Unit for orientation and acceleration data
- **GPS**: Global Positioning System for outdoor navigation (Optional, future extension)
- **Jetson AGX Orin**: Edge compute platform for running the ROS2 stack
- **DBW (Drive-by-Wire)**: System for controlling vehicle steering, throttle, and brake via ADAS Interface Messages
- **ROS2 Humble**: Middleware for perception, planning, and control
- **TensorRT**: NVIDIA inference optimization for real-time performance on Jetson

---

## Implementation Phases

### Phase 1: Project Setup & Infrastructure

#### 1.1 ROS2 Workspace Setup
- [ ] Create ROS2 workspace directory structure
- [ ] Initialize colcon workspace
- [ ] Setup package dependencies in `package.xml`
- [ ] Configure CMakeLists.txt for each package

#### 1.2 Directory Structure
```
vision-based-av/
├── src/
│   ├── av_perception/          # Perception packages
│   │   ├── oak_camera_driver/  # OAK-D Lite camera interface
│   │   ├── yolo_detector/      # YOLOv11s object detection
│   │   └── segmentation/       # Drivable area segmentation
│   ├── av_mapping/             # Mapping packages
│   │   └── occupancy_grid/     # Occupancy grid generation
│   ├── av_planning/            # Planning packages
│   │   └── rrt_planner/        # RRT* path planning
│   ├── av_control/             # Control packages
│   │   ├── waypoint_follower/  # Waypoint controller
│   │   └── dbw_interface/      # Drive-by-Wire interface
│   └── adas_interfaces/        # ✅ ADAS interface messages (CREATED)
│       ├── msg/                # Message definitions
│       │   ├── SystemCommand.msg
│       │   ├── SystemFeedback.msg
│       │   ├── SteeringCommand.msg
│       │   ├── SteeringFeedback.msg
│       │   ├── ThrottleCommand.msg
│       │   ├── ThrottleFeedback.msg
│       │   ├── BrakeCommand.msg
│       │   ├── BrakeFeedback.msg
│       │   ├── DioCommand.msg
│       │   ├── DioFeedback.msg
│       │   ├── VehicleFeedback.msg
│       │   ├── BatteryFeedback.msg
│       │   ├── CalibrationCommand.msg
│       │   └── CalibrationFeedback.msg
│       ├── CMakeLists.txt
│       └── package.xml
├── config/                     # Configuration files
├── launch/                     # Launch files
├── rviz/                       # RViz configurations
├── docs/                       # Documentation
└── scripts/                    # Utility scripts
```

#### 1.3 Dependencies Installation
```bash
# ROS2 Humble (Jetson AGX Orin - Ubuntu 22.04)
sudo apt install ros-humble-desktop

# OAK-D Lite Camera Drivers
sudo apt install ros-humble-depthai-ros

# Jetson-specific: Install JetPack SDK (includes CUDA, cuDNN, TensorRT)
# Follow NVIDIA JetPack installation guide for AGX Orin

# Python dependencies
pip install ultralytics opencv-python numpy

# PyTorch for Jetson (use NVIDIA pre-built wheels)
# Download from: https://developer.nvidia.com/embedded/downloads
pip install torch torchvision  # Use Jetson-compatible wheels

# TensorRT Python bindings (included in JetPack)
pip install tensorrt

# Additional dependencies for model optimization
pip install onnx onnxruntime-gpu
```

---

### Phase 2: Perception Layer

#### 2.1 OAK-D Lite Camera Node (`oak_camera_driver`)
**Purpose**: Interface with OAK-D Lite camera for RGB and depth data

**Tasks**:
- [ ] Create ROS2 package `oak_camera_driver`
- [ ] Implement camera initialization and configuration
- [ ] Setup synchronized RGB-D publishing
- [ ] Implement camera calibration loading
- [ ] Add IMU data extraction from OAK-D (if available)

**Published Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | RGB image stream |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth map stream |
| `/camera/rgb/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration |
| `/camera/imu` | `sensor_msgs/Imu` | IMU data (if available) |

**Parameters**:
- `fps`: Camera frame rate (default: 30)
- `rgb_resolution`: RGB resolution (default: 1080p)
- `depth_resolution`: Depth resolution (default: 400p)
- `enable_imu`: Enable IMU data (default: true)

---

#### 2.2 YOLOv11s Object Detection Node (`yolo_detector`)
**Purpose**: Detect and track objects in the environment using YOLOv11s

**Tasks**:
- [ ] Create ROS2 package `yolo_detector`
- [ ] Integrate Ultralytics YOLOv11s model
- [ ] **Export YOLOv11s to TensorRT engine for Jetson AGX Orin**
- [ ] Implement TensorRT inference pipeline for optimized performance
- [ ] Implement object detection pipeline
- [ ] Add depth-based distance calculation for detected objects
- [ ] Implement object tracking (ByteTrack/DeepSORT)
- [ ] Create custom detection message type

**TensorRT Optimization**:
```bash
# Export YOLOv11s to TensorRT (run on Jetson AGX Orin)
from ultralytics import YOLO
model = YOLO('yolov11s.pt')
model.export(format='engine', device=0, half=True)  # FP16 for Jetson
```

**Subscribed Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | RGB image input |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth map input |

**Published Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/detection/objects` | `av_msgs/DetectionArray` | Detected objects with 3D positions |
| `/detection/image` | `sensor_msgs/Image` | Annotated image with bounding boxes |

**Custom Message - `av_msgs/Detection`**:
```
std_msgs/Header header
string class_name
int32 class_id
float32 confidence
int32[4] bbox          # [x, y, width, height]
float32[3] position_3d # [x, y, z] in camera frame
int32 track_id
```

---

#### 2.3 Segmentation Node (`segmentation`)
**Purpose**: Identify drivable areas using semantic segmentation

**Tasks**:
- [ ] Create ROS2 package `segmentation`
- [ ] Integrate DeepLabV3 or similar model (consider lighter models for Jetson)
- [ ] **Export segmentation model to ONNX → TensorRT for Jetson optimization**
- [ ] Implement TensorRT inference pipeline
- [ ] Implement drivable area extraction
- [ ] Create binary drivable mask output
- [ ] Optimize for real-time performance on Jetson AGX Orin

**Model Options for Jetson**:
- DeepLabV3-MobileNetV3 (lightweight, ~15ms inference)
- BiSeNetV2 (real-time segmentation, ~10ms inference)
- PIDNet (state-of-art real-time, optimized for edge)

**Subscribed Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | RGB image input |

**Published Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/segmentation/mask` | `sensor_msgs/Image` | Semantic segmentation mask |
| `/segmentation/drivable` | `sensor_msgs/Image` | Binary drivable area mask |

---

### Phase 3: Mapping Layer

#### 3.1 Occupancy Grid Mapper (`occupancy_grid`)
**Purpose**: Create occupancy grid map from perception data

**Tasks**:
- [ ] Create ROS2 package `occupancy_grid`
- [ ] Implement sensor fusion for detections, segmentation, and depth
- [ ] Create 2D occupancy grid generation
- [ ] Add temporal filtering for stability
- [ ] Implement coordinate transformation (camera → base_link → map)
- [ ] Configure grid resolution and size parameters

**Subscribed Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/detection/objects` | `av_msgs/DetectionArray` | Detected objects |
| `/segmentation/drivable` | `sensor_msgs/Image` | Drivable area mask |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth map |
| `/camera/rgb/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration |

**Published Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/map/occupancy_grid` | `nav_msgs/OccupancyGrid` | 2D occupancy grid |
| `/map/costmap` | `nav_msgs/OccupancyGrid` | Costmap for planning |

**Parameters**:
- `grid_resolution`: Grid cell size in meters (default: 0.1)
- `grid_width`: Grid width in meters (default: 20.0)
- `grid_height`: Grid height in meters (default: 20.0)
- `obstacle_inflation`: Obstacle inflation radius (default: 0.3)

---

### Phase 4: Planning Layer

#### 4.1 RRT* Path Planner (`rrt_planner`)
**Purpose**: Generate collision-free paths using RRT* algorithm

**Tasks**:
- [ ] Create ROS2 package `rrt_planner`
- [ ] Implement RRT* algorithm
- [ ] Add path smoothing and optimization
- [ ] Implement dynamic replanning
- [ ] Create waypoint generation from path
- [ ] Add goal management service

**Subscribed Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/map/costmap` | `nav_msgs/OccupancyGrid` | Costmap for planning |
| `/vehicle/pose` | `geometry_msgs/PoseStamped` | Current vehicle pose |

**Published Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/planning/path` | `nav_msgs/Path` | Planned path |
| `/planning/waypoints` | `av_msgs/WaypointArray` | Waypoints for controller |

**Services**:
| Service | Type | Description |
|---------|------|-------------|
| `/planning/set_goal` | `av_msgs/SetGoal` | Set navigation goal |

**Parameters**:
- `max_iterations`: Maximum RRT* iterations (default: 5000)
- `step_size`: RRT* step size (default: 0.5)
- `goal_tolerance`: Goal reached tolerance (default: 0.5)
- `replan_frequency`: Replanning frequency Hz (default: 2.0)

---

### Phase 5: Control Layer

#### 5.1 Waypoint Follower (`waypoint_follower`)
**Purpose**: Follow planned waypoints and generate actuator commands

**Tasks**:
- [ ] Create ROS2 package `waypoint_follower`
- [ ] Implement Pure Pursuit controller
- [ ] Add PID controller for speed control
- [ ] Create ADAS interface message publishing
- [ ] Implement safety checks and emergency stop
- [ ] Add velocity profiling for waypoints

**Subscribed Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/planning/waypoints` | `av_msgs/WaypointArray` | Target waypoints |
| `/vehicle/pose` | `geometry_msgs/PoseStamped` | Current vehicle pose |
| `/vehicle/velocity` | `geometry_msgs/TwistStamped` | Current velocity |

**Published Topics**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/control/adas_cmd` | `av_msgs/AdasCommand` | DBW actuator commands |
| `/control/steering` | `std_msgs/Float32` | Steering angle command |
| `/control/throttle` | `std_msgs/Float32` | Throttle command |
| `/control/brake` | `std_msgs/Float32` | Brake command |

**Custom Message - `av_msgs/AdasCommand`**:
```
std_msgs/Header header
float32 steering_angle    # rad (-max to +max, negative=left, positive=right)
float32 steering_rate     # rad/s (rate of steering change)
float32 throttle          # 0.0 - 1.0 (0=no throttle, 1=full throttle)
float32 brake             # 0.0 - 1.0 (0=no brake, 1=full brake)
float32 target_speed      # m/s (desired vehicle speed)
bool emergency_stop       # Emergency stop flag
uint8 gear                # 0=Park, 1=Reverse, 2=Neutral, 3=Drive
```

**Control Outputs**:
The controller generates three primary actuator commands:
1. **Steering**: Steering wheel angle in radians
2. **Throttle**: Acceleration command (0.0 - 1.0)
3. **Brake**: Deceleration command (0.0 - 1.0)

**Parameters**:
- `lookahead_distance`: Pure pursuit lookahead (default: 2.0)
- `max_steering_angle`: Maximum steering angle rad (default: 0.5)
- `max_speed`: Maximum speed m/s (default: 5.0)
- `min_speed`: Minimum speed m/s (default: 0.5)

---

#### 5.2 DBW Interface (`dbw_interface`)
**Purpose**: Interface with Drive-by-Wire ECU for vehicle actuation using `adas_interfaces` messages

**Status**: ✅ Message definitions created in `adas_interfaces` package

**Tasks**:
- [x] Create ROS2 message package `adas_interfaces`
- [ ] Create ROS2 package `dbw_interface` for ECU communication
- [ ] Implement DBW communication protocol (CAN/Ethernet to ECU)
- [ ] Create waypoint controller → DBW message translation
- [ ] Implement feedback processing from vehicle actuators
- [ ] Add safety monitoring and fault detection
- [ ] Create enable/disable DBW control service

**Published Topics (to DBW ECU)**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/dbw/system_cmd` | `adas_interfaces/SystemCommand` | System enable/mode commands |
| `/dbw/steering_cmd` | `adas_interfaces/SteeringCommand` | Steering position & intensity |
| `/dbw/throttle_cmd` | `adas_interfaces/ThrottleCommand` | Throttle position & intensity |
| `/dbw/brake_cmd` | `adas_interfaces/BrakeCommand` | Brake position & intensity |
| `/dbw/dio_cmd` | `adas_interfaces/DioCommand` | Digital I/O (lights, horn, indicators) |

**Subscribed Topics (from DBW ECU)**:
| Topic | Message Type | Description |
|-------|--------------|-------------|
| `/dbw/system_feedback` | `adas_interfaces/SystemFeedback` | System status feedback |
| `/dbw/steering_feedback` | `adas_interfaces/SteeringFeedback` | Steering actuator feedback |
| `/dbw/throttle_feedback` | `adas_interfaces/ThrottleFeedback` | Throttle actuator feedback |
| `/dbw/brake_feedback` | `adas_interfaces/BrakeFeedback` | Brake actuator feedback |
| `/dbw/dio_feedback` | `adas_interfaces/DioFeedback` | Digital I/O feedback |
| `/dbw/vehicle_feedback` | `adas_interfaces/VehicleFeedback` | Vehicle state (speed, RPM, fuel) |
| `/dbw/battery_feedback` | `adas_interfaces/BatteryFeedback` | Battery status |

**ADAS Interface Messages (adas_interfaces package)**:

```
# adas_interfaces/SystemCommand - Master control for DBW system
std_msgs/Header header
bool enable_dbw                 # Enable DBW system
bool enable_sw_emergency        # Software emergency stop
bool enable_manual_override     # Allow manual override
bool enable_reset               # Reset faults
bool enable_steering            # Enable steering control
bool enable_throttle            # Enable throttle control
bool enable_brake               # Enable brake control
bool enable_dio                 # Enable digital I/O
bool enable_logs                # Enable logging
uint8 enable_system_mode        # System operating mode
bool enable_sos                 # SOS/Emergency signal

# adas_interfaces/SteeringCommand - Steering actuator command
std_msgs/Header header
float32 position                # Steering position
float32 intensity               # Steering intensity/rate
bool enable                     # Enable steering

# adas_interfaces/ThrottleCommand - Throttle actuator command
std_msgs/Header header
float32 position                # Throttle position (0.0 - 1.0)
float32 intensity               # Throttle intensity/rate
bool enable                     # Enable throttle

# adas_interfaces/BrakeCommand - Brake actuator command
std_msgs/Header header
float32 position                # Brake position (0.0 - 1.0)
float32 intensity               # Brake intensity/rate
bool enable                     # Enable brake

# adas_interfaces/DioCommand - Digital I/O for lights, indicators
std_msgs/Header header
bool auto_mode                  # Autonomous mode indicator
bool forward_direction          # Forward/Reverse direction
bool speed_control              # Speed control active
bool low_light                  # Low beam lights
bool high_light                 # High beam lights
bool brake_light                # Brake lights
bool horn                       # Horn
bool left_indicator             # Left turn indicator
bool right_indicator            # Right turn indicator
bool enable                     # Enable DIO

# adas_interfaces/VehicleFeedback - Vehicle state from ECU
std_msgs/Header header
float32 vehicle_speed_kmph      # Vehicle speed in km/h
float32 vehicle_speed_mph       # Vehicle speed in mph
float32 vehicle_fuel_level      # Fuel level
float32 vehicle_engine_rpm      # Engine RPM
float32 vehicle_engine_load     # Engine load percentage
float32 vehicle_throttle_position  # Current throttle position
bool vehicle_fault              # Fault flag
string vehicle_fault_status     # Fault description
bool ignition_status            # Ignition on/off
string shifter_status           # Gear shifter position

# adas_interfaces/SystemFeedback - System status from ECU
std_msgs/Header header
uint8 status_dbw                # DBW system status
bool status_sw_emergency        # Emergency stop active
bool status_manual_override     # Manual override active
bool status_reset               # Reset status
bool status_steering            # Steering enabled
bool status_throttle            # Throttle enabled
bool status_brake               # Brake enabled
bool status_dio                 # DIO enabled
bool status_logs                # Logging active
uint8 status_system_mode        # Current system mode
bool status_sos                 # SOS active
```

**Parameters**:
- `can_interface`: CAN interface name (default: "can0")
- `dbw_update_rate`: DBW command rate Hz (default: 50.0)
- `steering_ratio`: Steering wheel to wheel angle ratio (default: 16.0)
- `max_steering_rate`: Maximum steering rate rad/s (default: 0.5)
- `enable_timeout`: Timeout for DBW enable s (default: 0.1)

---

### Phase 6: Integration & Testing

#### 6.1 Launch Files
- [ ] Create `bringup.launch.py` - Full stack launch
- [ ] Create `perception.launch.py` - Perception only
- [ ] Create `planning.launch.py` - Planning and control
- [ ] Create `simulation.launch.py` - Simulation mode

#### 6.2 Configuration Files
- [ ] `camera_params.yaml` - Camera configuration
- [ ] `detection_params.yaml` - Detection model parameters
- [ ] `planner_params.yaml` - Planner configuration
- [ ] `controller_params.yaml` - Controller tuning
- [ ] `dbw_params.yaml` - DBW interface configuration

#### 6.3 Testing & Visualization
- [ ] Create RViz configuration for stack visualization
- [ ] Implement diagnostic nodes for monitoring
- [ ] Create rosbag recording scripts
- [ ] Add unit tests for each node

---

## Data Flow Diagram

```
┌─────────────────┐
│  OAK-D Lite     │
│  Camera + IMU   │
└────────┬────────┘
         │
         ▼
┌─────────────────┐     ┌─────────────────┐     ┌─────────────────┐
│  RGB Image      │────▶│  YOLOv11s       │────▶│  Detections     │
│  Depth Map      │     │  Detector       │     │  + 3D Positions │
└────────┬────────┘     └─────────────────┘     └────────┬────────┘
         │                                                │
         │              ┌─────────────────┐               │
         └─────────────▶│  Segmentation   │───────────────┤
                        │  (DeepLabV3)    │               │
                        └─────────────────┘               │
                                                          ▼
                                               ┌─────────────────┐
                                               │  Occupancy      │
                                               │  Grid Mapper    │
                                               └────────┬────────┘
                                                        │
                                                        ▼
                                               ┌─────────────────┐
                                               │  RRT* Path      │
                                               │  Planner        │
                                               └────────┬────────┘
                                                        │
                                                        ▼
                                               ┌─────────────────┐
                                               │  Waypoint       │
                                               │  Controller     │
                                               └────────┬────────┘
                                                        │
                                                        ▼
                                               ┌─────────────────┐
                                               │  DBW Interface  │
                                               │  (ADAS Msgs)    │
                                               └────────┬────────┘
                                                        │
                                                        ▼
                                               ┌─────────────────┐
                                               │  Vehicle DBW    │
                                               │  Steering       │
                                               │  Throttle       │
                                               │  Brake          │
                                               └─────────────────┘
```

---

## Timeline Estimate

| Phase | Description | Estimated Duration |
|-------|-------------|-------------------|
| Phase 1 | Project Setup | 1 week |
| Phase 2 | Perception Layer | 3 weeks |
| Phase 3 | Mapping Layer | 2 weeks |
| Phase 4 | Planning Layer | 2 weeks |
| Phase 5 | Control Layer | 2 weeks |
| Phase 6 | Integration & Testing | 2 weeks |
| **Total** | | **12 weeks** |

---

## Technical Considerations

### Performance Requirements
- **Latency**: End-to-end < 100ms
- **Frame Rate**: Perception at 15-30 FPS
- **Replanning**: 2-5 Hz

### Hardware Requirements
- **Jetson AGX Orin** (32GB or 64GB recommended)
  - JetPack 5.x or later
  - CUDA 11.4+, cuDNN 8.x, TensorRT 8.x
- OAK-D Lite camera
- IMU sensor (or use OAK-D built-in IMU)
- Ubuntu 22.04 with ROS2 Humble
- Power supply: 15W-60W depending on performance mode

### Jetson Performance Optimization
- Use `jetson_clocks` for maximum performance
- Set power mode: `sudo nvpmodel -m 0` (MAXN mode)
- Use FP16 inference for all deep learning models
- Enable DLA (Deep Learning Accelerator) where possible
- Target inference times:
  - YOLOv11s (TensorRT FP16): ~8-12ms
  - Segmentation (TensorRT FP16): ~10-15ms

### Safety Considerations
- Emergency stop functionality
- Obstacle distance thresholds
- Speed limiting based on environment
- Watchdog timers for node health monitoring

---

## Next Steps

1. **Setup ROS2 workspace** with the proposed directory structure
2. **Start with camera driver** to validate hardware integration
3. **Implement perception nodes** incrementally
4. **Test each component** before integration
5. **Create launch files** for easy deployment

---

*Document created: December 2024*
*Last updated: December 2025*
*Target Platform: NVIDIA Jetson AGX Orin with TensorRT*
