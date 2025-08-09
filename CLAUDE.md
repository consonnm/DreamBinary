# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a drone navigation competition project for MeiTuan's UAV Challenge 2025. The project implements a Vision-Language Navigation (VLN) system for autonomous drone control using ROS (Robot Operating System) in a containerized environment.

## Development Commands

### Docker Development Workflow
```bash
# Pull the base SDK image
docker login uav-challenge.tencentcloudcr.com --username 'tcr$2025' --password TAUAHrX8DU4ZXbQPbpC2w7H1SbQltDPc
docker pull uav-challenge.tencentcloudcr.com/uav_challenge_2025/uav_challenge:sdk

# Run development container
docker run --platform linux/amd64 -d --name race_user_sdk_container \
-v ./catkin_ws:/root/catkin_ws \
-v ./scripts/run.sh:/root/run.sh \
uav-challenge.tencentcloudcr.com/uav_challenge_2025/uav_challenge:sdk \
tail -f /dev/null

# Enter container for development
docker exec -it race_user_sdk_container bash -c "cd /root/catkin_ws && bash"
```

### Python Code Linting
```bash
# Run ruff linting (configured with 120 character line length)
ruff check
ruff format

# Run black formatting (also configured for 120 characters)
black .
```

### Competition Workflow
```bash
# Commit and push changes to registry
bash scripts/commit.sh race_user_sdk_container <tag_name>

# Submit for online debugging (task_type=2)
bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:<tag> test.json 2

# Submit for competition (task_type=1)
bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:<tag> test.json 1

# Query results
bash scripts/result.sh <taskID>
```

### Visualization
```bash
# Run visualization container
docker run -d -it --rm -p 6080:80 --name vis ct2034/vnc-ros-kinetic-full

# Copy rosbag files for visualization
docker cp <rosbag_file>.bag vis:/root/Desktop

# Access visualization at http://localhost:6080/
# Run: roscore (terminal 1), rviz (application), rosbag play -l <file>.bag (terminal 2)
```

## Architecture

### Core Components

1. **State Management** (`catkin_ws/src/state.py`)
   - `State` dataclass: Tracks vehicle position, orientation, velocity, and sensor data
   - Stores current instruction, 3D position (x,y,z), orientation (yaw), velocities, and optional image/pointcloud data

2. **Control System** (`catkin_ws/src/control.py`)
   - `PositionController`: Handles discrete position commands
   - Methods: `forward()`, `turn()`, `move()` for basic navigation
   - `execute_command()`: JSON command execution interface

3. **Main VLN Node** (`catkin_ws/src/vln.py`)
   - `VLNDemoMock`: Main ROS node for vision-language navigation
   - Subscribes to: instruction, odometry, pointcloud, compressed images
   - Publishes to: status, position commands, velocity commands
   - Integrates all components and handles ROS communication

4. **Custom ROS Messages** (`catkin_ws/src/magv_vln_msgs/`)
   - `PositionCommand`: Custom message type for position/orientation commands
   - Fields: position (Point), velocity (Vector3), yaw, yaw_dot

### ROS Topics

**Subscribed:**
- `/instruction`: String messages with navigation instructions
- `/magv/odometry/gt`: Ground truth odometry data
- `/magv/scan/3d`: 3D point cloud sensor data
- `/magv/camera/image_compressed/compressed`: Compressed camera images

**Published:**
- `/status`: Int32 status messages (0 = task complete)
- `/magv/planning/pos_cmd`: PositionCommand for discrete control
- `/magv/omni_drive_controller/cmd_vel`: Twist for continuous velocity control

### Execution Flow

1. Container starts with `scripts/run.sh`
2. ROS environment is sourced and rosbag recording begins
3. Main VLN node (`vln.py`) initializes and waits for instruction
4. Upon receiving instruction, executes predefined action sequence
5. Publishes status=0 to signal task completion
6. All logs saved to `/user_log/log.log`, rosbags to `/user_log/rosbag/`

## Development Notes

- The project uses ROS Noetic in a Docker container environment
- All Python code follows 120-character line length limit
- The main execution script automatically records relevant ROS topics during runtime
- State management is centralized in the `State` dataclass with an `update()` method
- Control commands are executed via JSON format through `execute_command()` interface
- Competition submissions require Docker image tagging and pushing to the contest registry