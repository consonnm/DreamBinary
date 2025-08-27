# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a ROS-based drone/robot competition project for MeiTuan. The system implements Visual-and-Language Navigation (VLN) for autonomous navigation using computer vision, LLM integration, and ROS middleware.

## Architecture

### Core Components

- **VLN System** (`catkin_ws/src/vln.py`): Main entry point that orchestrates navigation using visual input and natural language instructions
- **Control System** (`catkin_ws/src/control.py`): Velocity controller with methods for forward, turn, move, and stop actions
- **Computer Vision** (`catkin_ws/src/aruco_detector.py`): ArUco marker detection for localization
- **LLM Integration** (`catkin_ws/src/llm.py`): Large language model interface for instruction processing
- **State Management** (`catkin_ws/src/state.py`): Robot state tracking and management
- **Point Cloud Processing** (`catkin_ws/src/point/`): 3D point cloud processing, mapping, and transformation
- **Utils** (`catkin_ws/src/utils/`): Shared utilities and helper functions

### Key Dependencies

- ROS Noetic for robot middleware
- OpenCV for computer vision tasks
- NumPy for numerical computations
- VLLM for LLM model serving (Qwen2.5-VL-7B-Instruct)
- Custom ROS messages (`magv_vln_msgs`)

## Development Commands

### Docker Workflow (Primary)

```bash
# Login to container registry
docker login uav-challenge.tencentcloudcr.com --username 'tcr$2025' --password TAUAHrX8DU4ZXbQPbpC2w7H1SbQltDPc

# Pull base image
docker pull uav-challenge.tencentcloudcr.com/uav_challenge_2025/uav_challenge:sdk

# Run container
docker run --platform linux/amd64 -d --name race_user_sdk_container race_user:V2 tail -f /dev/null

# Enter container for development
docker exec -it race_user_sdk_container bash -c "cd /root/catkin_ws && bash"
```

### Running the System

```bash
# Main execution script (inside container)
bash scripts/run.sh

# Direct Python execution
ROS_LOG_DIR="/user_log" LLM_BASE_URL="http://0.0.0.0:1234" LLM_MODEL_NAME="Qwen2.5-VL-7B-Instruct" /usr/bin/python3 /catkin_ws/src/vln.py
```

### Code Quality

```bash
# Lint with ruff (line length: 120)
ruff check .

# Format with black (line length: 120) 
black --line-length 120 .

# Pre-commit hooks
pre-commit run --all-files
```

### Competition Submission

```bash
# Commit container changes
bash scripts/commit.sh race_user_sdk_container [image_tag] [auto_submit:true/false]

# Submit to competition (1=online race, 2=debug)
bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:[tag] test.json 2

# Check results
bash scripts/result.sh [taskID]
```

### Testing Configuration

Test scenarios are defined in `scripts/test.json` with:
- Scene ID, reference length, timeout
- Start pose coordinates and goal coordinates  
- Natural language navigation instructions

### Visualization and Debugging

```bash
# Run ROS visualization container
docker run -d -it --rm -p 6080:80 --name vis ct2034/vnc-ros-kinetic-full

# Copy bag files for analysis
docker cp [bagfile].bag vis:/root/Desktop

# Access visualization at http://localhost:6080/
# In the container: roscore, rviz, rosbag play -l [bagfile].bag
```

## ROS Topics

Key topics the system uses:
- `/magv/camera/image_compressed/compressed` - Compressed camera images
- `/magv/odometry/gt` - Ground truth odometry
- `/magv/scan/3d` - 3D LiDAR scan
- `/magv/omni_drive_controller/cmd_vel` - Velocity commands
- `/instruction` - Natural language instructions

## Development Notes

- The system runs inside Docker containers with ROS Noetic
- LLM model (Qwen2.5-VL-3B) is served via VLLM on port 1234
- Uses uv for Python dependency management (pyproject.toml)
- Log files and debug images stored in `/user_log/` during execution
- ArUco markers used for visual localization and navigation checkpoints