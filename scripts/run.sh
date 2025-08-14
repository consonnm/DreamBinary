#!/bin/bash
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash

TIMESTAMP=$(date +"%Y%m%d_%H%M%S")
rm -rf /user_log/*

###############
## Log setup ##
###############
LOG_FILE=/user_log/log.log
touch $LOG_FILE
exec 1> >(tee -a $LOG_FILE)
exec 2> >(tee -a $LOG_FILE >&2)

######################
## Model deployment ##
######################
host="0.0.0.0"
port="1234"
model_name="Qwen2.5-VL-3B-Instruct-AWQ"

bash /vllm.sh $host $port $model_name & echo $! > /user_log/vllm.pid
# Wait for vllm to be ready
echo "Waiting for vllm to start..."
cnt=0
while ! curl -s http://$host:$port/health > /dev/null 2>&1; do
    echo "vllm not ready yet, waiting..."
    sleep 5
    cnt=$((cnt+1))
    if [ $cnt -gt 20 ]; then
        echo "vllm not ready after 10 retries, exiting..."
        kill $(cat /user_log/vllm.pid)
        exit 1
    fi
done

##########################################################################
## run rosbag record in background to record ros topics during runtime, ##     
## you can add or remove topics as you need                             ##
##########################################################################
# rosbag record \
#   /rosout_agg \
#   /tf \
#   /tf_static \
#   /magv/odometry/gt \
#   /magv/scan/3d \
#   /magv/camera/image_compressed/compressed \
#   /magv/omni_drive_controller/cmd_vel \
#   /instruction \
#   -O /user_log/rosbag_${TIMESTAMP}.bag \
#   --lz4 &

# rosbag record \
#   /instruction \
#   -O /user_log/rosbag_${TIMESTAMP}.bag \
#   /magv/camera/image_compressed/compressed \
#   --lz4 &

##########################
## write your code here ##
##########################
ROS_LOG_DIR="/user_log" \
LLM_BASE_URL="http://$host:$port" \
LLM_MODEL_NAME="$model_name" \
/usr/bin/python3 /catkin_ws/src/vln.py
echo "finish vln, killing vllm..."
kill $(cat /user_log/vllm.pid)
