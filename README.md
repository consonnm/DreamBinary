# Drone
Competition for MeiTuan


# Commnit
```bash
# pip install pre-commit
# pre-commit install
pre-commit run --all-files
```

# Env

## ~~Install NVIDIA Container Toolkit~~
```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
  && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo sed -i -e '/experimental/ s/^#//g' /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

## ~~Install ROS Noetic in MAC Via conda~~

- install ros_env from [ros_env](https://robostack.github.io/GettingStarted.html#__tabbed_9_1)
```bash
# in terminal 1
export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
conda activate ros_env
roscore
# in terminal 2
conda activate ros_env
rviz
# in terminal 3
conda activate ros_env
rosbag play xxxxx.bag
```

## ROS via docker

```bash
docker pull ct2034/vnc-ros-kinetic-full
```

## Docker

### 1. pull
```bash
docker login uav-challenge.tencentcloudcr.com --username 'tcr$2025' --password TAUAHrX8DU4ZXbQPbpC2w7H1SbQltDPc

docker pull uav-challenge.tencentcloudcr.com/uav_challenge_2025/uav_challenge:sdk
```

### 2. run
```bash
docker run --platform linux/amd64 -d --name llmV \
race_user:V2 \
tail -f /dev/null

docker exec -it race_user_sdk_container bash -c "cd /root/catkin_ws && bash"
```

### 3. commit
```bash
bash scripts/commit.sh race_user_sdk_container xxxx
```

### 4. new image
```bash
vllm+qwen3bawq : uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:vllm_qwen3bawq_v6
```

# Result
```bash

# wget https://s3plus.meituan.net/udss-sim-data/submit.sh -O scripts/submit.sh
# chmod +x scripts/submit.sh
# macOS系统需要使用 -i '' 参数
# sed -i '' 's/AK="app-key"/AK="1b7d50dd29d64aadb18177d5d62714d8"/g' scripts/submit.sh
# sed -i '' 's/SK="app-secret"/SK="3b29bf27ce3ddeaa6a4111eaf9770259"/g' scripts/submit.sh

# 1 代表在线竞赛，2 代表在线调试
bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:xxx test.json 2
# or set true when commit example:
bash scripts/commit.sh race_user_sdk_container xxxx true
# taskID 由上面获取
bash scripts/result.sh `taskID`
```

# Visualization
```bash
# 1. 在docker中运行
docker run -d -it --rm -p 6080:80 --name vis ct2034/vnc-ros-kinetic-full
# 2. 复制.bag到docker中
docker cp xxxx.bag vis:/root/Desktop
# 3. 在本地浏览器中访问 http://localhost:6080/ , 分别运行: 
roscore # terminal 1
rviz # application
rosbag play -l xxxx.bag # terminal 2
```

# Tips

modelscope download --model Qwen/Qwen2.5-VL-7B-Instruct --local_dir data/Qwen/Qwen2.5-VL-7B-Instruct

docker cp  /Users/consonnm/Documents/Drone/data/Qwen/Qwen2.5-VL-7B-Instruct llmV:/





docker commit llmV race_user:Qwen7B

docker tag race_user:Qwen7B uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:Qwen7B





docker run --platform linux/amd64 -d --name llmV \
race_user:Qwen7B \
tail -f /dev/null



docker push uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:Qwen7B

bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:Qwen7B test.json 2



pip install flash-attn

docker exec -it llmV bash -c "cd /root/catkin_ws && bash"
