# Drone
Competition for MeiTuan


# Commnit
```bash
# pip install pre-commit
# pre-commit install
pre-commit run --all-files
```

# env

## Install NVIDIA Container Toolkit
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

## Install ROS Noetic
```bash
sudo sh -c '. /etc/lsb-release && echo "deb http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/ `lsb_release -cs` main" > /etc/apt/sources.list.d/ros-latest.list'
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key  -o /usr/share/keyrings/ros-archive-keyring.gpg
sudo echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt-get update
sudo apt install ros-noetic-desktop-full
```


## Docker

### 1. pull
```bash
docker login uav-challenge.tencentcloudcr.com --username 'tcr$2025' --password TAUAHrX8DU4ZXbQPbpC2w7H1SbQltDPc

docker pull uav-challenge.tencentcloudcr.com/uav_challenge_2025/uav_challenge:sdk
```

### 2. run
```bash
docker run --platform linux/amd64 -d --name race_user_sdk_container -v ./catkin_ws:/catkin_ws uav-challenge.tencentcloudcr.com/uav_challenge_2025/uav_challenge:sdk tail -f /dev/null

docker exec -it race_user_sdk_container bash
```

### 3. commit
```bash
docker tag race_user:fivv1 uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:tag

docker push uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:tag
```


## Result
```bash

wget https://s3plus.meituan.net/udss-sim-data/submit.sh -O scripts/submit.sh
chmod +x scripts/submit.sh
# macOS系统需要使用 -i '' 参数
sed -i '' 's/AK="app-key"/AK="1b7d50dd29d64aadb18177d5d62714d8"/g' scripts/submit.sh
sed -i '' 's/SK="app-secret"/SK="3b29bf27ce3ddeaa6a4111eaf9770259"/g' scripts/submit.sh

# 1 代表在线竞赛，2 代表在线调试
bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:tag test.json 2
# taskID 由上面获取
bash scripts/submit.sh query `taskID`
```