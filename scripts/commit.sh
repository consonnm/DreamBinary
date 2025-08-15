#!/bin/bash

container_name=$1
tag=$2
to_debug=${3:-false}

mkdir -p logs
log_file="logs/submit.log"

docker cp ./catkin_ws $container_name:/
docker cp ./scripts/run.sh $container_name:/
docker cp ./scripts/vllm.sh $container_name:/
docker exec $container_name bash -c "rm -rf /root/.cache; rm -rf /tmp/*"
docker commit $container_name race_user:$tag
docker tag race_user:$tag uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:$tag
docker push uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:$tag

if [ "$to_debug" == "true" ]; then
    bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:$tag test.json 2 2>&1 | tee -a "$log_file"
fi

# bash scripts/submit.sh submit uav-challenge.tencentcloudcr.com/uav_challenge_2025/1b7d50dd29d64aadb18177d5d62714d8:V3 test.json 2 