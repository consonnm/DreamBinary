#!/bin/bash
set -e

# 检查参数
if [ $# -lt 2 ]; then
    echo "Usage: $0 <container_name> <tag> [timeout_minutes]"
    exit 1
fi

container_name=$1
tag=$2
timeout_minutes=${3:-30}  # 默认30分钟超时
timeout_seconds=$((timeout_minutes * 60))

echo "-->> Starting evaluation for container: $container_name, tag: $tag"
echo "-->> Timeout set to: ${timeout_minutes} minutes"

# 提交任务
echo "-->> Submitting task..."
commit_output=$(bash scripts/commit.sh $container_name $tag true | tee /dev/tty)

# extract taskID
task_id=$(echo "$commit_output" | grep -o 'taskID: [0-9]*' | tail -1 | awk '{print $2}')

if [ -z "$task_id" ]; then
    echo "Error: Failed to extract task ID from commit output"
    echo "Commit output: $commit_output"
    exit 1
fi

echo "-->> Task ID: $task_id"
echo "-->> Waiting for results..."

# 记录开始时间
start_time=$(date +%s)
attempt=0

while true; do
    attempt=$((attempt + 1))
    current_time=$(date +%s)
    elapsed=$((current_time - start_time))
    
    # 检查超时
    if [ $elapsed -gt $timeout_seconds ]; then
        echo "Error: Timeout after ${timeout_minutes} minutes. Task may still be running."
        echo "You can check the result manually later using: bash scripts/result.sh $task_id"
        exit 1
    fi
    
    echo "[$(date '+%H:%M:%S')] Attempt $attempt - Checking result..."
    
    # 执行结果查询
    result_output=$(bash scripts/result.sh $task_id 2>&1 | tee /dev/tty)
    exit_code=$?
    
    # 检查是否有错误
    if [ $exit_code -ne 0 ]; then
        echo "Error: result.sh failed with exit code $exit_code"
        echo "Output: $result_output"
        sleep 10
        continue
    fi
    
    # 检查是否包含dataAddress（表示任务完成）
    if echo "$result_output" | grep -q '"dataAddress"'; then
        echo "✅ Task completed successfully!"
        echo "$result_output"
        break
    fi
    
    # 检查是否有其他错误信息
    if echo "$result_output" | grep -q "Don't find dataAddress"; then
        echo "⏳ Task still running... (${elapsed}s elapsed)"
    else
        echo "📋 Status update: $result_output"
    fi
    
    sleep 10
done

echo "-->> Processing result files..."
result_dir="result/$task_id/$task_id/"

if [ ! -d "$result_dir" ]; then
    echo "Error: Result directory not found: $result_dir"
    exit 1
fi

rosbag_file=$(find "$result_dir" -name "*.bag" | head -1)

if [ -z "$rosbag_file" ]; then
    echo "Warning: No .bag file found in $result_dir"
    echo "Available files:"
    ls -la "$result_dir"
else
    echo "Found rosbag file: $rosbag_file"
    echo "Copying to container: vis:/root/Desktop/"
    docker cp "$rosbag_file" "vis:/root/Desktop/"
    echo "✅ Evaluation completed successfully!"
fi
