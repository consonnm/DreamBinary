#!/bin/bash

source /root/miniforge3/bin/activate vllm

host=${1:-"0.0.0.0"}
port=${2:-"1234"}
model_name=${3:-"model_name"}
model_path="/data/Qwen/Qwen2.5-VL-7B-Instruct"

LOG_FILE=/user_log/vllm.log
touch $LOG_FILE
exec 1>>$LOG_FILE
exec 2>>$LOG_FILE

nvidia-smi >> $LOG_FILE 2>&1

CUDA_CNT=$(nvidia-smi -L | wc -l)
export CUDA_VISIBLE_DEVICES=$(seq -s, 0 $((CUDA_CNT)))
# VLLM_LOGGING_LEVEL=DEBUG
vllm serve $model_path \
    --host $host \
    --port $port \
    --max-model-len 15168 \
    --served $model_name \
    --max-num-batched-tokens 4096 \
    --max-num-seqs 32 \
    --gpu-memory-utilization 0.9