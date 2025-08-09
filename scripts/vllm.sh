#!/bin/bash


source /root/miniforge3/bin/activate vllm

model_path="/data/Qwen/Qwen2.5-VL-3B-Instruct-AWQ"

LOG_FILE=/user_log/vllm.log
if [ -f $LOG_FILE ]; then
    rm $LOG_FILE
fi
touch $LOG_FILE
exec 1> >(tee -a $LOG_FILE)
exec 2> >(tee -a $LOG_FILE >&2)

nvidia-smi >> $LOG_FILE 2>&1

CUDA_CNT=$(nvidia-smi -L | wc -l)
export CUDA_VISIBLE_DEVICES=$(seq -s, 0 $((CUDA_CNT)))
VLLM_LOGGING_LEVEL=DEBUG vllm serve $model_path \
    --host 0.0.0.0 \
    --port 1234 \
    --max-model-len 2048 \
    --served "Qwen2.5-VL-3B-Instruct-AWQ"