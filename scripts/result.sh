#!/bin/bash

TASK_ID=$1

RESULT_DIR="result"
TASK_DIR=$RESULT_DIR/$TASK_ID
if [ ! -d $RESULT_DIR ]; then
    mkdir -p $RESULT_DIR
fi
if [ ! -d $TASK_DIR ]; then
    mkdir -p $TASK_DIR
fi

bash scripts/submit.sh query $TASK_ID > $TASK_DIR/result.log
cat $TASK_DIR/result.log

DATA_ADDRESS=$(grep -o '"dataAddress":"[^"]*"' $TASK_DIR/result.log | sed 's/"dataAddress":"//;s/"//')

if [ -n "$DATA_ADDRESS" ]; then
    FILENAME=$(basename "$DATA_ADDRESS")
    if which wget >/dev/null 2>&1; then
        wget "$DATA_ADDRESS" -O "$TASK_DIR/$FILENAME"
        echo "Downloaded to: $TASK_DIR/$FILENAME"
        tar -xvf $TASK_DIR/$FILENAME -C $TASK_DIR
    elif which curl >/dev/null 2>&1; then
        curl -L "$DATA_ADDRESS" -o "$TASK_DIR/$FILENAME"
        echo "Downloaded to: $TASK_DIR/$FILENAME"
        tar -xvf $TASK_DIR/$FILENAME -C $TASK_DIR
    else
        echo "Don't find wget or curl, can't download file"
        echo "Please download manually: $DATA_ADDRESS"
    fi
else
    echo "Don't find dataAddress"
    echo "Please check the query result"
fi