#!/bin/bash

# [IMPORTANT] put your ak and sk here
AK="1b7d50dd29d64aadb18177d5d62714d8"
SK="3b29bf27ce3ddeaa6a4111eaf9770259"

# server address, DO NOT change unless notified
HOST1="http://sim.race.meituan.com:8090"
HOST2="http://sim.race.meituan.com:8090"

set -e
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
pushd $SCRIPT_DIR >> /dev/null

help_info() {
  echo "submit tools"
  echo "usage:"
  echo "    [IMPORTANT] Before using this script, edit with it text editor, and put your app-key and secret-key in AK and SK"
  echo "    [IMPORTANT] Before submitting, you must push your IMAGE to docker hub [SEE official DOC]"
  echo "    To query result: ./submit.sh query task-id"
  echo "    To submit image: ./submit.sh submit ImageName:ImageTag param-file"
  echo ""
}

download_file() {
  if which wget >/dev/null ; then
    wget "$1" -qO "$2"
  elif which curl >/dev/null ; then
    curl -s --output "$2" "$1"
  else
    echo "Cannot download, neither wget nor curl is available."
    exit 1
  fi
}

if [[ "$OSTYPE" == "linux-gnu"* ]]; then
  # Linux
  SUBMIT_CLIENT="submit_client"
  DOWNLOAD_URL="https://s3plus.sankuai.com/udss-sim-data/submit_client "
elif [[ "$OSTYPE" == "darwin"* ]]; then
  # Mac OSX
  SUBMIT_CLIENT="submit_client"
  DOWNLOAD_URL="https://s3plus.sankuai.com/udss-sim-data/submit_client_osx"
elif [[ "$OSTYPE" == "cygwin" ]]; then
  # POSIX compatibility layer and Linux environment emulation for Windows
  SUBMIT_CLIENT="submit_client.exe"
  DOWNLOAD_URL="https://s3plus.sankuai.com/udss-sim-data/submit_client.exe"

elif [[ "$OSTYPE" == "msys" ]]; then
  # Lightweight shell and GNU utilities compiled for Windows (part of MinGW)
  SUBMIT_CLIENT="submit_client.exe"
  DOWNLOAD_URL="https://s3plus.sankuai.com/udss-sim-data/submit_client.exe"
elif [[ "$OSTYPE" == "win32" ]]; then
  # WIN32?
  SUBMIT_CLIENT="submit_client.exe"
  DOWNLOAD_URL="https://s3plus.sankuai.com/udss-sim-data/submit_client.exe"
else
  # Unknown.
  echo "Unknown OSTYPE: $OSTYPE"
  exit 1
fi

if [ ! -e "$SUBMIT_CLIENT" ];then
  download_file $DOWNLOAD_URL $SUBMIT_CLIENT
fi
chmod a+x $SUBMIT_CLIENT

if [ "$1" == "submit" ]; then
  if [ -z "$2" ]; then
    echo "submit must have image url, using: ./submit.sh submit ImageName:ImageTag param-file"
    exit 1
  fi

  TASK_TYPE=2
  if [ ! -z "$4" ]; then
    TASK_TYPE="$4"
  fi

  ./$SUBMIT_CLIENT --app-key=$AK --secret-key=${SK} --server-host=${HOST1} --submit --docker-uri="$2" --param-file="$3" --task-type="$TASK_TYPE"
  if [ $? -ne 0 ]; then
    ./$SUBMIT_CLIENT --app-key=$AK --secret-key=${SK} --server-host=${HOST2} --submit --docker-uri="$2"  --param-file="$3" --task-type="$TASK_TYPE"
  fi
elif [ "$1" == "query" ]; then
  if [ -z "$2" ]; then
      echo "query must specify task-id, which is returned by submit, using: ./submit.sh query task-id"
      exit 1
    fi
  ./$SUBMIT_CLIENT --app-key=$AK --secret-key=${SK} --server-host=${HOST1} --query --task-id="$2"
  if [ $? -ne 0 ]; then
    ./$SUBMIT_CLIENT --app-key=$AK --secret-key=${SK} --server-host=${HOST2} --query --task-id="$2"
  fi
else
  help_info
fi

popd >> /dev/null