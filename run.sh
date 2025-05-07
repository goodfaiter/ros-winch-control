#!/bin/bash

REPOSITORY_NAME="$(basename "$(dirname -- "$( readlink -f -- "$0"; )")")"

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )

export HOST_UID=$(id -u)

docker compose -f $SCRIPT_DIR/docker-compose.yml run \
--volume $(pwd)/winch_control:/colcon_ws/src/winch_control \
--volume $(pwd)/winch_control_interfaces:/colcon_ws/src/winch_control_interfaces \
--volume /home/rock/.ros:/tmp \
${REPOSITORY_NAME} bash
