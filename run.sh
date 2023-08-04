#!/bin/bash

docker run -it --net=host \
--volume $(pwd)/winch_control:/colcon_ws/src/winch_control \
ghcr.io/rosblox/ros-winch-control:humble 

