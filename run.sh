#!/bin/bash

docker run -it --net=host \
--volume $(pwd)/winch_control:/colcon_ws/src/winch_control \
--volume $(pwd)/winch_control_interfaces:/colcon_ws/src/winch_control_interfaces \
--volume /home/rock/.ros:/tmp \
ghcr.io/rosblox/ros-winch-control:humble 

