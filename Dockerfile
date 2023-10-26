ARG ROS_DISTRO

FROM ros:${ROS_DISTRO}-ros-core

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    libi2c-dev \
    python3-colcon-common-extensions \
    ros-humble-joy \
    ros-humble-controller-manager \
    ros-humble-teleop-twist-joy \
    ros-humble-tf2-ros-py \
    ros-humble-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*


WORKDIR /
COPY ros_entrypoint.sh .

WORKDIR /colcon_ws
COPY winch_control src/winch_control
COPY winch_control_interfaces src/winch_control_interfaces

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build --symlink-install --event-handlers console_direct+

RUN echo 'alias build="colcon build --symlink-install  --event-handlers console_direct+"' >> ~/.bashrc
RUN echo 'alias run="ros2 launch winch_control noodle.launch.py"' >> ~/.bashrc
