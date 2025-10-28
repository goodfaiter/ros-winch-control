ARG ROS_DISTRO=humble

FROM ros:${ROS_DISTRO}-ros-core

# Update GPG that is outdated in the ros:humble-ros-core image.
RUN rm /etc/apt/sources.list.d/ros*
RUN apt update && apt install curl -y --no-install-recommends
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null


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

ENV LAUNCH_COMMAND='ros2 launch winch_control noodle.launch.py'

# Create build and run aliases
RUN echo 'alias build="colcon build --symlink-install  --event-handlers console_direct+"' >> ~/.bashrc && \
    echo 'alias run="su - ros --whitelist-environment=\"ROS_DOMAIN_ID\" /run.sh"' >> /etc/bash.bashrc && \
    echo "source /colcon_ws/install/setup.bash; echo UID: $UID; echo ROS_DOMAIN_ID: $ROS_DOMAIN_ID; $LAUNCH_COMMAND" >> /run.sh && chmod +x /run.sh
