# Multi-arch ROS 2 Humble robot image (linux/amd64 and linux/arm64)
# Build on x86 laptop:
#   docker build -f deploy/docker/Dockerfile.robot -t amr-ix1-robot:humble .
# Build for Pi 5 (arm64):
#   docker buildx build --platform linux/arm64 -f deploy/docker/Dockerfile.robot -t amr-ix1-robot:humble .
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

RUN apt-get update && apt-get install -y --no-install-recommends \
    curl gnupg2 lsb-release locales ca-certificates build-essential cmake git python3-pip \
    && locale-gen en_US en_US.UTF-8 \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-base \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-robot-localization \
    ros-humble-laser-filters \
    ros-humble-twist-stamper \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-xacro \
    python3-colcon-common-extensions \
    python3-paho-mqtt \
    python3-yaml \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src /ws/src

RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install"

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
 && echo "source /ws/install/setup.bash" >> /root/.bashrc

CMD ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 launch amr_ix1_bringup real_bringup.launch.py hardware:=real launch_nav:=true"]
