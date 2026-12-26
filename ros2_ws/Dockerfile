FROM ros:humble-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-opencv python3-numpy python3-serial python3-smbus \
    ros-humble-cv-bridge ros-humble-image-transport \
    ros-humble-image-transport-plugins ros-humble-camera-ros \
    ros-humble-foxglove-bridge ros-humble-tf2-ros \
    ros-humble-ackermann-msgs python3-lgpio i2c-tools \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> /root/.bashrc
WORKDIR /ros2_ws
