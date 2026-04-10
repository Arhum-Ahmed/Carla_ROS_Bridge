FROM osrf/ros:humble-desktop-full

USER root

# Install all dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    git \
    wget \
    nano \
    ros-humble-tf2-eigen \
    ros-humble-pcl-ros \
    ros-humble-vision-opencv \
    && rm -rf /var/lib/apt/lists/*

# Install CARLA Python API
RUN pip3 install carla==0.9.16

# Create workspace
WORKDIR /root/carla_ros2_ws
RUN mkdir -p /root/carla_ros2_ws/src

# Clone CARLA ROS2 bridge
RUN cd /root/carla_ros2_ws/src && \
    git clone --recurse-submodules https://github.com/carla-simulator/ros-bridge.git

# CRITICAL FIX: Patch ALL CARLA_VERSION files to 0.9.16
RUN find /root/carla_ros2_ws/src -name "CARLA_VERSION" -type f -exec sh -c 'echo "0.9.16" > {}' \;

# Install ROS dependencies
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    apt-get update && \
    cd /root/carla_ros2_ws && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y && \
    rm -rf /var/lib/apt/lists/*"

# Build ALL packages
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    cd /root/carla_ros2_ws && \
    colcon build --packages-skip pcl_recorder rviz_carla_plugin carla_ad_demo"

# Setup bashrc for convenience
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /root/carla_ros2_ws/install/setup.bash" >> /root/.bashrc && \
    echo "export CARLA_HOST=localhost" >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /root/carla_ros2_ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
