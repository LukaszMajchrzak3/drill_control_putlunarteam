# Zamrożona dystrybucja ROS 2 Humble (kod C++17 zgodny źródłowo także z Jazzy)
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base
ARG ROS_DISTRO=humble
ENV ROS_DISTRO=${ROS_DISTRO}

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    can-utils \
    iproute2 \
    python3-yaml \
    python3-colcon-common-extensions \
    ros-${ROS_DISTRO}-action-msgs \
    ros-${ROS_DISTRO}-ament-cmake-gtest \
    ros-${ROS_DISTRO}-diagnostic-msgs \
    ros-${ROS_DISTRO}-geometry-msgs \
    ros-${ROS_DISTRO}-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Samodzielny pakiet drill_control (kontekst budowania: software/drill/)
COPY CMakeLists.txt package.xml /ros2_ws/src/drill_control/
COPY action /ros2_ws/src/drill_control/action
COPY config /ros2_ws/src/drill_control/config
COPY include /ros2_ws/src/drill_control/include
COPY launch /ros2_ws/src/drill_control/launch
COPY src /ros2_ws/src/drill_control/src
COPY scripts /ros2_ws/scripts
COPY test/ ./src/drill_control/test/

RUN chmod +x /ros2_ws/scripts/*.py /ros2_ws/scripts/*.sh

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build --packages-select drill_control --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash && source /ros2_ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "drill_control", "drill_bringup.launch.py"]
