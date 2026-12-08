# Zamrożona dystrybucja ROS 2 Humble (spójna z bazą łazika po weryfikacji candle_ros2; kod C++17 zgodny także z Jazzy)
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    can-utils \
    iproute2 \
    python3-can \
    python3-yaml \
    ros-${ROS_DISTRO}-diagnostic-msgs \
    ros-${ROS_DISTRO}-geometry-msgs \
    ros-${ROS_DISTRO}-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Kopiujemy wspólny pakiet kontraktów oraz pakiet sterownika wiertła
COPY ambition_interfaces /ros2_ws/src/ambition_interfaces
COPY drill/CMakeLists.txt drill/package.xml /ros2_ws/src/drill_control/
COPY drill/include /ros2_ws/src/drill_control/include
COPY drill/src /ros2_ws/src/drill_control/src
COPY drill/config /ros2_ws/src/drill_control/config
COPY drill/launch /ros2_ws/src/drill_control/launch
COPY drill/scripts /ros2_ws/scripts

RUN chmod +x /ros2_ws/scripts/*.py /ros2_ws/scripts/*.sh

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build --packages-up-to drill_control --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash && source /ros2_ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "drill_control", "drill_bringup.launch.py"]
