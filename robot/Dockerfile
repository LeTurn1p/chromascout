# ROS 2 Jazzy + slam_toolbox + YDLIDAR driver for the GoPiGo3 robot (Raspberry Pi 5, arm64)
FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-slam-toolbox \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-tf2-ros \
      ros-jazzy-nav2-map-server \
      python3-numpy \
      git cmake build-essential python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# YDLIDAR SDK (C++ library used by the ROS driver)
RUN git clone --depth 1 https://github.com/YDLIDAR/YDLidar-SDK.git /opt/YDLidar-SDK \
 && cmake -S /opt/YDLidar-SDK -B /opt/YDLidar-SDK/build -DBUILD_EXAMPLES=OFF -DBUILD_TEST=OFF \
 && cmake --build /opt/YDLidar-SDK/build -j4 \
 && cmake --install /opt/YDLidar-SDK/build

# YDLIDAR ROS 2 driver (official "humble" branch; C++17 is needed for Jazzy)
RUN mkdir -p /ws/src \
 && git clone --depth 1 -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git /ws/src/ydlidar_ros2_driver \
 && cd /ws && . /opt/ros/jazzy/setup.sh \
 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17

RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/jazzy/setup.bash\nsource /ws/install/setup.bash\nexec "$@"\n' > /entry.sh \
 && chmod +x /entry.sh

WORKDIR /robot
ENTRYPOINT ["/entry.sh"]
CMD ["ros2", "launch", "/robot/robot.launch.py"]
