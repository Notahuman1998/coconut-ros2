# ROS 2 Jazzy desktop in a browser tab (noVNC), on Apple Silicon (arm64) or a PC (amd64).
FROM tiryoh/ros2-desktop-vnc:jazzy

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher-gui \
      python3-pytest \
 && rm -rf /var/lib/apt/lists/*

# The package itself is mounted at /ws/src/coconut_ros2 (see compose.yaml).
RUN mkdir -p /ws/src && chown -R 1000:1000 /ws   # 1000 = user "ubuntu" (desktop user)
WORKDIR /ws
