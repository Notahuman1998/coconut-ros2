# ROS 2 Jazzy desktop in a browser tab (noVNC), on Apple Silicon (arm64) or a PC (amd64).
# Pinned to the image this repo was built and tested on (2026-12-06, amd64 + arm64).
# To update: docker buildx imagetools inspect tiryoh/ros2-desktop-vnc:jazzy, then retest.
FROM tiryoh/ros2-desktop-vnc:jazzy@sha256:feff11fe938fd963919e2f722ab747812f59e81b36223bb781eda69bc3305cb4

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher-gui \
      python3-pytest \
 && rm -rf /var/lib/apt/lists/*

# The package itself is mounted at /ws/src/coconut_ros2 (see compose.yaml).
RUN mkdir -p /ws/src && chown -R 1000:1000 /ws   # 1000 = user "ubuntu" (desktop user)
WORKDIR /ws
