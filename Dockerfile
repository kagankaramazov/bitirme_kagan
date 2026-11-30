FROM osrf/ros:jazzy-simulation

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential ros-jazzy-behaviortree-cpp \
    espeak-ng pulseaudio pulseaudio-utils \
    ffmpeg fonts-dejavu-core openbox wmctrl xterm xvfb xauth \
    && rm -rf /var/lib/apt/lists/*

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /workspace
COPY src ./src
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install
COPY scripts ./scripts
CMD ["bash", "scripts/record_demo.sh"]
