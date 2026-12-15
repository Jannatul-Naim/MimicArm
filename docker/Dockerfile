# RoboMimic ROS 2 Humble image for the Raspberry Pi 5 (arm64; also builds on x86).
# Owner: M3.  Used by docker/compose.yaml.
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        ros-humble-web-video-server \
        ros-humble-robot-state-publisher \
        v4l-utils \
        libgl1 \
        libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# MediaPipe for arm tracking. numpy<2 keeps Humble's Python packages working.
# 0.10.18 is the newest release with an arm64 (Pi 5) wheel for Python 3.10 that
# still ships mp.solutions; 0.10.20+ has no arm64 wheel, 0.10.14 is gone from PyPI.
RUN pip3 install --no-cache-dir "numpy<2" "mediapipe==0.10.18"

WORKDIR /ws
