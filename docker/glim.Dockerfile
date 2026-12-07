# Isolated ROS 2 Jazzy CPU environment for GLIM (koide3/glim, MIT; D-022).
#
# Build and run through compose.yaml:  docker compose run --rm glim
#
# The base image is pinned by digest. Packages from the Koide3 PPA are installed
# inside the container so host dependencies remain untouched.
FROM ros:jazzy-ros-base-noble@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        gnupg \
        lsb-release \
        ros-jazzy-rosbag2-storage-mcap \
        sudo \
    && curl -fsSL https://koide3.github.io/ppa/setup_ppa.sh | bash \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        libgtsam-points-dev \
        ros-jazzy-glim-ros \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
