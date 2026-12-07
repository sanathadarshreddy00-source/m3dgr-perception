# ROS 2 Jazzy environment: SLAM, bag playback and the live system (D-006, D-010).
#
# Build and run through compose.yaml:  docker compose run --rm ros
#
# The base image is pinned by digest. Packages installed with apt are not
# version-pinned: the ROS apt repository keeps only the latest version of each
# package (see D-012).
FROM ros:jazzy-ros-base-noble@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6

# Listed explicitly even where the base image already contains them, so the
# image's dependencies are declared here rather than inherited by accident.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        git \
        libeigen3-dev \
        libpcl-dev \
        python3-colcon-common-extensions \
        python3-dev \
        ros-jazzy-pcl-conversions \
        ros-jazzy-pcl-ros \
        ros-jazzy-ros2bag \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-tf2-eigen \
        ros-jazzy-tf2-ros \
        ros-jazzy-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# Build external GPL-2.0 FAST-LIO2 (D-003, D-007) against MIT Livox message
# definitions in an isolated container workspace; never copied into the repo.
ARG FAST_LIO_ROS2_COMMIT=2fffc570a25d0df172720bac034fbdb6a13d2162
COPY ros2_ws/src/livox_ros_driver /opt/fast_lio_ws/src/livox_ros_driver
COPY ros2_ws/src/livox_ros_driver2 /opt/fast_lio_ws/src/livox_ros_driver2
RUN git clone https://github.com/Ericsii/FAST_LIO_ROS2.git /opt/fast_lio_ws/src/FAST_LIO_ROS2 \
    && git -C /opt/fast_lio_ws/src/FAST_LIO_ROS2 checkout "${FAST_LIO_ROS2_COMMIT}" \
    && git -C /opt/fast_lio_ws/src/FAST_LIO_ROS2 submodule update --init --recursive \
    && sed -i '/-std=c++14/d' /opt/fast_lio_ws/src/FAST_LIO_ROS2/CMakeLists.txt \
    && bash -c "source /opt/ros/jazzy/setup.bash && cd /opt/fast_lio_ws && MAKEFLAGS='-j2' colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release"

# Build MIT C++17 ROS 2 Lifecycle preprocessing package (D-023).
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        clang-format \
        ros-jazzy-ament-cmake-gtest \
        ros-jazzy-launch-ros \
        ros-jazzy-lifecycle-msgs \
        ros-jazzy-rclcpp-components \
        ros-jazzy-rclcpp-lifecycle \
    && rm -rf /var/lib/apt/lists/*

COPY ros2_ws/src/m3dgr_livox_preprocess /opt/m3dgr_ros_ws/src/m3dgr_livox_preprocess
RUN bash -c "source /opt/ros/jazzy/setup.bash && source /opt/fast_lio_ws/install/setup.bash && cd /opt/m3dgr_ros_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"

WORKDIR /ws
