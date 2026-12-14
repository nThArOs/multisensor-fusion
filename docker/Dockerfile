# syntax=docker/dockerfile:1.7
# Image multi-stage : CUDA 12.6 + ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04).
#   builder : outils de compilation + nvcc, compile le workspace
#   runtime : runtime CUDA + ROS, ne contient que les binaires installés
#   dev     : builder + outils de dev, pour travailler avec les sources montées
ARG CUDA_VERSION=12.6.3
ARG CUDA_ARCHS="75;86;87;89"

# ------------------------------------------------------------------ builder ---
FROM nvidia/cuda:${CUDA_VERSION}-devel-ubuntu24.04 AS builder
ARG CUDA_ARCHS
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY docker/install_ros.sh /tmp/install_ros.sh
RUN /tmp/install_ros.sh python3-colcon-common-extensions python3-rosdep build-essential cmake \
      libgtest-dev git

WORKDIR /ws
# Copie d'abord les manifestes : la couche de dépendances reste en cache tant
# que les package.xml ne changent pas.
COPY src/perception_core/package.xml src/perception_core/package.xml
COPY src/perception_msgs/package.xml src/perception_msgs/package.xml
COPY src/perception_ros/package.xml  src/perception_ros/package.xml
COPY src/perception_sim/package.xml  src/perception_sim/package.xml
COPY src/perception_alerts/package.xml src/perception_alerts/package.xml
RUN rosdep init 2>/dev/null || true && rosdep update --rosdistro jazzy && \
    apt-get update && source /opt/ros/jazzy/setup.bash && \
    rosdep install --from-paths src --ignore-src -y --rosdistro jazzy && \
    rm -rf /var/lib/apt/lists/*

COPY src src
# drone_inspection dépend de px4_msgs et de PX4 SITL, absents de l'image : il n'y est pas compilé.
RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --merge-install --event-handlers console_direct+ \
      --packages-skip drone_inspection \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
                   -DPERCEPTION_WITH_CUDA=ON \
                   "-DCMAKE_CUDA_ARCHITECTURES=${CUDA_ARCHS}" && \
    colcon test --merge-install --packages-select perception_core && \
    colcon test-result --verbose

# ---------------------------------------------------------------------- dev ---
FROM builder AS dev
RUN apt-get update && apt-get install -y --no-install-recommends \
      gdb clang-format-18 ros-jazzy-rviz2 && rm -rf /var/lib/apt/lists/*
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

# ------------------------------------------------------------------ runtime ---
FROM nvidia/cuda:${CUDA_VERSION}-runtime-ubuntu24.04 AS runtime
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
COPY docker/install_ros.sh /tmp/install_ros.sh
RUN /tmp/install_ros.sh ros-jazzy-rviz2 && rm /tmp/install_ros.sh
COPY --from=builder /ws/install /ws/install
COPY docker/entrypoint.sh /entrypoint.sh
ENV NVIDIA_DRIVER_CAPABILITIES=all \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    GZ_SIM_RESOURCE_PATH=/ws/install/share/perception_sim/worlds
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "perception_sim", "demo.launch.py"]
