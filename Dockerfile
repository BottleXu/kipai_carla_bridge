# kiapi_carla_bridge on ROS 2 Humble with the carla Python client (default 1.0).
#
#   cp <CARLA_1.0>/PythonAPI/carla/dist/carla-1.0-cp310-cp310-linux_x86_64.whl docker/
#   docker compose -f docker/compose.yaml build
#   docker build --build-context display_info_msgs=../display_info_msgs -t kiapi/carla_bridge:1.4.1 .   # without compose
#   docker build --build-context display_info_msgs=../display_info_msgs \
#     --build-arg CARLA_VERSION=0.9.16 -t kiapi/carla_bridge:1.4.1-916 .              # 0.9.16 client (PyPI)
#
# The build context is this package; carla_msgs and carla_common are fetched from ros-bridge at the
# commits used in carla_ws. display_info_msgs (teleoperation display) is not in a git repository, so it
# comes from the build context "display_info_msgs" (carla_ws/src/display_info_msgs). See README.md "Docker".

ARG ROS_DISTRO=humble

# ---------------------------------------------------------------- runtime dependencies
FROM ros:${ROS_DISTRO}-ros-base-jammy AS base

ARG CARLA_VERSION=1.0
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# python3-geopandas: spawn pose GUI shapefiles; fonts-nanum: Korean GUI text; iproute2/iputils-ping:
# carla_net_check route and ping; autoware_*_msgs: Autoware display; GStreamer: rtsp.enable (x264enc,
# rtspclientsink) and carla_rtsp_stream_010 (rtspsrc, avdec_h264, jpegenc).
# point-cloud-transport*: mux.lidar_transport zstd/draco (PointCloudCodec) for wired_rtsp_broadcast.
# compressed-image-transport: RViz Image display on /carla/.../image (transport compressed) from
# carla_rtsp_stream_010 CompressedImage topics.
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip \
      python3-numpy \
      python3-transforms3d \
      python3-pyproj \
      python3-yaml \
      python3-psutil \
      python3-pyqt5 \
      python3-geopandas \
      ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-launch-xml \
      ros-${ROS_DISTRO}-diagnostic-msgs \
      ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
      ros-${ROS_DISTRO}-autoware-perception-msgs \
      ros-${ROS_DISTRO}-autoware-planning-msgs \
      ros-${ROS_DISTRO}-point-cloud-transport-py \
      ros-${ROS_DISTRO}-zstd-point-cloud-transport \
      ros-${ROS_DISTRO}-draco-point-cloud-transport \
      ros-${ROS_DISTRO}-compressed-image-transport \
      ros-${ROS_DISTRO}-rviz2 \
      python3-gi \
      gir1.2-gstreamer-1.0 \
      gstreamer1.0-plugins-base \
      gstreamer1.0-plugins-good \
      gstreamer1.0-plugins-bad \
      gstreamer1.0-plugins-ugly \
      gstreamer1.0-libav \
      gstreamer1.0-rtsp \
      iproute2 \
      iputils-ping \
      fonts-nanum \
 && rm -rf /var/lib/apt/lists/*

# Both client versions are imported as "carla"; 1.0 / 0.10.0 are not on PyPI, so wheels come from docker/.
COPY docker/ /tmp/docker/
RUN case "${CARLA_VERSION}" in \
      0.9.16) pip3 install --no-cache-dir --no-deps carla==0.9.16 ;; \
      0.10.0) wheel=$(ls /tmp/docker/carla-0.10.0-cp310-*.whl 2>/dev/null | head -n 1); \
              if [ -z "${wheel}" ]; then \
                echo "docker/carla-0.10.0-cp310-*.whl not found: copy it from <CARLA_0.10.0>/PythonAPI/carla/dist/"; \
                exit 1; \
              fi; \
              pip3 install --no-cache-dir --no-deps "${wheel}" ;; \
      1.0) wheel=$(ls /tmp/docker/carla-1.0-cp310-*.whl 2>/dev/null | head -n 1); \
              if [ -z "${wheel}" ]; then \
                echo "docker/carla-1.0-cp310-*.whl not found: copy it from <CARLA_1.0>/PythonAPI/carla/dist/"; \
                exit 1; \
              fi; \
              pip3 install --no-cache-dir --no-deps "${wheel}" ;; \
      *) echo "CARLA_VERSION must be 1.0, 0.10.0 or 0.9.16"; exit 1 ;; \
    esac \
 && install -m 0755 /tmp/docker/entrypoint.sh /entrypoint.sh \
 && install -D -m 0644 /tmp/docker/cyclonedds.xml /etc/cyclonedds/cyclonedds.xml \
 && rm -rf /tmp/docker \
 && cd / && python3 -c "import carla; print('carla client', carla.__file__)"

# ---------------------------------------------------------------- build
FROM base AS build

ARG ROS_BRIDGE_COMMIT=e9063d97ff5a724f76adbb1b852dc71da1dcfeec
ARG CARLA_MSGS_COMMIT=081fdcdc8a4f8d4ce936b792c4ef13aba3fd7478

RUN apt-get update && apt-get install -y --no-install-recommends \
      git \
      python3-colcon-common-extensions \
      ros-${ROS_DISTRO}-ament-cmake-python \
      ros-${ROS_DISTRO}-rosidl-default-generators \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /ws/src
RUN fetch() { mkdir -p "$1" && git -C "$1" init -q && git -C "$1" fetch -q --depth 1 "$2" "$3" \
              && git -C "$1" checkout -q FETCH_HEAD; } \
 && fetch /tmp/ros-bridge https://github.com/carla-simulator/ros-bridge.git "${ROS_BRIDGE_COMMIT}" \
 && fetch carla_msgs https://github.com/carla-simulator/ros-carla-msgs.git "${CARLA_MSGS_COMMIT}" \
 && mv /tmp/ros-bridge/carla_common . \
 && rm -rf /tmp/ros-bridge carla_msgs/.git

COPY --from=display_info_msgs . display_info_msgs/
COPY . kiapi_carla_bridge/

WORKDIR /ws
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
 && colcon build --event-handlers console_direct- --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

# ---------------------------------------------------------------- runtime
FROM base AS runtime

COPY --from=build /ws/install /ws/install

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=/etc/cyclonedds/cyclonedds.xml \
    QT_X11_NO_MITSHM=1
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
 && echo "source /ws/install/setup.bash" >> /root/.bashrc

WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "kiapi_carla_bridge", "kiapi_carla_bridge.launch.xml"]
