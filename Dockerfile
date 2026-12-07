# livox_camera_calib (Yuan et al., RA-L 2021) - headless Docker replication (ROS 1 Noetic, CPU only).
#
# Build:
#   docker build --progress=plain -t osrr/hku-mars__livox_camera_calib:demo .
# Data: the authors' OneDrive example data is gone (HTTP 404) and the Baidu share needs a login,
#   so the demo uses the public Koide et al. LiDAR-camera calibration dataset (Zenodo 7780490),
#   livox_ros1.tar.gz (1.9 GB, 5 ROS1 bags, Livox Avia + 2448x2048 camera):
#   curl -L -o livox_ros1.tar.gz https://zenodo.org/api/records/7780490/files/livox_ros1.tar.gz/content
#   tar xzf livox_ros1.tar.gz            # -> <data>/livox_ros1/*.bag
# Run (converts bags to pcd+png once, then: single-scene calibrations from perturbed initial
#   guesses, a multi-scene calibration on all scenes, and consistency/agreement statistics vs. the
#   Koide-toolbox reference extrinsic):
#   docker run --rm --cpus=3 --name osrr_lcc -e ROS_DOMAIN_ID=396 \
#     -v <data>:/data:ro -v <out>:/out osrr/hku-mars__livox_camera_calib:demo
#   env: TRIALS (per scene, default 2), ROT_DEG (default 2), TRANS_M (default 0.05), SEED,
#        SCENES="<bag basenames>", MULTI=0 to skip the multi-scene run, CONFIG=outdoor|indoor
# The upstream launch files start rviz and OpenCV windows and end in an endless getchar() loop;
# docker/calib_headless.launch + docker/headless_shim.so (LD_PRELOAD) make them headless and save
# the overlays as PNG.
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      libceres-dev libgoogle-glog-dev python3-opencv python3-numpy python3-yaml \
      build-essential pkg-config \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
# upstream sources first (cached build layer), the replication helpers (docker/) afterwards
COPY CMakeLists.txt package.xml /catkin_ws/src/livox_camera_calib/
COPY include /catkin_ws/src/livox_camera_calib/include
COPY src /catkin_ws/src/livox_camera_calib/src
COPY config /catkin_ws/src/livox_camera_calib/config
COPY launch /catkin_ws/src/livox_camera_calib/launch
RUN . /opt/ros/noetic/setup.sh && catkin_make -DCMAKE_BUILD_TYPE=Release -j3
COPY docker /catkin_ws/src/livox_camera_calib/docker

RUN g++ -O2 -shared -fPIC -o /catkin_ws/src/livox_camera_calib/docker/headless_shim.so \
      /catkin_ws/src/livox_camera_calib/docker/headless_shim.cpp $(pkg-config --cflags --libs opencv4) -ldl \
    && mkdir -p /home/ycj/data/calib \
    && chmod +x /catkin_ws/src/livox_camera_calib/docker/*.sh

ENV ROS_MASTER_URI=http://localhost:11696
CMD ["/catkin_ws/src/livox_camera_calib/docker/run_demo.sh"]
