# R3LIVE (ICRA 2022) -- LiDAR-Inertial-Visual state estimation and RGB mapping, ROS 1 Noetic, CPU only.
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/hku-mars__r3live:demo .
#
# Headless demo on the paper's Experiment-1 sequence (degenerate_seq_02, LiDAR-degenerate + texture-less
# indoor loop). The sequence is fetched (887 MB ROS 2 MCAP mirror on Hugging Face) into the mounted /data
# volume on first run and converted to a ROS 1 bag; later runs reuse it.
#   docker run --rm --name osrr_r3live -e ROS_DOMAIN_ID=220 -e ROS_PORT=11520 \
#       -v /path/to/r3live_data:/data osrr/hku-mars__r3live:demo
#
# Options (env vars):
#   ALGOS="r3live fastlio"   which estimators to run (FAST-LIO2 = LiDAR-inertial baseline, built in the image)
#   RATE=0.5                 rosbag play rate (R3LIVE drops images when it lags; lower = closer to real-time on a busy host)
#   MESH=1                   after R3LIVE, save the RGB map ('s' key sent via xdotool) and run r3live_meshing
#   SEQ=degenerate_seq_02    any sequence of the R3LIVE dataset present in the HF mirror (DapengFeng/MCAP)
# Output: /data/out/<seq>/ (TUM trajectories, logs, rgb_pt.pcd, textured mesh) and a final line
#   [demo] RESULT: PASS|FAIL
#
# Interactive with RViz (X11 host):
#   xhost +local:docker
#   docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v /path/to/data:/data \
#       osrr/hku-mars__r3live:demo bash -c "roscore & sleep 3; roslaunch r3live r3live_bag.launch & \
#       sleep 5; rosbag play /data/degenerate_seq_02.bag"

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential git curl ca-certificates \
        libcgal-dev libgmp-dev libmpfr-dev \
        ros-noetic-cv-bridge ros-noetic-tf ros-noetic-message-filters ros-noetic-image-transport \
        ros-noetic-image-transport-plugins \
        xvfb xdotool python3-dev python3-pip python3-numpy python3-scipy \
    && rm -rf /var/lib/apt/lists/*

# MCAP (ROS 2) -> ROS 1 bag converter; 0.9.23 is the last rosbags release supporting Python 3.8
RUN pip3 install rosbags==0.9.23

ARG FAST_LIO_COMMIT=7cc4175de6f8ba2edf34bab02a42195b141027e9
WORKDIR /catkin_ws/src
# FAST-LIO2 baseline (paper Table III compares against it)
RUN git clone https://github.com/hku-mars/FAST_LIO.git && cd FAST_LIO && git checkout ${FAST_LIO_COMMIT} \
    && git submodule update --init --recursive

COPY . /catkin_ws/src/r3live
ARG JOBS=3
# livox (and FAST-LIO) messages first: r3live's CMakeLists has no dependency on the generated message headers.
# r3live_mapping uses pcl::VoxelGrid but links only pcl_common/pcl_io: add pcl_filters (PCL 1.10 no longer header-only there).
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES=livox_ros_driver -j${JOBS} \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES="" \
           -DCMAKE_CXX_STANDARD_LIBRARIES="-lpcl_filters" -j${JOBS} fast_lio_generate_messages \
    && catkin_make -j${JOBS} \
    && ls devel/lib/r3live devel/lib/fast_lio

RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc && chmod +x /catkin_ws/src/r3live/docker/*.sh
WORKDIR /catkin_ws
ENTRYPOINT ["/catkin_ws/src/r3live/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/r3live/docker/run_demo.sh"]
