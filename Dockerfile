# CamVox (ICRA 2021) -- Lidar-assisted visual SLAM (ORB-SLAM2 RGB-D with Livox lidar depth)
# Replication image: Ubuntu 18.04 + ROS Melodic, CPU only, headless (Xvfb for the PCL viewer thread).
#
# Contents:
#   /home/zyw/catkin_ws/src/camvox/isee-camvox   CamVox library + ROS node `online/camvox` (paths in
#                                                 src/System.cc are hard-coded to this location)
#   /opt/ORB_SLAM2                                upstream ORB-SLAM2 (baseline, RGB-D and monocular)
#   /opt/runner/{camvox_offline,orbslam2_offline} deterministic rosbag runners (docker/runner)
#   /opt/demo/run_demo.sh                         demo: CamVox vs ORB-SLAM2 RGB-D/mono vs RTK ground truth
#
# Build:
#   docker build --progress=plain -t osrr/isee-technology__camvox:demo .
# Data (not bundled): first N bytes (default 576 MiB ~ 14 s) of the authors' CamVox.bag (Zenodo 5749452, 24 GB; rosbag reindex
# makes a truncated prefix usable) + Groundtruth bag (Google Drive, 27 MB). See docker/fetch_data.sh.
#   docker/fetch_data.sh /path/to/data
# Run the demo:
#   docker run --rm --cpus=3 --name osrr_camvox -e ROS_DOMAIN_ID=270 \
#     -v /path/to/data:/data osrr/isee-technology__camvox:demo
#   -> prints ATE RMSE of each system and `[demo] RESULT: PASS|FAIL`
# Original ROS node (as in README 4.3, needs roscore + rosbag play), headless:
#   docker run --rm --cpus=3 -v /path/to/data:/data osrr/isee-technology__camvox:demo /opt/demo/run_ros_node.sh
FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git wget ca-certificates \
      libeigen3-dev libglew-dev libgl1-mesa-dev libegl1-mesa-dev libpython2.7-dev \
      libboost-dev libboost-thread-dev libboost-filesystem-dev \
      libceres-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev liblapack-dev \
      libpcl-dev libvtk6-dev freeglut3-dev \
      xvfb xauth python-numpy \
      ros-melodic-cv-bridge ros-melodic-image-transport ros-melodic-tf ros-melodic-pcl-conversions \
      ros-melodic-rosbag ros-melodic-message-filters \
    && rm -rf /var/lib/apt/lists/*

# Pangolin v0.5 (era-appropriate; linked by CamVox and ORB-SLAM2, viewer disabled in the demo)
RUN git clone https://github.com/stevenlovegrove/Pangolin.git /opt/Pangolin && cd /opt/Pangolin \
    && git checkout v0.5 && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF \
    && make -j3 && make install && ldconfig

# ---- CamVox ------------------------------------------------------------------------------------
COPY isee-camvox /home/zyw/catkin_ws/src/camvox/isee-camvox
WORKDIR /home/zyw/catkin_ws/src/camvox/isee-camvox
# drop the authors' prebuilt binaries (Ubuntu 16.04 build products tracked in git)
RUN rm -rf build lib/*.so bin Thirdparty/DBoW2/build Thirdparty/DBoW2/lib Thirdparty/g2o/build Thirdparty/g2o/lib \
           camvox/online/build camvox/online/camvox \
    && sed -i 's/find_package(OpenCV 3.4.1 QUIET)/find_package(OpenCV 3 QUIET)/' CMakeLists.txt camvox/online/CMakeLists.txt \
    && cd Thirdparty/DBoW2 && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && cd ../../g2o && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && cd ../../.. && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && cd .. && test -f Vocabulary/ORBvoc.bin && tar xzf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
# flann (PCL) bundles its own lz4.h which clashes with roslz4 on Melodic: use the system header
RUN for h in lz4.h lz4hc.h; do mv /usr/include/flann/ext/$h /usr/include/flann/ext/$h.bak \
      && ln -s /usr/include/$h /usr/include/flann/ext/$h; done
# ROS (rosbuild) node `online camvox`: link the system boost/opencv instead of the prebuilt
# lib/libboost_*.so and lib/libopencv_core3.so from the authors' machine
RUN sed -i -e '/lib\/libboost_filesystem.so/d' -e '/lib\/libboost_system.so/d' -e '/lib\/libopencv_core3.so/d' \
        camvox/online/CMakeLists.txt \
    && sed -i 's#^rosbuild_add_executable(camvox src/ros_rgbd.cc)#rosbuild_add_executable(camvox src/ros_rgbd.cc)\nrosbuild_link_boost(camvox system filesystem)#' camvox/online/CMakeLists.txt \
    && bash -c 'source /opt/ros/melodic/setup.bash && export ROS_PACKAGE_PATH=$PWD/camvox:$ROS_PACKAGE_PATH \
       && cd camvox/online && mkdir build && cd build && cmake .. -DROS_BUILD_TYPE=Release && make -j3' \
    && ls -la camvox/online/camvox

# ---- ORB-SLAM2 baseline (upstream, pinned) -------------------------------------------------------
RUN git clone https://github.com/raulmur/ORB_SLAM2.git /opt/ORB_SLAM2 && cd /opt/ORB_SLAM2 \
    && git checkout f2e6f51cdc8d067655d90a78c06261378e07e8f3 \
    && sed -i '/#define SYSTEM_H/a #include <unistd.h>' include/System.h \
    && sed -i 's/std::pair<const KeyFrame\*, *g2o::Sim3>/std::pair<KeyFrame* const, g2o::Sim3>/' include/LoopClosing.h \
    && cd Thirdparty/DBoW2 && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && cd ../../g2o && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && cd /opt/ORB_SLAM2 && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release \
    && make -j3 ORB_SLAM2 && cd ../Vocabulary && tar xzf ORBvoc.txt.tar.gz

# ---- offline runners + demo ----------------------------------------------------------------------
COPY docker/runner /opt/runner/src
RUN bash -c 'source /opt/ros/melodic/setup.bash && mkdir -p /opt/runner/build && cd /opt/runner/build \
    && cmake ../src -DCAMVOX_ROOT=/home/zyw/catkin_ws/src/camvox/isee-camvox -DORBSLAM2_ROOT=/opt/ORB_SLAM2 \
    && make -j3 && cp camvox_offline orbslam2_offline /opt/runner/'
COPY docker/demo /opt/demo
RUN chmod +x /opt/demo/*.sh

ENV ROS_MASTER_URI=http://localhost:11570
CMD ["/opt/demo/run_demo.sh"]
