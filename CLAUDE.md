# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

CamVox (ICRA 2021): a lidar-assisted visual SLAM system. It is a fork of ORB-SLAM2 (namespace `Camvox`)
run in RGB-D mode, where the "depth" image is the Livox Horizon point cloud projected into the camera
(`/isee_depth`, produced by `isee-preprocessing` from `/livox/lidar`), plus an automatic lidar-camera
extrinsic calibration thread that runs when the robot stands still, and a dense colored point-cloud map.

## Layout

- `isee-camvox/` – the SLAM system (C++11, CMake). `src/` and `include/` are the ORB-SLAM2 core plus
  `Calibrating.cc` (Ceres-based calibration), `pointcloudmapping.cc` (PCL dense map + `CloudViewer`),
  `Viewer.cc` (Pangolin; also detects "robot is still" and triggers calibration). `Thirdparty/` has
  DBoW2 and g2o. `Vocabulary/ORBvoc.bin` is the binary ORB vocabulary.
- `isee-camvox/camvox/online/` – rosbuild ROS1 node `camvox` (`src/ros_rgbd.cc`): subscribes
  `/isee_rgb`, `/isee_depth` (ApproximateTime) and `/livox/lidar` (livox_ros_driver/CustomMsg, header
  vendored in `include/`). Settings: `Livox.yaml` (1520x568 camera, `DepthMapFactor: 504`).
  `camvox Vocabulary/ORBvoc.bin camvox/online/Livox.yaml [N]` saves `CameraTrajectory.txt`,
  `KeyFrameTrajectory.txt` and `CamVox.pcd` after N frames.
- `isee-preprocessing/` – catkin package for the real hardware: camera/lidar/RTK synchronisation and
  lidar-to-depth projection. `inertial-sense-ros/` – RTK/INS driver. Not needed for the bag demo.
- `src/System.cc` hard-codes the calibration file paths to
  `/home/zyw/catkin_ws/src/camvox/isee-camvox/camvox/calibration/` (the Docker image puts the code there).
- The repo tracks build products from the authors' 16.04 machine (`build/`, `lib/*.so`, `bin/`); the
  Docker build deletes and rebuilds them.

## Build (native, as in README)

Ubuntu 16.04/18.04, ROS Kinetic/Melodic, OpenCV 3, PCL 1.7+, Pangolin, Ceres, Eigen3:
`cd isee-camvox && ./build.sh && ./build_ros.sh` (needs `ROS_PACKAGE_PATH` to include `isee-camvox/camvox`).

## Docker (replication)

- `Dockerfile` – `ros:melodic-perception-bionic`, Pangolin v0.5, CamVox lib + rosbuild node (CMake
  patched in the image to drop the prebuilt `lib/libboost_*.so`/`libopencv_core3.so`), upstream
  ORB-SLAM2 (pinned `f2e6f51`, unistd/Eigen allocator fixes) as baseline, and the offline runners.
- `docker/runner/offline_runner.cc` – deterministic rosbag runner: reads `/isee_rgb` + `/isee_depth`,
  calls `TrackRGBD` (CamVox / ORB-SLAM2) or `TrackMonocular` (ORB-SLAM2), viewer disabled, paces at
  10 Hz (`RATE`), saves TUM trajectories. Built twice (`camvox_offline`, `orbslam2_offline`).
- `docker/fetch_data.sh <dir> [bytes]` – downloads a prefix (default 576 MiB ≈ 14 s / 52 m) of the 24 GB
  `CamVox.bag` from Zenodo with Range requests, and the RTK ground-truth bag (27 MB, Google Drive).
- `docker/demo/run_demo.sh` (default CMD) – reindexes the truncated bag, runs CamVox and the ORB-SLAM2
  RGB-D / mono baselines, then `docker/demo/ate.py` (NavSatFix -> ENU, Umeyama SE3/Sim3 alignment)
  prints ATE and `[demo] RESULT: PASS|FAIL` (CamVox ATE RMSE < 5 % of path length).
- `docker/demo/run_ros_node.sh` – the original ROS node + `rosbag play` under Xvfb. Known issue: in this
  build the rosbuild node segfaults in `Calibrating::convertByIntensity` (Calibrating constructor, before
  any frame) under Xvfb; the offline runner uses the same `libCamvox.so` without the crash.
- Upstream bug: `PointCloudMapping::loopbusy/cloudbusy` are uninitialised, so the node's final
  `while (loopbusy || cloudbusy)` wait can spin forever; the runner bounds it (`CAMVOX_PCD_WAIT_S`, 10 s).

```bash
docker build --progress=plain -t osrr/isee-technology__camvox:demo .
docker/fetch_data.sh /path/to/data
docker run --rm --cpus=3 --name osrr_camvox -v /path/to/data:/data osrr/isee-technology__camvox:demo
```
