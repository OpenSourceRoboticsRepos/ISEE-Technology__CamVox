---
venue: ICRA
year: 2021
repo: ISEE-Technology__CamVox
url: https://github.com/ISEE-Technology/CamVox
commit: 34ed22c
paper: "CamVox: A Low-cost and Accurate Lidar-assisted Visual SLAM System"
languages: C++ (ORB-SLAM2 fork, ROS1 rosbuild node)
ros: "ROS 1 Melodic (upstream: Kinetic/Melodic)"
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/fetch_data.sh, docker/runner/{offline_runner.cc,CMakeLists.txt}, docker/demo/{run_demo.sh,ate.py,run_ros_node.sh}
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: downloaded first 576 MiB (13.9 s, 139 RGB+lidar-depth frames, 52 m) of the authors' CamVox.bag (Zenodo 5749452, 24 GB total, HTTP Range) + RTK ground-truth bag (27 MB, Google Drive); also calibration.bag (2.07 GB, Google Drive) for an extra run
demo: CamVox RGB-D SLAM (lidar depth) + ORB-SLAM2 RGB-D and mono baselines on the same bag segment, ATE vs RTK/INS ground truth
run_command: docker build -t osrr/isee-technology__camvox:demo . && docker/fetch_data.sh /data/dir && docker run --rm --cpus=3 --name osrr_camvox -e ROS_DOMAIN_ID=270 -v /data/dir:/data osrr/isee-technology__camvox:demo
result: partial
result_detail: "SUSTech CamVox.bag first 13.9 s (139 frames, 52 m): CamVox tracked 139/139, ATE RMSE 0.247 m SE3 (0.48 % of length; 0.117 m Sim3, scale 1.014); ORB-SLAM2 RGB-D 0.255 m SE3; ORB-SLAM2 mono 0.106 m after Sim3 (scale 10.95, metric scale lost); [demo] RESULT: PASS"
fixes: OpenCV version check 3.4.1->3 (bionic has 3.2); removed prebuilt 16.04 binaries (lib/*.so, build/) and prebuilt boost/opencv from rosbuild CMake; flann lz4.h vs roslz4 conflict (symlink system lz4.h); repo placed at hard-coded /home/zyw/catkin_ws/src/camvox; Xvfb for the always-on PCL CloudViewer thread; bounded wait on uninitialised loopbusy/cloudbusy flags; offline rosbag runner instead of rosbag play; ORB-SLAM2 baseline unistd.h + Eigen allocator fixes; Zenodo 504s -> parallel 32 MB Range pieces + rosbag reindex of truncated bag; CamVox.bag Google Drive link dead (404)
image_size: 3.05 GB
build_minutes: 15
work_minutes: 85
date: "2026-12-06"
---

## Summary

CamVox (ORB-SLAM2 fork in RGB-D mode, depth = Livox Horizon point cloud projected into the camera, plus
automatic lidar-camera calibration and dense colored mapping) builds in an Ubuntu 18.04 / ROS Melodic
image and runs headless on CPU. On the first 13.9 s (139 frames, 51.6 m of driving) of the authors'
SUSTech `CamVox.bag`, CamVox tracked every frame in real time (~40 ms/frame, `--cpus=3`) with ATE RMSE
0.25 m after SE3 alignment against the RTK/INS ground truth (0.48 % of the path length; 0.12 m with Sim3,
scale factor 1.014, so metric scale is kept). The ORB-SLAM2 RGB-D baseline on the same lidar-depth
images gives almost the same numbers (0.255 m SE3 / 0.107 m Sim3). ORB-SLAM2 monocular initialises
late (75 keyframes over 13.3 s) and has no metric scale (Sim3 scale 10.95). Its 0.106 m Sim3 ATE is not
comparable with the SE3 numbers.
The paper reports the comparison only as a trajectory plot over the full ~500 s campus loop (CamVox
closest to ground truth among CamVox / VINS-Mono / livox_horizon_loam; no numeric ATE in the arXiv version), so
the comparison here is qualitative and on a short segment: loop closure, the main long-run benefit, is not
exercised.

## Repository

- `isee-camvox/`: CamVox library (ORB-SLAM2 core, `Calibrating.cc` with Ceres, `pointcloudmapping.cc`
  with a PCL `CloudViewer` thread, Pangolin `Viewer.cc` which also triggers calibration when the robot is
  still), DBoW2/g2o, `Vocabulary/ORBvoc.bin`; `camvox/online/` rosbuild node `camvox` subscribing
  `/isee_rgb`, `/isee_depth`, `/livox/lidar`.
- `isee-preprocessing/`, `inertial-sense-ros/`: drivers and sync for the real hardware (not needed for bags).
- The repo tracks the authors' build products (Ubuntu 16.04 `.so`, `build/`, `bin/`, and stale
  trajectories/PCD) and hard-codes `/home/zyw/catkin_ws/src/camvox/isee-camvox/...` paths in `System.cc`.
- Data: `CamVox.bag` (24 GB) on Zenodo (the Google Drive link is 404 now), `Groundtruth.bag`
  (`apx_align.bag`: `/gnss_inertial/navsatfix` 100 Hz RTK + IMU, 503 s), `calibration.bag` (Drive, 1.9 GB,
  43 s, static scenes for the calibration thread). VINS-mono/LOAM bags are 404.

## Steps

1. Read the README and code. The bag demo is `rosrun online camvox Vocabulary/ORBvoc.bin camvox/online/Livox.yaml [N]`
   + `rosbag play`. The node always enables the Pangolin viewer, and `PointCloudMapping` always opens a PCL
   `CloudViewer`, so both need X.
2. Data: Zenodo API/HTML returned 403/504 at first. With a browser UA the record page loaded (CamVox.bag =
   24,090,318,859 bytes) and Range requests work (header: 12,598 chunks of ~2.5 MB, uncompressed). Big ranges
   kept failing with 504 after 60 s, so `docker/fetch_data.sh` fetches 32 MB pieces, 4 in parallel, each
   retried. Throughput was poor and bursty (about 22 pieces in 40 min, long 504 stalls), so the demo uses 18
   contiguous pieces (576 MiB ~ 13.9 s). The truncated bag is fixed with `rosbag reindex` inside the
   container. Bag timestamps (1589530469.3...) share the GT clock.
3. Dockerfile (`ros:melodic-perception-bionic`, Pangolin v0.5, libceres-dev 1.13, PCL 1.8/VTK6). Errors and fixes:
   - `OpenCV > 2.4.3 not found`: `find_package(OpenCV 3.4.1)` rejects 3.2, and the 2.4.3 fallback rejects
     major 3. The copy's CMakeLists is changed with sed to `find_package(OpenCV 3)`.
   - rosbuild node: `/usr/include/lz4.h: conflicting declaration 'typedef struct LZ4_stream_t'` (flann vs
     roslz4, a known Melodic issue). Fixed by symlinking flann/ext/lz4*.h to the system headers. The prebuilt
     `lib/libboost_*.so` / `libopencv_core3.so` are dropped from the node's link line.
   - Upstream ORB-SLAM2 (f2e6f51) baseline: `unistd.h` + `Eigen::aligned_allocator<std::pair<KeyFrame* const,...>>` fixes.
4. Added `docker/runner/offline_runner.cc`: a deterministic rosbag reader that pairs `/isee_rgb` and
   `/isee_depth` by stamp, calls `TrackRGBD` (or `TrackMonocular` for ORB-SLAM2), runs at 10 Hz (real time)
   with the viewer off, and saves TUM trajectories using the same calls as the upstream node. It is built
   against libCamvox (run under Xvfb because of the PCL viewer thread) and against libORB_SLAM2.
5. Found that `PointCloudMapping::loopbusy/cloudbusy` are never initialised (printed values 61..205 and 208).
   The upstream node's final `while (loopbusy || cloudbusy)` therefore spins forever. The runner bounds this
   wait (10 s). `Calibrating::Run` is a busy loop that keeps one core at 100 % (upstream behaviour).
6. The original ROS node (`docker/demo/run_ros_node.sh`, roscore on 11570, Xvfb) segfaults in
   `Camvox::Calibrating::convertByIntensity` inside the Calibrating constructor before any frame: gdb
   shows the crash on the main thread, and it reproduced 3/3 times. Without X it aborts earlier (VTK: bad X
   connection). The offline runner calls the same library constructor (same pcd, 1,857,992 points) without
   crashing, so the fault is in the node build or run environment and was not chased further (time box).
7. Ran the demo: first on 64 MB (15 frames), then on 448 MB (108 frames, where mono never initialised), then the
   final 576 MiB segment. An extra CamVox run on `calibration.bag` (433 frames, 43 s) tracked 433/433 at
   33 ms/frame. That bag has no ground truth (recorded after the GT bag ends).

## Result

Final run (`docker run --rm --cpus=3 ...`, host load average 7.5 at start and 10.1 at end, CPU only):
```
[demo] reindexing truncated bag ...
duration:    13.9s
[runner] CamVox rgbd finished: frames=139 tracked_ok=139 lost=0 mean_track=40.1ms wall=14.1s
[runner] ORB-SLAM2 rgbd finished: frames=139 tracked_ok=139 lost=0 mean_track=41.3ms wall=14.1s
[runner] ORB-SLAM2 mono finished: frames=139 tracked_ok=132 lost=0 mean_track=38.4ms wall=14.1s
[ate] ground truth: 48982 fixes, 503.8 s
[ate] CamVox_RGBD        poses= 139 span=13.8s gt_length=51.6m align=se3  scale=1.000  ATE_RMSE=0.247m mean=0.231m max=0.491m (0.48% of length)
[ate] CamVox_RGBD_KF     poses= 132 span=13.8s gt_length=51.6m align=se3  scale=1.000  ATE_RMSE=0.247m mean=0.231m max=0.483m (0.48% of length)
[ate] CamVox_RGBD_sim3   poses= 139 span=13.8s gt_length=51.6m align=sim3 scale=1.014  ATE_RMSE=0.117m mean=0.108m max=0.219m (0.23% of length)
[ate] ORBSLAM2_RGBD      poses= 139 span=13.8s gt_length=51.6m align=se3  scale=1.000  ATE_RMSE=0.255m mean=0.231m max=0.573m (0.49% of length)
[ate] ORBSLAM2_RGBD_sim3 poses= 139 span=13.8s gt_length=51.6m align=sim3 scale=1.015  ATE_RMSE=0.107m mean=0.097m max=0.228m (0.21% of length)
[ate] ORBSLAM2_mono_KF   poses=  75 span=13.3s gt_length=50.1m align=sim3 scale=10.950 ATE_RMSE=0.106m mean=0.093m max=0.247m (0.21% of length)
[demo] CamVox ATE = 0.48% of path length (< 5%)
[demo] RESULT: PASS
```
An earlier identical run gave CamVox 0.237 m and ORB-SLAM2 RGB-D 0.226 m (SE3), so the run-to-run spread
from multithreading is about ±0.01–0.02 m. Comparison with the paper: the paper (Fig. "compare", README)
shows CamVox closest to the RTK ground truth over the whole loop, with no numeric ATE in the available
arXiv v1. On this short segment, CamVox and plain ORB-SLAM2 RGB-D with the same lidar depth are
indistinguishable. Both keep metric scale (about 1.4 % scale error), which monocular SLAM cannot (scale 10.95).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ISEE-Technology__CamVox.git
cd ISEE-Technology__CamVox
docker build --progress=plain -t osrr/isee-technology__camvox:demo .
docker/fetch_data.sh /path/to/data            # 576 MiB prefix of CamVox.bag + 27 MB GT bag (Zenodo can be very slow / 504)
docker run --rm --cpus=3 --name osrr_camvox -e ROS_DOMAIN_ID=270 -v /path/to/data:/data osrr/isee-technology__camvox:demo
# options: -e MAX_FRAMES=N -e RATE=1.0 -e BASELINES=0 -e ATE_PASS_PCT=5 ; outputs in /path/to/data/out/
# original ROS node (currently segfaults, see notes):
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=270 -v /path/to/data:/data osrr/isee-technology__camvox:demo /opt/demo/run_ros_node.sh
```
Build log: /data/ecervera/replication_scratch/ISEE-Technology__CamVox/build.log; demo log: demo_final.log (same dir).

## Limitations / notes

- Only a 13.9 s / 52 m segment was evaluated because Zenodo is slow and often returns 504. The full 503 s loop
  with loop closure (the paper's figure) was not run. A larger prefix works the same way: `fetch_data.sh <dir> <bytes>`.
- The demo uses my offline runner (same `libCamvox.so`, same `System`/`TrackRGBD`/`SaveTrajectoryTUM` calls as
  `ros_rgbd.cc`, viewer off). The original rosbuild node builds but segfaults in the calibration constructor
  under Xvfb in this image.
- The automatic lidar-camera calibration is triggered from the Pangolin viewer thread ("robot still" detector),
  so it is not exercised with the viewer off. The constructor's initial calibration pass on the bundled
  `calibration.pcd` does run (it prints `lidar_cloud_xyz_:0` and a PCL warning about an empty KD-tree, with NaN cost).
- Upstream bugs seen: uninitialised `loopbusy/cloudbusy` (the node's end-of-run wait can hang), a busy-looping
  `Calibrating::Run` thread, and stale `CameraTrajectory.txt`/`CamVox.pcd` and prebuilt 16.04 binaries tracked in git.
- ATE uses positions only. GNSS lat/lon/alt is converted to local ENU, with no camera-to-antenna lever arm,
  so part of the SE3 residual is the lever arm and rotation. The PASS threshold is ATE < 5 % of path length.
- Reviewer note (result changed from success to partial): CamVox builds and tracks the authors' SUSTech sequence, but only the first 13.9 s (52 m) were evaluated. On that short segment its ATE (0.247 m) is essentially that of ORB-SLAM2 RGB-D on the same frames (0.255 m). Its advantage over monocular ORB-SLAM2 is only that metric scale is kept. The paper's main claim (accurate, low-drift lidar-assisted visual SLAM over the full large-scale sequence) was therefore not checked.
