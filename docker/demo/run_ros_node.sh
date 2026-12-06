#!/bin/bash
# Original CamVox ROS node (README section 4.3.2) on the bag, headless under Xvfb (Pangolin + PCL viewers
# render into the virtual display). roscore on port 11570 (ROS_MASTER_URI). Saves CameraTrajectory.txt
# after NFRAMES frames, then the ATE is computed like in run_demo.sh.
set -u
source /opt/ros/melodic/setup.bash
DATA=${DATA:-/data}; OUT=${OUT:-$DATA/out_rosnode}; mkdir -p $OUT; NFRAMES=${NFRAMES:-300}
RBAG=${BAG:-$DATA/reindexed/CamVox_head.bag}; [ -f $RBAG ] || RBAG=$DATA/CamVox_head.bag
export ROS_MASTER_URI=http://localhost:11570
roscore -p 11570 >/dev/null 2>&1 & sleep 5
cd /home/zyw/catkin_ws/src/camvox/isee-camvox
export ROS_PACKAGE_PATH=$PWD/camvox:$ROS_PACKAGE_PATH
rm -f CameraTrajectory.txt KeyFrameTrajectory.txt CamVox.pcd   # stale copies tracked in git
timeout ${NODE_TIMEOUT:-900} xvfb-run -a -s "-screen 0 1280x1024x24" camvox/online/camvox Vocabulary/ORBvoc.bin camvox/online/Livox.yaml $NFRAMES > $OUT/node.log 2>&1 &
NODE=$!
sleep 15
rosbag play -q -r ${PLAY_RATE:-0.5} $RBAG --topics /isee_rgb /isee_depth /livox/lidar &
PLAY=$!
wait $NODE; st=$?
kill $PLAY 2>/dev/null
echo "[rosnode] node exit status: $st (124 = killed by timeout)"
grep -aE "Robot keep|Start calibration|Calibrating processing|init distance|cost:|New map|Saving|saved" $OUT/node.log | head -40
ls -la camvox/calibration/ CameraTrajectory.txt KeyFrameTrajectory.txt CamVox.pcd 2>/dev/null
cp CameraTrajectory.txt KeyFrameTrajectory.txt $OUT/ 2>/dev/null
python /opt/demo/ate.py $DATA/groundtruth_apx_align.bag CamVox_ROSnode:$OUT/CameraTrajectory.txt:se3
pkill -f rosmaster; exit 0
