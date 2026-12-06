#!/bin/bash
# CamVox demo (headless, CPU): run CamVox (RGB-D with Livox-lidar depth) and the ORB-SLAM2 RGB-D and
# monocular baselines on the same CamVox.bag segment, then compute ATE against the RTK ground truth.
# Expects in /data: CamVox_head.bag (prefix of CamVox.bag, see docker/fetch_data.sh) and
# groundtruth_apx_align.bag. Outputs go to /data/out (or $OUT).
# Env: MAX_FRAMES (0 = all), RATE (playback pacing, 1.0 = real time 10 Hz, 0 = as fast as possible),
#      BASELINES (1 = also run ORB-SLAM2 rgbd + mono), ATE_PASS_PCT (PASS threshold, % of path length)
set -u
source /opt/ros/melodic/setup.bash
DATA=${DATA:-/data}; OUT=${OUT:-$DATA/out}; mkdir -p "$OUT"
MAX_FRAMES=${MAX_FRAMES:-0}; RATE=${RATE:-1.0}; BASELINES=${BASELINES:-1}; ATE_PASS_PCT=${ATE_PASS_PCT:-5}
CV=/home/zyw/catkin_ws/src/camvox/isee-camvox
BAG=$DATA/CamVox_head.bag
GT=$DATA/groundtruth_apx_align.bag
[ -f "$BAG" ] && [ -f "$GT" ] || { echo "[demo] missing $BAG or $GT (run docker/fetch_data.sh)"; echo "[demo] RESULT: FAIL"; exit 1; }

# a truncated bag has no index: reindex once into $DATA/reindexed/
RBAG=$DATA/reindexed/CamVox_head.bag
if [ ! -f "$RBAG" ] || [ "$RBAG" -ot "$BAG" ] || ! rosbag info "$RBAG" >/dev/null 2>&1; then
  if rosbag info "$BAG" >/dev/null 2>&1; then RBAG=$BAG; else
    echo "[demo] reindexing truncated bag ..."; mkdir -p $DATA/reindexed; rm -f "$RBAG"
    rosbag reindex --output-dir=$DATA/reindexed "$BAG" >/dev/null || { echo "[demo] RESULT: FAIL"; exit 1; }
  fi
fi
rosbag info "$RBAG" | head -20

cd $CV   # CamVox reads camvox/... relative paths
echo "[demo] uptime: $(uptime)"
echo "[demo] === CamVox RGB-D (lidar depth) ==="
xvfb-run -a -s "-screen 0 640x480x24" /opt/runner/camvox_offline rgbd Vocabulary/ORBvoc.bin camvox/online/Livox.yaml \
  "$RBAG" $OUT/camvox $MAX_FRAMES $RATE 2>&1 | grep -E "^\[runner\]|Vocabulary loaded|New map|Loop|loop" | tail -40
SPECS="CamVox_RGBD:$OUT/camvox_CameraTrajectory.txt:se3 CamVox_RGBD_KF:$OUT/camvox_KeyFrameTrajectory.txt:se3 CamVox_RGBD_sim3:$OUT/camvox_CameraTrajectory.txt:sim3"
if [ "$BASELINES" = 1 ]; then
  for mode in rgbd mono; do
    echo "[demo] === ORB-SLAM2 $mode ==="
    /opt/runner/orbslam2_offline $mode /opt/ORB_SLAM2/Vocabulary/ORBvoc.txt camvox/online/Livox.yaml "$RBAG" \
      $OUT/orbslam2_$mode $MAX_FRAMES $RATE 2>&1 | grep -E "^\[runner\]|Vocabulary loaded|New Map|map created|Loop" | tail -30
  done
  SPECS="$SPECS ORBSLAM2_RGBD:$OUT/orbslam2_rgbd_CameraTrajectory.txt:se3 ORBSLAM2_RGBD_sim3:$OUT/orbslam2_rgbd_CameraTrajectory.txt:sim3 ORBSLAM2_mono_KF:$OUT/orbslam2_mono_KeyFrameTrajectory.txt:sim3"
fi
echo "[demo] uptime: $(uptime)"
echo "[demo] === ATE vs RTK ground truth ==="
python /opt/demo/ate.py "$GT" $SPECS | tee $OUT/ate.txt
pct=$(grep "CamVox_RGBD " $OUT/ate.txt | sed -n 's/.*(\([0-9.]*\)% of length).*/\1/p')
if [ -n "$pct" ] && python -c "import sys; sys.exit(0 if float('$pct') < $ATE_PASS_PCT else 1)"; then
  echo "[demo] CamVox ATE = ${pct}% of path length (< ${ATE_PASS_PCT}%)"; echo "[demo] RESULT: PASS"
else
  echo "[demo] CamVox ATE = ${pct:-n/a}% of path length"; echo "[demo] RESULT: FAIL"; exit 1
fi
