#!/bin/bash
# Fetch the demo data for CamVox (no login needed):
#   - the first N bytes (default 576 MiB = 18 x 32 MiB, ~14 s / 52 m of driving; 2 GB ~ 44 s) of the authors' CamVox.bag on Zenodo
#     (record 5749452, 24 GB) via HTTP Range requests: 32 MB pieces, 4 in parallel, each retried
#     (Zenodo is slow and often answers 504). The truncated bag is made readable inside the container
#     with `rosbag reindex` (run_demo.sh does that).
#   - the RTK/INS ground-truth bag (Google Drive "Groundtruth.bag" = apx_align.bag, 27 MB).
# Usage: docker/fetch_data.sh <data_dir> [bytes] [parallel]
set -u
out_dir=${1:?data dir}; target=${2:-603979776}; par=${3:-4}
mkdir -p "$out_dir/pieces"; cd "$out_dir"
export URL="https://zenodo.org/records/5749452/files/CamVox.bag?download=1"
export UA="Mozilla/5.0 (X11; Linux x86_64)"
piece=$((32*1024*1024))
get_piece() {  # $1=index $2=start $3=end
  f=pieces/$(printf %05d $1); exp=$(( $3 - $2 + 1 ))
  for try in $(seq 1 60); do
    [ -f $f ] && [ $(stat -c %s $f) -eq $exp ] && return 0
    code=$(curl -sL -A "$UA" --max-time 600 -r $2-$3 -o $f.tmp -w "%{http_code}" "$URL")
    if [ "$code" = 206 ] && [ $(stat -c %s $f.tmp 2>/dev/null || echo 0) -eq $exp ]; then mv $f.tmp $f; echo "$(date +%T) piece $1 ok"; return 0; fi
    rm -f $f.tmp; sleep 10
  done
  echo "piece $1 FAILED"; return 1
}
export -f get_piece
n=$(( (target + piece - 1) / piece ))
for i in $(seq 0 $((n-1))); do s=$((i*piece)); e=$((s+piece-1)); [ $e -ge $target ] && e=$((target-1)); echo "$i $s $e"; done \
  | xargs -P $par -n 3 bash -c 'get_piece "$0" "$1" "$2"' || { echo "download incomplete"; exit 1; }
for i in $(seq 0 $((n-1))); do cat pieces/$(printf %05d $i); done > CamVox_head.bag && rm -rf pieces
if [ ! -s groundtruth_apx_align.bag ]; then
  curl -sL -o groundtruth_apx_align.bag \
    "https://drive.usercontent.google.com/download?id=1SxpXTQau9ooB2AhMO_3HVM0Z9ZZbt1cQ&export=download"
fi
ls -la "$out_dir"
