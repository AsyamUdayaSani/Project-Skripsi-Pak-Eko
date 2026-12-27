#!/bin/bash
set -e

WS_DIR="/home/raspitampan/skripsi_ws_asyam"
DEFAULT_BAG="/home/raspitampan/skripsi_ws_asyam/~/bags/bag_diam_20261209_201036"
BAG_PATH="${1:-$DEFAULT_BAG}"

if [ ! -e "$BAG_PATH" ]; then
  echo "[ERROR] BAG_PATH tidak ditemukan: $BAG_PATH"
  exit 1
fi

RUN_STAMP=$(date +"%Y%m%d_%H%M%S")
OUT_ROOT="$WS_DIR/hasil_uji_max_iter_${RUN_STAMP}"
PCD_EVAL_DIR="$OUT_ROOT/pcd_deskewed_eval"
CSV_OUT="$WS_DIR/rekap_max_iter_${RUN_STAMP}.csv"

# Daftar variasi max_iter_gn (N) dan parameter dt_knot tetap (detik)
N_LIST=(1 2 3 4 5 6)
DT_KNOT=0.06

if pgrep -f "bspline_deskew_node" > /dev/null 2>&1; then
  echo "[WARN] Mematikan bspline_deskew_node sisa sesi lama..."
  pkill -SIGTERM -f "bspline_deskew_node" || true
  sleep 2
  pkill -SIGKILL -f "bspline_deskew_node" || true
fi

source /opt/ros/$ROS_DISTRO/setup.bash
source "$WS_DIR/install/setup.bash"

rm -rf "$PCD_EVAL_DIR"
mkdir -p "$OUT_ROOT" "$PCD_EVAL_DIR"

NODE_PID=""
REC_PID=""
PIDSTAT_PID=""

start_bg() {
  local LOG_OUT="$1"
  shift
  python3 -c '
import os, signal, sys
try:
    os.setsid()
except PermissionError:
    pass
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])
' "$@" > "$LOG_OUT" 2>&1 < /dev/null &
  LAST_BG_PID=$!
}

stop_pgid() {
  local PGID="$1"
  [ -z "$PGID" ] && return 0

  if kill -0 -- -"$PGID" 2>/dev/null; then
    kill -SIGINT -- -"$PGID" 2>/dev/null || true
    for _ in $(seq 1 10); do
      kill -0 -- -"$PGID" 2>/dev/null || break
      sleep 0.5
    done
  fi

  if kill -0 -- -"$PGID" 2>/dev/null; then
    kill -SIGTERM -- -"$PGID" 2>/dev/null || true
    for _ in $(seq 1 6); do
      kill -0 -- -"$PGID" 2>/dev/null || break
      sleep 0.5
    done
  fi

  if kill -0 -- -"$PGID" 2>/dev/null; then
    kill -SIGKILL -- -"$PGID" 2>/dev/null || true
    sleep 0.5
  fi

  wait "$PGID" 2>/dev/null || true
}

stop_bg() {
  stop_pgid "$REC_PID"
  REC_PID=""

  stop_pgid "$PIDSTAT_PID"
  PIDSTAT_PID=""

  stop_pgid "$NODE_PID"
  NODE_PID=""
}
trap stop_bg EXIT

for i in "${!N_LIST[@]}"; do
  IDX=$((i + 1))
  N_VAL="${N_LIST[$i]}"
  TAG="iter_${IDX}_N${N_VAL}"

  OUT_BAG="$OUT_ROOT/out_${TAG}"
  LOG_FILE="$OUT_ROOT/log_${TAG}.txt"
  REC_LOG="$OUT_ROOT/rec_${TAG}.txt"
  PID_LOG="$OUT_ROOT/pidstat_${TAG}.txt"
  PCD_DIR="$OUT_ROOT/pcd_${TAG}"

  rm -rf "$OUT_BAG" "$PCD_DIR"
  mkdir -p "$PCD_DIR"

  echo "=========================================="
  echo "Uji $IDX / ${#N_LIST[@]} | Tag: $TAG (max_iter_gn=$N_VAL, dt_knot=$DT_KNOT)"
  echo "=========================================="

  start_bg "$LOG_FILE" \
    ros2 run bspline_deskew bspline_deskew_node --ros-args \
      -p use_sim_time:=true \
      -p dt_knot:=$DT_KNOT \
      -p max_iter_gn:=$N_VAL
  NODE_PID=$LAST_BG_PID

  if command -v pidstat > /dev/null 2>&1; then
    start_bg "$PID_LOG" pidstat -u -r -C "bspline_deskew" 1
    PIDSTAT_PID=$LAST_BG_PID
  fi

  start_bg "$REC_LOG" \
    ros2 bag record -s mcap -o "$OUT_BAG" \
      /bspline/status \
      /bspline/perf \
      /point_cloud_raw \
      /point_cloud_deskewed
  REC_PID=$LAST_BG_PID

  sleep 4

  ros2 bag play "$BAG_PATH" --clock --disable-keyboard-controls

  sleep 3
  stop_bg

  if pgrep -f "bspline_deskew_node" > /dev/null 2>&1; then
    echo "[WARN] Membersihkan sisa proses bspline_deskew_node..."
    pkill -SIGKILL -f "bspline_deskew_node" || true
    sleep 1
  fi

  python3 "$WS_DIR/tools/export_mcap_pointcloud_to_pcd.py" "$OUT_BAG" -o "$PCD_DIR" || \
    echo "[WARN] Ekspor PCD gagal atau kosong untuk $TAG (cek $LOG_FILE)"

  DESKEWED_PCD=$(find "$PCD_DIR" -maxdepth 2 -type f -name "*deskewed*all.pcd" | head -n 1)
  if [ -n "$DESKEWED_PCD" ]; then
    ln -sf "$DESKEWED_PCD" "$PCD_EVAL_DIR/${TAG}.pcd"
    echo "[OK] $TAG -> $DESKEWED_PCD"
  else
    echo "[WARN] File deskewed_all.pcd tidak ditemukan di $PCD_DIR (cek $LOG_FILE dan $REC_LOG)"
  fi
done

echo "=========================================="
echo "Menghitung metrik semua variasi max_iter_gn ke CSV..."
echo "=========================================="

ros2 run bspline_deskew batch_test_node --ros-args \
  -p folder_pcd:="$PCD_EVAL_DIR" \
  -p file_output_csv:="$CSV_OUT"

echo "=========================================="
echo "Selesai! Folder hasil : $OUT_ROOT"
echo "Rekap CSV             : $CSV_OUT"
echo "=========================================="