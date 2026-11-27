#!/bin/bash
# Run a headless mission and record a composed demo video.  Usage: bash scripts/make_demo_video.sh [mission_s] [out.mp4]
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash; source install/setup.bash
DUR=${1:-180}
OUT=${2:-$HOME/aqua_demo.mp4}
LOG=/tmp/aqua_video; mkdir -p "$LOG"
export GZ_PARTITION="aqua_video_$$"; export ROS_DOMAIN_ID=$(( ($$ % 100) + 100 ))
setsid ros2 launch aqua_autonomy mission.launch.py duration:=$DUR >"$LOG/run.log" 2>&1 &
SIM=$!
trap 'kill -INT -$SIM 2>/dev/null; sleep 3; kill -9 -$SIM 2>/dev/null; pkill -9 -f "gz sim.*drain_basic" 2>/dev/null' EXIT
python3 scripts/record_demo.py "$LOG/raw.mp4" $(( DUR + 40 ))
# re-encode to H.264 so it plays everywhere
if command -v ffmpeg >/dev/null; then
  ffmpeg -y -loglevel error -i "$LOG/raw.mp4" -c:v libx264 -preset medium -crf 22 -pix_fmt yuv420p -movflags +faststart "$OUT"
else
  cp "$LOG/raw.mp4" "$OUT"   # mp4v; re-encode elsewhere if needed
fi
ls -l "$OUT"
grep -o "HAZARD .*" "$LOG/run.log" | head
grep -o "MISSION COMPLETE.*" "$LOG/run.log"
