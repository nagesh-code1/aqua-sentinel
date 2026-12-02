#!/bin/bash
# End-to-end: headless mission in drain_basic; checks dashboard, SLAM map, hazards, decisions, report.
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash; source install/setup.bash
DUR=${1:-150}
LOG=/tmp/aqua_e2e; rm -rf "$LOG"; mkdir -p "$LOG"
REPORTS="$LOG/reports"
export GZ_PARTITION="aqua_e2e_$$"; export ROS_DOMAIN_ID=$(( ($$ % 100) + 100 ))
setsid ros2 launch aqua_autonomy mission.launch.py duration:=$DUR >"$LOG/run.log" 2>&1 &
SIM=$!
trap 'kill -INT -$SIM 2>/dev/null; sleep 3; kill -9 -$SIM 2>/dev/null; pkill -9 -f "gz sim.*drain_basic" 2>/dev/null' EXIT
# point report output at the log dir
sleep 20
ros2 param set /mission_control report_dir "$REPORTS" >/dev/null 2>&1 || true
curl -s localhost:8080/api/state > "$LOG/state_early.json"
curl -s -o /dev/null -w "%{http_code}" localhost:8080/ > "$LOG/dash_code"
echo "  dashboard http: $(cat $LOG/dash_code)"
for i in $(seq 1 $(( DUR * 3 + 900 ))); do
  grep -q "MISSION COMPLETE" "$LOG/run.log" && break
  sleep 1
done
sleep 2
timeout 20 ros2 topic echo --once /model/aqua_sentinel/ground_truth --field pose.pose.position > "$LOG/truth_end.txt" 2>/dev/null
curl -s localhost:8080/api/state > "$LOG/state_end.json"
curl -s -o "$LOG/dash_map.png" localhost:8080/api/map.png
curl -s -o "$LOG/dash_cam.jpg" localhost:8080/api/camera.jpg
REPORT_DIR=$(grep -o "report written to .*" "$LOG/run.log" | tail -1 | sed 's/report written to //')
echo "  report: $REPORT_DIR"
python3 - "$LOG" "$REPORT_DIR" <<'EOF'
import json, os, sys
log, rd = sys.argv[1], sys.argv[2]
res = []
def check(name, ok, detail): res.append(ok); print(f"  [{'OK' if ok else 'FAIL'}]   {name}: {detail}")
s = json.load(open(f'{log}/state_end.json'))
check('dashboard serves page + state', open(f'{log}/dash_code').read() == '200' and 'state' in s, f"http {open(f'{log}/dash_code').read()}, state={s.get('state')}")
check('dashboard map + camera images', os.path.getsize(f'{log}/dash_map.png') > 500 and os.path.getsize(f'{log}/dash_cam.jpg') > 2000,
      f"map {os.path.getsize(f'{log}/dash_map.png')} B, camera {os.path.getsize(f'{log}/dash_cam.jpg')} B")
check('mission completed', s.get('state') == 'COMPLETE', s.get('state'))
check('explored distance > 15 m', s.get('distance_m', 0) > 15, f"{s.get('distance_m')} m")
import math, yaml
check('drove back to base (Nav2 reported success)', s.get('returned') is True, s.get('returned'))
try:
    tp = yaml.safe_load(open(f'{log}/truth_end.txt').read().split('---')[0])
    off = math.hypot(tp['x'], tp['y'])
except Exception as e:
    off = None
check('true final position within 1 m of start', off is not None and off < 1.0, f'{off} m (Gazebo ground truth)')
truth = yaml.safe_load(open(os.path.expanduser('~/aqua_sentinel_ws/src/aqua_gazebo/worlds/drain_basic.hazards.yaml')))
def near_truth(h):
    if h['type'] == 'flooding':
        return any(z['box'][0] - 1.5 <= h['x'] <= z['box'][2] + 1.5 and z['box'][1] - 1.5 <= h['y'] <= z['box'][3] + 1.5
                   for z in truth['water_zones'])
    if h['type'] == 'excess_heat':
        return any(math.hypot(h['x'] - z['center'][0], h['y'] - z['center'][1]) < 3.0 for z in truth['heat_sources'])
    metric = h['metric'] if h['metric'] != 'o2_pct' else None
    return any(math.hypot(h['x'] - z['center'][0], h['y'] - z['center'][1]) < 3.5 and (metric is None or z.get(metric, 0) > 0)
               for z in truth['gas_zones'])
hz = s.get('hazards', [])
check('detected >= 2 hazards', len(hz) >= 2, [(h['type'], h['metric'], round(h['x'], 1), round(h['y'], 1)) for h in hz])
wrong = [h for h in hz if not near_truth(h)]
check('every detected hazard matches ground truth (type + location)', hz and not wrong, f'{len(hz) - len(wrong)}/{len(hz)} correct')
# Recall, reported but not pass/fail: a time-limited explorer may not visit every planted hazard.
found = {}
for z in truth['gas_zones']:
    found[z['name']] = any(h['type'] in ('toxic_gas', 'explosive_gas', 'oxygen_deficiency') and math.hypot(h['x'] - z['center'][0], h['y'] - z['center'][1]) < 3.5 for h in hz)
for z in truth['water_zones']:
    found[z['name']] = any(h['type'] == 'flooding' and near_truth(h) for h in hz)
for z in truth['heat_sources']:
    found[z['name']] = any(h['type'] == 'excess_heat' and near_truth(h) for h in hz)
print(f"  [INFO] planted hazards found: {sum(found.values())}/{len(found)} {found}")
print(f"  [INFO] distance {s.get('distance_m')} m, total time {s.get('elapsed_s')} s")
ok_report = bool(rd) and os.path.isfile(os.path.join(rd, 'report.md'))
check('report written', ok_report, rd)
if ok_report:
    txt = open(os.path.join(rd, 'report.md')).read()
    check('report has map + hazard table', os.path.isfile(os.path.join(rd, 'map.png')) and '| 1 |' in txt, 'map.png + table rows')
    import re
    m = re.search(r'Area mapped: (\d+)', txt)
    area = int(m.group(1)) if m else 0
    check('SLAM mapped area > 60 m2', area > 60, f'{area} m2')
print('\nE2E MISSION: ' + ('PASS' if all(res) else 'FAIL'))
sys.exit(0 if all(res) else 1)
EOF
RC=$?
echo "--- decisions taken:"; grep -oE "mode [A-Z]+ -> [A-Z]+" "$LOG/run.log" | sort | uniq -c
echo "--- hazard log:"; grep -o "HAZARD .*" "$LOG/run.log" | head -10
echo "--- errors:"; grep -iE "\[error\]|Traceback|exception" "$LOG/run.log" | head -8
cp -r "$REPORT_DIR" "$LOG/last_report" 2>/dev/null
exit $RC
