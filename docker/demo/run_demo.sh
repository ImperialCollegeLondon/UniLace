#!/bin/bash
# Headless UniLace demo. Usage: run_demo.sh [baseline|gym|demo]  (default baseline)
#   demo     : README "make demo" (Demo scene, scripted lacing of all eyelets)          ~1-3 min
#   gym      : README "make start-gym" (UniLaceGym, one step() + reset(), saves obs PNG) ~1 min
#   baseline : README "make start-live" + "make run-baseline" (UniLaceLive + robot_sl, the paper's
#              baseline: colour-segmentation vision, LAMA/Fast-Downward planner, MoveIt on YuMi)
# Env: DEMO_TIMEOUT (s), DEMO_RES (Xvfb/window size, default 640x360), DEMO_OUT (output dir).
# Prints "[demo] RESULT: PASS|FAIL".
set -u
MODE=${1:-baseline}
export DEMO_RES=${DEMO_RES:-640x360}
export UNITY_LOG_DIR=${UNITY_LOG_DIR:-/tmp/unity_logs}
export DEMO_OUT=${DEMO_OUT:-/tmp/demo_out}
export PYTHONUNBUFFERED=1
mkdir -p "$UNITY_LOG_DIR" "$DEMO_OUT"

echo "[demo] mode=$MODE ROS_MASTER_URI=$ROS_MASTER_URI res=$DEMO_RES"
if command -v nvidia-smi >/dev/null; then
  nvidia-smi --query-gpu=name,temperature.gpu,power.draw,memory.used --format=csv,noheader
else
  echo "[demo] WARNING: no nvidia-smi; Vulkan rendering needs --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all"
fi

# Virtual X server (Unity's Linux player needs an X display even when rendering with Vulkan).
if [ -z "${DISPLAY:-}" ]; then
  export DISPLAY=:99
  Xvfb :99 -screen 0 ${DEMO_RES}x24 -nolisten tcp >/tmp/xvfb.log 2>&1 &
  XVFB_PID=$!
  sleep 2
fi
vulkaninfo --summary 2>/dev/null | grep -E "deviceName|driverVersion" | head -2 | sed 's/^/[demo] vulkan: /'

cleanup() {
  pkill -f '\.real ' 2>/dev/null
  [ -n "${BASE_PID:-}" ] && kill -INT $BASE_PID 2>/dev/null
  [ -n "${LIVE_PID:-}" ] && kill -INT $LIVE_PID 2>/dev/null
  sleep 2
  pkill -f roslaunch 2>/dev/null; pkill -f rosmaster 2>/dev/null
  [ -n "${GT_PID:-}" ] && kill $GT_PID 2>/dev/null
  [ -n "${XVFB_PID:-}" ] && kill $XVFB_PID 2>/dev/null
}
trap cleanup EXIT

case "$MODE" in
  demo|gym)
    export DEMO_TIMEOUT=${DEMO_TIMEOUT:-240}
    python3 /UniLace/docker/demo/unilace_driver.py "$MODE"
    RC=$?
    ;;
  baseline)
    export DEMO_TIMEOUT=${DEMO_TIMEOUT:-1500}
    LOG=$UNITY_LOG_DIR/UniLaceLive.log
    roslaunch uni_lace uni_lace_live.launch >"$DEMO_OUT/live.log" 2>&1 &
    LIVE_PID=$!
    # Start the baseline as soon as Unity has connected (it registers the unity_metric_info service):
    # param_live.yaml has no_motion_time_thresh=30 s, i.e. the trial fails if the robot has not moved
    # within 30 s of the scene start (the upstream two-terminal workflow relies on a quick manual start).
    for i in $(seq 1 120); do
      rosservice list 2>/dev/null | grep -q unity_metric_info && break
      sleep 1
    done
    echo "[demo] UniLaceLive connected after ${i}s; starting robot_sl (MoveIt + vision + LAMA planner)"
    python3 /UniLace/docker/demo/gt_monitor.py "$DEMO_OUT/gt_status.json" &
    GT_PID=$!
    roslaunch sl_ctrl robot_sl.launch sim:=true >"$DEMO_OUT/baseline.log" 2>&1 &
    BASE_PID=$!
    # Outcome: the scene's own judge sets success=true in the /groundtruth JSON (all eyelets laced and both
    # aglets pulled away from the shoe), recorded by gt_monitor.py. Failures ("Status: Failed (...)": no motion,
    # rope over-tension) are only drawn on screen and read by OCR every ~10 s (Debug.Log lines do not reach the
    # player log here). sl_ctrl's final unity_metric_info call pauses the scene and redraws
    # "Status: Success + branch lengths" unconditionally, so that final screen is not used as the verdict.
    OCR() { python3 -c "import sys; sys.path.insert(0,'/UniLace/docker/demo'); import unilace_driver as d; t=d.screen_status(); print(d.classify(t), '|', t)"; }
    T0=$(date +%s); RC=1; SCENE=none
    while true; do
      sleep 10
      NOW=$(( $(date +%s) - T0 ))
      if grep -qE "Mission accomplished" "$DEMO_OUT/baseline.log"; then
        sleep 5; echo "[demo] baseline finished all planned actions after ${NOW}s"; break; fi
      ST=$(OCR)
      case "$ST" in
        failed*)  echo "[demo] t=${NOW}s scene judge: $ST"; SCENE=failed; break ;;
      esac
      if ! kill -0 $BASE_PID 2>/dev/null; then echo "[demo] baseline exited after ${NOW}s"; break; fi
      if [ $NOW -gt $DEMO_TIMEOUT ]; then echo "[demo] timeout after ${NOW}s"; break; fi
      if [ $((NOW % 120)) -lt 12 ]; then
        echo "[demo] t=${NOW}s actions done: $(grep -c 'Current action' "$DEMO_OUT/baseline.log") gpu: $(nvidia-smi --query-gpu=temperature.gpu,power.draw --format=csv,noheader 2>/dev/null)"; fi
    done
    sleep 3; xwd -root -display "$DISPLAY" -silent > "$DEMO_OUT/final_screen.xwd" 2>/dev/null && echo "[demo] final screen saved to $DEMO_OUT/final_screen.xwd"
    echo "---- UniLaceLive log (events) ----"
    grep -E "Marking eyelet|Stop monitoring|laced|threshold|penetrated|No motion|Success|Branch" "$LOG" | grep -v "^ *$" | tail -40
    echo "---- baseline log (actions/metrics) ----"
    grep -E "Current action|Mission accomplished|Pattern|Plan found|Metrics|eyelet|ERROR|Error|error" "$DEMO_OUT/baseline.log" | tail -60
    RESULTS=$(rospack find sl_ctrl 2>/dev/null)/results/logs.txt
    [ -f "$RESULTS" ] && { echo "---- sl_ctrl results/logs.txt ----"; tail -30 "$RESULTS"; cp "$RESULTS" "$DEMO_OUT/"; }
    grep -A3 "Mission accomplished" "$DEMO_OUT/baseline.log" | grep -E "Mission|branch_lengths" | cut -c1-400
    sleep 2; kill $GT_PID 2>/dev/null
    GT=$(cat "$DEMO_OUT/gt_status.json" 2>/dev/null)
    echo "[demo] /groundtruth summary: $GT"
    echo "[demo] final screen (after the metric call, always 'Success'): $(OCR)"
    # PASS = the benchmark trial ran to the end and was scored by the scene (the paper's metrics: lacing
    # success, completion = laced/total eyelets, time, branch lengths). The trial outcome is printed separately.
    OUTCOME=$(echo "$GT" | python3 -c "import json,sys; d=json.loads(sys.stdin.read() or '{}'); e=d.get('eyelet_to_be_laced') or []; print('success' if d.get('success') else 'incomplete', '%d/%d' % (e.count(False), len(e)))" 2>/dev/null)
    echo "[demo] trial outcome (scene judge): ${OUTCOME:-unknown} eyelets laced; scene failure on screen: $SCENE"
    grep -q "Mission accomplished" "$DEMO_OUT/baseline.log" && [ -n "$OUTCOME" ] && RC=0
    echo "[demo] RESULT: $([ $RC -eq 0 ] && echo PASS || echo FAIL)"
    ;;
  *) echo "unknown mode $MODE"; exit 2 ;;
esac
exit $RC
