#!/bin/bash
# Run HandoverRobogamiController headless for a while, from the build tree (no install needed), and stop at the first
# QP failure or exception.
#
#   scripts/run_headless.sh OUT_DIR [options]
#     --run-for S        simulated seconds (default 70: the whole FSM, TouchBall included)
#     --set 'SED'        sed expression applied to the controller config (e.g. 's/^  mode: monitor/  mode: constraint/')
#     --port N           GUI server TCP ports N, N+1 (default 4330)
#
# Writes OUT_DIR/out.log (ends with "exit <code>"; the states' summaries: grep "settled\|Completed"), logs/ and the
# configs used. Paths (environment): BUILD (default build/), MC_RTC_PREFIX (default: where mc_rtc_ticker is),
# PERSON_DESCRIPTION (default ../../catkin_data_ws/install/share/person_description), MC_ROBOGAMI_WORKSPACE_DIR (default
# ../../robot_modules/mc_robogami/workspace/data when it exists, else the installed workspaces), MC_RTC_VENV (default
# ~/.mc-rtc-venv, sourced when it exists).
set -u
[ $# -lt 1 ] && { sed -n '2,16p' "$0"; exit 1; }
OUT=$(readlink -f "$1"); shift
RUN_FOR=70; SET='s/^XX//'; PORT=4330
while [ $# -gt 0 ]; do
  case $1 in
    --run-for) RUN_FOR=$2; shift 2 ;; --set) SET=$2; shift 2 ;; --port) PORT=$2; shift 2 ;;
    *) echo "unknown option $1"; exit 1 ;;
  esac
done
REPO=$(dirname "$(dirname "$(readlink -f "$0")")")
VENV=${MC_RTC_VENV:-$HOME/.mc-rtc-venv}; [ -f "$VENV/bin/activate" ] && source "$VENV/bin/activate"
B=${BUILD:-$REPO/build}
TICKER=$(command -v mc_rtc_ticker || echo "${MC_RTC_PREFIX:-}/bin/mc_rtc_ticker")
TORSO=${PERSON_DESCRIPTION:-$(readlink -f "$REPO/../../catkin_data_ws/install/share/person_description")}
SRC_WS=$(readlink -f "$REPO/../../robot_modules/mc_robogami/workspace/data" 2>/dev/null)
[ -z "${MC_ROBOGAMI_WORKSPACE_DIR:-}" ] && [ -d "$SRC_WS" ] && export MC_ROBOGAMI_WORKSPACE_DIR=$SRC_WS
rm -rf "$OUT/ctl" "$OUT/logs" "$OUT/out.log"; mkdir -p "$OUT/ctl/etc" "$OUT/logs"
ln -sf "$B/src/HandoverRobogamiController_controller.so" "$OUT/ctl/"
sed -e "s#^- \".*/HandoverRobogamiController/states\"#- \"$B/src/states\"#" -e "$SET" \
    "$B/etc/HandoverRobogamiController.yaml" > "$OUT/ctl/etc/HandoverRobogamiController.yaml"
cat > "$OUT/mc_rtc.yaml" <<EOF
MainRobot: [env, $TORSO, male]
Enabled: HandoverRobogamiController
Timestep: 0.005
ClearControllerModulePath: true
ControllerModulePaths: ["$OUT/ctl"]
ClearGlobalPluginPath: true
Log: true
LogDirectory: $OUT/logs
GUIServer:   # kept enabled: mc_rtc_ticker crashes without it
  Enable: true
  IPC:
    Socket: /tmp/hsck_$(basename "$OUT")_$PORT
  TCP:
    Host: "127.0.0.1"
    Ports: [$PORT, $((PORT + 1))]
EOF
cd "$OUT"
LD_LIBRARY_PATH=$B/src:${LD_LIBRARY_PATH:-} timeout 1800 "$TICKER" -f "$OUT/mc_rtc.yaml" -s --run-for "$RUN_FOR" > out.log 2>&1 &
PID=$!
while kill -0 $PID 2>/dev/null; do
  if grep -qE "QP failed|what\(\)|terminate called" out.log; then
    echo "[watchdog] stopped: $(grep -m1 -E 'QP failed|what\(\)|terminate called' out.log)" >> out.log; kill $PID; break
  fi
  sleep 1
done
wait $PID 2>/dev/null
echo "exit $?" >> out.log
grep -E "settled|Completed|Missed|watchdog|^exit" out.log
