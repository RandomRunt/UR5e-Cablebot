#!/usr/bin/env bash
# One command, whole mission. Started through scripts/cablebot.sh sim-run or real-run.
#   sim  : fake UR5e + rendered D435, runs straight through. RViz stays open until Ctrl-C.
#   real : the UR5e from config/local/bringup.yaml. Refuses unless the operator's measurement
#          settings are true and the devices are present; 5 s countdown, then the whole
#          mission. --confirm asks for RUN before home and after the scan instead.
# --exit stops everything when the mission ends. Ctrl-C stops the motion first.
set -u
mode="$1"; shift
root="${CABLEBOT_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
exit_after=false
confirm=false
config_given=false
config="$root/config/local/bringup.yaml"
args=()
extra=" "
for arg in "$@"; do
  case "$arg" in
    --exit) exit_after=true ;;
    --confirm) confirm=true ;;
    bringup_config:=*) config="${arg#bringup_config:=}"; config_given=true ;;
    *) args+=("$arg"); extra+="$arg " ;;
  esac
done
given() { [[ "$extra" == *" $1"* ]]; }

refuse() { echo "REFUSED: $1" >&2; exit 1; }

if [ "$mode" = real ]; then
  [ -f "$config" ] || refuse "no config at $config"
  setting_true() { grep -Eq "^\s*$1:\s*true\b" "$config"; }
  setting_true pickup_orientation_calibrated ||
    refuse "set pickup_orientation_calibrated: true in $config after validating the TCP and grasp orientation"
  setting_true payload_geometry_configured ||
    refuse "measure the plug, then set payload_dimensions, payload_offset and payload_geometry_configured: true in $config"
  if ! given launch_d435:=false; then
    lsusb | grep -q '8086:0b07' || refuse "real D435 not found (no 8086:0b07 in lsusb); replug it"
  fi
  if grep -Eq '^\s*perception_detector:\s*yolo' "$config" && ! given perception_detector:=geometric; then
    yolo_path="$(sed -n "s/^\s*yolo_python_path:\s*'\{0,1\}\([^' #]*\).*/\1/p" "$config" | head -1)"
    yolo_path="${yolo_path/#\~/$HOME}"
    if [ -n "$yolo_path" ]; then
      PYTHONPATH="$yolo_path" /usr/bin/python3 -c 'import ultralytics' 2>/dev/null ||
        refuse "YOLO (ultralytics) not installed in $yolo_path; see docs/PICKUP_TESTING.md"
    fi
  fi
  if ! given gripper_mode:=mock; then
    device="$(sed -n 's/^\s*gripper_serial:\s*\([^ #]*\).*/\1/p' "$config" | head -1)"
    [ -e "$device" ] || refuse "gripper Teensy not found at $device"
  fi
  speed=0.1
  for arg in "${args[@]}"; do [[ "$arg" == velocity_scale:=* ]] && speed="${arg#velocity_scale:=}"; done
  args+=("velocity_scale:=$speed")
  launch_command=("$root/scripts/cablebot.sh" pickup "bringup_config:=$config" execute:=true scene_ready:=true "${args[@]}")
else
  given sim_scene:= || args+=('sim_scene:=0.30,0.20,45,0.50,0.30,60')
  "$config_given" && args+=("bringup_config:=$config")
  launch_command=("$root/scripts/cablebot.sh" sim-mission "${args[@]}")
fi

if ros2 service list --no-daemon --spin-time 3 2>/dev/null | grep -qx '/mission/next'; then
  refuse "a mission is already running in this ROS domain; stop it first"
fi

mkdir -p "$root/log"
log="$root/log/${mode}_run_$(date +%Y%m%d_%H%M%S).log"
setsid "${launch_command[@]}" >"$log" 2>&1 </dev/null &
launch=$!

stop_all() {
  trap - INT TERM EXIT
  timeout 5 ros2 service call /motion/stop std_srvs/srv/Trigger '{}' >/dev/null 2>&1
  timeout 5 ros2 service call /mission/stop std_srvs/srv/Trigger '{}' >/dev/null 2>&1
  kill -INT -- "-$launch" 2>/dev/null
  for _ in 1 2 3 4 5 6 7 8; do
    kill -0 "$launch" 2>/dev/null || return 0
    sleep 1
  done
  kill -KILL -- "-$launch" 2>/dev/null
}
trap stop_all EXIT
trap 'echo; echo "Stopping."; exit 130' INT TERM

fail() {
  echo "FAILED: $1" >&2
  echo "Full log: $log" >&2
  exit 1
}

wait_until() {  # description, timeout in s, command...
  local what="$1" limit="$2"; shift 2
  local end=$((SECONDS + limit))
  echo "Waiting for $what..."
  until "$@" >/dev/null 2>&1; do
    kill -0 "$launch" 2>/dev/null || fail "the launch stopped while waiting for $what"
    [ "$SECONDS" -lt "$end" ] || fail "$what not ready after $limit s"
    sleep 1
  done
}

# Plan-only home: succeeds once motion, MoveIt, robot state and the collision scene are all up.
home_plans() {
  timeout 15 ros2 service call /motion/named cablebot_interfaces/srv/MoveToNamed \
    "{name: home, execute: false}" | grep -q 'success=True'
}
program_running() {
  timeout 15 ros2 topic echo --once /io_and_status_controller/robot_program_running | grep -q 'data: true'
}
ask_run() {
  local answer
  echo
  echo "$1"
  # Read the keyboard, after discarding anything typed while waiting (an Enter pressed
  # earlier would otherwise answer this prompt).
  while read -r -t 0.2 -n 10000 _ </dev/tty; do :; done
  read -r -p "Hand on the e-stop. Type RUN to continue, anything else stops: " answer </dev/tty
  answer="$(tr -d '[:space:]' <<<"$answer")"
  [ "$answer" = RUN ] || fail "not confirmed (got '${answer}'); nothing further was commanded"
}
step() {  # one mission stage through /mission/next
  local reply
  reply="$(timeout 300 ros2 service call /mission/next std_srvs/srv/Trigger '{}')"
  echo "  stage: $1"
  grep -q 'success=True' <<<"$reply" || fail "$1: $(sed -n "s/.*message='\(.*\)').*/\1/p" <<<"$reply")"
}
show_position() {  # label, topic, pose field
  timeout 10 ros2 topic echo --once "$2" 2>/dev/null | sed -n "/^$3:/,/orientation:/p" |
    sed -n "s/^ *\([xyz]\): \(.*\)/\1=\2/p" | head -3 | tr '\n' ' ' | sed "s/^/  $1: /"
  echo
}

wait_until 'the robot and collision scene' 120 home_plans
if [ "$mode" = real ]; then
  if ! given robot_mode:=fake && ! program_running >/dev/null 2>&1; then
    # Same as scripts/cablebot.sh robot-on + robot-program (pendant in Remote Control).
    echo "Powering on the UR5e, releasing the brakes and sending the robot program..."
    timeout 10 ros2 service call /dashboard_client/close_safety_popup std_srvs/srv/Trigger '{}' >/dev/null 2>&1
    timeout 15 ros2 service call /dashboard_client/power_on std_srvs/srv/Trigger '{}' >/dev/null 2>&1
    sleep 3
    timeout 15 ros2 service call /dashboard_client/brake_release std_srvs/srv/Trigger '{}' >/dev/null 2>&1
    sleep 6
    timeout 15 ros2 service call /io_and_status_controller/resend_robot_program std_srvs/srv/Trigger '{}' >/dev/null 2>&1
  fi
  given robot_mode:=fake || wait_until 'the robot program (if stuck: scripts/cablebot.sh robot-on, then robot-program)' 60 program_running
  if "$confirm"; then
    ask_run "The UR5e will move to HOME at velocity scale $speed. Speed slider low, area clear."
    step home
    sleep 2
    step scan_workspace
    echo "Detected in base_link (metres):"
    show_position 'cable grasp' /cable_pose grasp_pose
    show_position 'port box' /port_box_pose pose
    ask_run "Check these against the real cable and box, and in RViz. Next: the full pick and insertion, no more stops."
  else
    echo
    echo "The UR5e runs the WHOLE mission at velocity scale $speed. Hand on the e-stop; Ctrl-C stops it."
    for n in 5 4 3 2 1; do printf '\rStarting in %s s... ' "$n"; sleep 1; done
    echo
  fi
else
  wait_until 'the rendered D435 and perception' 60 timeout 15 ros2 topic echo --once /port_box_pose
  wait_until 'the mission' 30 timeout 15 ros2 action info /execute_task
  echo "Running the mission (simulation; no hardware is used)."
fi

result="$(mktemp)"
ros2 action send_goal /execute_task cablebot_interfaces/action/ExecuteTask \
  '{cable_ids: [], port_ids: []}' --feedback 2>&1 | tee "$result" |
  stdbuf -oL sed -n 's/^ *stage: *\(.*\)$/  stage: \1/p'
reason="$(sed -n 's/^ *reason: *//p' "$result" | tail -1)"
if grep -q 'Goal finished with status: SUCCEEDED' "$result"; then
  echo "MISSION COMPLETE: $reason"
  status=0
else
  echo "MISSION FAILED: ${reason:-no result, see the log}" >&2
  status=1
fi
rm -f "$result"
echo "Full log: $log"
"$exit_after" && exit "$status"
echo "Everything stays up (RViz too). Press Ctrl-C to stop."
while kill -0 "$launch" 2>/dev/null; do sleep 1; done
exit "$status"
