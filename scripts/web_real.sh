#!/usr/bin/env bash
# One command: browser dashboard + REAL robot session. Started through scripts/cablebot.sh web-real.
#   1. checks the dashboard's apt packages (prints the install command if any is missing)
#   2. starts the web stack (scripts/cablebot.sh web), output in log/
#   3. points the dashboard at the real-robot config (default config/local/bringup_motion_test.yaml,
#      else config/local/bringup.yaml; or bringup_config:=PATH)
#   4. runs the dashboard's real-robot checks and stops if any fails
#   5. starts the real session (launch with execution enabled; the arm does not move yet)
#   6. opens http://localhost:8000 (while the session is still starting)
#   7. as real-run: waits until the robot and collision scene are up (plan-only home), and only if
#      the robot program is still not running then, powers on the UR5e, releases the brakes and
#      sends the program (pendant in Remote Control). A robot that is already on is left alone.
# The arm moves only from the page's Mission control (Next stage / Run to end). Ctrl-C here stops
# the session and the web stack.
set -u
root="${CABLEBOT_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
config=''
speed=0.2
open_browser=true
web_args=()
for arg in "$@"; do
  case "$arg" in
    bringup_config:=*) config="${arg#bringup_config:=}" ;;
    velocity_scale:=*) speed="${arg#velocity_scale:=}" ;;
    --no-browser) open_browser=false ;;
    *) web_args+=("$arg") ;;   # forwarded to web.launch.py (port:=..., rviz_view:=false, ...)
  esac
done
if [ -z "$config" ]; then
  config="$root/config/local/bringup_motion_test.yaml"
  [ -f "$config" ] || config="$root/config/local/bringup.yaml"
fi
case "$config" in /*) ;; *) config="$PWD/$config" ;; esac

fail() { echo "FAILED: $1" >&2; exit 1; }
[ -f "$config" ] || fail "no config at $config"

missing=()
for package in ros-humble-rosbridge-suite ros-humble-web-video-server xvfb x11vnc novnc websockify; do
  dpkg -s "$package" 2>/dev/null | grep -q '^Status: install ok installed' || missing+=("$package")
done
if [ "${#missing[@]}" -gt 0 ]; then
  echo "The dashboard needs packages that are not installed. Run this once, then start again:" >&2
  echo "  sudo apt install ${missing[*]}" >&2
  exit 1
fi

if ros2 service list --no-daemon --spin-time 3 2>/dev/null | grep -qx '/mission/next'; then
  fail "a mission is already running in this ROS domain; stop it first"
fi
if ros2 service list --no-daemon --spin-time 1 2>/dev/null | grep -qx '/launcher/start'; then
  fail "the dashboard is already running; stop it first (or just open http://localhost:8000)"
fi

mkdir -p "$root/log"
log="$root/log/web_$(date +%Y%m%d_%H%M%S).log"
setsid "$root/scripts/cablebot.sh" web "${web_args[@]}" >"$log" 2>&1 </dev/null &
web=$!

call() { timeout "$1" ros2 service call "$2" "$3" "$4" 2>/dev/null; }
stop_all() {
  trap - INT TERM EXIT
  echo
  echo "Stopping the session and the dashboard..."
  call 30 /launcher/stop std_srvs/srv/Trigger '{}' >/dev/null
  kill -INT -- "-$web" 2>/dev/null
  for _ in 1 2 3 4 5 6 7 8 9 10; do
    kill -0 "$web" 2>/dev/null || return 0
    sleep 1
  done
  kill -KILL -- "-$web" 2>/dev/null
}
trap stop_all EXIT
trap 'exit 130' INT TERM

wait_for() {  # description, seconds, command...
  local what="$1" limit="$2"; shift 2
  local end=$((SECONDS + limit))
  echo "Waiting for $what..."
  until "$@" >/dev/null 2>&1; do
    kill -0 "$web" 2>/dev/null || fail "the dashboard stopped while waiting for $what (see $log)"
    [ "$SECONDS" -lt "$end" ] || fail "$what not ready after $limit s (see $log)"
    sleep 1
  done
}
service_up() { ros2 service list --no-daemon --spin-time 2 2>/dev/null | grep -qx "$1"; }

wait_for 'the dashboard' 60 service_up /launcher/start
timeout 15 ros2 param set /launch_manager real_config "$config" >/dev/null 2>&1 ||
  fail "could not set the dashboard's real-robot config"
echo "Real-robot config: $config"

reply="$(call 90 /launcher/check_real std_srvs/srv/Trigger '{}')"
if ! grep -q 'success=True' <<<"$reply"; then
  fail "real-robot checks: $(sed -n "s/.*message='\(.*\)').*/\1/p" <<<"$reply")"
fi
echo "Real-robot checks pass."

reply="$(call 60 /launcher/start cablebot_interfaces/srv/StartSession "{mode: real, velocity_scale: $speed}")"
grep -q 'success=True' <<<"$reply" ||
  fail "session not started: $(sed -n "s/.*message='\(.*\)').*/\1/p" <<<"$reply")"
echo "Real session started at velocity scale $speed (launch with execution enabled; the arm has not moved)."

program_running() {
  timeout 15 ros2 topic echo --once /io_and_status_controller/robot_program_running | grep -q 'data: true'
}
url='http://localhost:8000'
"$open_browser" && command -v xdg-open >/dev/null && (xdg-open "$url" >/dev/null 2>&1 &)
# Plan-only home: succeeds once motion, MoveIt, robot state and the collision scene are all up
# (the same wait as real-run; by then a powered-on robot has its program running).
home_plans() {
  timeout 15 ros2 service call /motion/named cablebot_interfaces/srv/MoveToNamed \
    "{name: home, execute: false}" | grep -q 'success=True'
}
wait_for 'the robot and collision scene' 120 home_plans
if ! program_running >/dev/null 2>&1; then
  # Same as scripts/cablebot.sh robot-on + robot-program (pendant in Remote Control).
  echo "Powering on the UR5e, releasing the brakes and sending the robot program..."
  call 10 /dashboard_client/close_safety_popup std_srvs/srv/Trigger '{}' >/dev/null
  call 15 /dashboard_client/power_on std_srvs/srv/Trigger '{}' >/dev/null
  sleep 3
  call 15 /dashboard_client/brake_release std_srvs/srv/Trigger '{}' >/dev/null
  sleep 6
  call 15 /io_and_status_controller/resend_robot_program std_srvs/srv/Trigger '{}' >/dev/null
fi
wait_for 'the robot program (if stuck: scripts/cablebot.sh robot-on, then robot-program)' 60 program_running
wait_for 'the mission' 120 service_up /mission/next

echo
echo "Ready. $url (this machine only)."
echo "Mission control (top right): Next stage or Run to end. Pick a cable and a port on the map first if you want a specific pair."
echo "Hand on the e-stop. Ctrl-C here stops the session and the dashboard."
while kill -0 "$web" 2>/dev/null; do sleep 1; done
echo "The dashboard stopped (see $log)."
