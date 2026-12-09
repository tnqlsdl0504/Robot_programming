#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-help}"
if [[ "$MODE" == help || "$MODE" == -h || "$MODE" == --help ]]; then
  echo 'Usage: bash run.sh camera|aruco|aruco-view|serial|serial-fast|check-serial|view|controller [arguments]'
  exit 0
fi
shift
case "$MODE" in camera|aruco|aruco-view|serial|serial-fast|check-serial|view|controller) ;; *) echo 'Unknown mode' >&2; exit 2;; esac
WS="${TWOLINK_WS:-$HOME/ros2_ws}"
DISTRO="${TWOLINK_ROS_DISTRO:-${ROS_DISTRO:-}}"
if [[ -z "$DISTRO" ]]; then
  shopt -s nullglob
  setups=(/opt/ros/*/setup.bash)
  if [[ ${#setups[@]} -ne 1 ]]; then
    echo 'Select ROS using TWOLINK_ROS_DISTRO (e.g. lyrical or humble).' >&2
    exit 1
  fi
  DISTRO="$(basename "$(dirname "${setups[0]}")")"
fi
[[ -f "/opt/ros/$DISTRO/setup.bash" ]] || { echo "ROS not found: $DISTRO" >&2; exit 1; }
[[ -f "$WS/install/local_setup.bash" ]] || { echo "Existing workspace required: $WS/install/local_setup.bash (set TWOLINK_WS)" >&2; exit 1; }
source "/opt/ros/$DISTRO/setup.bash"
source "$WS/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-56}"
export ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$ROOT/src/twolink_vs${PYTHONPATH:+:$PYTHONPATH}"
case "$MODE" in
  camera) exec ros2 run realsense2_camera realsense2_camera_node --ros-args -p enable_depth:=false -p enable_infra1:=false -p enable_infra2:=false -p "rgb_camera.color_profile:=${CAMERA_PROFILE:-640x480x60}" -p rgb_camera.auto_exposure_priority:=false "$@";;
  aruco) exec python3 -m twolink_vs.vs_aruco_node "$@";;
  aruco-view)
    viewer_prefix="$(ros2 pkg prefix rqt_image_view)"
    viewer="$viewer_prefix/lib/rqt_image_view/rqt_image_view"
    python3 -m twolink_vs.vs_aruco_node "$@" &
    aruco_pid=$!
    "$viewer" /vs/debug_image &
    viewer_pid=$!
    stop_vision() {
      kill "$aruco_pid" "$viewer_pid" 2>/dev/null || true
      # Allow normal shutdown before stopping any unresponsive child.
      for ((attempt=0; attempt<30; attempt++)); do
        if ! kill -0 "$aruco_pid" 2>/dev/null && ! kill -0 "$viewer_pid" 2>/dev/null; then
          break
        fi
        sleep 0.1
      done
      kill -KILL "$aruco_pid" "$viewer_pid" 2>/dev/null || true
      wait "$aruco_pid" "$viewer_pid" 2>/dev/null || true
    }
    trap stop_vision EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    wait -n "$aruco_pid" "$viewer_pid"
    ;;
  serial) exec ros2 run twolink_control serial_node "$@";;
  check-serial) exec python3 "$ROOT/check_serial_source.py";;
  serial-fast)
    python3 "$ROOT/check_serial_source.py"
    printf '%s\n' 'Use only after stopping the original serial node; physical stop, cleared workspace and authorized board required.'
    read -r -p 'Type SERIAL to use v11 feedback experiment: ' answer
    [[ "$answer" == SERIAL ]] || exit 1
    exec python3 "$ROOT/serial_feedback_v11.py" "$@";;
  view) exec ros2 run rqt_image_view rqt_image_view "$@";;
  controller)
    printf '%s\n' 'Confirm physical emergency stop, clear workspace, authorized robot initialization, and no competing controller.'
    read -r -p 'Type START to enable v11 (unchanged v10) FK/IK (adaptive command lead and v8 reacquisition ramp): ' answer
    [[ "$answer" == START ]] || exit 1
    exec python3 -m twolink_vs.vs_controller_node "$@";;
esac
