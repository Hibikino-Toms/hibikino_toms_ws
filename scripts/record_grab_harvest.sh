#!/usr/bin/env bash
set -o pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
records_dir="$workspace_root/records"
mkdir -p "$records_dir"
record_video=false
launch_args=()
for arg in "$@"; do
  if [[ "$arg" == "--record-video" ]]; then
    record_video=true
  else
    launch_args+=("$arg")
  fi
done
timestamp="$(date +%Y%m%d_%H%M%S)"
log_file="$records_dir/grab_harvest_${timestamp}.log"
bag_dir="$records_dir/grab_harvest_${timestamp}_bag"
video_file="$records_dir/grab_harvest_${timestamp}_camera.mp4"
bag_log="$records_dir/grab_harvest_${timestamp}_rosbag.log"
tegrastats_log="$records_dir/grab_harvest_${timestamp}_tegrastats.log"
ik_diag_file="$records_dir/grab_harvest_${timestamp}_ik_limits.log"
sweep_diag_file="$records_dir/grab_harvest_${timestamp}_sweep.log"
hardware_log_file="$records_dir/grab_harvest_${timestamp}_hardware.log"
tracker_diag_file="$records_dir/grab_harvest_${timestamp}_tracker_state.log"
y_diag_file="$records_dir/grab_harvest_${timestamp}_y_state.log"
motion_diag_file="$records_dir/grab_harvest_${timestamp}_motion_state.log"
kernel_log_file="$records_dir/grab_harvest_${timestamp}_kernel.log"
bag_pid=""
tegrastats_pid=""
tracker_echo_pid=""
y_echo_pid=""
motion_echo_pid=""
kernel_log_pid=""

finish() {
  local exit_code=$?
  trap - EXIT INT TERM
  if [[ -n "$bag_pid" ]] && kill -0 "$bag_pid" 2>/dev/null; then
    printf '\nStopping ROS bag recorder and finalizing bag...\n'
    kill -INT "$bag_pid" 2>/dev/null || true
    wait "$bag_pid" 2>/dev/null || true
  fi
  if [[ -n "$tegrastats_pid" ]] && kill -0 "$tegrastats_pid" 2>/dev/null; then
    kill -TERM "$tegrastats_pid" 2>/dev/null || true
    wait "$tegrastats_pid" 2>/dev/null || true
  fi
  for pid_var in tracker_echo_pid y_echo_pid motion_echo_pid kernel_log_pid; do
    pid="${!pid_var}"
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
  if [[ -f "$log_file" ]]; then
    grep -F 'IK_LIMIT_DIAG=' "$log_file" >"$ik_diag_file" || true
    grep -F 'SWEEP_DIAG=' "$log_file" >"$sweep_diag_file" || true
  fi
  if [[ ! -s "$ik_diag_file" ]]; then
    printf 'No IK joint-limit diagnostic was emitted in this run.\n' >"$ik_diag_file"
  fi
  if [[ ! -s "$sweep_diag_file" ]]; then
    printf 'No sweep diagnostic was emitted in this run.\n' >"$sweep_diag_file"
  fi
  printf 'Launch log: %s\nROS bag: %s\nBag recorder log: %s\nJetson stats: %s\nHardware snapshot: %s\nTracker state: %s\nY-stage state: %s\nGrab motion state: %s\nKernel log: %s\nIK joint-limit summary: %s\nSweep diagnostics: %s\n' \
    "$log_file" "$bag_dir" "$bag_log" "$tegrastats_log" "$hardware_log_file" \
    "$tracker_diag_file" "$y_diag_file" "$motion_diag_file" "$kernel_log_file" \
    "$ik_diag_file" "$sweep_diag_file"
  if [[ "$record_video" == true ]]; then
    printf 'Camera view video: %s\n' "$video_file"
  fi
  exit "$exit_code"
}
trap 'exit 130' INT
trap 'exit 143' TERM
trap finish EXIT

source /opt/ros/humble/setup.bash
source "$workspace_root/install/setup.bash"
if [[ -f "$HOME/yolo26_env/bin/activate" ]]; then
  source "$HOME/yolo26_env/bin/activate"
fi

printf 'Saving launch output to %s\n' "$log_file"
printf 'Saving ROS bag to %s\n' "$bag_dir"
printf 'Saving Jetson resource metrics to %s\n' "$tegrastats_log"
printf 'Saving tracker/Y diagnostics to %s and %s\n' "$tracker_diag_file" "$y_diag_file"
if [[ "$record_video" == true ]]; then
  printf 'Saving displayed D405/D435 camera view to %s\n' "$video_file"
  launch_args+=("record_video:=true" "video_output:=$video_file")
fi
cd "$workspace_root"

# Capture device identities before any node opens the serial ports.
{
  printf 'timestamp=%s\n' "$(date --iso-8601=ns)"
  printf '\n--- serial device links ---\n'
  ls -l /dev/serial/by-id 2>&1 || true
  printf '\n--- ACM devices ---\n'
  ls -l /dev/ttyACM* 2>&1 || true
  printf '\n--- USB devices ---\n'
  lsusb 2>&1 || true
} >"$hardware_log_file"

if command -v tegrastats >/dev/null 2>&1; then
  tegrastats --interval 1000 --logfile "$tegrastats_log" &
  tegrastats_pid=$!
fi

# USB reset/disconnect messages can explain a controller state that stops
# updating. Best effort: some systems restrict kernel-log access.
if command -v dmesg >/dev/null 2>&1; then
  dmesg --follow --human >"$kernel_log_file" 2>&1 &
  kernel_log_pid=$!
fi

ros2 bag record -o "$bag_dir" \
  /patrol/state \
  /patrol/command \
  /patrol/scene \
  /patrol/scout_scene \
  /grab/state \
  /grab/timing \
  /grab/motion \
  /grab/motion_state \
  /patrol/tracker_state \
  /arm_xy/y/state \
  /arm_xy/stage_diagnostics \
  /arm_xy/diagnostics \
  /arm_xy/command_joints \
  /arm_xy/joints \
  /arm_xy/actual \
  /arm_xy/world_actual \
  /arm_xy/error \
  /arm_xy/z/state \
  /y_axis/actual \
  /ee_grab/command \
  /ee_grab/state \
  /vision/servo_diagnostics \
  /tf \
  /tf_static \
  /rosout >"$bag_log" 2>&1 &
bag_pid=$!

# Readable copies complement the bag: Y state contains the requested goal and
# decoded Pico telemetry; tracker state contains measured arm/Y/Z and control
# status; motion state confirms whether each harvest segment completed.
ros2 topic echo /patrol/tracker_state >"$tracker_diag_file" 2>&1 &
tracker_echo_pid=$!
ros2 topic echo /arm_xy/y/state >"$y_diag_file" 2>&1 &
y_echo_pid=$!
ros2 topic echo /grab/motion_state >"$motion_diag_file" 2>&1 &
motion_echo_pid=$!

# Give rosbag a moment to initialize before launching nodes that publish data.
sleep 2
if ! kill -0 "$bag_pid" 2>/dev/null; then
  wait "$bag_pid"
  bag_status=$?
  bag_pid=""
  cat "$bag_log"
  printf 'ROS bag recorder failed to start (exit %s).\n' "$bag_status" >&2
  exit 1
fi

ros2 launch vision_pkg vision_grab_harvest.launch.py \
  backend:=can_mixed \
  synthetic_camera:=false \
  auto_start:=false \
  show_window:=true \
  "${launch_args[@]}" 2>&1 | tee "$log_file"
launch_status=$?
exit "$launch_status"
