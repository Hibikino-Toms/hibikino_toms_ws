#!/usr/bin/env bash
set -o pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
records_dir="$workspace_root/records"
unified_config="$workspace_root/src/vision_pkg/config/vision_grab_harvest.yaml"
recover=false
resume=false
record_args=()
for arg in "$@"; do
  case "$arg" in
    --recover) recover=true ;;
    --resume) resume=true ;;
    *) record_args+=("$arg") ;;
  esac
done
if [[ "$resume" == true && "$recover" != true ]]; then
  printf '%s\n' '--resume requires --recover.' >&2
  exit 2
fi
last_args_file="$records_dir/.grab_harvest_last_args"
if [[ "$recover" == true && ${#record_args[@]} -eq 0 ]]; then
  if [[ ! -f "$last_args_file" ]]; then
    printf '%s\n' 'No managed run saved yet. Pass the normal launch arguments after --recover.' >&2
    exit 2
  fi
  mapfile -d '' -t record_args <"$last_args_file"
fi

record_video=false
rgbd_topics=()
motion_topics=()
motion_defaults=()
motion_args=()
move_mode=""
launch_args=()
for arg in "${record_args[@]}"; do
  if [[ "$arg" == "--record-video" ]]; then
    record_video=true
  elif [[ "$arg" == "--record-rgbd" ]]; then
    rgbd_topics=(
      /harvest_hook/input/rgb
      /harvest_hook/input/depth
      /harvest_hook/input/camera_info
      /harvest_hook/input/detections
    )
  elif [[ "$arg" == "--straight" || "$arg" == "--nav2" || "$arg" == "--nav2-imu" ]]; then
    if [[ -n "$move_mode" && "$move_mode" != "$arg" ]]; then
      printf 'Choose one movement mode: --straight, --nav2, or --nav2-imu.\n' >&2
      exit 2
    fi
    move_mode="$arg"
  elif [[ "$arg" == "--help" || "$arg" == "-h" ]]; then
    printf '%s\n' "Usage: $0 [--recover [--resume]] [--straight|--nav2|--nav2-imu] [--record-video] [--record-rgbd] [launch arguments]" \
      '  --recover  Stop the managed run and restart once. With no arguments, reuse its launch arguments.' \
      '  --resume   After recovery, send /patrol/start once at measured READY_TO_START.' \
      '  --straight  Use odometry-based out-and-back patrol. Waits for /patrol/start.' \
      '              Reads patrol.navigation.straight_patrol in vision_grab_harvest.yaml.' \
      '              Override with straight_distance_m:=5.0 straight_speed_m_s:=0.158.' \
      '  --nav2      Use Nav2 with wheel odometry.' \
      '  --nav2-imu  Use Nav2 with wheel speed and bias-corrected Livox gyro fusion.' \
      '              Both Nav2 modes default to EMCL2. Add localization:=amcl to select AMCL.' \
      '  With neither option, use a physically fixed base in stationary mode.' \
      '  Uses the D405/D435 ripeness settings in vision_grab_harvest.yaml by default.' \
      '  Arm, Y, Z and EE prepare automatically. Send /patrol/start after READY_TO_START.' \
      '  Override with prepare_on_launch:=false for manual initialization.'
    exit 0
  else
    launch_args+=("$arg")
  fi
done
case "$move_mode" in
  --straight)
    motion_defaults=(start_crawler:=true start_lidar:=true)
    motion_args=(mode:=navigation straight_patrol:=true start_navigation:=false auto_start:=false)
    motion_topics=(/odom /livox/imu /cmd_vel_cr /patrol/navigation_event)
    ;;
  --nav2)
    motion_defaults=(start_crawler:=true start_lidar:=true start_rviz:=true localization:=emcl2)
    motion_args=(mode:=navigation straight_patrol:=false start_navigation:=true use_imu_fusion:=false)
    motion_topics=(/odom /cmd_vel /cmd_vel_cr)
    ;;
  --nav2-imu)
    motion_defaults=(start_crawler:=true start_lidar:=true start_rviz:=true localization:=emcl2)
    motion_args=(mode:=navigation straight_patrol:=false start_navigation:=true use_imu_fusion:=true)
    motion_topics=(/wheel/odom /odom /livox/imu /livox/imu_corrected /cmd_vel /cmd_vel_cr)
    ;;
esac
mkdir -p "$records_dir"
source /opt/ros/humble/setup.bash
source "$workspace_root/install/setup.bash"

# Keep one owner until launch and recording processes have exited.
owner_file="$records_dir/.grab_harvest_owner"
recovery_helper="$workspace_root/scripts/grab_harvest_recovery_ros.py"
exec 9>"$records_dir/.grab_harvest.lock"
if [[ "$recover" == true ]]; then
  exec 8>"$records_dir/.grab_harvest_recovery.lock"
  flock -n 8 || { printf '%s\n' 'A recovery is already in progress.' >&2; exit 1; }
fi
if ! flock -n 9; then
  if [[ "$recover" != true ]]; then
    printf '%s\n' 'A managed harvest launch is already running. Use --recover to restart it.' >&2
    exit 1
  fi
  if ! read -r owner_pid owner_start owner_domain owner_localhost <"$owner_file" ||
     [[ "$owner_domain" != "${ROS_DOMAIN_ID:-0}" || "$owner_localhost" != "${ROS_LOCALHOST_ONLY:-0}" ]]; then
    printf '%s\n' 'The managed run is starting or its ROS environment differs. Check the launch terminal.' >&2
    exit 1
  fi
  /usr/bin/python3 "$recovery_helper" stop-owner "$owner_pid" "$owner_start" 8>&- 9>&- || exit 1
  flock -w 30 9 || { printf '%s\n' 'Previous run is still shutting down.' >&2; exit 1; }
fi
if [[ "$recover" == true ]]; then
  /usr/bin/python3 "$recovery_helper" check-idle 8>&- 9>&- || exit 1
  exec 8>&-
fi

# /proc start time prevents a reused PID from being treated as the old run.
read -r proc_stat <"/proc/$$/stat" || exit 1
read -ra proc_fields <<<"${proc_stat##*) }"
printf '%s\n' "$$ ${proc_fields[19]} ${ROS_DOMAIN_ID:-0} ${ROS_LOCALHOST_ONLY:-0}" >"$owner_file"
saved_args="$(mktemp "$records_dir/.grab_harvest_args.XXXXXX")" || exit 1
if (( ${#record_args[@]} )); then
  printf '%s\0' "${record_args[@]}" >"$saved_args"
fi
mv -f "$saved_args" "$last_args_file" || exit 1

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
launch_pid=""
launch_log_pid=""
recovery_pid=""

finish() {
  local exit_code=$?
  trap - EXIT INT TERM
  if [[ -n "$recovery_pid" ]]; then
    kill -TERM "$recovery_pid" 2>/dev/null || true
    wait "$recovery_pid" 2>/dev/null || true
  fi
  if [[ -n "$launch_pid" ]]; then
    if kill -0 "$launch_pid" 2>/dev/null; then
      kill -INT "$launch_pid" 2>/dev/null || true
    fi
    wait "$launch_pid" 2>/dev/null || true
  fi
  if [[ -n "$launch_log_pid" ]]; then
    wait "$launch_log_pid" 2>/dev/null || true
  fi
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
  rm -f "$owner_file"
  exit "$exit_code"
}
trap 'exit 130' INT
trap 'exit 143' TERM
trap finish EXIT

if [[ -f "$HOME/yolo26_env/bin/activate" ]]; then
  source "$HOME/yolo26_env/bin/activate"
fi

printf 'Saving launch output to %s\n' "$log_file"
printf 'Saving ROS bag to %s\n' "$bag_dir"
if [[ ${#rgbd_topics[@]} -gt 0 ]]; then
  printf 'Including D405 RGB, depth, camera info and detection masks in the bag\n'
fi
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
  tegrastats --interval 1000 --logfile "$tegrastats_log" 9>&- &
  tegrastats_pid=$!
fi

# USB reset/disconnect messages can explain a controller state that stops
# updating. Best effort: some systems restrict kernel-log access.
if command -v dmesg >/dev/null 2>&1; then
  dmesg --follow --human >"$kernel_log_file" 2>&1 9>&- &
  kernel_log_pid=$!
fi

# Isolate ROS children from terminal Ctrl-C so the wrapper can stop them in order.
setsid env --default-signal=INT,QUIT ros2 bag record -o "$bag_dir" \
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
  /rosout \
  "${rgbd_topics[@]}" "${motion_topics[@]}" >"$bag_log" 2>&1 9>&- &
bag_pid=$!

# Readable copies complement the bag: Y state contains the requested goal and
# decoded Pico telemetry; tracker state contains measured arm/Y/Z and control
# status; motion state confirms whether each harvest segment completed.
ros2 topic echo /patrol/tracker_state std_msgs/msg/String >"$tracker_diag_file" 2>&1 9>&- &
tracker_echo_pid=$!
ros2 topic echo /arm_xy/y/state std_msgs/msg/String >"$y_diag_file" 2>&1 9>&- &
y_echo_pid=$!
ros2 topic echo /grab/motion_state std_msgs/msg/String >"$motion_diag_file" 2>&1 9>&- &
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

recovery_args=()
if [[ "$recover" == true ]]; then
  recovery_args=(auto_start:=false prepare_on_launch:=true reset_y_fault_on_startup:=true
    recover_y_home_switch_on_startup:=true)
fi
exec {launch_output}> >(env --ignore-signal=INT,QUIT tee "$log_file" 9>&-)
launch_log_pid=$!
setsid env --default-signal=INT,QUIT ros2 launch vision_pkg vision_grab_harvest.launch.py \
  unified_config:="$unified_config" \
  backend:=can_mixed \
  synthetic_camera:=false \
  auto_start:=false \
  prepare_on_launch:=true \
  reset_y_fault_on_startup:=true \
  show_window:=true \
  "${motion_defaults[@]}" "${launch_args[@]}" "${motion_args[@]}" "${recovery_args[@]}" \
  >&"$launch_output" 2>&1 9>&- &
launch_pid=$!
exec {launch_output}>&-
if [[ "$recover" == true ]]; then
  /usr/bin/python3 "$recovery_helper" wait-ready "$resume" 9>&- &
  recovery_pid=$!
fi
wait "$launch_pid"
exit "$?"
