"""Allowlist of recoverable mission failures; unknown hardware faults stay latched."""

DEFAULTS = dict(enabled=True, wait_timeout_sec=20.0, stable_sec=0.6,
    fresh_samples=3, target_reacquire_sec=8.0, retry_delay_sec=1.0,
    max_attempts=3, observation_max_age_sec=0.4, pose_sync_tolerance_sec=0.15,
    unreachable_confirm_sec=1.0)


def recovery_kind(reason):
    if reason in ('camera_scene_stale','d435_scout_stale','wheel_odometry_stale',
                  'motor_measurement_stale','tracker_state_stale','mission_command_lease_expired'):
        return 'observation'
    if reason in ('target_lost_during_base_stop','target_lost_or_group_ambiguous'):
        return 'target'
    if (reason in ('unreachable_arm_or_stage_goal','approach_timeout',
                  'd435_target_metric_missing_after_stop','d435_coarse_pose_unreachable',
                  'd405_coarse_alignment_timeout','base_moved_during_d405_acquisition',
                  'base_moved_during_approach','base_moved_during_hold')
            or reason.startswith(('vision_approach_fault: ','nonfatal_motion_limit: '))):
        return 'abandon_target'
    if reason in ('straight_odom_stale','straight_no_progress'):
        return 'straight_travel'
    if reason=='mechanism_failed_to_settle':
        return 'realign'
    if reason in ('hook_observer_heartbeat_stale','hook_observer_state_stale'):
        return 'hook'
    # A rejected or terminal-aborted goal is known to have stopped. A missing
    # response/result or an external cancellation does NOT provide that proof.
    if reason in ('navigation_goal_rejected','navigation_feedback_timeout',
                  'navigation_action_server_unavailable','navigation_aborted_or_external_cancel: 6'):
        return 'navigation'
    return None
