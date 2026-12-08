from dataclasses import dataclass

from base_utils.base_node_config import BaseNodeConfig


@dataclass
class ManipulationNodeConfig(BaseNodeConfig):
    # How far to lift straight up (link_base Z) after closing the gripper on
    # a pick, before moving to the place pose. See grasp_bridge's memory notes
    # on why this must be a strict Cartesian lift, not a joint-space retract.
    # Was 0.15 -- raised after a live failure where the Cartesian path only
    # reached 90% feasible (needs >=0.95, see grasp_planning.py's
    # _lift_straight_up) and aborted with the arm still close enough to
    # the table to immediately fail the next home_arm's start-state
    # collision check. More margin here means a partial-fraction lift
    # still clears the table box.
    lift_height_in_meters: float = 0.20

    # How long wait_for_manipulator blocks for /xarm/robot_states to report
    # err == 0 before publishing the failure trigger.
    wait_for_manipulator_timeout_in_seconds: float = 30.0

    # How long manipulator_bring_up waits for each MoveIt/gripper/GPD server
    # to become available before publishing the failure trigger.
    server_ready_timeout_in_seconds: float = 10.0

    # manipulator_remote_control: joystick jog of the end-effector via
    # moveit_servo (collision-aware, respects the table/chassis boxes). Pad
    # input arrives via joy_control_mode_arbiter (see teleop package) on
    # this node's own /teleop/joy, already gated to only this node when the
    # operator has switched into arm mode. Mapping: left stick = X/Y in
    # link_base, right stick = end-effector yaw/pitch, Y-button/A-button =
    # Z up/down. Axis/button indices below CONFIRMED LIVE by the user on
    # 2026-09-17 via `ros2 topic echo /MoMo/teleop/joy` (reported 1-indexed,
    # corrected to 0-indexed here). RB (button 5) / RT (axis 5) are known
    # but currently unused in this mapping.
    remote_control_joy_topic: str = "teleop/joy"
    remote_control_axis_index_x: int = 7
    remote_control_axis_index_y: int = 6
    remote_control_axis_index_yaw: int = 3
    remote_control_axis_index_pitch: int = 4
    remote_control_button_index_z_up: int = 3
    remote_control_button_index_z_down: int = 0
    remote_control_button_index_deadman: int = 4
    remote_control_linear_scale_in_meters_per_second: float = 0.1
    remote_control_angular_scale_in_radians_per_second: float = 0.4
    remote_control_publish_rate_in_hz: float = 20.0
    servo_twist_command_topic: str = "/servo_node/delta_twist_cmds"

    # NOTE: grasp_bridge's own tuning parameters (cloud_topic, gpd_service_name,
    # planning_group, tip_link, base_frame, min_score, position/orientation
    # tolerance, velocity/acceleration scaling, hand_depth -- see
    # grasp_bridge/grasp_planning.py) are NOT exposed here. The internal
    # GraspPlanningNode helper this node composes declares them as its own
    # ROS2 parameters with grasp_bridge's hardcoded defaults, on a node named
    # "manipulation_grasp_helper" -- override them via a params file targeting
    # that node name if they ever need tuning from this integration, rather
    # than through ManipulationNodeConfig/mission_control.
