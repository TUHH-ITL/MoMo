#! /usr/bin/env python3
"""
Bridges the mission_control feature/state-machine system to the standalone
xArm6 + RealSense grasp pipeline in ~/grasp_ws/src/grasp_bridge (see that
workspace's README.md for the underlying hardware/pipeline details).

Order/instant-action triggered only (v1): an operator or VDA5050 order
activates one of these features via the existing order_conversion mapping
(entries.py) -- there is no autonomous standing loop here, unlike
grasp_bridge's own `grasp_demo_node`, which remains available standalone via
`ros2 run grasp_bridge grasp_demo_node` for unattended demo/test use.

Architecture note on pick_object / place_object inputs: their declared
FeatureInput requires a `pick_place_object_pose` (a real, known object/target
pose -- see order_conversion's pick_object_template.py / place_object_template.py,
which populate it from a VDA5050 action's item_pose/target_position). This
node's pipeline instead determines the *pick* pose live via GPD point-cloud
detection -- it deliberately IGNORES the supplied pose for pick_object (there
is currently no localization feature upstream that would make a pre-supplied
pose meaningful for blind tabletop grasping; see README "Known gaps" section
of this package). For place_object, the supplied pose IS used (transformed
into link_base via TF) when present and resolvable, falling back to the
hardcoded PLACE_POSITION/PLACE_ORIENTATION constants from grasp_demo_node
otherwise -- only position is taken from the order, orientation stays fixed
(gripper straight down).
"""
import threading

from rclpy.duration import Duration
from rclpy.time import Time

from tf2_geometry_msgs import do_transform_pose
from geometry_msgs.msg import TwistStamped
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ServoCommandType
from sensor_msgs.msg import JointState, Joy
from xarm_msgs.msg import RobotMsg

from base_utils.base_node import BaseNode
from base_utils.log_level import LogLevel
from dependency_management.container import Container

from mission_control.features.node_infos import manipulation_node_info
from mission_control.features.generated.triggers import Triggers
from mission_control.features.generated.features import (
    pick_object,
    place_object,
    home_arm,
    position_manipulator,
    open_gripper,
    close_gripper,
    drop_object,
    clear_manipulator_scene,
    assume_manipulator_transport_pose,
    wait_for_manipulator,
    manipulator_bring_up,
    manipulator_bring_down,
    manipulator_remote_control,
    convert_box_center_to_stack,
    PickObjectFeatureInput,
    PlaceObjectFeatureInput,
    HomeArmFeatureInput,
    PositionManipulatorFeatureInput,
    OpenGripperFeatureInput,
    CloseGripperFeatureInput,
    DropObjectFeatureInput,
    ClearManipulatorSceneFeatureInput,
    AssumeManipulatorTransportPoseFeatureInput,
    WaitForManipulatorFeatureInput,
    ManipulatorBringUpFeatureInput,
    ConvertBoxCenterToStackFeatureInput,
    ManipulatorBringDownFeatureInput,
)

from manipulation.manipulation_node_config import ManipulationNodeConfig

from grasp_bridge.grasp_planning import GraspPlanningNode, RemoteControlEngaged
from grasp_bridge.grasp_demo_node import (
    OBSERVATION_JOINTS,
    OBSERVATION_JOINTS_ALT,
    OBSERVATION_JOINTS_ALT2,
    PLACE_POSITION,
    PLACE_ORIENTATION,
    GRIPPER_OPEN,
    GRIPPER_CLOSED,
)
from grasp_bridge.setup_collision_scene import make_box, box_from_minmax

# "hold-up" MoveIt named state (joint5 folded back, rest zero) -- the
# collision-clear retract used for manipulator_bring_down. NOT the "home"
# named state, which the grasp_ws memory/README documents as penetrating the
# mobile-base chassis collision box by ~10cm.
HOLD_UP_JOINTS = {
    "joint1": 0.0,
    "joint2": 0.0,
    "joint3": 0.0,
    "joint4": 0.0,
    "joint5": -1.5708,
    "joint6": 0.0,
}

# Same measured chassis/table collision boxes setup_collision_scene.py
# defaults to, duplicated here as the fallback used by manipulator_bring_up /
# clear_manipulator_scene since we publish directly rather than shelling out
# to that node's own __main__.
CHASSIS_MIN = [-0.40, -0.20, -0.85]
CHASSIS_MAX = [0.40, 0.80, 0.09]
TABLE_MIN = [-0.40, -0.80, -0.85]
# Table height changed 2026-09-16 -- corrected twice this session: was
# -0.27 (22cm too low, let the planner drive through the real table), then
# -0.03 (still too tall, rejected legitimate near-table grasps), then -0.05
# (still ~2.5cm too tall per live testing), now -0.075. RE-MEASURE AND
# UPDATE HERE if the table height ever changes again -- this is a
# hardcoded fallback, not read from any sensor, and has needed repeated
# correction against the REAL physical table rather than estimates.
TABLE_MAX = [0.40, -0.20, -0.075]


class ManipulationNode(BaseNode[ManipulationNodeConfig]):
    """
    Composition, not inheritance: GraspPlanningNode is itself a real
    rclpy.Node (owns its own TF listener, action/service clients), and
    BaseNode's mission_control contract is built on `RosApi` (a *wrapper*
    around a separate rclpy.Node, not an rclpy.Node itself) -- so there is no
    diamond/MRO conflict, but GraspPlanningNode's own callbacks would never
    fire unless it's added to the executor RosApi.spin() actually spins.
    We instantiate it as `self._grasp` and manually add it to that same
    executor below.
    """

    def __init__(self, container: Container[ManipulationNodeConfig]) -> None:
        super().__init__(manipulation_node_info, container, ManipulationNodeConfig)

        self._grasp = GraspPlanningNode("manipulation_grasp_helper")
        self._ros_api.get_executor().add_node(self._grasp)

        self._planning_scene_pub = self._grasp.create_publisher(PlanningScene, "/planning_scene", 10)

        pick_object.set_activated_callback(self._mission_control_api, self._on_pick_object_activated)
        place_object.set_activated_callback(self._mission_control_api, self._on_place_object_activated)
        home_arm.set_activated_callback(self._mission_control_api, self._on_home_arm_activated)
        open_gripper.set_activated_callback(self._mission_control_api, self._on_open_gripper_activated)
        close_gripper.set_activated_callback(self._mission_control_api, self._on_close_gripper_activated)
        manipulator_bring_up.set_activated_callback(
            self._mission_control_api, self._on_manipulator_bring_up_activated
        )
        manipulator_bring_down.set_activated_callback(
            self._mission_control_api, self._on_manipulator_bring_down_activated
        )
        wait_for_manipulator.set_activated_callback(
            self._mission_control_api, self._on_wait_for_manipulator_activated
        )
        clear_manipulator_scene.set_activated_callback(
            self._mission_control_api, self._on_clear_manipulator_scene_activated
        )

        self._latest_joy: Joy = None
        self._remote_control_led_active = False
        self._servo_command_type_set = False
        self._remote_control_twist_pub = self._grasp.create_publisher(
            TwistStamped, self._configuration.servo_twist_command_topic, 10
        )
        self._servo_command_type_client = self._grasp.create_client(
            ServoCommandType, "/servo_node/switch_command_type"
        )
        self._grasp.create_subscription(
            Joy, self._configuration.remote_control_joy_topic, self._on_joy_message_received, 10
        )
        # Runs UNCONDITIONALLY from startup, not gated by
        # manipulator_remote_control's own mission_control activation --
        # this is deliberate, not an oversight. The engaged/released
        # triggers this timer publishes are what mission_control's
        # `.when(manipulator_remote_control_engaged > ...)` pause listens
        # for to ACTIVATE that feature in the first place (e.g. from
        # inside test_manipulation_pick_loop.py's autonomous loop) -- if
        # this timer only ran once the feature was already active, nothing
        # could ever fire the trigger that activates it. Confirmed live
        # 2026-09-18: gating it on feature-activation (the original
        # design) deadlocked -- the standalone test SMD masked this
        # because it activated the feature directly as a sequence step,
        # never through the trigger. The feature/timer lifecycle are now
        # independent: this timer always runs; the ACTUAL Cartesian jog
        # commands only have any effect while the operator holds deadman
        # in arm mode (arbiter-gated) regardless of mission_control state.
        self._remote_control_timer = self._grasp.create_timer(
            1.0 / self._configuration.remote_control_publish_rate_in_hz,
            self._publish_remote_control_twist,
        )
        self._mission_control_api.set_feature_activated_callback(
            manipulator_remote_control, self._on_manipulator_remote_control_activated
        )
        self._mission_control_api.set_feature_deactivated_callback(
            manipulator_remote_control, self._on_manipulator_remote_control_deactivated
        )

        # Stubs -- declared features with no implementation yet (see class docstring).
        position_manipulator.set_activated_callback(
            self._mission_control_api, self._on_position_manipulator_activated
        )
        assume_manipulator_transport_pose.set_activated_callback(
            self._mission_control_api, self._on_assume_manipulator_transport_pose_activated
        )
        drop_object.set_activated_callback(self._mission_control_api, self._on_drop_object_activated)
        convert_box_center_to_stack.set_activated_callback(
            self._mission_control_api, self._on_convert_box_center_to_stack_activated
        )

        self._heartbeat.start_beat()
        self._ros_api.spin()

    def handle_shutdown(self) -> None:
        super().handle_shutdown()
        if self._remote_control_timer is not None:
            self._remote_control_timer.cancel()
        self._grasp.destroy_node()

    # ----- manipulator_remote_control -----

    def _on_joy_message_received(self, msg: Joy) -> None:
        self._latest_joy = msg

    def _on_manipulator_remote_control_activated(self, _) -> None:
        # The twist-publishing timer runs permanently from __init__ now
        # (see the comment there) -- nothing to start here. This callback
        # only means "mission_control's state machine is currently in the
        # manual_control pause state," which is itself a downstream
        # EFFECT of the engaged trigger this node already published, not
        # something this node needs to react to for its own logic.
        self._log(LogLevel.Info, "manipulator_remote_control activated (mission_control state)")

    def _on_manipulator_remote_control_deactivated(self, _) -> None:
        self._remote_control_twist_pub.publish(TwistStamped())
        # Belt-and-braces: normally already cleared by the live deadman
        # transition in _publish_remote_control_twist, but the feature can
        # in principle deactivate while deadman is still held (e.g. the
        # test SMD process being killed) -- never leave the abort flag
        # stuck set, or every future pick_object call would immediately
        # abort.
        self._grasp.remote_control_abort_event.clear()
        if self._remote_control_led_active:
            self._remote_control_led_active = False
            self._grasp._publish_pick_status("idle")

    def _ensure_servo_command_type_set(self) -> None:
        # moveit_servo's ServoNode refuses ALL input ("Command type has not
        # been set, cannot accept input") until this is called once --
        # xarm_moveit_servo's own JoyToServoPub does this internally, but
        # our hand-rolled twist publisher never did (confirmed live
        # 2026-09-17 via the servo_node WARN log). Called lazily on the
        # first deadman-engagement rather than at startup, since servo_node
        # may not be up yet when this node starts -- retried on every
        # engagement until it actually succeeds.
        if self._servo_command_type_set:
            return
        if not self._servo_command_type_client.service_is_ready():
            return
        req = ServoCommandType.Request()
        req.command_type = ServoCommandType.Request.TWIST
        try:
            self._grasp._wait_for_future(
                self._servo_command_type_client.call_async(req), timeout_sec=5.0
            )
            self._servo_command_type_set = True
        except RuntimeError as e:
            self._log(LogLevel.Error, f"switch_command_type(TWIST) failed: {e}")

    def _publish_remote_control_twist(self) -> None:
        """Left stick -> X/Y (link_base), right stick -> end-effector
        yaw/pitch, button_index_z_up/z_down -> Z up/down. Deadman-gated
        (mirrors teleop_node's own pattern): publishes an explicit zero
        twist -- not just silence -- the instant the deadman button is
        released, rather than waiting on moveit_servo's own
        incoming_command_timeout (0.2s) to notice and halt.
        """
        cfg = self._configuration
        joy = self._latest_joy
        twist = TwistStamped()
        twist.header.frame_id = self._grasp.base_frame
        twist.header.stamp = self._grasp.get_clock().now().to_msg()

        deadman_held = joy is not None and bool(joy.buttons[cfg.remote_control_button_index_deadman])

        # Sticky solid-CYAN LED (arduino_status_indicator.py's
        # _PICK_STATUS_COLOR), tracked from LIVE deadman state each tick --
        # not just whether this feature is active -- since the arbiter
        # only routes messages to this node's /teleop/joy while the
        # operator is actually in arm mode with deadman held. Tying it to
        # feature-activation instead (tried first) left the LED stuck on
        # after switching back to base mode, since the feature itself
        # stays active for the whole test-SMD run regardless of which
        # mode the joystick is currently routed to.
        if deadman_held != self._remote_control_led_active:
            self._remote_control_led_active = deadman_held
            self._grasp._publish_pick_status("remote_control_active" if deadman_held else "idle")
            # Same live transition drives: (a) the abort flag pick_object/
            # _execute_trajectory check to step out of (and cancel) the
            # CURRENT step immediately rather than finishing it first, and
            # (b) the mission_control trigger an autonomous loop like
            # test_manipulation_pick_loop.py listens for via
            # `.when(manipulator_remote_control_engaged > ...)` to pause
            # itself. Set/cleared together so both stay consistent with
            # what the operator is actually doing right now.
            if deadman_held:
                self._ensure_servo_command_type_set()
                self._grasp.remote_control_abort_event.set()
                self._mission_control_api.publish_state_event(Triggers.manipulator_remote_control_engaged)
            else:
                self._grasp.remote_control_abort_event.clear()
                self._mission_control_api.publish_state_event(Triggers.manipulator_remote_control_released)

        if not deadman_held:
            self._remote_control_twist_pub.publish(twist)
            return

        z = 0.0
        if joy.buttons[cfg.remote_control_button_index_z_up]:
            z += 1.0
        if joy.buttons[cfg.remote_control_button_index_z_down]:
            z -= 1.0

        twist.twist.linear.x = joy.axes[cfg.remote_control_axis_index_x] * cfg.remote_control_linear_scale_in_meters_per_second
        twist.twist.linear.y = joy.axes[cfg.remote_control_axis_index_y] * cfg.remote_control_linear_scale_in_meters_per_second
        twist.twist.linear.z = z * cfg.remote_control_linear_scale_in_meters_per_second
        twist.twist.angular.y = joy.axes[cfg.remote_control_axis_index_pitch] * cfg.remote_control_angular_scale_in_radians_per_second
        twist.twist.angular.z = joy.axes[cfg.remote_control_axis_index_yaw] * cfg.remote_control_angular_scale_in_radians_per_second

        self._remote_control_twist_pub.publish(twist)

    # ----- pick_object -----

    def _on_pick_object_activated(self, input: PickObjectFeatureInput) -> None:
        self._log(
            LogLevel.Info,
            f"pick_object activated (pickup_object_id={input.pickup_object_id!r}, "
            f"pickup_object_type={input.pickup_object_type!r}) -- supplied "
            "pick_place_object_pose is IGNORED, this implementation detects the "
            "grasp live via GPD instead (see module docstring).",
        )
        try:
            summary = self._grasp.pick_object(
                self._configuration.lift_height_in_meters, GRIPPER_CLOSED,
                alt_observation_joints=[OBSERVATION_JOINTS_ALT, OBSERVATION_JOINTS_ALT2],
            )
            self._log(LogLevel.Info, f"pick_object succeeded: {summary}")
            self._mission_control_api.publish_state_event(Triggers.pickup_success)
        except RemoteControlEngaged:
            # Operator took over mid-pick -- already handled by the
            # manipulator_remote_control_engaged trigger published live
            # from the joystick handling; publishing pickup_failure here
            # too would race it and read as a real grasp failure.
            self._log(LogLevel.Info, "pick_object stepped out: manipulator_remote_control engaged")
        except RuntimeError as e:
            self._log(LogLevel.Error, f"pick_object failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.pickup_failure)

    # ----- place_object -----

    def _on_place_object_activated(self, input: PlaceObjectFeatureInput) -> None:
        position, orientation = self._resolve_place_pose(input)
        try:
            self._grasp._move_to_pose(
                position, orientation,
                velocity_scaling=self._grasp.fast_velocity_scaling,
                acceleration_scaling=self._grasp.fast_acceleration_scaling,
            )
            self._grasp._set_gripper(GRIPPER_OPEN)
            self._log(LogLevel.Info, f"place_object succeeded at {position}")
            self._mission_control_api.publish_state_event(Triggers.place_success)
        except RemoteControlEngaged:
            self._log(LogLevel.Info, "place_object stepped out: manipulator_remote_control engaged")
        except RuntimeError as e:
            self._log(LogLevel.Error, f"place_object failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.place_failure)

    def _resolve_place_pose(self, input: PlaceObjectFeatureInput):
        """Use the order-supplied target position (transformed into link_base)
        when present and resolvable; otherwise fall back to grasp_demo_node's
        hardcoded PLACE_POSITION. Orientation is always the fixed
        PLACE_ORIENTATION (gripper straight down) -- only position ever comes
        from the order, see module docstring."""
        pose_dto = input.pick_place_object_pose
        frame_id = pose_dto.header.frame_id if pose_dto is not None and pose_dto.header else ""

        if not frame_id:
            self._log(LogLevel.Info, "place_object: no usable supplied pose, using hardcoded PLACE_POSITION")
            return PLACE_POSITION, PLACE_ORIENTATION

        try:
            pose_msg = pose_dto.to_msg()
            transform = self._grasp.tf_buffer.lookup_transform(
                self._grasp.base_frame,
                frame_id,
                Time(),
                timeout=Duration(seconds=3.0),
            )
            pose_base = do_transform_pose(pose_msg.pose, transform)
            position = (pose_base.position.x, pose_base.position.y, pose_base.position.z)
            self._log(LogLevel.Info, f"place_object: using order-supplied target pose in frame '{frame_id}'")
            return position, PLACE_ORIENTATION
        except Exception as e:
            self._log(
                LogLevel.Warning,
                f"place_object: failed to resolve supplied pose ({e}), falling back to hardcoded PLACE_POSITION",
            )
            return PLACE_POSITION, PLACE_ORIENTATION

    # ----- home_arm -----

    def _on_home_arm_activated(self, input: HomeArmFeatureInput) -> None:
        try:
            self._grasp._move_to_joint_pose(
                OBSERVATION_JOINTS,
                velocity_scaling=self._grasp.fast_velocity_scaling,
                acceleration_scaling=self._grasp.fast_acceleration_scaling,
            )
            self._mission_control_api.publish_state_event(Triggers.home_arm_success)
        except RemoteControlEngaged:
            self._log(LogLevel.Info, "home_arm stepped out: manipulator_remote_control engaged")
        except RuntimeError as e:
            self._log(LogLevel.Error, f"home_arm failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.home_arm_failure)

    # ----- open_gripper / close_gripper -----

    def _on_open_gripper_activated(self, input: OpenGripperFeatureInput) -> None:
        try:
            self._grasp._set_gripper(GRIPPER_OPEN)
            self._mission_control_api.publish_state_event(Triggers.open_gripper_success)
        except RuntimeError as e:
            self._log(LogLevel.Error, f"open_gripper failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.open_gripper_failure)

    def _on_close_gripper_activated(self, input: CloseGripperFeatureInput) -> None:
        try:
            self._grasp._set_gripper(GRIPPER_CLOSED)
            self._mission_control_api.publish_state_event(Triggers.close_gripper_success)
        except RuntimeError as e:
            self._log(LogLevel.Error, f"close_gripper failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.close_gripper_failure)

    # ----- manipulator_bring_up / manipulator_bring_down -----

    def _on_manipulator_bring_up_activated(self, input: ManipulatorBringUpFeatureInput) -> None:
        timeout = self._configuration.server_ready_timeout_in_seconds
        checks = [
            ("MoveGroup action server", self._grasp.move_group_client.wait_for_server),
            ("ExecuteTrajectory action server", self._grasp.execute_client.wait_for_server),
            ("Gripper action server", self._grasp.gripper_client.wait_for_server),
            ("GPD detect_grasps service", self._grasp.gpd_client.wait_for_service),
            ("compute_cartesian_path service", self._grasp.cartesian_client.wait_for_service),
        ]
        for name, wait_fn in checks:
            if not wait_fn(timeout_sec=timeout):
                self._log(LogLevel.Error, f"manipulator_bring_up failed: {name} not available within {timeout}s")
                self._mission_control_api.publish_state_event(Triggers.manipulator_bring_up_failure)
                return

        # Action/service servers being up does NOT mean move_group's own
        # CurrentStateMonitor has received a first /joint_states message yet
        # (that only starts flowing once ros2_control's controller spawner
        # finishes activating xarm6_traj_controller, which can lag behind
        # move_group coming up). Planning with no current state falls back
        # to an all-zero joint state, which genuinely intersects the
        # chassis/table collision boxes -- seen live as a spurious
        # CheckStartStateCollision failure on the very first home_arm right
        # after launch ("Found empty JointState message" in move_group's
        # log). Wait for a real joint_states message here so bring_up
        # actually means "safe to plan", not just "servers exist".
        if not self._wait_for_joint_states(timeout):
            self._log(LogLevel.Error, f"manipulator_bring_up failed: no /joint_states received within {timeout}s")
            self._mission_control_api.publish_state_event(Triggers.manipulator_bring_up_failure)
            return

        self._publish_collision_scene()
        self._mission_control_api.publish_state_event(Triggers.manipulator_bring_up_success)

    def _wait_for_joint_states(self, timeout: float) -> bool:
        event = threading.Event()
        sub = self._grasp.create_subscription(JointState, "/joint_states", lambda msg: event.set(), 10)
        try:
            return event.wait(timeout)
        finally:
            self._grasp.destroy_subscription(sub)

    def _on_manipulator_bring_down_activated(self, input: ManipulatorBringDownFeatureInput) -> None:
        try:
            self._grasp._move_to_joint_pose(
                HOLD_UP_JOINTS,
                velocity_scaling=self._grasp.fast_velocity_scaling,
                acceleration_scaling=self._grasp.fast_acceleration_scaling,
            )
            self._mission_control_api.publish_state_event(Triggers.manipulator_bring_down_success)
        except RuntimeError as e:
            self._log(LogLevel.Error, f"manipulator_bring_down failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.manipulator_bring_down_failure)

    # ----- wait_for_manipulator -----

    def _on_wait_for_manipulator_activated(self, input: WaitForManipulatorFeatureInput) -> None:
        timeout = self._configuration.wait_for_manipulator_timeout_in_seconds
        event = threading.Event()
        last_err = {"value": None}

        def _on_robot_states(msg: RobotMsg) -> None:
            last_err["value"] = msg.err
            if msg.err == 0:
                event.set()

        sub = self._grasp.create_subscription(RobotMsg, "/xarm/robot_states", _on_robot_states, 10)
        try:
            ready = event.wait(timeout)
        finally:
            self._grasp.destroy_subscription(sub)

        if ready:
            self._mission_control_api.publish_state_event(Triggers.manipulator_initialized)
        else:
            self._log(
                LogLevel.Error,
                f"wait_for_manipulator timed out after {timeout}s (last err={last_err['value']})",
            )
            self._mission_control_api.publish_state_event(Triggers.manipulator_initialization_timeout)

    # ----- clear_manipulator_scene -----

    def _on_clear_manipulator_scene_activated(self, input: ClearManipulatorSceneFeatureInput) -> None:
        try:
            self._publish_collision_scene()
            self._mission_control_api.publish_state_event(Triggers.clear_manipulator_scene_success)
        except Exception as e:
            self._log(LogLevel.Error, f"clear_manipulator_scene failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.clear_manipulator_scene_failure)

    def _publish_collision_scene(self) -> None:
        """Same two boxes as `ros2 run grasp_bridge setup_collision_scene`
        (chassis + table), published directly via self._grasp rather than
        shelling out to that node's own __main__."""
        chassis_dims, chassis_center = box_from_minmax(CHASSIS_MIN, CHASSIS_MAX)
        table_dims, table_center = box_from_minmax(TABLE_MIN, TABLE_MAX)
        objects = [
            make_box("momo_chassis", self._grasp.base_frame, chassis_dims, chassis_center),
            make_box("table", self._grasp.base_frame, table_dims, table_center),
        ]
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects
        # Published a few times, no sleep/spin needed -- publish() over the
        # already-running executor's DDS layer doesn't require spin_once, and
        # this callback already runs on an executor worker thread.
        for _ in range(5):
            self._planning_scene_pub.publish(scene)
        self._log(LogLevel.Info, f"Published collision objects to /planning_scene: {[o.id for o in objects]}")

    # ----- stubs: position_manipulator, assume_manipulator_transport_pose, drop_object -----

    def _on_position_manipulator_activated(self, input: PositionManipulatorFeatureInput) -> None:
        self._log(LogLevel.Warning, "position_manipulator activated but not implemented")
        self._mission_control_api.publish_state_event(Triggers.arm_positioning_failure)

    def _on_assume_manipulator_transport_pose_activated(
        self, input: AssumeManipulatorTransportPoseFeatureInput
    ) -> None:
        # No dedicated transport pose defined yet -- reuse OBSERVATION_JOINTS
        # (same pose home_arm drives to), already proven collision-safe.
        # pick_object_template.py chains this in right after a successful
        # pick, before the chassis drives off with the object in the
        # gripper -- must not leave the stub failure here, or every
        # GUI-assembled pick_object order fails on this last step despite
        # the physical grasp having succeeded.
        try:
            self._grasp._move_to_joint_pose(
                OBSERVATION_JOINTS,
                velocity_scaling=self._grasp.fast_velocity_scaling,
                acceleration_scaling=self._grasp.fast_acceleration_scaling,
            )
            self._mission_control_api.publish_state_event(Triggers.manipulator_transport_pose_assumed)
        except RemoteControlEngaged:
            self._log(
                LogLevel.Info,
                "assume_manipulator_transport_pose stepped out: manipulator_remote_control engaged",
            )
        except RuntimeError as e:
            self._log(LogLevel.Error, f"assume_manipulator_transport_pose failed: {e}")
            self._mission_control_api.publish_state_event(Triggers.manipulator_transport_pose_not_assumed)

    def _on_drop_object_activated(self, input: DropObjectFeatureInput) -> None:
        self._log(LogLevel.Warning, "drop_object activated but not implemented")
        self._mission_control_api.publish_state_event(Triggers.drop_object_failure)

    def _on_convert_box_center_to_stack_activated(
        self, input: ConvertBoxCenterToStackFeatureInput
    ) -> None:
        # Only reached by place_object_template.py's apriltag-box-stacking
        # variant -- our GPD-based pick/place never uses it, this node
        # only needs to EXIST so check_feature_node_status doesn't report
        # NO_CONTACT and fail the whole factsheet/order (confirmed live:
        # this missing stub blocked post_factsheet entirely once placeObject
        # was added to the factsheet's advertised actions, 2026-10-16).
        self._log(
            LogLevel.Warning, "convert_box_center_to_stack activated but not implemented"
        )
        self._mission_control_api.publish_state_event(Triggers.box_center_to_stack_not_converted)


def main():
    ManipulationNode(Container())
