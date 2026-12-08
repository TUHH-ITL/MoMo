# manipulation

mission_control feature node bridging the standalone xArm6 grasp pipeline
(`~/grasp_ws/src/grasp_bridge`, see that workspace's own README.md for the
hardware/pipeline details) into MoMo's state-machine feature system.

Implements: `pick_object`, `place_object`, `home_arm`, `open_gripper`,
`close_gripper`, `manipulator_bring_up`, `manipulator_bring_down`,
`wait_for_manipulator`, `clear_manipulator_scene`.

Stubbed (declared in `mission_control/features/features.py`, immediately
publish their failure trigger, not implemented): `position_manipulator`,
`assume_manipulator_transport_pose`, `drop_object`.

## Required sourcing order (cross-workspace dependency)

This package imports `grasp_bridge` (a separate, standalone colcon workspace)
directly -- it is NOT a colcon build dependency (both are pure `ament_python`,
no compile-time linkage), so colcon cannot resolve or enforce this
automatically. The `<exec_depend>` entries in `package.xml` are documentation
only. Before `manipulation`'s node will actually import successfully, source
all three workspaces in this exact order:

```bash
source /opt/ros/jazzy/setup.bash
source ~/xarm_ws/install/setup.bash    # grasp_bridge depends on xarm message/MoveIt packages
source ~/grasp_ws/install/setup.bash   # provides grasp_bridge + gpd_ros2_interfaces
source ~/MoMo/install/setup.bash       # provides this package + the rest of MoMo
```

This machine also has a stray `/opt/ros/humble` install -- never source it
alongside jazzy, mixing distros breaks the C extensions
(`rclpy`/`service_msgs` symbol mismatches). See the top-level MoMo session
notes if `ros2` commands print `ROS_DISTRO was set to 'X' before` warnings --
that means the shell environment is already contaminated, start over in a
fresh shell.

`ros2 launch startup momo_in_master_control_mocap.launch.py` will fail to
start the `manipulation` node (import error for `grasp_bridge`) unless the
launching shell had all three workspaces sourced in the order above *before*
`ros2 launch` was invoked -- sourcing inside the launch file itself is not
attempted, matching how every other cross-workspace dependency in this
codebase (e.g. `grasp_ws` depending on `xarm_ws`) is handled: it's the
operator's responsibility at launch time, not something the launch
description does for you.

## Architecture: why `pick_object`/`place_object` ignore/reinterpret their inputs

Both features' declared `FeatureInput` (see
`mission_control/features/features.py`) require a `pick_place_object_pose` --
in the existing warehouse/cargo order-conversion templates
(`order_conversion/converter/templates/pick_object_template.py`,
`place_object_template.py`), this is a real, already-known object/target pose
supplied by a VDA5050 order (e.g. from `PickObjectAction.item_pose`).

This node's pipeline instead detects the pick pose *live* via GPD point-cloud
grasp detection -- there is no upstream localization feature in this
workspace that would make a pre-supplied pose meaningful for blind tabletop
grasping of arbitrary objects (the user's actual use case: detect random
objects on a table, not pick a known SKU from a known shelf slot). So:

- `pick_object` **ignores** the supplied `pick_place_object_pose` entirely
  and always runs live GPD detection instead. `pickup_object_type` /
  `pickup_object_id` are logged but otherwise unused (GPD has no object
  classification).
- `place_object` **uses** the supplied pose (transformed into `link_base` via
  TF) when its `header.frame_id` is non-empty and the TF lookup succeeds --
  falling back to `grasp_demo_node`'s hardcoded `PLACE_POSITION` otherwise.
  Only *position* is taken from the order; orientation is always the fixed
  `PLACE_ORIENTATION` (gripper straight down) -- full orientation-aware
  placing was out of scope for this pass.

This is a deliberate v1 scope decision, not an oversight -- flagging it here
because a future task ("pick a specific known object from a specific known
location") would need a real change to this behavior, not just a bug fix.

## Known gaps

- `position_manipulator`, `assume_manipulator_transport_pose`, `drop_object`
  are stubs (see above) -- not exercised by the pick-from-table-drop-in-box
  workflow this was built for, but declared in `node_infos.py`'s feature list
  and will need real implementations before any order/SMD tries to use them.
- `grasp_bridge`'s own tuning parameters (GPD service name, planning group,
  velocity/acceleration scaling, hand geometry tolerances, etc. -- see
  `grasp_bridge/grasp_planning.py`) are declared as ROS2 parameters on the
  internal `manipulation_grasp_helper` node this package composes, with
  grasp_bridge's own hardcoded defaults. They are NOT exposed through
  `ManipulationNodeConfig`/`manipulation.yaml` -- override via a separate
  params file targeting that node name if they ever need tuning through this
  integration.
- Not tested against real hardware or a running state machine in the session
  that wrote this -- only build-tested (`colcon build`) and import-tested.
  Physical testing (stay near the e-stop) is a required follow-up before any
  order/instant-action actually triggers these features on the real arm.
