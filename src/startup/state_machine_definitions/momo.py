from state_machine_definitions.base import BaseStateMachineDefinition

from mission_control.features.generated.features import (
    camera_stream,
    manipulator_bring_up,
    manipulator_remote_control,
    qualisys_localization,
    suspend_order,
    teleop,
)
from mission_control.features.generated.triggers import Triggers
from mission_control.smd.control import Trigger
from mission_control.smd.smd_utils import emit, loop
from mission_control.state_machine.state_machine import StateMachine

LEAVE_ARM_SUSPENSION_TRIGGER = Trigger("leave_arm_suspension")


class MoMoStateMachineDefinition(BaseStateMachineDefinition):
    """MoMo: mecanum base localized by mocap, with an xArm6 manipulator."""

    _camera = (camera_stream,)
    _qualisys = (qualisys_localization,)
    _teleop = (teleop, manipulator_remote_control)

    def wait_for_controller(self):
        return (
            *super().wait_for_controller(),
            manipulator_bring_up.until(
                Triggers.manipulator_bring_up_success,
                Triggers.manipulator_bring_up_failure,
            ),
        )

    def order_loop(self):
        return (
            super()
            .order_loop()
            .when(
                Triggers.manipulator_remote_control_engaged
                > loop("arm_remote_control")(
                    emit(Triggers.pause_navigation_requested),
                    suspend_order.until(Triggers.manipulator_remote_control_released),
                    suspend_order.until(Triggers.order_resumed),
                    emit(LEAVE_ARM_SUSPENSION_TRIGGER),
                )
                .restart(Triggers.manipulator_remote_control_engaged)
                .until(LEAVE_ARM_SUSPENSION_TRIGGER)
            )
        )


def get() -> StateMachine:
    return MoMoStateMachineDefinition().build()
