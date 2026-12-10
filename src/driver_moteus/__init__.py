"""driver_moteus: the moteus real driver and its firmware twin behind one API (robotparts PEP 0008)."""

from .actuator_model import ActuatorModel
from .board import BoardTick, MoteusBoard
from .conf_table import ConfError, ConfKey, ConfTable
from .config import MoteusConfig
from .driver import BACKENDS, MoteusServo, Servo
from .plant import RigidJointPlant
from .twin import MoteusServoTwin, VirtualClock, WallClock
from .frame_budget import (
    CAN_FD_MAX_DATA_BYTES,
    CONSOLE_LINE_BYTES,
    TUNNEL_INPUT_BYTES,
    FrameBudgetError,
    check_frame_budget,
    guard_transport,
    open_fdcanusb,
    paced_stream,
)
from .hardware import (
    MoteusCommunicationError,
    MoteusConfigError,
    MoteusDependencyError,
    MoteusHardware,
    command_to_python_kwargs,
    feedback_from_result,
)
from .model import (
    MoteusDigitalTwin,
    TorqueModel,
    accept_moteus_command,
    identity_torque_model,
    step_moteus_controller,
)
from .types import (
    MOTEUS_CONTROLLER_STATE_VECTOR_SIZE,
    MOTEUS_FIRMWARE_REFERENCE,
    MoteusCommand,
    MoteusControllerState,
    MoteusFeedback,
    MoteusPidConfig,
    MoteusTorqueOutput,
    controller_state_from_vector,
    controller_state_to_vector,
    pid_config_from_mapping,
)

__all__ = [
    "BACKENDS",
    "BoardTick",
    "ConfError",
    "ConfKey",
    "ConfTable",
    "MoteusBoard",
    "MoteusConfig",
    "MoteusConfigError",
    "MoteusServo",
    "MoteusServoTwin",
    "RigidJointPlant",
    "Servo",
    "VirtualClock",
    "WallClock",
    "CAN_FD_MAX_DATA_BYTES",
    "CONSOLE_LINE_BYTES",
    "FrameBudgetError",
    "ActuatorModel",
    "MOTEUS_CONTROLLER_STATE_VECTOR_SIZE",
    "MOTEUS_FIRMWARE_REFERENCE",
    "MoteusCommand",
    "MoteusCommunicationError",
    "MoteusControllerState",
    "MoteusDependencyError",
    "MoteusDigitalTwin",
    "MoteusFeedback",
    "MoteusHardware",
    "MoteusPidConfig",
    "MoteusTorqueOutput",
    "TUNNEL_INPUT_BYTES",
    "TorqueModel",
    "accept_moteus_command",
    "check_frame_budget",
    "command_to_python_kwargs",
    "controller_state_from_vector",
    "controller_state_to_vector",
    "feedback_from_result",
    "guard_transport",
    "identity_torque_model",
    "open_fdcanusb",
    "paced_stream",
    "pid_config_from_mapping",
    "step_moteus_controller",
]

__version__ = "0.1.0"
