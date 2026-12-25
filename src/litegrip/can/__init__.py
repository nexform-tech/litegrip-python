"""LiteGrip CAN subpackage — self-contained DM motor protocol over CAN.

No dependency on damiao_socketcan or any arm-specific library.  SocketCAN uses
only Python stdlib + socket (Linux); the optional ``SlcanTransport`` speaks the
slcan protocol over a serial port and lazily imports pyserial only when used.
"""

from .transport import CanTransport, CanMode, CanFrame
from .slcan import (
    SlcanTransport,
    is_serial_channel,
    resolve_serial_port,
)
from .protocol import (
    pack_mit_frame,
    unpack_status_frame,
    pack_command_frame,
    pack_refresh_frame,
    pack_read_param_frame,
    pack_write_param_frame,
    pack_save_param_frame,
    unpack_param_response,
    float_to_uint,
    uint_to_float,
)
from .motor import MotorState, MotorType, MotorParams
from .controller import MotorController

__all__ = [
    "CanTransport",
    "SlcanTransport",
    "is_serial_channel",
    "resolve_serial_port",
    "CanMode",
    "CanFrame",
    "pack_mit_frame",
    "unpack_status_frame",
    "pack_command_frame",
    "pack_refresh_frame",
    "pack_read_param_frame",
    "pack_write_param_frame",
    "pack_save_param_frame",
    "unpack_param_response",
    "float_to_uint",
    "uint_to_float",
    "MotorState",
    "MotorType",
    "MotorParams",
    "MotorController",
]
