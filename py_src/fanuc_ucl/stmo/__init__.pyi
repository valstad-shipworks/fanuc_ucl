from collections.abc import Sequence
from enum import IntEnum
from typing import Literal

from _communication.fanuc_ucl.py_src.fanuc_ucl._common import JointFormat, JointTemplate
from typing_extensions import Self

from fanuc_ucl._options import SocketOptionsLike, ThreadOptionsLike, TuningReportDict

__all__ = [
    "AxisMotionConstraint",
    "CommandPositionResponsePacket",
    "IoType",
    "JointMovementLimit",
    "JointMovementLimits",
    "MotionCommandPacket",
    "PoseData",
    "RobotStatusPacket",
    "StatusBitfield",
    "StmoHandle",
    "StmoStats",
    "StreamMotionDriver",
]

class PoseData:
    x: float
    y: float
    z: float
    w: float
    p: float
    r: float
    e1: float
    e2: float
    e3: float

    def __init__(
        self,
        x: float,
        y: float,
        z: float,
        w: float,
        p: float,
        r: float,
        e1: float = 0.0,
        e2: float = 0.0,
        e3: float = 0.0,
    ) -> None: ...

class IoType(IntEnum):
    DI = 1
    DO = 2
    RI = 8
    RO = 9
    SI = 11
    SO = 12
    WI = 16
    WO = 17
    UI = 20
    UO = 21
    WSI = 26
    WSO = 27
    F = 35
    M = 36

class MotionCommandPacket:
    @staticmethod
    def try_from_joints(
        format: JointFormat,
        template: JointTemplate,
        joints: Sequence[float],
    ) -> MotionCommandPacket: ...
    def set_read_io(self, io_type: IoType, index: int, mask: int) -> None: ...
    def set_write_io(
        self,
        io_type: IoType,
        index: int,
        mask: int,
        value: int,
    ) -> None: ...
    def set_last_command(self, last: bool) -> None: ...

class StatusBitfield:
    def in_motion(self) -> bool: ...
    def ready_for_commands(self) -> bool: ...
    def command_received(self) -> bool: ...
    def sysrdy(self) -> bool: ...
    def packet_rate(self) -> int: ...

class RobotStatusPacket:
    seq: int
    status: int
    read_io_type: int
    read_io_index: int
    read_io_mask: int
    read_io_value: int
    time_stamp: int
    pose: PoseData
    """
    Length of 9
    """
    motor_current: list[float]
    """
    Length of 9
    """

    def status_bits(self) -> StatusBitfield: ...
    def joints(self, format: JointFormat, template: JointTemplate) -> list[float]: ...

class CommandPositionResponsePacket:
    timestamp: int
    position: PoseData

    def joints(self, format: JointFormat, template: JointTemplate) -> list[float]: ...

class AxisMotionConstraint:
    no_payload: Sequence[float]
    max_payload: Sequence[float]

    def __init__(self, no_payload: list[float], max_payload: list[float]) -> None: ...
    def calculate(
        self,
        tcp_speed: float,
        payload: float,
        vmax: float,
        max_payload: float,
    ) -> float: ...

class JointMovementLimit:
    velocity: AxisMotionConstraint
    acceleration: AxisMotionConstraint
    jerk: AxisMotionConstraint

    def __init__(
        self,
        velocity: AxisMotionConstraint,
        acceleration: AxisMotionConstraint,
        jerk: AxisMotionConstraint,
    ) -> None: ...
    def calculate(
        self,
        tcp_speed: float,
        payload: float,
        vmax: float,
        max_payload: float,
    ) -> tuple[float, float, float]: ...

class JointMovementLimits:
    joints: Sequence[JointMovementLimit]
    vmax: int

    def as_json(self) -> str: ...
    @staticmethod
    def from_json(json_str: str) -> JointMovementLimits: ...
    def __init__(self, vmax: int, joints: list[JointMovementLimit]) -> None: ...

class StmoStats:
    """I/O health counters for one connection, cumulative since ``connect``."""

    send_failures: int
    short_sends: int
    send_retries: int
    stale_statuses: int
    tx_errors: int
    lost_statuses: int
    missed_status_cycles: int
    catchup_commands: int
    overflow_skips: int
    underruns: int
    statuses_during_retry: int
    buffer_depth: int
    cycle_us: int

class StmoHandle:
    def is_set(self) -> bool: ...
    def get(self) -> None: ...
    def wait_timeout(self, timeout_secs: float = 10.0) -> None: ...
    def wait(self) -> None: ...
    def timestamp(self) -> float | None: ...

class StmoControlLoop:
    def __enter__(self) -> Self: ...
    def __exit__(self, exc_type, exc_value, traceback) -> None: ...
    def wait_for_status(self, timeout_secs: float) -> RobotStatusPacket: ...
    def send_command(self, motion: MotionCommandPacket) -> None: ...

class StreamMotionDriver:
    def __init__(
        self,
        addr: str,
        buffer_size_before_drain: int,
        send_last_command: bool = False,
    ) -> None:
        """Create a driver for the controller at ``addr``.

        ``buffer_size_before_drain`` must match the controller's ``$STMO.$START_MOVE``:
        how many commands it queues before it begins executing them. The driver
        mirrors that queue to decide how many commands may go out at once and
        how long a blocked send may be retried before the robot runs out of
        motion, so a value that disagrees with the controller costs resilience
        in both directions. Clamped to ``1..=BUFFER_CAPACITY``.
        """
    def get_remote_addr(self) -> str: ...
    def refresh(self) -> None: ...
    def command_motion(
        self,
        motions: Sequence[MotionCommandPacket],
    ) -> StmoHandle: ...
    def connect(
        self,
        thread: ThreadOptionsLike = None,
        socket: SocketOptionsLike = None,
    ) -> None:
        """Binds the local UDP socket and spawns the I/O thread.

        ``thread`` is applied by the I/O thread to itself and ``socket`` to the
        UDP socket before it is bound; ``None`` (the default) applies nothing.
        The I/O thread answers every interpolation cycle, so every thread and
        socket option is accepted. Options for another platform, or that this
        platform cannot do, are skipped with a warning; one that is attempted
        and fails raises. ``tuning_report()`` lists what was applied, adjusted
        and skipped. Process-wide settings are the application's to make with
        ``fanuc_ucl.apply_process_options``.
        """
    def disconnect(self) -> None: ...
    def start(
        self,
        timeout_secs: float = 2.0,
        packet_type: Literal[0, 100, 200] = 0,
        option: int = 0,
    ):
        """Sends the start packet of type ``packet_type`` and waits for the
        controller's version response. Type 100 also suppresses the
        controller's jerk-limit alarms and carries ``option``, whose low byte
        sets the first-segment flag; type 200 also suppresses the jerk-limit
        alarms, commands J3 relative to J2 where the axis configuration allows
        it, and locks the I/O layout until ``stop``."""
    def stop(self) -> None: ...
    def abort(self) -> None:
        """Sends an abort packet (type -1) straight away, outside the status
        exchange."""
    def is_connected(self) -> bool: ...
    def tuning_report(self) -> TuningReportDict | None:
        """What the connection's thread and socket options did, or ``None``
        while disconnected."""
    def has_connection_errored(self) -> bool:
        """Returns ``True`` if the background runner thread failed during setup.

        When this returns ``True`` the connection is non-functional and should
        be disconnected and re-established.
        """
    def is_started(self) -> bool: ...
    def fetch_movement_limits(
        self,
        extra_axis: int = 0,
    ) -> JointMovementLimits | None: ...
    def pull_states(self) -> list[RobotStatusPacket]: ...
    def pull_command_positions(self) -> list[CommandPositionResponsePacket]: ...
    def wait_for_command_position(
        self,
        timeout_secs: float = 0.2,
    ) -> CommandPositionResponsePacket | None: ...
    def control_loop(self) -> StmoControlLoop: ...
    def stats(self) -> StmoStats:
        """I/O health counters for the current connection, all zero without one.

        Non-zero ``send_failures`` or ``tx_errors`` mean commands did not reach
        the wire; non-zero ``missed_status_cycles`` means the controller's side
        dropped; non-zero ``underruns`` means the robot faulted.
        """
