"""通道字符串 → backend 选择（SocketCAN / slcan 串口）与可安装依赖。

``can0`` / ``vcan0`` 保持原来的 SocketCAN 路径；``/dev/ttyACM*``、``COMx``、
``slcan:...`` 走 :class:`~litegrip.can.SlcanTransport`。串口只有经典 CAN，
``canfd_mode=True`` 必须在打开任何东西之前给出明确 ``ConnectError``；缺少
可选依赖 ``pyserial`` 时只有真正使用串口通道才报可操作的 ``ImportError``。

真机上 pyserial 是可选依赖，这里把 ``serial`` 模块整个换成假替身注入
``sys.modules``，不依赖本机是否装了 pyserial。
"""

from __future__ import annotations

import re
import sys
import types
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    tomllib = None

import pytest

import _sdkpath  # noqa: F401
import litegrip.protocols.can_bus as can_bus
from litegrip import LiteGrip, MotionConfig
from litegrip.can import (
    CanMode,
    CanTransport,
    SlcanTransport,
    is_serial_channel,
    resolve_serial_port,
)
from litegrip.can.protocol import float_to_uint, uint_to_float
from litegrip.can.slcan import is_serial_channel as is_serial_channel_direct
from litegrip.can.slcan import resolve_serial_port as resolve_serial_port_direct
from litegrip.exceptions import ConnectError
from litegrip.protocols.can_bus import LiteGripCAN, _make_transport

from fake_can import DT, FakeMotor, tick_clock


# ── 假 pyserial ──────────────────────────────────────────────────────────

_DEFAULT_REPLIES = {
    b"V\r": b"V0100\r",
    b"C\r": b"\r",
    b"S8\r": b"\r",
    b"O\r": b"\r",
}


class _FakeSerial:
    """最小串口替身：收到命令按 ``reply_for`` 塞进 RX。"""

    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs
        self.rx = bytearray()
        self.writes = []
        self.reply_for = {}
        self.closed = False
        self.write_timeout = kwargs.get("write_timeout")

    @property
    def in_waiting(self) -> int:
        return len(self.rx)

    def read(self, size: int = 1) -> bytes:
        out = bytes(self.rx[:size])
        del self.rx[:size]
        return out

    def write(self, data: bytes) -> int:
        data = bytes(data)
        self.writes.append(data)
        if data in self.reply_for:
            self.rx.extend(self.reply_for[data])
        return len(data)

    def flush(self) -> None:
        pass

    def reset_input_buffer(self) -> None:
        self.rx.clear()

    def close(self) -> None:
        self.closed = True


class _FakeSerialException(OSError):
    """pyserial ``SerialException`` 的替身（IOError/OSError 子类）。"""


class _FakeSerialTimeoutException(_FakeSerialException):
    """pyserial ``SerialTimeoutException`` 的替身。"""


class _FakeSerialModule:
    """可配置的假 ``serial`` 模块，记录构造出来的全部串口实例。"""

    def __init__(self, replies=None):
        self.replies = dict(replies if replies is not None else _DEFAULT_REPLIES)
        self.instances = []
        #: 可选回调 ``on_write(serial_instance, data)``，模拟固件回包/电机。
        self.on_write = None
        owner = self

        class Serial(_FakeSerial):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.reply_for = owner.replies
                owner.instances.append(self)

            def write(self, data: bytes) -> int:
                written = super().write(data)
                if owner.on_write is not None:
                    owner.on_write(self, bytes(data))
                return written

        module = types.ModuleType("serial")
        module.Serial = Serial
        module.SerialException = _FakeSerialException
        module.SerialTimeoutException = _FakeSerialTimeoutException
        self.module = module


@pytest.fixture(autouse=True)
def _isolate_calib_env(monkeypatch, tmp_path):
    """Never read the developer's ~/.litegrip or LITEGRIP_CALIB."""
    for key in ("HOME", "USERPROFILE", "HOMEDRIVE", "HOMEPATH",
                "LITEGRIP_CALIB"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    yield


@pytest.fixture
def fake_serial(monkeypatch):
    fake = _FakeSerialModule()
    monkeypatch.setitem(sys.modules, "serial", fake.module)
    return fake


# ── 通道识别 ─────────────────────────────────────────────────────────────

@pytest.mark.parametrize("channel,expect", [
    ("can0", False),
    ("can1", False),
    ("vcan0", False),
    ("can0x", False),
    ("ttyACM1", False),
    ("COM", False),
    ("COM5x", False),
    ("/dev/ttyACM1", True),
    ("/dev/ttyUSB0", True),
    ("COM5", True),
    ("COM10", True),
    ("com5", True),
    ("\\\\.\\COM7", True),
    ("slcan:COM5", True),
    ("slcan:/dev/ttyACM1", True),
    ("slcan:\\\\.\\COM7", True),
    ("SLCAN:COM5", True),
    ("SLCAN:/dev/ttyACM1", True),
    ("slcan:", True),
])
def test_channel_kind(channel, expect):
    assert is_serial_channel(channel) is expect


def test_channel_helpers_are_exported_from_the_package():
    assert is_serial_channel is is_serial_channel_direct
    assert resolve_serial_port is resolve_serial_port_direct


@pytest.mark.parametrize("channel,port", [
    ("slcan:/dev/ttyACM1", "/dev/ttyACM1"),
    ("slcan:COM5", "COM5"),
    ("slcan:\\\\.\\COM7", "\\\\.\\COM7"),
    ("SLCAN:COM5", "COM5"),
    ("/dev/ttyACM1", "/dev/ttyACM1"),
    ("COM5", "COM5"),
    ("can0", "can0"),
])
def test_resolve_serial_port(channel, port):
    assert resolve_serial_port(channel) == port


@pytest.mark.parametrize("channel", ["slcan:", "SLCAN:", "slcan:   "])
def test_empty_serial_port_is_rejected(channel, fake_serial):
    assert is_serial_channel(channel) is True
    with pytest.raises(ValueError) as ctx:
        resolve_serial_port(channel)
    assert "缺少端口名" in str(ctx.value)
    with pytest.raises(ValueError):
        SlcanTransport(channel)
    with pytest.raises(ConnectError) as ctx2:
        _make_transport(channel, can_bus.TransportMode.CAN)
    assert "缺少端口名" in str(ctx2.value)


@pytest.mark.parametrize("factory", [
    lambda: LiteGripCAN("slcan:"),
    lambda: LiteGrip("slcan:"),
])
def test_connect_empty_serial_port_is_connect_error(fake_serial, factory):
    with pytest.raises(ConnectError) as ctx:
        factory().connect()
    assert "缺少端口名" in str(ctx.value)
    assert fake_serial.instances == []


# ── 工厂选择 ─────────────────────────────────────────────────────────────

def test_make_transport_keeps_socketcan_for_interface_names():
    t = _make_transport("can0", can_bus.TransportMode.CAN)
    assert isinstance(t, CanTransport)
    assert t.channel == "can0"
    assert t.mode == CanMode.CAN

    fd = _make_transport("vcan0", can_bus.TransportMode.CANFD)
    assert isinstance(fd, CanTransport)
    assert fd.channel == "vcan0"
    assert fd.mode == CanMode.CANFD


def test_make_transport_chooses_slcan_for_serial(fake_serial):
    t = _make_transport("COM5", can_bus.TransportMode.CAN)
    assert isinstance(t, SlcanTransport)
    assert t.channel == "COM5"
    assert t.mode == CanMode.CAN

    t2 = _make_transport("slcan:/dev/ttyACM1", can_bus.TransportMode.CAN)
    assert isinstance(t2, SlcanTransport)
    assert t2.channel == "/dev/ttyACM1"


def test_make_transport_refuses_canfd_on_serial(fake_serial):
    with pytest.raises(ConnectError) as ctx:
        _make_transport("COM5", can_bus.TransportMode.CANFD)
    assert "slcan 仅支持经典 CAN" in str(ctx.value)
    assert fake_serial.instances == []


# ── connect() 路由 ───────────────────────────────────────────────────────

@pytest.mark.parametrize("channel,canfd,expect_mode", [
    ("can0", False, can_bus.TransportMode.CAN),
    ("can0", True, can_bus.TransportMode.CANFD),
    ("vcan0", False, can_bus.TransportMode.CAN),
    ("COM5", False, can_bus.TransportMode.CAN),
    ("COM5", None, can_bus.TransportMode.CAN),
    ("slcan:/dev/ttyACM1", False, can_bus.TransportMode.CAN),
])
def test_connect_routes_through_factory(monkeypatch, channel, canfd,
                                        expect_mode):
    calls = []

    class FakeTransport:
        def __init__(self):
            self.mode = expect_mode
            self.opened = False
            self.closed = False

        def open(self):
            self.opened = True

        def close(self):
            self.closed = True

        def set_id_filter(self, can_ids):
            pass

    def fake_factory(ch, mode):
        t = FakeTransport()
        calls.append((ch, mode, t))
        return t

    monkeypatch.setattr(can_bus, "_make_transport", fake_factory)

    can = LiteGripCAN(channel=channel, canfd_mode=canfd)
    assert can.connect() is True
    try:
        assert len(calls) == 1
        seen_channel, seen_mode, transport = calls[0]
        assert seen_channel == channel
        assert seen_mode == expect_mode
        assert can._transport is transport
        assert transport.opened is True
    finally:
        can.disconnect()
    assert calls[0][2].closed is True


def test_connect_chooses_slcan_for_serial(monkeypatch, fake_serial):
    constructed = []

    class SpySlcan(SlcanTransport):
        def __init__(self, channel):
            super().__init__(channel)
            constructed.append(self)

    def no_socketcan(*args, **kwargs):
        raise AssertionError("serial channel must not build CanTransport")

    monkeypatch.setattr(can_bus, "SlcanTransport", SpySlcan)
    monkeypatch.setattr(can_bus, "CanTransport", no_socketcan)

    can = LiteGripCAN(channel="slcan:/dev/ttyACM1")
    try:
        assert can.connect() is True
        assert len(constructed) == 1
        transport = constructed[0]
        assert isinstance(transport, SpySlcan)
        assert transport.channel == "/dev/ttyACM1"
        assert transport.is_open is True
        assert can._transport is transport

        ser = fake_serial.instances[-1]
        assert ser.args[0] == "/dev/ttyACM1"
        assert ser.writes[:5] == [
            b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]
    finally:
        can.disconnect()
    assert fake_serial.instances[-1].closed is True


def test_litegrip_connects_over_serial_channel(fake_serial):
    grip = LiteGrip(channel="slcan:/dev/ttyACM1", mst_id=0x18,
                    canfd_mode=None)
    try:
        assert grip.connect() is True
        assert isinstance(grip._can._transport, SlcanTransport)
        assert fake_serial.instances[-1].args[0] == "/dev/ttyACM1"
    finally:
        grip.disconnect()
    assert fake_serial.instances[-1].closed is True


def test_serial_canfd_none_is_accepted_as_classic_can(fake_serial):
    can = LiteGripCAN(channel="COM5", canfd_mode=None)
    try:
        assert can.connect() is True
        assert isinstance(can._transport, SlcanTransport)
        assert can._transport.mode == CanMode.CAN
        assert fake_serial.instances[-1].writes[:5] == [
            b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]
    finally:
        can.disconnect()


# ── canfd_mode + 串口 ────────────────────────────────────────────────────

def test_canfd_on_serial_is_refused(fake_serial):
    # 构造不做强制校验：配置可以先建好，真正 connect() 时才明确拒绝。
    grip = LiteGrip(channel="COM5", canfd_mode=True)
    with pytest.raises(ConnectError) as ctx:
        grip.connect()
    message = str(ctx.value)
    assert "slcan 仅支持经典 CAN" in message
    assert "canfd_mode" in message
    assert "COM5" in message
    assert grip.is_connected is False
    assert fake_serial.instances == []

    can = LiteGripCAN(channel="slcan:/dev/ttyACM1", canfd_mode=True)
    with pytest.raises(ConnectError) as ctx2:
        can.connect()
    assert "slcan 仅支持经典 CAN" in str(ctx2.value)
    assert can._connected is False
    assert fake_serial.instances == []


# ── 缺少 pyserial / 握手失败 ─────────────────────────────────────────────

def test_missing_pyserial_only_fails_when_serial_is_used(monkeypatch):
    monkeypatch.setitem(sys.modules, "serial", None)

    # 不用串口的路径在构造时完全不碰 pyserial。
    grip = LiteGrip("can0")
    assert grip.channel == "can0"

    with pytest.raises(ImportError) as ctx:
        LiteGripCAN("COM5").connect()
    assert 'pip install "litegrip-python[serial]"' in str(ctx.value)

    with pytest.raises(ImportError) as ctx2:
        LiteGrip("COM5").connect()
    assert "pyserial" in str(ctx2.value)


def test_serial_handshake_bel_propagates_as_connect_error(monkeypatch):
    fake = _FakeSerialModule(replies={
        b"V\r": b"V0100\r",
        b"C\r": b"\r",
        b"S8\r": b"\r",
        b"O\r": b"\a",
    })
    monkeypatch.setitem(sys.modules, "serial", fake.module)

    with pytest.raises(ConnectError) as ctx:
        LiteGripCAN("COM5").connect()
    message = str(ctx.value)
    assert "can0" in message
    assert "ip link set can0 down" in message
    assert fake.instances[0].closed is True


def test_litegrip_serial_handshake_bel_propagates_as_connect_error(monkeypatch):
    fake = _FakeSerialModule(replies={
        b"V\r": b"V0100\r",
        b"C\r": b"\r",
        b"S8\r": b"\r",
        b"O\r": b"\a",
    })
    monkeypatch.setitem(sys.modules, "serial", fake.module)

    grip = LiteGrip("COM5", mst_id=0x18)
    with pytest.raises(ConnectError) as ctx:
        grip.connect()
    message = str(ctx.value)
    assert "can0" in message
    assert "ip link set can0 down" in message
    assert grip.is_connected is False
    assert fake.instances[0].closed is True


@pytest.mark.parametrize("channel,expected", [
    ("COM5", "串口 'COM5' 不可用"),
    ("can0", "CAN 接口 'can0' 不可用"),
])
def test_connect_oserror_message_names_the_backend(monkeypatch, channel,
                                                   expected):
    class Failing:
        mode = CanMode.CAN

        def open(self):
            raise OSError("boom")

        def close(self):
            pass

    monkeypatch.setattr(can_bus, "_make_transport",
                        lambda ch, mode: Failing())
    with pytest.raises(ConnectError) as ctx:
        LiteGripCAN(channel=channel, canfd_mode=False).connect()
    assert expected in str(ctx.value)


# ── 可安装依赖 ───────────────────────────────────────────────────────────

def test_pyproject_declares_serial_optional_dependency():
    pyproject = Path(__file__).resolve().parents[1] / "pyproject.toml"
    text = pyproject.read_text(encoding="utf-8")
    if tomllib is not None:
        data = tomllib.loads(text)
        assert data["project"]["optional-dependencies"]["serial"] == [
            "pyserial>=3.5"]
    else:
        assert re.search(r'^serial\s*=\s*\[\s*"pyserial>=3\.5"\s*\]',
                         text, re.MULTILINE)


# ── 端到端：串口 + 假电机 ─────────────────────────────────────────────────

class _SlcanFirmware:
    """最小 slcan 固件 + DM 电机模型：按收到的 CAN 帧回状态帧。

    握手命令（``C``/``S8``/``O``）由 ``_FakeSerial.reply_for`` 回 ``\r``；
    这里的 ``on_write`` 只处理 ``t...`` 数据帧：
    - 0x7FF 参数读（0x33）回参数应答（CTRL_MODE = 1，即 MIT）；
    - 0x7FF 状态刷新（0xCC）回一帧状态；
    - 0x08 命令帧（0xFC 使能 / 0xFD 失能 / 0xFB / 0xFE）回状态帧；
    - 0x08 MIT 帧解码后用 :class:`FakeMotor` 推进，再回状态帧。
    """

    def __init__(self, motor):
        self.motor = motor
        self.can_id = 0x08
        self.mst_id = 0x18
        self.enabled = False
        self.mit_frames = 0

    def on_write(self, ser, data):
        if not (data.startswith(b"t") and data.endswith(b"\r")):
            return
        body = data[1:-1]
        if len(body) < 4:
            return
        try:
            can_id = int(body[:3], 16)
            dlc = int(body[3:4], 16)
            payload = bytes.fromhex(body[4:].decode("ascii"))
        except ValueError:
            return
        if len(payload) != dlc:
            return

        if can_id == 0x7FF:
            if dlc >= 4 and payload[2] == 0x33:
                rid = payload[3]
                value = 1 if rid == 10 else 0   # CTRL_MODE -> MIT
                self._reply(ser, self.mst_id,
                            bytes([self.can_id, 0, 0x33, rid, value, 0, 0, 0]))
            elif dlc >= 3 and payload[2] == 0xCC:
                self._reply_status(ser)
            return

        if can_id != self.can_id:
            return
        if dlc == 8 and payload[:7] == b"\xff" * 7:
            cmd = payload[7]
            if cmd == 0xFC:
                self.enabled = True
            elif cmd == 0xFD:
                self.enabled = False
            self._reply_status(ser)
            return
        if dlc != 8:
            return

        q = uint_to_float((payload[0] << 8) | payload[1], -12.5, 12.5, 16)
        dq = uint_to_float((payload[2] << 4) | (payload[3] >> 4),
                           -30.0, 30.0, 12)
        kp = uint_to_float(((payload[3] & 0x0F) << 8) | payload[4],
                           0.0, 500.0, 12)
        tau = uint_to_float(((payload[6] & 0x0F) << 8) | payload[7],
                            -10.0, 10.0, 12)
        self.mit_frames += 1
        self.motor.step(q, kp, dq, tau, DT)
        self._reply_status(ser)

    def _reply_status(self, ser):
        m = self.motor
        err = 1 if self.enabled else 0
        q_u = float_to_uint(m.pos, -12.5, 12.5, 16)
        dq_u = float_to_uint(m.vel, -30.0, 30.0, 12)
        tau_u = float_to_uint(m.tau, -10.0, 10.0, 12)
        data = bytes([
            (err << 4) | (self.can_id & 0x0F),
            (q_u >> 8) & 0xFF, q_u & 0xFF,
            (dq_u >> 4) & 0xFF,
            ((dq_u & 0x0F) << 4) | ((tau_u >> 8) & 0x0F),
            tau_u & 0xFF,
            30, 35,
        ])
        self._reply(ser, self.mst_id, data)

    def _reply(self, ser, can_id, data):
        ser.rx.extend(
            f"t{can_id:03X}{len(data):X}{data.hex().upper()}\r".encode("ascii"))


def test_litegrip_over_serial_enable_open_grasp_end_to_end(fake_serial):
    """主用户故事：``LiteGrip`` 走 slcan 串口，从使能到张开、夹取、读状态。"""
    grip = LiteGrip("slcan:COM5", can_id=0x08, mst_id=0x18,
                    canfd_mode=False)
    grip.motion_config = MotionConfig(sleep_fn=lambda _: None,
                                      monotonic_fn=tick_clock(DT))
    try:
        assert grip.connect() is True
        assert grip.load_calibration() is True
        cfg = grip.config
        travel = cfg.pos_closed_rad - cfg.pos_open_rad   # 正装：闭合侧数值大

        start = cfg.pos_open_rad + 0.25 * travel
        object_rad = cfg.pos_open_rad + 0.75 * travel  # 闭合方向上的工件
        motor = FakeMotor(pos=start, block_rad=object_rad,
                          limit_lo=cfg.pos_open_rad,
                          limit_hi=cfg.pos_closed_rad)
        firmware = _SlcanFirmware(motor)
        fake_serial.on_write = firmware.on_write

        enabled = grip.enable(retries=1)
        assert enabled.ok is True, enabled

        opened = grip.open()
        assert opened.ok is True, opened
        assert opened.reached is True, opened
        assert motor.pos == pytest.approx(opened.target_rad, abs=1e-2)

        grasped = grip.grasp(force_n=5.0, hold_s=0.02)
        assert grasped.stalled is True, grasped
        assert grasped.ok is True, grasped
        assert motor.pos == pytest.approx(object_rad, abs=1e-3)
        assert firmware.mit_frames > 0

        # 状态帧经 slcan 回传、解包进 MotorState 和 GripperState。
        assert grip.refresh_status() is True
        state = grip.get_state(wait=True)
        assert state.error_code == 1
        assert state.position_rad == pytest.approx(
            motor.reported_pos(), abs=1e-3)
        assert state.fresh is True
    finally:
        grip.disconnect()
    assert fake_serial.instances[-1].closed is True


# ── 生命周期：失败清理 / 失能帧 / 空口 ────────────────────────────────────

def test_litegrip_connect_bad_motor_type_releases_port_and_allows_retry(
        fake_serial):
    grip = LiteGrip("COM5", mst_id=0x18, motor_type="bad")
    with pytest.raises(ConnectError):
        grip.connect()

    assert grip.is_connected is False
    assert grip._can is None
    first = fake_serial.instances[-1]
    assert first.closed is True
    assert first.writes[-1] == b"C\r"

    # 失败的连接没有把串口/句柄占住：同一通道可以重新连。
    retry = LiteGrip("COM5", mst_id=0x18)
    try:
        assert retry.connect() is True
        assert len(fake_serial.instances) == 2
    finally:
        retry.disconnect()
    assert fake_serial.instances[-1].closed is True


def test_litegrip_connect_non_int_can_id_releases_port(fake_serial):
    grip = LiteGrip("COM5", can_id="0x08", mst_id=None)
    with pytest.raises(ConnectError):
        grip.connect()

    assert grip.is_connected is False
    assert grip._can is None
    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert ser.writes[-1] == b"C\r"


def test_litegrip_connect_keyboard_interrupt_during_detect_releases_port(
        fake_serial, monkeypatch):
    from litegrip.can.controller import MotorController

    def interrupted(self, can_id, timeout_s=0.5):
        raise KeyboardInterrupt()

    monkeypatch.setattr(MotorController, "_detect_mst_id", interrupted)

    grip = LiteGrip("COM5", mst_id=None)
    with pytest.raises(KeyboardInterrupt):
        grip.connect()

    assert grip.is_connected is False
    assert grip._can is None
    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert ser.writes[-1] == b"C\r"


def test_litegripcan_connect_controller_failure_closes_transport(
        fake_serial, monkeypatch):
    class Boom:
        def __init__(self, transport):
            raise RuntimeError("controller init failed")

    monkeypatch.setattr(can_bus, "MotorController", Boom)

    can = LiteGripCAN("COM5")
    with pytest.raises(RuntimeError):
        can.connect()

    assert can._connected is False
    assert can._transport is None
    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert ser.writes[-1] == b"C\r"


def test_litegripcan_disconnect_closes_transport_even_not_connected(fake_serial):
    can = LiteGripCAN("COM5")
    can._transport = SlcanTransport("COM5")
    can._transport.open()
    can._connected = False
    ser = fake_serial.instances[-1]

    can.disconnect()

    assert ser.closed is True
    assert can._transport is None


def test_disconnect_after_enable_only_sends_disable_before_c(fake_serial):
    motor = FakeMotor(pos=0.0)
    firmware = _SlcanFirmware(motor)
    fake_serial.on_write = firmware.on_write
    can = LiteGripCAN("COM5")
    try:
        assert can.connect() is True
        assert can.register_gripper(can_id=0x08, mst_id=0x18) == 0x18
        assert can.enable() is True
        assert firmware.enabled is True
        assert can.is_initialized is False
        ser = fake_serial.instances[-1]
        ser.writes.clear()

        can.disconnect()

        assert firmware.enabled is False
        assert any(w.startswith(b"t0088FFFFFFFFFFFFFFFD")
                   for w in ser.writes), ser.writes
        assert ser.writes[-1] == b"C\r"
    finally:
        can.disconnect()


def test_disconnect_after_clear_fault_sends_disable_before_c(fake_serial):
    motor = FakeMotor(pos=0.0)
    firmware = _SlcanFirmware(motor)
    fake_serial.on_write = firmware.on_write
    can = LiteGripCAN("COM5")
    try:
        assert can.connect() is True
        assert can.register_gripper(can_id=0x08, mst_id=0x18) == 0x18
        assert can.clear_fault() is True
        assert firmware.enabled is True
        ser = fake_serial.instances[-1]
        ser.writes.clear()

        can.disconnect()

        assert firmware.enabled is False
        assert any(w.startswith(b"t0088FFFFFFFFFFFFFFFD")
                   for w in ser.writes), ser.writes
        assert ser.writes[-1] == b"C\r"
    finally:
        can.disconnect()
