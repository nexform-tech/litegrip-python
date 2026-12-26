"""``SlcanTransport`` —— 走 CDC 串口（slcan 协议）的经典 CAN 传输层。

真机上 pyserial 是可选依赖（基础安装仍零依赖），这里把整个 ``serial`` 模块
换成 :class:`FakeSerialModule` 注入 ``sys.modules``，逐字节钉住握手、
``t`` 帧编码/解析、用户态 ID 过滤、drain 和失败不静默的契约。
"""

from __future__ import annotations

import importlib
import sys
import threading
import time
import types

import pytest

import _sdkpath  # noqa: F401
import litegrip.can.slcan as slcan_mod
from litegrip.can import SlcanTransport
from litegrip.can.slcan import SlcanTransport as SlcanTransportDirect
from litegrip.can.transport import CanFrame, CanMode
from litegrip.exceptions import CommError, ConnectError

#: 默认每条握手命令的回包：固件收到就回一个回车（OK），V 回版本串。
DEFAULT_REPLIES = {
    b"V\r": b"V0100\r",
    b"C\r": b"\r",
    b"S8\r": b"\r",
    b"O\r": b"\r",
}


class SerialException(OSError):
    """pyserial ``SerialException`` 的替身（IOError/OSError 子类）。"""


class SerialTimeoutException(SerialException):
    """pyserial ``SerialTimeoutException`` 的替身。"""


class FakeSerial:
    """最小串口替身：只实现 SlcanTransport 会用到的成员。"""

    def __init__(self, owner, *args, **kwargs):
        self.owner = owner
        self.args = args
        self.kwargs = kwargs
        self.rx = bytearray()
        self.writes = []
        self.write_attempts = []
        self.reset_input_calls = 0
        self.flush_calls = 0
        self.closed = False
        self.close_calls = 0
        self.write_error = None
        self.write_errors = []
        self.write_returns = None
        self.chunk_size = None
        self.io_error = None
        self._write_timeout = kwargs.get("write_timeout")
        self.write_timeout_changes = []
        self.write_timeouts = []
        self._line_buf = bytearray(owner.stale_firmware_line)

    # ── pyserial 接口 ──────────────────────────────────────────────────
    @property
    def write_timeout(self):
        return self._write_timeout

    @write_timeout.setter
    def write_timeout(self, value):
        self.write_timeout_changes.append(value)
        self._write_timeout = value

    @property
    def in_waiting(self) -> int:
        if self.io_error is not None:
            raise self.io_error
        return len(self.rx)

    def read(self, size: int = 1) -> bytes:
        if self.io_error is not None:
            raise self.io_error
        if size <= 0:
            return b""
        if self.chunk_size is not None:
            size = min(size, self.chunk_size)
        n = min(size, len(self.rx))
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def write(self, data: bytes) -> int:
        data = bytes(data)
        self.write_attempts.append(data)
        if self.write_error is not None:
            raise self.write_error
        while self.write_errors:
            exc = self.write_errors.pop(0)
            if exc is not None:
                raise exc
        self.writes.append(data)
        self.write_timeouts.append(self.write_timeout)
        # 模拟固件：收到命令就按 owner.replies 把回包塞进 RX。
        self._reply_to_commands(data)
        if self.write_returns is not None:
            return self.write_returns
        return len(data)

    def flush(self) -> None:
        self.flush_calls += 1
        if self.owner.flush_delay:
            time.sleep(self.owner.flush_delay)

    def reset_input_buffer(self) -> None:
        self.reset_input_calls += 1
        if self.owner.reset_error is not None:
            raise self.owner.reset_error
        self.rx.clear()
        if self.owner.stale_after_reset:
            self.rx.extend(self.owner.stale_after_reset)

    def close(self) -> None:
        self.close_calls += 1
        self.closed = True

    # 测试用
    def feed(self, data: bytes) -> None:
        self.rx.extend(data)

    def _reply_to_commands(self, data: bytes) -> None:
        # 固件按行解析：写进来的字节先进入行缓冲，遇 \r 才处理一行。
        self._line_buf.extend(data)
        while True:
            end = self._line_buf.find(b"\r")
            if end < 0:
                return
            cmd = bytes(self._line_buf[:end + 1])
            del self._line_buf[:end + 1]
            if self._is_valid_t_frame(cmd):
                self.owner.executed_frames.append(cmd)
            if cmd in self.owner.replies:
                reply = self.owner.replies[cmd]
                if isinstance(reply, list):
                    reply = reply.pop(0) if reply else b""
                if reply:
                    self.rx.extend(reply)
            elif self.owner.bel_on_unknown and cmd != b"\r":
                # 非空但无法识别的行：固件回 BEL（空行静默）。
                self.rx.extend(b"\a")

    @staticmethod
    def _is_valid_t_frame(cmd: bytes) -> bool:
        if not cmd.startswith(b"t") or not cmd.endswith(b"\r"):
            return False
        body = cmd[1:-1]
        if len(body) < 5:
            return False
        if not all(c in b"0123456789abcdefABCDEF" for c in body[:4]):
            return False
        if not all(c in b"0123456789abcdefABCDEF" for c in body[4:]):
            return False
        dlc = int(body[3:4], 16)
        return dlc <= 8 and len(body) == 5 + 2 * dlc


class FakeSerialModule:
    """可配置的假 ``serial`` 模块，记录构造出来的全部串口实例。"""

    def __init__(self):
        self.instances = []
        self.replies = dict(DEFAULT_REPLIES)
        self.exclusive_type_error = False
        self.create_error = None
        self.reset_error = None
        self.create_attempts = 0
        self.stale_after_reset = b""
        self.executed_frames = []
        self.stale_firmware_line = b""
        self.bel_on_unknown = False
        self.flush_delay = 0.0
        owner = self

        class Serial(FakeSerial):
            def __init__(self, *args, **kwargs):
                owner.create_attempts += 1
                if owner.create_error is not None:
                    raise owner.create_error
                if owner.exclusive_type_error and "exclusive" in kwargs:
                    raise TypeError("unexpected keyword argument 'exclusive'")
                super().__init__(owner, *args, **kwargs)
                owner.instances.append(self)

        module = types.ModuleType("serial")
        module.Serial = Serial
        module.SerialException = SerialException
        module.SerialTimeoutException = SerialTimeoutException
        self.module = module


@pytest.fixture(autouse=True)
def fake_serial(monkeypatch):
    """给每个用例注入假 ``serial``，用例结束后 monkeypatch 自动还原。"""
    fake = FakeSerialModule()
    monkeypatch.setitem(sys.modules, "serial", fake.module)
    return fake


def opened(fake_serial, channel="COM5"):
    transport = SlcanTransport(channel)
    transport.open()
    return transport, fake_serial.instances[-1]


# ── 导入 / 构造 ──────────────────────────────────────────────────────────

def test_module_and_package_export_the_same_class():
    assert SlcanTransport is SlcanTransportDirect


def test_mode_is_always_classic_can():
    assert SlcanTransport("COM5").mode == CanMode.CAN
    # 串口只有经典 CAN；canfd 的拒绝在 Task 2 的接入层做，这里 mode 恒为 CAN。
    assert SlcanTransport("COM5", CanMode.CANFD).mode == CanMode.CAN


def test_channel_strips_the_slcan_prefix_and_defaults_to_closed():
    t = SlcanTransport("slcan:/dev/ttyACM1")
    assert t.channel == "/dev/ttyACM1"
    assert t.is_open is False
    assert SlcanTransport("COM5").channel == "COM5"


def test_missing_pyserial_raises_actionable_import_error(monkeypatch):
    # 阻断懒加载的 ``import serial``；模块导入本身不受影响。
    monkeypatch.setitem(sys.modules, "serial", None)
    assert importlib.import_module("litegrip.can.slcan").SlcanTransport is SlcanTransport

    with pytest.raises(ImportError) as ctx:
        SlcanTransport("COM5")

    message = str(ctx.value)
    assert "pyserial" in message
    assert 'pip install "litegrip-python[serial]"' in message
    assert 'pip install "pyserial>=3.5"' in message


# ── open / 握手 ──────────────────────────────────────────────────────────

def test_open_handshake_writes_commands_in_order_and_accepts_cr(fake_serial):
    t, ser = opened(fake_serial, "slcan:/dev/ttyACM1")

    assert t.is_open is True
    assert ser.args[0] == "/dev/ttyACM1"
    assert ser.kwargs == {
        "baudrate": 115200,
        "timeout": 0,
        "write_timeout": 0.1,
        "exclusive": True,
    }
    assert ser.reset_input_calls == 1
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]


def test_open_retries_without_exclusive_when_platform_rejects_it(fake_serial):
    fake_serial.exclusive_type_error = True

    t = SlcanTransport("COM5")
    t.open()

    assert t.is_open is True
    ser = fake_serial.instances[-1]
    assert "exclusive" not in ser.kwargs
    assert ser.kwargs["baudrate"] == 115200
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]


def test_open_is_idempotent_when_already_open(fake_serial):
    t, ser = opened(fake_serial)
    t.open()
    assert len(fake_serial.instances) == 1
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]


def test_open_bel_on_O_names_can0_occupancy_and_down_hint(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_BUDGET_S", 0.0)
    fake_serial.replies[b"O\r"] = b"\a"

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    message = str(ctx.value)
    assert "can0" in message
    assert "down" in message
    assert t.is_open is False
    ser = fake_serial.instances[-1]
    assert ser.closed is True
    # 失败后不能留下半开状态：send/recv 都要当作未打开。
    assert t.recv() is None
    with pytest.raises(RuntimeError):
        t.send(0x08, b"\x01")


def test_open_discards_stale_frames_before_each_handshake_reply(fake_serial):
    fake_serial.replies = {
        b"V\r": b"V0100\r",
        b"C\r": b"t08A20102\r\r",
        b"S8\r": b"t08A20102\r\r",
        b"O\r": b"t08A20102\r\r",
    }

    t = SlcanTransport("COM5")
    t.open()

    assert t.is_open is True
    ser = fake_serial.instances[-1]
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]
    assert len(ser.rx) == 0  # all stale frames + replies were consumed


def test_open_discards_stale_frame_before_bel_on_O(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_BUDGET_S", 0.0)
    fake_serial.replies[b"O\r"] = b"t08A20102\r\a"

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    message = str(ctx.value)
    assert "can0" in message
    assert "down" in message
    assert t.is_open is False
    assert fake_serial.instances[-1].closed is True


def test_open_handshake_noise_cannot_bypass_deadline(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_HANDSHAKE_TIMEOUT_S", 0.02)
    # 连续没有 CR/BEL 的噪声：必须先撞截止时间，而不是跟着噪声无限循环。
    fake_serial.replies[b"C\r"] = b"x" * 100_000

    started = time.monotonic()
    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()
    elapsed = time.monotonic() - started

    assert "超时" in str(ctx.value)
    assert elapsed < 1.0
    assert t.is_open is False
    assert fake_serial.instances[-1].closed is True


def test_open_handshake_times_out_raises_connect_error(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_HANDSHAKE_TIMEOUT_S", 0.02)
    fake_serial.replies.pop(b"S8\r")

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    message = str(ctx.value)
    assert "超时" in message
    assert "MI_03" in message     # wrong-port hint: arm port is MI_01
    ser = fake_serial.instances[-1]
    assert b"".join(ser.writes) == b"x\rV\rC\rS8\rC\r"
    assert ser.closed is True
    assert t.is_open is False


def test_open_serial_error_becomes_connect_error(fake_serial):
    fake_serial.create_error = SerialException("could not open port COM5")

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    assert "COM5" in str(ctx.value)
    assert t.is_open is False


# ── send ─────────────────────────────────────────────────────────────────

def test_send_encodes_classic_standard_frame_exactly(fake_serial):
    t, ser = opened(fake_serial)
    ser.writes.clear()

    t.send(0x08, b"\x01\x02")
    t.send(0x18, bytes([0xFF, 0x00, 0xAB, 0xCD, 0x12, 0x34, 0x56, 0x78]))
    t.send(0x7FF, b"")

    assert ser.writes == [
        b"t00820102\r",
        b"t0188FF00ABCD12345678\r",
        b"t7FF0\r",
    ]


def test_send_refuses_extended_id_and_long_payload_without_writing(fake_serial):
    t, ser = opened(fake_serial)
    before = len(ser.writes)

    with pytest.raises(ValueError):
        t.send(0x800, b"\x01\x02")
    with pytest.raises(ValueError):
        t.send(-1, b"\x01")
    with pytest.raises(ValueError):
        t.send(0x08, bytes(9))

    assert len(ser.writes) == before


def test_send_before_open_is_refused():
    t = SlcanTransport("COM5")
    with pytest.raises(RuntimeError):
        t.send(0x08, b"\x01\x02")


def test_send_write_timeout_is_a_timeouterror(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_error = SerialTimeoutException("Write timeout")

    with pytest.raises(TimeoutError):
        t.send(0x08, b"\x01\x02")


def test_send_write_failure_is_a_commerror(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_error = SerialException("device disconnected")

    with pytest.raises(CommError):
        t.send(0x08, b"\x01\x02")


def test_send_short_write_is_not_reported_as_success(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_returns = 3

    with pytest.raises(CommError):
        t.send(0x08, b"\x01\x02")


def test_send_multi_repeats_the_frame_and_sleeps(fake_serial, monkeypatch):
    t, ser = opened(fake_serial)
    ser.writes.clear()
    sleeps = []
    monkeypatch.setattr(slcan_mod.time, "sleep", sleeps.append)

    t.send_multi(0x08, b"\x01\x02", count=3, interval_s=0.002)

    assert ser.writes == [b"t00820102\r"] * 3
    assert sleeps == [0.002] * 3


def test_send_honors_timeout_and_restores_open_write_timeout(fake_serial):
    t, ser = opened(fake_serial)
    ser.writes.clear()
    ser.write_timeouts.clear()
    ser.write_timeout_changes.clear()

    t.send(0x08, b"\x01\x02", timeout=0.05)

    assert ser.writes == [b"t00820102\r"]
    assert ser.write_timeouts == [0.05]
    assert ser.write_timeout == 0.1
    assert ser.write_timeout_changes == [0.05, 0.1]


def test_default_send_does_not_reconfigure_write_timeout(fake_serial):
    t, ser = opened(fake_serial)
    ser.writes.clear()
    ser.write_timeouts.clear()
    ser.write_timeout_changes.clear()

    t.send(0x08, b"\x01\x02")

    assert ser.write_timeouts == [0.1]
    assert ser.write_timeout_changes == []
    assert ser.write_timeout == 0.1


# ── recv / 解析 ───────────────────────────────────────────────────────────

def test_recv_parses_standard_frame(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"t08A80102030405060708\r")

    before = time.monotonic()
    frame = t.recv()

    assert isinstance(frame, CanFrame)
    assert frame.can_id == 0x08A
    assert frame.data == bytes([1, 2, 3, 4, 5, 6, 7, 8])
    assert frame.is_extended is False
    assert frame.is_fd is False
    assert frame.timestamp >= before


def test_recv_accepts_lowercase_hex(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"t08a2ff0a\r")

    frame = t.recv()

    assert frame is not None
    assert frame.can_id == 0x08A
    assert frame.data == b"\xff\x0a"


def test_recv_joins_a_frame_split_across_chunks(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"t08A201")
    assert t.recv() is None  # 半帧不能当帧交出，也不能丢

    ser.feed(b"02\r")
    frame = t.recv()
    assert frame is not None
    assert frame.can_id == 0x08A
    assert frame.data == b"\x01\x02"


def test_recv_returns_multiple_available_frames_in_order(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"t08A20102\rt0183AABBCC\r")

    first = t.recv()
    second = t.recv()
    third = t.recv()

    assert (first.can_id, first.data) == (0x08A, b"\x01\x02")
    assert (second.can_id, second.data) == (0x018, b"\xAA\xBB\xCC")
    assert third is None


def test_recv_ignores_noise_and_malformed_lines(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(
        b"\r\x07\r"                 # CR / BEL
        b"C\rS8\rO\r"               # 命令回显
        b"hello\r"                  # 未知行
        b"T08A20001\r"              # 扩展帧格式不支持
        b"r08A2\r"                  # 远程帧不支持
        b"t08A2zzzz\r"              # 非法 hex
        b"t08A201\r"              # DLC 与数据长度不符
        b"t08A9" + b"00" * 9 + b"\r"  # DLC > 8
        b"tFFF20102\r"          # 非标准 ID (> 0x7FF)
        b"t08A20102\r"          # 唯一的合法帧
    )

    frame = t.recv()

    assert frame is not None
    assert frame.can_id == 0x08A
    assert frame.data == b"\x01\x02"


def test_recv_ignores_bel_before_a_frame(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"\x07t08A20102\r")

    frame = t.recv()

    assert frame is not None
    assert frame.data == b"\x01\x02"


def test_recv_resyncs_to_frame_after_garbage_prefix(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"junk-t08A20102\r")

    frame = t.recv()

    assert frame is not None
    assert (frame.can_id, frame.data) == (0x08A, b"\x01\x02")


def test_recv_resyncs_when_a_half_frame_merges_with_the_next_frame(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"t08A2")             # 半帧残留在行缓冲里
    assert t.recv() is None
    ser.feed(b"t01820304\r")      # 下一帧没有前导 CR，直接拼在后面

    frame = t.recv()

    assert frame is not None
    assert (frame.can_id, frame.data) == (0x018, b"\x03\x04")


def test_recv_zero_timeout_returns_none_when_idle(fake_serial):
    t, _ = opened(fake_serial)

    started = time.monotonic()
    assert t.recv(timeout_s=0) is None
    assert time.monotonic() - started < 0.1


def test_recv_waits_up_to_timeout_then_returns_none(fake_serial):
    t, _ = opened(fake_serial)

    started = time.monotonic()
    assert t.recv(timeout_s=0.02) is None
    elapsed = time.monotonic() - started
    assert elapsed >= 0.015


def test_recv_returns_none_when_closed():
    t = SlcanTransport("COM5")
    assert t.recv() is None


def test_a_very_long_garbage_run_does_not_grow_buffer_unbounded(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"x" * 5000)       # 没有终止符的超长垃圾
    assert t.recv() is None
    assert len(t._rx_buf) <= slcan_mod._MAX_LINE

    ser.feed(b"\rt08A20102\r")
    frame = t.recv()
    assert frame is not None
    assert frame.data == b"\x01\x02"


# ── 用户态 ID 过滤 ────────────────────────────────────────────────────────

def test_id_filter_accepts_only_configured_ids(fake_serial):
    t, ser = opened(fake_serial)
    t.set_id_filter({0x18})
    ser.feed(b"t08A20102\rt01820304\r")

    frame = t.recv()

    assert frame is not None
    assert frame.can_id == 0x018
    assert frame.data == b"\x03\x04"


def test_id_filter_none_and_empty_accept_all(fake_serial):
    t, ser = opened(fake_serial)
    t.set_id_filter({0x18})

    t.set_id_filter(None)
    ser.feed(b"t08A20102\r")
    assert t.recv().can_id == 0x08A

    t.set_id_filter(set())
    ser.feed(b"t08A20506\r")
    assert t.recv().can_id == 0x08A


def test_add_id_filter_extends_the_set(fake_serial):
    t, ser = opened(fake_serial)
    t.set_id_filter({0x18})
    t.add_id_filter(0x19)
    ser.feed(b"t01920102\rt08A20304\rt01820506\r")

    first = t.recv()
    second = t.recv()

    assert (first.can_id, first.data) == (0x019, b"\x01\x02")
    assert (second.can_id, second.data) == (0x018, b"\x05\x06")


def test_id_filter_set_before_open_is_kept(fake_serial):
    t = SlcanTransport("COM5")
    t.set_id_filter({0x18})
    t.open()
    ser = fake_serial.instances[-1]
    ser.feed(b"t08A20102\rt01820304\r")

    frame = t.recv()
    assert frame is not None
    assert frame.can_id == 0x018


# ── drain / close ─────────────────────────────────────────────────────────

def test_drain_discards_pending_frames_and_partial_line(fake_serial):
    t, ser = opened(fake_serial)
    # 先把半帧读进内部行缓冲 _rx_buf；再留一条完整帧在串口待读区。
    ser.feed(b"t08A2")
    assert t.recv() is None
    assert bytes(t._rx_buf) == b"t08A2"
    ser.feed(b"t08A20304\r")

    t.drain()
    assert t._rx_buf == bytearray()
    assert len(ser.rx) == 0

    ser.feed(b"t0182AABB\r")
    frame = t.recv()
    assert frame is not None
    assert (frame.can_id, frame.data) == (0x018, b"\xAA\xBB")


def test_close_sends_C_and_closes_handle(fake_serial):
    t, ser = opened(fake_serial)
    ser.writes.clear()

    t.close()

    assert ser.writes == [b"C\r"]
    assert ser.closed is True
    assert t.is_open is False
    assert t.recv() is None
    with pytest.raises(RuntimeError):
        t.send(0x08, b"\x01")


def test_close_consumes_stale_line_and_C_ack_before_closing(fake_serial):
    t, ser = opened(fake_serial)
    ser.feed(b"t08A20102\r")  # 升级前遗留的旧帧回包

    t.close()

    assert ser.writes[-1] == b"C\r"
    assert len(ser.rx) == 0     # 旧帧与 C 的 ack 都被有界读掉
    assert ser.closed is True
    assert t.is_open is False


def test_close_still_closes_when_sending_C_fails(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_error = SerialException("gone")

    t.close()  # 不抛异常

    assert ser.closed is True
    assert t.is_open is False


def test_close_before_open_is_a_noop(fake_serial):
    t = SlcanTransport("COM5")
    t.close()
    assert fake_serial.instances == []
    assert t.is_open is False


# ── 生命周期 / 握手鲁棒性 ────────────────────────────────────────────────

def test_is_serial_channel_rejects_trailing_newline_and_resolve_strips_ws():
    assert slcan_mod.is_serial_channel("COM5\n") is False
    assert slcan_mod.is_serial_channel("/dev/ttyACM1\n") is False
    assert slcan_mod.resolve_serial_port("slcan:COM5 ") == "COM5"
    assert slcan_mod.resolve_serial_port("  /dev/ttyACM1  ") == "/dev/ttyACM1"


def test_open_ignores_stale_bare_cr_and_bel_during_v_sync(fake_serial):
    fake_serial.stale_after_reset = b"\r\a"

    t, ser = opened(fake_serial)

    assert t.is_open is True
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]
    assert len(ser.rx) == 0


def test_open_stale_device_ack_cannot_hide_bel_on_O(fake_serial, monkeypatch):
    """设备 FIFO 里遗留的 ACK 不能让 O 的 BEL 被错位吞掉。"""
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_BUDGET_S", 0.0)
    fake_serial.stale_after_reset = b"\r"
    fake_serial.replies[b"O\r"] = b"\a"

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    assert "can0" in str(ctx.value)
    assert t.is_open is False
    ser = fake_serial.instances[-1]
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r", b"C\r"]
    assert ser.closed is True


def test_open_clears_stale_partial_firmware_line_with_invalidating_cr(fake_serial):
    fake_serial.stale_firmware_line = b"t008201"
    fake_serial.bel_on_unknown = True

    t, ser = opened(fake_serial)

    assert t.is_open is True
    assert ser.writes[0] == b"x\r"
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]
    assert len(ser.rx) == 0
    assert fake_serial.executed_frames == []


def test_open_does_not_execute_stale_complete_unterminated_frame(fake_serial):
    """A complete frame missing only CR must not execute when open syncs."""
    fake_serial.stale_firmware_line = b"t0088FFFFFFFFFFFFFFFD"
    fake_serial.bel_on_unknown = True

    t, ser = opened(fake_serial)

    assert t.is_open is True
    assert ser.writes[0] == b"x\r"
    assert fake_serial.executed_frames == [], fake_serial.executed_frames


def test_open_v_timeout_raises_connect_error_and_releases(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_HANDSHAKE_TIMEOUT_S", 0.02)
    fake_serial.replies.pop(b"V\r")

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    assert "V" in str(ctx.value)
    assert "超时" in str(ctx.value)
    ser = fake_serial.instances[-1]
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"V\r", b"C\r"]
    assert ser.closed is True
    assert t.is_open is False


def test_open_v_bel_only_is_bounded_connect_error(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_HANDSHAKE_TIMEOUT_S", 0.02)
    fake_serial.replies[b"V\r"] = b"\a"

    started = time.monotonic()
    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError):
        t.open()

    assert time.monotonic() - started < 1.0
    assert fake_serial.instances[-1].closed is True
    assert t.is_open is False


def test_open_failure_after_o_best_effort_sends_c(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_HANDSHAKE_TIMEOUT_S", 0.02)
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_BUDGET_S", 0.0)
    fake_serial.replies.pop(b"O\r")

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError):
        t.open()

    ser = fake_serial.instances[-1]
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r", b"C\r"]
    assert ser.closed is True
    assert t.is_open is False


def test_open_keyboard_interrupt_during_handshake_closes_and_releases(
        fake_serial, monkeypatch):
    t = SlcanTransport("COM5")

    def interrupted():
        raise KeyboardInterrupt()

    monkeypatch.setattr(t, "_handshake", interrupted)

    with pytest.raises(KeyboardInterrupt):
        t.open()

    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert b"C\r" in ser.writes
    assert t._ser is None
    assert t.is_open is False


def test_open_keyboard_interrupt_during_reset_closes_handle(fake_serial):
    fake_serial.reset_error = KeyboardInterrupt()

    t = SlcanTransport("COM5")
    with pytest.raises(KeyboardInterrupt):
        t.open()

    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert ser.writes == []
    assert t._ser is None
    assert t.is_open is False


def test_open_reset_input_buffer_error_becomes_connect_error(fake_serial):
    fake_serial.reset_error = SerialException("reset failed")

    t = SlcanTransport("COM5")
    with pytest.raises(ConnectError) as ctx:
        t.open()

    assert "COM5" in str(ctx.value)
    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert ser.writes == []
    assert t._ser is None


def test_open_non_exclusive_type_error_is_not_retried_and_wrapped(fake_serial):
    fake_serial.create_error = TypeError("boom")

    with pytest.raises(ConnectError):
        SlcanTransport("COM5").open()

    assert fake_serial.create_attempts == 1


def test_open_value_error_is_wrapped_as_connect_error(fake_serial):
    fake_serial.create_error = ValueError("embedded null byte")

    with pytest.raises(ConnectError):
        SlcanTransport("COM5").open()

    assert fake_serial.create_attempts == 1


def test_close_does_not_flush_and_stays_bounded(fake_serial):
    t, ser = opened(fake_serial)
    ser.flush_delay = 1.0
    ser.flush_calls = 0

    started = time.monotonic()
    t.close()
    elapsed = time.monotonic() - started

    assert elapsed < 0.4
    assert ser.flush_calls == 0
    assert ser.writes[-1] == b"C\r"
    assert ser.closed is True
    assert t.is_open is False


def test_close_ack_wait_is_bounded(fake_serial):
    t, ser = opened(fake_serial)
    fake_serial.replies.pop(b"C\r")

    started = time.monotonic()
    t.close()
    elapsed = time.monotonic() - started

    assert 0.05 <= elapsed < 0.5
    assert ser.closed is True
    assert t.is_open is False


# ── send 校验 / 超时 / 部分写重同步 ──────────────────────────────────────

@pytest.mark.parametrize("can_id", [True, False, 8.9, "8", None])
def test_send_rejects_non_int_id(fake_serial, can_id):
    t, ser = opened(fake_serial)
    ser.write_attempts.clear()

    with pytest.raises(ValueError):
        t.send(can_id, b"\x01")

    assert ser.write_attempts == []


@pytest.mark.parametrize("data", [4, [1, 2], "ab", None])
def test_send_rejects_non_bytes_like_data(fake_serial, data):
    t, ser = opened(fake_serial)
    ser.write_attempts.clear()

    with pytest.raises(ValueError):
        t.send(0x08, data)

    assert ser.write_attempts == []


def test_send_accepts_bytearray_and_memoryview(fake_serial):
    t, ser = opened(fake_serial)
    ser.writes.clear()

    t.send(0x08, bytearray(b"\x01\x02"))
    t.send(0x08, memoryview(b"\x03\x04"))

    assert ser.writes == [b"t00820102\r", b"t00820304\r"]


@pytest.mark.parametrize("timeout", [float("nan"), float("inf"), float("-inf")])
def test_send_rejects_non_finite_timeout(fake_serial, timeout):
    t, ser = opened(fake_serial)
    ser.write_attempts.clear()

    with pytest.raises(ValueError):
        t.send(0x08, b"\x01", timeout=timeout)

    assert ser.write_attempts == []


@pytest.mark.parametrize("timeout", [0, 0.0, -1.0])
def test_send_non_positive_timeout_becomes_tiny_positive_bound(
        fake_serial, timeout):
    t, ser = opened(fake_serial)
    ser.write_timeouts.clear()

    t.send(0x08, b"\x01", timeout=timeout)

    assert ser.write_timeouts[-1] == slcan_mod._MIN_WRITE_TIMEOUT_S
    assert ser.write_timeout == 0.1


def test_send_timeout_resyncs_partial_line_with_invalidating_line(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_attempts.clear()
    ser.writes.clear()
    ser.write_errors = [SerialTimeoutException("Write timeout"), None]

    with pytest.raises(TimeoutError) as ctx:
        t.send(0x08, b"\x01\x02")

    assert "部分" in str(ctx.value)
    assert ser.write_attempts == [b"t00820102\r", b"x\r"]
    assert ser.writes == [b"x\r"]
    assert ser.write_timeout == 0.1


def test_send_short_write_resyncs_and_reports_partial(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_attempts.clear()
    ser.writes.clear()
    ser.write_returns = 3

    with pytest.raises(CommError) as ctx:
        t.send(0x08, b"\x01\x02")

    assert "部分" in str(ctx.value)
    assert ser.write_attempts == [b"t00820102\r", b"x\r"]
    assert ser.writes == [b"t00820102\r", b"x\r"]


# ── recv 读错误 / 无限等待 / 并发 ─────────────────────────────────────────

def test_recv_surfaces_serial_read_io_error_as_commerror(fake_serial):
    t, ser = opened(fake_serial)
    ser.io_error = SerialException("device unplugged")

    with pytest.raises(CommError) as ctx:
        t.recv()

    assert "读取失败" in str(ctx.value)
    assert "unplugged" in str(ctx.value)

    # 恢复后（例如下一次调用）可以继续读。
    ser.io_error = None
    ser.feed(b"t08A20102\r")
    frame = t.recv()
    assert frame is not None
    assert frame.data == b"\x01\x02"


def test_recv_none_timeout_waits_for_a_frame(fake_serial):
    t, ser = opened(fake_serial)
    result = []

    def feed_later():
        time.sleep(0.03)
        ser.feed(b"t08A20102\r")

    th = threading.Thread(target=feed_later)
    th.start()
    try:
        result.append(t.recv(timeout_s=None))
    finally:
        th.join(1.0)

    assert result[0] is not None
    assert result[0].data == b"\x01\x02"


def test_concurrent_recv_delivers_each_frame_once(fake_serial):
    t, ser = opened(fake_serial)
    ids = list(range(0x100, 0x114))
    ser.feed(b"".join(f"t{i:03X}20102\r".encode() for i in ids))
    got = []
    got_lock = threading.Lock()

    def reader():
        while True:
            frame = t.recv(timeout_s=0.0)
            if frame is None:
                return
            with got_lock:
                got.append(frame.can_id)

    threads = [threading.Thread(target=reader) for _ in range(2)]
    for th in threads:
        th.start()
    for th in threads:
        th.join(2.0)

    assert sorted(got) == ids


def test_concurrent_sends_serialize_and_restore_write_timeout(fake_serial):
    t, ser = opened(fake_serial)
    ser.writes.clear()
    ser.write_timeouts.clear()
    entered_first = threading.Event()
    release_first = threading.Event()
    orig_write = ser.write

    def gated_write(data):
        if not entered_first.is_set():
            entered_first.set()
            release_first.wait(1.0)
        return orig_write(data)

    ser.write = gated_write
    errors = []

    def send_a():
        try:
            t.send(0x08, b"\x01", timeout=0.05)
        except Exception as exc:  # pragma: no cover - reported below
            errors.append(exc)

    def send_b():
        try:
            t.send(0x09, b"\x02", timeout=0.30)
        except Exception as exc:  # pragma: no cover - reported below
            errors.append(exc)

    th1 = threading.Thread(target=send_a)
    th2 = threading.Thread(target=send_b)
    th1.start()
    assert entered_first.wait(1.0)
    th2.start()
    time.sleep(0.05)
    assert th2.is_alive(), "第二个 send 没有等待 TX 锁"
    release_first.set()
    th1.join(2.0)
    th2.join(2.0)

    assert errors == []
    assert ser.writes == [b"t008101\r", b"t009102\r"]
    assert ser.write_timeouts == [0.05, 0.30]
    assert ser.write_timeout == 0.1


def test_close_keyboard_interrupt_still_closes_handle_and_clears_state(
        fake_serial):
    t, ser = opened(fake_serial)
    ser.write_error = KeyboardInterrupt()

    with pytest.raises(KeyboardInterrupt):
        t.close()

    assert ser.closed is True
    assert t.is_open is False
    assert t._ser is None


# ── 二次审计回归：握手恢复 / 超时 / 生命周期 / 校验 ─────────────────────

def test_open_recovers_when_firmware_tx_ring_full_dropped_first_v(fake_serial, monkeypatch):
    """满 ring 时首个 V 应答被固件丢弃；C 清 ring 后重试 V 成功。"""
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_BUDGET_S", 0.2)
    fake_serial.replies = {
        b"V\r": [b"", b"V0100\r"],
        b"C\r": b"\r",
        b"S8\r": b"\r",
        b"O\r": b"\r",
    }
    t, ser = opened(fake_serial)
    assert t.is_open is True
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"V\r", b"S8\r", b"O\r"]


def test_open_stale_v_with_real_firmware_bel_on_x_succeeds(fake_serial):
    fake_serial.stale_after_reset = b"V0100\r"
    fake_serial.bel_on_unknown = True
    t, ser = opened(fake_serial)
    assert t.is_open is True
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r"]


def test_open_retries_o_bel_within_budget(fake_serial, monkeypatch):
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_BUDGET_S", 0.5)
    monkeypatch.setattr(slcan_mod, "_O_BEL_RETRY_INTERVAL_S", 0.01)
    fake_serial.replies[b"O\r"] = [b"\a", b"\r"]
    t, ser = opened(fake_serial)
    assert t.is_open is True
    assert ser.writes == [b"x\r", b"V\r", b"C\r", b"S8\r", b"O\r", b"O\r"]


def test_send_non_positive_timeout_uses_millisecond_scale_bound(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_timeouts.clear()
    t.send(0x08, b"\x01", timeout=0)
    assert slcan_mod._MIN_WRITE_TIMEOUT_S >= 0.001
    assert ser.write_timeouts[-1] == slcan_mod._MIN_WRITE_TIMEOUT_S


@pytest.mark.parametrize("bad", [10 ** 400, "1", True, float("nan")])
def test_send_and_recv_reject_invalid_timeouts(fake_serial, bad):
    t, ser = opened(fake_serial)
    with pytest.raises(ValueError):
        t.send(0x08, b"\x01", timeout=bad)
    with pytest.raises(ValueError):
        t.recv(bad)


def test_send_rejects_absurd_finite_write_timeout(fake_serial):
    t, _ser = opened(fake_serial)
    with pytest.raises(ValueError):
        t.send(0x08, b"\x01", timeout=1e12)


def test_write_timeout_setter_failure_restores_previous(fake_serial):
    t, ser = opened(fake_serial)
    original = ser._write_timeout
    real_write = ser.write

    def set_then_fail(value):
        raise SerialException("reconfigure failed")

    type(ser).write_timeout = property(
        lambda self: self._write_timeout,
        lambda self, value: setattr(self, "_write_timeout", value) or set_then_fail(value))
    try:
        t.send(0x08, b"\x01", timeout=0.05)
        assert ser.write_timeout == original
    finally:
        type(ser).write_timeout = property(
            lambda self: self._write_timeout,
            lambda self, value: (setattr(self, "_write_timeout", value),
                                 self.write_timeout_changes.append(value)))


def test_base_exception_during_write_invalidates_partial_line(fake_serial):
    t, ser = opened(fake_serial)
    ser.write_attempts.clear(); ser.writes.clear()
    ser.write_errors = [KeyboardInterrupt()]
    with pytest.raises(KeyboardInterrupt):
        t.send(0x08, b"\x01\x02")
    assert ser.write_attempts == [b"t00820102\r", b"x\r"]


def test_concurrent_close_waits_for_open_then_releases_owner(fake_serial):
    t = SlcanTransport("COM5")
    started = threading.Event()
    release = threading.Event()
    real_handshake = t._handshake

    def slow_handshake():
        real_handshake()
        started.set()
        release.wait(1.0)

    t._handshake = slow_handshake
    errs = []
    th = threading.Thread(target=lambda: _capture_open(t, errs))
    th.start()
    assert started.wait(1.0)
    closer = threading.Thread(target=t.close)
    closer.start()
    time.sleep(0.02)
    release.set()
    th.join(1.0); closer.join(1.0)
    assert errs == []
    assert t.is_open is False
    assert t._ser is None
    ser = fake_serial.instances[-1]
    assert ser.closed is True
    assert ser.writes[-1] == b"C\r"


def _capture_open(t, errs):
    try:
        t.open()
    except BaseException as e:  # pragma: no cover - diagnostic
        errs.append(e)


def test_serial_channel_ignores_surrounding_spaces_but_rejects_newline():
    assert slcan_mod.is_serial_channel("  COM5  ") is True
    assert slcan_mod.is_serial_channel(" slcan: /dev/ttyACM1 ") is True
    assert slcan_mod.is_serial_channel("COM5\n") is False
