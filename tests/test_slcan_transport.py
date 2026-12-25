"""``SlcanTransport`` —— 走 CDC 串口（slcan 协议）的经典 CAN 传输层。

真机上 pyserial 是可选依赖（基础安装仍零依赖），这里把整个 ``serial`` 模块
换成 :class:`FakeSerialModule` 注入 ``sys.modules``，逐字节钉住握手、
``t`` 帧编码/解析、用户态 ID 过滤、drain 和失败不静默的契约。
"""

from __future__ import annotations

import importlib
import sys
import time
import types

import pytest

import _sdkpath  # noqa: F401
import litegrip.can.slcan as slcan_mod
from litegrip.can import SlcanTransport
from litegrip.can.slcan import SlcanTransport as SlcanTransportDirect
from litegrip.can.transport import CanFrame, CanMode
from litegrip.exceptions import CommError, ConnectError

#: 默认每条握手命令的回包：固件收到就回一个回车（OK）。
DEFAULT_REPLIES = {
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
        self.reset_input_calls = 0
        self.flush_calls = 0
        self.closed = False
        self.close_calls = 0
        self.write_error = None
        self.write_returns = None
        self.chunk_size = None
        self.write_timeout = kwargs.get("write_timeout")
        self.write_timeouts = []

    # ── pyserial 接口 ──────────────────────────────────────────────────
    @property
    def in_waiting(self) -> int:
        return len(self.rx)

    def read(self, size: int = 1) -> bytes:
        if size <= 0:
            return b""
        if self.chunk_size is not None:
            size = min(size, self.chunk_size)
        n = min(size, len(self.rx))
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def write(self, data: bytes) -> int:
        if self.write_error is not None:
            raise self.write_error
        data = bytes(data)
        self.writes.append(data)
        self.write_timeouts.append(self.write_timeout)
        # 模拟固件：收到命令就按 owner.replies 把回包塞进 RX。
        self._reply_to_commands(data)
        if self.write_returns is not None:
            return self.write_returns
        return len(data)

    def flush(self) -> None:
        self.flush_calls += 1

    def reset_input_buffer(self) -> None:
        self.reset_input_calls += 1
        self.rx.clear()

    def close(self) -> None:
        self.close_calls += 1
        self.closed = True

    # 测试用
    def feed(self, data: bytes) -> None:
        self.rx.extend(data)

    def _reply_to_commands(self, data: bytes) -> None:
        # 支持一条 write 里拼多条命令（C\rS8\rO\r）或单条命令。
        pos = 0
        while True:
            end = data.find(b"\r", pos)
            if end < 0:
                return
            cmd = data[pos:end + 1]
            pos = end + 1
            if cmd in self.owner.replies:
                reply = self.owner.replies[cmd]
                if reply:
                    self.rx.extend(reply)


class FakeSerialModule:
    """可配置的假 ``serial`` 模块，记录构造出来的全部串口实例。"""

    def __init__(self):
        self.instances = []
        self.replies = dict(DEFAULT_REPLIES)
        self.exclusive_type_error = False
        self.create_error = None
        owner = self

        class Serial(FakeSerial):
            def __init__(self, *args, **kwargs):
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
        "write_timeout": 0.5,
        "exclusive": True,
    }
    assert ser.reset_input_calls == 1
    assert ser.writes == [b"C\r", b"S8\r", b"O\r"]


def test_open_retries_without_exclusive_when_platform_rejects_it(fake_serial):
    fake_serial.exclusive_type_error = True

    t = SlcanTransport("COM5")
    t.open()

    assert t.is_open is True
    ser = fake_serial.instances[-1]
    assert "exclusive" not in ser.kwargs
    assert ser.kwargs["baudrate"] == 115200
    assert ser.writes == [b"C\r", b"S8\r", b"O\r"]


def test_open_is_idempotent_when_already_open(fake_serial):
    t, ser = opened(fake_serial)
    t.open()
    assert len(fake_serial.instances) == 1
    assert ser.writes == [b"C\r", b"S8\r", b"O\r"]


def test_open_bel_on_O_names_can0_occupancy_and_down_hint(fake_serial):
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
        b"C\r": b"t08A20102\r\r",
        b"S8\r": b"t08A20102\r\r",
        b"O\r": b"t08A20102\r\r",
    }

    t = SlcanTransport("COM5")
    t.open()

    assert t.is_open is True
    ser = fake_serial.instances[-1]
    assert ser.writes == [b"C\r", b"S8\r", b"O\r"]
    assert len(ser.rx) == 0  # all stale frames + replies were consumed


def test_open_discards_stale_frame_before_bel_on_O(fake_serial):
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
    assert b"".join(fake_serial.instances[-1].writes) == b"C\rS8\r"
    assert fake_serial.instances[-1].closed is True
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

    t.send(0x08, b"\x01\x02", timeout=0.05)

    assert ser.writes == [b"t00820102\r"]
    assert ser.write_timeouts == [0.05]
    assert ser.write_timeout == 0.5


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
