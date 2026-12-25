"""SLCAN (serial CAN) transport — classic CAN standard frames over a CDC serial port.

Same duck-typed interface as :class:`~litegrip.can.transport.CanTransport`, but
speaks the ``slcan`` ASCII protocol over a serial port so no gs_usb/libusb or
kernel slcan driver is needed (Linux and Windows 10/11).

``pyserial`` is an optional dependency, imported lazily when a
:class:`SlcanTransport` is constructed — importing ``litegrip.can`` (and the
``can0`` SocketCAN path) stays dependency-free.
"""

from __future__ import annotations

import logging
import math
import re
import threading
import time
from typing import Optional

from .transport import CAN_SFF_MASK, CanFrame, CanMode
from ..exceptions import CommError, ConnectError

log = logging.getLogger("litegrip.can.slcan")

#: Max wait for each handshake command's reply (seconds).
_HANDSHAKE_TIMEOUT_S = 0.3
#: Recovery budget for the first version probe when the device is busy (0x25
#: flash save stalls CPU/ISR ~1.9 s) or a crashed session left the TX ring full.
_RECOVERY_TIMEOUT_S = 2.2
#: Total budget for retrying `O` while firmware is still booting or saving.
_O_BEL_RETRY_BUDGET_S = 2.5
_O_BEL_RETRY_INTERVAL_S = 0.15
#: Handshake commands after version sync (the channel is cleared before them).
_HANDSHAKE_COMMANDS = (b"S8\r", b"O\r")
#: A complete ``t`` frame is at most 1 + 3 + 1 + 16 = 21 bytes; keep some slack
#: so an unterminated garbage run cannot grow the RX buffer without bound.
_MAX_LINE = 64
#: Poll interval while waiting for serial bytes (no ``select`` — Windows COM
#: handles do not support it).
_READ_POLL_S = 0.001
#: Single bounded write timeout set at open (also the default ``send`` bound),
#: so normal frames do not reconfigure the pyserial port twice per send.
_DEFAULT_WRITE_TIMEOUT_S = 0.1
#: Non-positive caller timeouts are mapped to this small positive bound: pyserial
#: treats 0 as non-blocking (a full buffer can spin forever), and its POSIX
#: write path checks elapsed time *after* the bytes were written, so a ~1 µs
#: bound falsely times out complete frames.  5 ms is safely above scheduling
#: jitter while still bounded.
_MIN_WRITE_TIMEOUT_S = 0.005
#: Upper bound for a caller-supplied write timeout (keeps close() bounded and
#: avoids overflow in pyserial's Windows COMMTIMEOUTS millisecond conversion).
_MAX_WRITE_TIMEOUT_S = 300.0
#: Short bound for cleanup writes (invalidating x\r / release C on a failed open).
_CLEANUP_WRITE_TIMEOUT_S = 0.05
#: Best-effort bounded wait for the ``C`` ack when closing.
_CLOSE_ACK_TIMEOUT_S = 0.1
#: Firmware version reply to ``V`` (``Vhhss``, see User/slcan.c).
_VERSION_RE = re.compile(rb"^V[0-9A-Fa-f]{4}\Z")

_HEX_DIGITS = frozenset(b"0123456789abcdefABCDEF")


def _import_serial():
    """Lazily import pyserial, with an actionable message when it is missing."""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise ImportError(
            "SlcanTransport 需要 pyserial，但当前环境未安装。"
            '请运行: pip install "litegrip-python[serial]"'
            '（或 pip install "pyserial>=3.5"）'
        ) from exc
    return serial


#: Serial port channel forms: POSIX device paths, Windows ``COMx`` and the
#: ``\\\\.\\COMx`` device path.  The ``slcan:`` prefix is handled separately.
_SERIAL_PORT_RE = re.compile(
    r"^(?:/dev/.+|COM\d+|\\\\\.\\COM\d+)\Z", re.IGNORECASE)
_SLCAN_PREFIX = "slcan:"


def _has_slcan_prefix(channel: str) -> bool:
    """Case-insensitive ``slcan:`` prefix test (Windows port names ignore case)."""
    return channel[:len(_SLCAN_PREFIX)].lower() == _SLCAN_PREFIX


def is_serial_channel(channel: str) -> bool:
    """True when *channel* names a serial (slcan) port rather than SocketCAN.

    ``slcan:`` prefixed strings, ``/dev/...`` device paths, ``COMx`` and the
    Windows ``\\\\.\\COMx`` device path select :class:`SlcanTransport`; anything
    else (``can0``, ``vcan0``) stays on SocketCAN.
    """
    if not isinstance(channel, str):
        return False
    # Keep rejecting embedded/trailing control newlines, but treat surrounding
    # spaces/tabs the same way resolve_serial_port()/calibration keys do.
    if "\n" in channel or "\r" in channel:
        return False
    text = channel.strip(" \t")
    if _has_slcan_prefix(text):
        return True
    return _SERIAL_PORT_RE.match(text) is not None


def resolve_serial_port(channel: str) -> str:
    """Return the port name for *channel*, stripping a leading ``slcan:``.

    Raises:
        ValueError: the stripped port name is empty (e.g. ``"slcan:"``).
    """
    port = channel[len(_SLCAN_PREFIX):] if _has_slcan_prefix(channel) else channel
    port = port.strip()
    if not port:
        raise ValueError(
            f"串口通道 {channel!r} 缺少端口名"
            "（例如 'slcan:/dev/ttyACM1' 或 'COM5'）"
        )
    return port


class SlcanTransport:
    """SLCAN transport — classic CAN standard frames over a serial port.

    Usage::

        transport = SlcanTransport("/dev/ttyACM1")   # or "COM5" / "slcan:..."
        transport.open()
        transport.send(0x08, b"\\x01\\x02")
        frame = transport.recv(timeout_s=0.1)
        transport.close()

    Only classic CAN standard frames (11-bit ID, DLC <= 8) are supported.
    ``mode`` is accepted for interface parity with ``CanTransport`` and is
    always :attr:`CanMode.CAN`; refusing CAN FD on a serial channel is done by
    the caller that chooses the backend.
    """

    def __init__(self, channel: str, mode: CanMode = CanMode.CAN):
        self._channel = resolve_serial_port(channel)
        # Serial slcan is classic CAN only; mode is constant regardless of the
        # argument (CAN FD requests are rejected by the backend selector).
        self._mode = CanMode.CAN
        self._serial_mod = _import_serial()
        self._ser = None
        self._is_open = False
        # Partial SLCAN line / unparsed serial bytes carried between recv()s.
        self._rx_buf = bytearray()
        # TX lock serializes write_timeout mutation + write + restore and
        # close's C write; RX lock serializes _rx_buf pump/pop.  Locks are
        # never held across sleep loops, so E-stop writes stay responsive.
        # Lifecycle lock serializes open()/close()/drain(); lock order is
        # life -> tx -> rx (recv/send take only rx or tx).
        self._life_lock = threading.RLock()
        self._tx_lock = threading.Lock()
        self._rx_lock = threading.Lock()
        # Last serial read I/O error seen by the pump; surfaced from recv().
        self._io_error: Optional[BaseException] = None
        # User-space ID filter: empty = accept all (same semantics as the
        # SocketCAN filter in CanTransport).
        self._accept_ids: set[int] = set()

    # ── properties ──────────────────────────────────────────────────────

    @property
    def channel(self) -> str:
        return self._channel

    @property
    def mode(self) -> CanMode:
        return self._mode

    @property
    def is_open(self) -> bool:
        return self._is_open

    # ── open / close ────────────────────────────────────────────────────

    def _open_serial(self, serial_mod, port: str):
        kwargs = dict(baudrate=115200, timeout=0,
                      write_timeout=_DEFAULT_WRITE_TIMEOUT_S)
        try:
            return serial_mod.Serial(port, exclusive=True, **kwargs)
        except TypeError as exc:
            # Only retry when the platform / older pyserial simply does not
            # know the `exclusive` keyword; a real TypeError elsewhere must
            # not trigger a second open attempt.
            if "exclusive" not in str(exc):
                raise ConnectError(f"无法打开串口 '{port}': {exc}") from exc
            try:
                return serial_mod.Serial(port, **kwargs)
            except (OSError, ValueError, TypeError) as exc2:
                raise ConnectError(f"无法打开串口 '{port}': {exc2}") from exc2
        except (OSError, ValueError) as exc:
            raise ConnectError(f"无法打开串口 '{port}': {exc}") from exc

    def open(self) -> None:
        """Open the serial port and run the slcan handshake.

        The handshake invalidates a partial firmware line (``x\\r``), synchronizes
        on the ``V`` version reply (``Vhhss``), clears the channel/ring with
        ``C`` and then opens at 1 Mbps (``S8``/``O``).  If the first ``V`` is
        lost because the previous session filled the TX ring or firmware is
        busy saving parameters, it recovers via ``C`` and one fresh ``V`` probe.
        ``O`` is retried for a bounded window while firmware boots / saves.

        Raises:
            ConnectError: the port could not be opened, a handshake command
                timed out, or the firmware rejected it with BEL (e.g. ``O``
                while ``can0`` is occupied or firmware is still booting).
        """
        with self._life_lock:
            if self._is_open:
                return

            port = self._channel
            ser = self._open_serial(self._serial_mod, port)

            self._ser = ser
            handshake_started = False
            try:
                try:
                    ser.reset_input_buffer()
                except (OSError, ValueError) as exc:
                    raise ConnectError(
                        f"无法初始化串口 '{port}': {exc}") from exc
                with self._rx_lock:
                    self._rx_buf.clear()
                self._io_error = None
                handshake_started = True
                self._handshake()
            except BaseException:
                # Any failure (including Ctrl-C / SystemExit) must release the
                # handle and, if we may have sent O, best-effort release the bus.
                try:
                    if handshake_started:
                        with self._tx_lock:
                            self._best_effort_release(ser)
                finally:
                    try:
                        ser.close()
                    except Exception:
                        pass
                    with self._rx_lock:
                        self._rx_buf.clear()
                    self._ser = None
                    self._is_open = False
                    self._io_error = None
                raise

            self._is_open = True
            log.info("slcan transport opened on %s (mode=CAN)", self._channel)

    def _best_effort_release(self, ser) -> None:
        """One short bounded ``C\\r`` so a failed open does not leave the bus owned."""
        try:
            self._write_serial(ser, b"C\r",
                               write_timeout=_CLEANUP_WRITE_TIMEOUT_S,
                               resync_on_error=False)
        except Exception as exc:
            log.debug("slcan open cleanup: 释放总线失败（%s）: %s",
                      self._channel, exc)

    def _write_handshake(self, data: bytes, what: str) -> None:
        try:
            self._write_raw(data)
        except (TimeoutError, CommError) as exc:
            raise ConnectError(
                f"slcan 握手失败：向 {self._channel} 发送{what}失败: {exc}"
            ) from exc

    def _handshake(self) -> None:
        timeout_s = _HANDSHAKE_TIMEOUT_S
        # A previous crashed session may have left a partial line in the
        # firmware's 64 B line buffer; send an invalidating byte + CR so a
        # complete-but-unterminated stale `t...` frame cannot be executed by
        # the firmware when the CR terminates it.
        self._write_handshake(b"x\r", "同步失效行")

        # Synchronize on a distinctive reply first, so a stale device-FIFO ACK
        # cannot shift replies and hide an O BEL (can0 occupied).
        self._write_handshake(b"V\r", " b'V\\r' ")
        channel_cleared = False
        if not self._wait_for_version(timeout_s):
            # A crashed session may have left the 32-slot firmware TX ring full
            # (V reply dropped), or a 0x25 flash save is pausing the CPU.  C
            # aborts EP5 IN and clears the ring; then retry V once.
            self._write_handshake(b"C\r", " b'C\\r'（恢复）")
            if not self._wait_for_c_ack(_RECOVERY_TIMEOUT_S):
                raise ConnectError(self._timeout_message(b"C\\r", _RECOVERY_TIMEOUT_S,
                                                         busy_hint=True))
            self._write_handshake(b"V\r", " b'V\\r'（恢复）")
            if not self._wait_for_version(timeout_s):
                raise ConnectError(self._timeout_message(b"V\\r", timeout_s,
                                                         busy_hint=True))
            channel_cleared = True
        if not channel_cleared:
            # Normal path: C clears the ring and releases any stale owner.  Its
            # ACK is a bare CR; ignore any earlier BEL/stale line.
            self._write_handshake(b"C\r", " b'C\\r' ")
            if not self._wait_for_c_ack(timeout_s):
                raise ConnectError(self._timeout_message(b"C\\r", timeout_s,
                                                         busy_hint=True))
            channel_cleared = True

        # S8 then O (with O retry: startup / flash save window returns BEL).
        self._write_handshake(b"S8\r", " b'S8\\r' ")
        reply = self._read_reply(timeout_s)
        if reply is None:
            raise ConnectError(self._timeout_message(b"S8\\r", timeout_s))
        if reply == b"\a":
            raise ConnectError(
                f"slcan 握手被固件拒绝（BEL）：{self._channel} 拒绝了 b'S8\\r'"
            )
        self._open_with_retry(timeout_s)

    def _timeout_message(self, cmd_repr: str, timeout_s: float,
                         busy_hint: bool = False) -> str:
        msg = (
            f"slcan 握手超时：{self._channel} 对 {cmd_repr} 在 "
            f"{timeout_s:.1f} s 内没有有效回包。确认选的是夹爪串口"
            "（USB interface 3 / MI_03），不是机械臂串口"
            "（interface 1 / MI_01）。"
        )
        if busy_hint:
            msg += ("若端口正确，固件可能仍在启动或正在保存参数（0x25，约 2 s），"
                    "稍后重试。")
        return msg

    def _wait_for_c_ack(self, timeout_s: float, ser=None) -> bool:
        """Wait for C's bare CR ack, ignoring stale BEL/echo/stale frames."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            res = self._read_line(remaining, ser=ser)
            if res is None:
                return False
            line, term = res
            if term == b"\r" and not line:
                return True
            # BEL (e.g. from the invalidating x line) and non-empty stale
            # lines/frames are not C's ack; keep waiting within the deadline.

    def _open_with_retry(self, timeout_s: float) -> None:
        """Send O; retry BEL/timeout while firmware boots or saves params."""
        deadline = time.monotonic() + max(0.0, _O_BEL_RETRY_BUDGET_S)
        last_reply = None
        while True:
            self._write_handshake(b"O\r", " b'O\\r' ")
            remaining_budget = deadline - time.monotonic()
            if remaining_budget <= 0:
                wait = timeout_s if last_reply is None else min(
                    timeout_s, max(0.01, timeout_s))
            else:
                wait = max(0.01, min(timeout_s, remaining_budget))
            reply = self._read_reply(wait)
            last_reply = reply
            if reply == b"\r":
                return
            if time.monotonic() >= deadline:
                if reply is None:
                    raise ConnectError(self._timeout_message(
                        "b'O\\r'", timeout_s, busy_hint=True))
                raise ConnectError(
                    "slcan 开启总线被固件拒绝（BEL）：CAN 入口(can0 / 夹爪串口) 可能正被占用"
                    "（先执行 `ip link set can0 down` 关闭 can0；若刚上电或正在保存参数"
                    "（0x25，约 2 s）请稍后重试）。"
                )
            time.sleep(min(_O_BEL_RETRY_INTERVAL_S,
                           max(0.0, deadline - time.monotonic())))

    def _wait_for_version(self, timeout_s: float) -> bool:
        """Wait for a valid ``Vhhss`` reply, ignoring stale bare CR/BEL/noise."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            res = self._read_line(remaining)
            if res is None:
                return False
            line, _term = res
            if _VERSION_RE.match(line):
                return True

    def _read_line(self, timeout_s: float, ser=None):
        """Read one CR/BEL-terminated line; return ``(line, terminator)`` or None.

        Runs into the deadline even if non-terminated noise is continuous.
        Overlong lines are flagged with a non-matching sentinel so they can
        never be mistaken for a short protocol reply.
        """
        if ser is None:
            ser = self._ser
        if ser is None:
            return None
        deadline = time.monotonic() + max(0.0, timeout_s)
        line = bytearray()
        overlong = False
        while True:
            if time.monotonic() >= deadline:
                return None
            try:
                waiting = ser.in_waiting
            except Exception as exc:
                raise ConnectError(
                    f"slcan 读取回包失败（{self._channel}）：{exc}"
                ) from exc
            if waiting:
                try:
                    byte = ser.read(1)
                except Exception as exc:
                    raise ConnectError(
                        f"slcan 读取回包失败（{self._channel}）：{exc}"
                    ) from exc
                if byte:
                    b = byte[:1]
                    if b in (b"\r", b"\a"):
                        return (b"\x00" if overlong else bytes(line)), b
                    if len(line) < _MAX_LINE:
                        line.extend(b)
                    else:
                        overlong = True
                    continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            time.sleep(min(_READ_POLL_S, remaining))

    def _read_reply(self, timeout_s: float, ser=None) -> Optional[bytes]:
        """Wait up to ``timeout_s`` for one bare ``\\r`` (OK) or ``\\a`` (BEL).

        Every SLCAN frame/line ends with ``\\r``, so a ``\\r`` is only an OK
        reply when nothing preceded it on this line.  Stale ``t...`` frames
        from a busy bus, command echoes and other noise accumulate until their
        own ``\\r`` and are discarded as a whole line; we keep waiting for
        the real reply.  The deadline is checked on every loop iteration so a
        continuous stream of non-CR noise cannot hang the handshake.
        """
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            res = self._read_line(remaining, ser=ser)
            if res is None:
                return None
            line, term = res
            if term == b"\a":
                return b"\a"
            if not line:
                return b"\r"
            # Non-empty line (echo / stale frame / noise): drop and keep waiting.

    def close(self) -> None:
        """Send ``C`` to release the bus, then close the serial handle.

        Always closes the handle and clears transport state, even if writing
        the release command fails.  Bounded: never calls pyserial ``flush()``,
        which can block forever on a wedged CDC device.
        """
        with self._life_lock:
            ser = None
            wrote_c = False
            try:
                with self._tx_lock:
                    with self._rx_lock:
                        ser = self._ser
                        was_open = self._is_open
                        self._ser = None
                        self._is_open = False
                        self._rx_buf.clear()
                        self._io_error = None
                    if ser is None:
                        return
                    if was_open:
                        try:
                            self._write_serial(
                                ser, b"C\r",
                                write_timeout=_DEFAULT_WRITE_TIMEOUT_S)
                            wrote_c = True
                        except Exception as exc:
                            log.warning("slcan close: 释放总线失败（%s）: %s",
                                        self._channel, exc)

                # Read the C ack outside the TX lock (bounded sleep loop must
                # not block an E-stop send); the handle is detached from the
                # transport.
                if wrote_c:
                    try:
                        self._wait_for_c_ack(_CLOSE_ACK_TIMEOUT_S, ser=ser)
                    except Exception:
                        pass
            finally:
                if ser is not None:
                    try:
                        ser.close()
                    except Exception as exc:
                        log.warning("slcan close: 关闭串口失败（%s）: %s",
                                    self._channel, exc)

    # ── receive filtering ─────────────────────────────────────────────────

    def set_id_filter(self, can_ids) -> None:
        """Restrict which CAN IDs :meth:`recv` returns.

        Same semantics as ``CanTransport.set_id_filter``: an iterable of SFF
        IDs to accept; empty/None clears the filter (accept all frames again).
        Applied in user space because slcan has no hardware filter.
        """
        self._accept_ids = {int(i) & CAN_SFF_MASK for i in (can_ids or [])}

    def add_id_filter(self, can_id: int) -> None:
        """Add a single CAN ID to the accept set (see :meth:`set_id_filter`)."""
        self.set_id_filter(self._accept_ids | {int(can_id) & CAN_SFF_MASK})

    # ── send ────────────────────────────────────────────────────────────

    def _is_write_timeout(self, exc: BaseException) -> bool:
        timeout_cls = getattr(self._serial_mod, "SerialTimeoutException", None)
        if timeout_cls is not None and isinstance(exc, timeout_cls):
            return True
        return isinstance(exc, TimeoutError)

    @staticmethod
    def _normalize_write_timeout(value) -> float:
        """Validate a write bound; map <= 0 to a small positive bound."""
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"非法写超时: {value!r}")
        try:
            v = float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"非法写超时: {value!r}") from exc
        if not math.isfinite(v):
            raise ValueError(f"写超时必须为有限数: {value!r}")
        if v > _MAX_WRITE_TIMEOUT_S:
            raise ValueError(
                f"写超时过大: {value!r}（上限 {_MAX_WRITE_TIMEOUT_S:g} s）")
        return _MIN_WRITE_TIMEOUT_S if v <= 0.0 else v

    @staticmethod
    def _normalize_recv_timeout(value) -> Optional[float]:
        if value is None:
            return None
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"非法读取超时: {value!r}")
        try:
            v = float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"非法读取超时: {value!r}") from exc
        if not math.isfinite(v):
            raise ValueError(f"读取超时必须为有限数: {value!r}")
        return max(0.0, v)

    def _terminate_line(self, ser) -> None:
        """Best-effort invalidating line to close a partial firmware line.

        Writes ``x\\r`` rather than a bare CR: if a complete-but-unterminated
        command/frame already sits in the firmware's line buffer, bare CR would
        execute it on a path where the write is being reported as failed.
        """
        try:
            try:
                previous = ser.write_timeout
            except Exception:
                previous = None
            try:
                ser.write_timeout = _CLEANUP_WRITE_TIMEOUT_S
            except Exception:
                pass
            try:
                ser.write(b"x\r")
            finally:
                if previous is not None:
                    try:
                        ser.write_timeout = previous
                    except Exception:
                        pass
        except Exception:
            pass

    def _write_serial(self, ser, data: bytes,
                      write_timeout: Optional[float] = None,
                      *, resync_on_error: bool = True) -> None:
        """Write *data* to *ser*; caller holds ``_tx_lock``."""
        attempted_timeout_change = False
        previous_timeout = None
        if write_timeout is not None:
            wanted = self._normalize_write_timeout(write_timeout)
            try:
                previous_timeout = ser.write_timeout
            except Exception:
                previous_timeout = None
            # Only touch the pyserial setter when the requested bound differs
            # from the open-time one; its setter reconfigures the whole port.
            if (previous_timeout is None
                    or abs(float(previous_timeout) - wanted) > 1e-12):
                attempted_timeout_change = True
                try:
                    ser.write_timeout = wanted
                except Exception:
                    # pyserial's setter may have updated the attribute before
                    # reconfigure_port() failed; restore it in finally.
                    pass

        try:
            try:
                written = ser.write(data)
            except Exception as exc:
                if resync_on_error and data != b"x\r":
                    self._terminate_line(ser)
                if self._is_write_timeout(exc):
                    log.warning(
                        "slcan send timeout on %s, %d bytes may be partially sent",
                        self._channel, len(data),
                    )
                    raise TimeoutError(
                        f"slcan 发送超时：{self._channel} 在写超时内没有写完 "
                        f"{len(data)} 字节（帧可能已部分发出）。"
                    ) from exc
                raise CommError(
                    f"slcan 发送失败（{self._channel}）：{exc}"
                    "（帧可能已部分发出）"
                ) from exc
            except BaseException:
                # Ctrl-C / SystemExit during write can leave a partial line in
                # the firmware; invalidate it before propagating.
                if resync_on_error and data != b"x\r":
                    self._terminate_line(ser)
                raise
            if written is not None and written != len(data):
                if resync_on_error and data != b"x\r":
                    self._terminate_line(ser)
                raise CommError(
                    f"slcan 发送不完整（{self._channel}）：只写入 "
                    f"{written}/{len(data)} 字节（帧可能已部分发出）"
                )
        finally:
            if attempted_timeout_change and previous_timeout is not None:
                try:
                    ser.write_timeout = previous_timeout
                except Exception:
                    pass

    def _write_raw(self, data: bytes,
                   write_timeout: Optional[float] = None) -> None:
        with self._tx_lock:
            ser = self._ser
            if ser is None:
                raise RuntimeError("Transport not open")
            self._write_serial(ser, data, write_timeout)

    def send(self, can_id: int, data: bytes, timeout: float = 0.1) -> None:
        """Send one classic CAN standard frame as ``t{id:03X}{dlc:X}{hex}\\r``.

        ``timeout`` bounds the serial write (default 0.1 s, the same as the
        open-time bound so normal frames do not reconfigure the port).  A
        non-positive value is mapped to a minimal positive bound instead of
        pyserial's non-blocking mode, which can spin forever on a full buffer;
        non-finite values are rejected.

        Raises:
            RuntimeError: transport is not open.
            ValueError: ``can_id`` is not an int in 0x000–0x7FF, ``data`` is
                not bytes-like, DLC > 8, or ``timeout`` is not finite.
            TimeoutError: the serial write timed out; the frame may have been
                partially transmitted (a best-effort ``x\r`` invalidating line
                is sent to resync; a bare CR must not be used).
            CommError: the serial write failed; the frame may have been
                partially transmitted.
        """
        if not self._is_open or self._ser is None:
            raise RuntimeError("Transport not open")

        if isinstance(can_id, bool) or not isinstance(can_id, int):
            raise ValueError(f"非法 CAN ID: {can_id!r}（必须是 int）")
        if can_id < 0 or can_id > CAN_SFF_MASK:
            raise ValueError(
                f"slcan 只支持经典标准帧（11-bit CAN ID 0x000–0x7FF），"
                f"收到 {can_id}"
            )
        if not isinstance(data, (bytes, bytearray, memoryview)):
            raise ValueError(
                "CAN 数据必须是 bytes/bytearray/memoryview，"
                f"收到 {type(data).__name__}")
        payload = bytes(data)
        if len(payload) > 8:
            raise ValueError(
                f"经典 CAN 帧最多 8 字节，收到 {len(payload)} 字节"
            )
        timeout_f = self._normalize_write_timeout(timeout)

        frame = (
            f"t{can_id:03X}{len(payload):X}{payload.hex().upper()}\r"
            .encode("ascii")
        )
        self._write_raw(frame, write_timeout=timeout_f)

    def send_multi(self, can_id: int, data: bytes, count: int,
                   interval_s: float = 0.002) -> None:
        """Send the same frame multiple times (same cadence as CanTransport)."""
        for _ in range(count):
            self.send(can_id, data)
            if count > 1 and interval_s > 0:
                time.sleep(interval_s)

    # ── recv ────────────────────────────────────────────────────────────

    def _pump_locked(self, ser) -> None:
        """Move whatever the serial port has available into the line buffer.

        Caller holds ``_rx_lock``.  Read I/O errors are remembered so
        :meth:`recv` can raise :class:`CommError` instead of silently
        returning ``None`` forever after an unplug.
        """
        try:
            waiting = ser.in_waiting
        except Exception as exc:
            self._io_error = exc
            log.debug("slcan in_waiting failed on %s: %s", self._channel, exc)
            return
        if waiting:
            try:
                chunk = ser.read(waiting)
            except Exception as exc:
                self._io_error = exc
                log.debug("slcan read failed on %s: %s", self._channel, exc)
                return
            if chunk:
                self._rx_buf.extend(chunk)
        self._io_error = None

    def _pop_line_locked(self) -> Optional[bytes]:
        """Return the next complete line (CR or BEL terminated), else None.

        Caller holds ``_rx_lock``.
        """
        buf = self._rx_buf
        cr = buf.find(b"\r")
        bel = buf.find(b"\a")
        if cr < 0 and bel < 0:
            if len(buf) > _MAX_LINE:
                overflow = len(buf) - _MAX_LINE
                log.debug("slcan dropping %d bytes of overlong garbage on %s",
                          overflow, self._channel)
                del buf[:overflow]
            return None
        if cr < 0:
            idx = bel
        elif bel < 0:
            idx = cr
        else:
            idx = min(cr, bel)
        line = bytes(buf[:idx])
        del buf[:idx + 1]
        return line

    @staticmethod
    def _parse_t_frame(line: bytes) -> Optional[CanFrame]:
        """Parse a line that starts with ``t``; invalid/unsupported → None."""
        body = line[1:]
        if len(body) < 4:
            return None
        head = body[:4]
        if not all(c in _HEX_DIGITS for c in head):
            return None

        can_id = int(head[:3], 16)
        dlc = int(head[3:4], 16)
        if can_id > CAN_SFF_MASK or dlc > 8:
            return None

        hexdata = body[4:]
        if len(hexdata) != dlc * 2:
            return None
        if not all(c in _HEX_DIGITS for c in hexdata):
            return None
        data = bytes.fromhex(hexdata.decode("ascii"))
        return CanFrame(
            can_id=can_id,
            data=data,
            is_extended=False,
            is_fd=False,
            timestamp=time.monotonic(),
        )

    @classmethod
    def _parse_line(cls, line: bytes) -> Optional[CanFrame]:
        """Parse one SLCAN standard data frame line (``t...``); invalid → None.

        If the line starts with a partial frame / garbage followed by a fresh
        ``t...`` frame (e.g. a residue merged with the next line), resync from
        the last ``t`` so the valid frame is not lost.
        """
        if line.startswith(b"t"):
            frame = cls._parse_t_frame(line)
            if frame is not None:
                return frame
        idx = line.rfind(b"t")
        if idx > 0:
            return cls._parse_t_frame(line[idx:])
        return None

    def recv(self, timeout_s: Optional[float] = 0.0) -> Optional[CanFrame]:
        """Receive a single CAN frame.

        Args:
            timeout_s: Max wait time in seconds. 0 = non-blocking poll (reads
                the serial port once and returns); ``None`` = wait indefinitely.

        Returns:
            CanFrame if an accepted frame arrived, None on timeout.

        Raises:
            CommError: a serial read I/O error occurred (e.g. device unplugged).
        """
        if not self._is_open or self._ser is None:
            return None
        timeout_f = self._normalize_recv_timeout(timeout_s)
        if timeout_f is None:
            deadline = None
        else:
            deadline = time.monotonic() + timeout_f

        while True:
            frame = None
            io_error = None
            with self._rx_lock:
                if not self._is_open or self._ser is None:
                    return None
                self._pump_locked(self._ser)
                while True:
                    line = self._pop_line_locked()
                    if line is None:
                        break
                    parsed = self._parse_line(line)
                    if parsed is None:
                        continue
                    if self._accept_ids and parsed.can_id not in self._accept_ids:
                        continue
                    frame = parsed
                    break
                io_error = self._io_error
                if io_error is not None and frame is None:
                    self._io_error = None

            if frame is not None:
                return frame
            if io_error is not None:
                raise CommError(
                    f"slcan 读取失败（{self._channel}）：{io_error}") from io_error
            if timeout_f is not None and timeout_f <= 0:
                return None
            if deadline is None:
                time.sleep(_READ_POLL_S)
                continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            time.sleep(min(_READ_POLL_S, remaining))

    def drain(self) -> None:
        """Discard all pending frames and any partial line in the RX buffer.

        This is host-side only: frames already queued in the device are still
        delivered afterwards.
        """
        with self._life_lock:
            with self._rx_lock:
                self._rx_buf.clear()
                ser = self._ser
                if ser is None:
                    return
                try:
                    ser.reset_input_buffer()
                    self._io_error = None
                except Exception as exc:
                    log.debug(
                        "slcan drain reset_input_buffer failed on %s: %s",
                        self._channel, exc)
                    try:
                        waiting = ser.in_waiting
                        if waiting:
                            ser.read(waiting)
                        self._io_error = None
                    except Exception as inner:
                        self._io_error = inner

    # ── context manager ─────────────────────────────────────────────────

    def __enter__(self) -> "SlcanTransport":
        self.open()
        return self

    def __exit__(self, *args) -> None:
        self.close()

    def __repr__(self) -> str:
        state = "open" if self._is_open else "closed"
        return f"SlcanTransport({self._channel!r}, {self._mode.name}, {state})"
