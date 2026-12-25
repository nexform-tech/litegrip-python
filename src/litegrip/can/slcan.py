"""SLCAN (serial CAN) transport — classic CAN standard frames over a CDC serial port.

Same duck-typed interface as :class:`~litegrip.can.transport.CanTransport`, but
speaks the ``slcan`` ASCII protocol over a serial port so no gs_usb/libusb or
kernel slcan driver is needed (works on Linux, Windows and macOS).

``pyserial`` is an optional dependency, imported lazily when a
:class:`SlcanTransport` is constructed — importing ``litegrip.can`` (and the
``can0`` SocketCAN path) stays dependency-free.
"""

from __future__ import annotations

import logging
import time
from typing import Optional

from .transport import CAN_SFF_MASK, CanFrame, CanMode
from ..exceptions import CommError, ConnectError

log = logging.getLogger("litegrip.can.slcan")

#: Max wait for each handshake command's reply (seconds).
_HANDSHAKE_TIMEOUT_S = 0.3
#: Handshake sequence: close channel, 1 Mbps (S8), open channel.
_HANDSHAKE_COMMANDS = (b"C\r", b"S8\r", b"O\r")
#: A complete ``t`` frame is at most 1 + 3 + 1 + 16 = 21 bytes; keep some slack
#: so an unterminated garbage run cannot grow the RX buffer without bound.
_MAX_LINE = 64
#: Poll interval while waiting for serial bytes (no ``select`` — Windows COM
#: handles do not support it).
_READ_POLL_S = 0.001

_HEX_DIGITS = frozenset(b"0123456789abcdefABCDEF")


def _import_serial():
    """Lazily import pyserial, with an actionable message when it is missing."""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise ImportError(
            "SlcanTransport 需要 pyserial，但当前环境未安装。"
            '请运行: pip install "litegrip-python[serial]"'
            "（或 pip install pyserial>=3.5）"
        ) from exc
    return serial


def _strip_slcan_prefix(channel: str) -> str:
    if channel.startswith("slcan:"):
        return channel[len("slcan:"):]
    return channel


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
        self._channel = _strip_slcan_prefix(channel)
        # Serial slcan is classic CAN only; mode is constant regardless of the
        # argument (CAN FD requests are rejected by the backend selector).
        self._mode = CanMode.CAN
        self._serial_mod = _import_serial()
        self._ser = None
        self._is_open = False
        # Partial SLCAN line / unparsed serial bytes carried between recv()s.
        self._rx_buf = bytearray()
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

    def open(self) -> None:
        """Open the serial port and run the slcan handshake (``C``/``S8``/``O``).

        Raises:
            ConnectError: the port could not be opened, a handshake command
                timed out, or the firmware rejected it with BEL (e.g. ``O``
                while ``can0`` is occupied).
        """
        if self._is_open:
            return

        port = self._channel
        serial_mod = self._serial_mod
        ser = None
        try:
            try:
                ser = serial_mod.Serial(
                    port,
                    baudrate=115200,
                    timeout=0,
                    write_timeout=0.5,
                    exclusive=True,
                )
            except TypeError:
                # Some platforms / older pyserial builds do not take `exclusive`.
                ser = serial_mod.Serial(
                    port,
                    baudrate=115200,
                    timeout=0,
                    write_timeout=0.5,
                )
        except OSError as exc:
            raise ConnectError(f"无法打开串口 '{port}': {exc}") from exc

        self._ser = ser
        try:
            ser.reset_input_buffer()
            self._rx_buf.clear()
            self._handshake()
        except Exception:
            try:
                ser.close()
            except Exception:
                pass
            finally:
                self._ser = None
                self._is_open = False
                self._rx_buf.clear()
            raise

        self._is_open = True
        log.info("slcan transport opened on %s (mode=CAN)", self._channel)

    def _handshake(self) -> None:
        timeout_s = _HANDSHAKE_TIMEOUT_S
        for cmd in _HANDSHAKE_COMMANDS:
            try:
                self._write_raw(cmd)
            except (TimeoutError, CommError) as exc:
                raise ConnectError(
                    f"slcan 握手失败：向 {self._channel} 发送 {cmd!r} 失败: {exc}"
                ) from exc

            reply = self._read_reply(timeout_s)
            if reply is None:
                raise ConnectError(
                    f"slcan 握手超时：{self._channel} 对 {cmd!r} 在 "
                    f"{timeout_s:.1f} s 内没有回包"
                )
            if reply == b"\a":
                if cmd == b"O\r":
                    raise ConnectError(
                        "slcan 开启总线被固件拒绝（BEL）：CAN 接口(can0) 可能正被占用，"
                        "先执行 `ip link set can0 down` 再重试。"
                    )
                raise ConnectError(
                    f"slcan 握手被固件拒绝（BEL）：{self._channel} 拒绝了 {cmd!r}"
                )
            # reply == b"\r": OK.

    def _read_reply(self, timeout_s: float) -> Optional[bytes]:
        """Wait up to ``timeout_s`` for one ``\\r`` (OK) or ``\\a`` (BEL)."""
        ser = self._ser
        if ser is None:
            return None
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                waiting = ser.in_waiting
            except Exception:
                waiting = 0
            if waiting:
                try:
                    byte = ser.read(1)
                except Exception as exc:
                    raise ConnectError(
                        f"slcan 读取回包失败（{self._channel}）：{exc}"
                    ) from exc
                if byte:
                    if byte[:1] == b"\r":
                        return b"\r"
                    if byte[:1] == b"\a":
                        return b"\a"
                    # Command echo or other noise — keep waiting.
                    continue
            if time.monotonic() >= deadline:
                return None
            time.sleep(_READ_POLL_S)

    def close(self) -> None:
        """Send ``C`` to release the bus, then close the serial handle.

        Always closes the handle and clears transport state, even if writing
        the release command fails.
        """
        ser = self._ser
        if ser is None:
            self._is_open = False
            self._rx_buf.clear()
            return

        if self._is_open:
            try:
                ser.write(b"C\r")
                flush = getattr(ser, "flush", None)
                if callable(flush):
                    flush()
            except Exception as exc:
                log.warning("slcan close: 发送 C\\r 失败（%s）: %s",
                            self._channel, exc)
        try:
            ser.close()
        except Exception as exc:
            log.warning("slcan close: 关闭串口失败（%s）: %s",
                        self._channel, exc)
        finally:
            self._ser = None
            self._is_open = False
            self._rx_buf.clear()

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

    def _write_raw(self, data: bytes) -> None:
        ser = self._ser
        if ser is None:
            raise RuntimeError("Transport not open")
        try:
            written = ser.write(data)
        except Exception as exc:
            if self._is_write_timeout(exc):
                log.warning(
                    "slcan send timeout on %s, %d bytes not sent",
                    self._channel, len(data),
                )
                raise TimeoutError(
                    f"slcan 发送超时：{self._channel} 在写超时内没有发出 "
                    f"{len(data)} 字节。"
                ) from exc
            raise CommError(
                f"slcan 发送失败（{self._channel}）：{exc}"
            ) from exc
        if written is not None and written != len(data):
            raise CommError(
                f"slcan 发送不完整（{self._channel}）：只写入 "
                f"{written}/{len(data)} 字节"
            )

    def send(self, can_id: int, data: bytes, timeout: float = 0.1) -> None:
        """Send one classic CAN standard frame as ``t{id:03X}{dlc:X}{hex}\\r``.

        ``timeout`` is accepted for interface parity with ``CanTransport``; the
        serial write timeout is bounded by ``write_timeout`` at open time.

        Raises:
            RuntimeError: transport is not open.
            ValueError: ``can_id`` is not an 11-bit standard ID or DLC > 8.
            TimeoutError: the serial write timed out; the frame was not sent.
            CommError: the serial write failed; the frame was not sent.
        """
        if not self._is_open or self._ser is None:
            raise RuntimeError("Transport not open")

        try:
            can_id = int(can_id)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"非法 CAN ID: {can_id!r}") from exc
        if can_id < 0 or can_id > CAN_SFF_MASK:
            raise ValueError(
                f"slcan 只支持经典标准帧（11-bit CAN ID 0x000–0x7FF），"
                f"收到 {can_id}"
            )
        payload = bytes(data)
        if len(payload) > 8:
            raise ValueError(
                f"经典 CAN 帧最多 8 字节，收到 {len(payload)} 字节"
            )

        frame = (
            f"t{can_id:03X}{len(payload):X}{payload.hex().upper()}\r"
            .encode("ascii")
        )
        self._write_raw(frame)

    def send_multi(self, can_id: int, data: bytes, count: int,
                   interval_s: float = 0.002) -> None:
        """Send the same frame multiple times (same cadence as CanTransport)."""
        for _ in range(count):
            self.send(can_id, data)
            if count > 1 and interval_s > 0:
                time.sleep(interval_s)

    # ── recv ────────────────────────────────────────────────────────────

    def _pump(self) -> None:
        """Move whatever the serial port has available into the line buffer."""
        ser = self._ser
        if ser is None:
            return
        try:
            waiting = ser.in_waiting
        except Exception:
            return
        if waiting:
            try:
                chunk = ser.read(waiting)
            except Exception as exc:
                log.debug("slcan read failed on %s: %s", self._channel, exc)
                return
            if chunk:
                self._rx_buf.extend(chunk)

    def _pop_line(self) -> Optional[bytes]:
        """Return the next complete line (CR or BEL terminated), else None."""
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
    def _parse_line(line: bytes) -> Optional[CanFrame]:
        """Parse one SLCAN standard data frame line (``t...``); invalid → None."""
        if not line.startswith(b"t"):
            return None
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

    def recv(self, timeout_s: float = 0.0) -> Optional[CanFrame]:
        """Receive a single CAN frame.

        Args:
            timeout_s: Max wait time in seconds. 0 = non-blocking poll (reads
                the serial port once and returns).

        Returns:
            CanFrame if an accepted frame arrived, None on timeout.
        """
        if not self._is_open or self._ser is None:
            return None

        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            self._pump()
            while True:
                line = self._pop_line()
                if line is None:
                    break
                frame = self._parse_line(line)
                if frame is None:
                    continue
                if self._accept_ids and frame.can_id not in self._accept_ids:
                    continue
                return frame

            if timeout_s <= 0:
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            time.sleep(min(_READ_POLL_S, remaining))

    def drain(self) -> None:
        """Discard all pending frames and any partial line in the RX buffer."""
        self._rx_buf.clear()
        ser = self._ser
        if ser is None:
            return
        try:
            ser.reset_input_buffer()
        except Exception as exc:
            log.debug("slcan drain reset_input_buffer failed on %s: %s",
                      self._channel, exc)
            try:
                waiting = ser.in_waiting
                if waiting:
                    ser.read(waiting)
            except Exception:
                pass

    # ── context manager ─────────────────────────────────────────────────

    def __enter__(self) -> "SlcanTransport":
        self.open()
        return self

    def __exit__(self, *args) -> None:
        self.close()

    def __repr__(self) -> str:
        state = "open" if self._is_open else "closed"
        return f"SlcanTransport({self._channel!r}, {self._mode.name}, {state})"
