"""Request/response link to the peripherals controller (no ROS dependencies).

Protocol: newline-delimited JSON. Every request carries an "id" that the controller echoes
in its reply, so several requests can be in flight at once (the geiger reply arrives seconds
later while other commands keep working). Lines without an "id" but with an "event" key are
announcements (boot, init progress, ready, gripper_released) and go to `on_event`.
"""
import json
import threading
import time
from typing import Callable, Optional

MAX_LINE = 8192


class LinkError(Exception):
    """The request could not be completed (port closed, connection lost, ...)."""


class DeviceTimeout(LinkError):
    """The controller did not answer in time."""


class DeviceError(Exception):
    """The controller answered with ok=false."""

    def __init__(self, code: str, doc: dict):
        super().__init__(code)
        self.code = code
        self.doc = doc


class _Pending:
    __slots__ = ('event', 'doc', 'error')

    def __init__(self):
        self.event = threading.Event()
        self.doc = None
        self.error = None


class PeripheralsLink:
    def __init__(self, port: str, baud: int,
                 on_event: Optional[Callable[[dict], None]] = None,
                 on_open: Optional[Callable[[], None]] = None,
                 on_close: Optional[Callable[[], None]] = None,
                 log=None, reconnect_s: float = 1.0):
        self.port = port
        self.baud = baud
        self._on_event = on_event
        self._on_open = on_open
        self._on_close = on_close
        self._log = log
        self._reconnect_s = reconnect_s

        self._ser = None
        self._broken = False
        self._write_lock = threading.Lock()
        self._pending_lock = threading.Lock()
        self._pending = {}
        self._next_id = 0
        self._stop = threading.Event()
        self._thread = None
        self._last_warn = {}

    # ---- public API -----------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._ser is not None and not self._broken

    def start(self):
        self._thread = threading.Thread(target=self._run, name='peripherals_serial', daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.5)
        self._close()

    def request(self, cmd: str, timeout: float, **params) -> dict:
        """Send one command and wait for its reply (matched by id).

        Returns the reply dict (ok=true). Raises DeviceError (ok=false), DeviceTimeout or LinkError.
        """
        pending = _Pending()
        with self._pending_lock:
            self._next_id += 1
            req_id = self._next_id
            self._pending[req_id] = pending
        try:
            line = json.dumps({'id': req_id, 'cmd': cmd, **params},
                              separators=(',', ':'), allow_nan=False) + '\n'
            with self._write_lock:
                if not self.connected:
                    raise LinkError('serial port is not open')
                try:
                    self._ser.write(line.encode('utf-8'))
                except Exception as exc:
                    self._broken = True
                    raise LinkError(f'serial write failed: {exc}') from exc

            if not pending.event.wait(timeout):
                raise DeviceTimeout(f"no reply to '{cmd}' within {timeout:.1f} s")
            if pending.error:
                raise LinkError(pending.error)
            doc = pending.doc
            if not doc.get('ok', False):
                raise DeviceError(str(doc.get('error', 'unknown_error')), doc)
            return doc
        finally:
            with self._pending_lock:
                self._pending.pop(req_id, None)

    # ---- reader thread ---------------------------------------------------------
    def _run(self):
        while not self._stop.is_set():
            if not self._open():
                self._stop.wait(self._reconnect_s)
                continue
            if self._on_open:
                self._safe(self._on_open)
            buf = b''
            while not self._stop.is_set() and not self._broken:
                try:
                    chunk = self._ser.read_until(b'\n', MAX_LINE)
                except Exception as exc:
                    self._warn(f'serial read failed: {exc}')
                    break
                if not chunk:
                    continue
                buf += chunk
                if not buf.endswith(b'\n'):          # partial line: wait for the rest
                    if len(buf) > 4 * MAX_LINE:
                        buf = b''                    # garbage without newline
                    continue
                line, buf = buf, b''
                self._handle_line(line)
            self._close()
            self._fail_all('connection lost')
            if self._on_close:
                self._safe(self._on_close)

    def _handle_line(self, raw: bytes):
        text = raw.decode('utf-8', errors='replace').strip()
        if not text.startswith('{'):
            return                                   # boot noise, not JSON
        try:
            doc = json.loads(text)
        except json.JSONDecodeError:
            return
        if not isinstance(doc, dict):
            return
        req_id = doc.get('id')
        if req_id is not None:
            with self._pending_lock:
                pending = self._pending.get(req_id)
            if pending is not None:
                pending.doc = doc
                pending.event.set()
            return                                   # late reply to a request that timed out
        if 'event' in doc:
            if self._on_event:
                self._safe(self._on_event, doc)
        elif doc.get('ok') is False:
            self._warn(f"controller reported: {doc.get('error')}")

    # ---- internals ---------------------------------------------------------------
    def _open(self) -> bool:
        try:
            import serial  # lazy: the protocol logic can be tested without pyserial
            # Do NOT touch DTR/RTS. Linux raises both on open (a no-op for the ESP32-S3 USB-Serial/JTAG),
            # but clearing DTR first and RTS second makes the pair pass through (DTR=0, RTS=1),
            # which the chip treats as a reset request: the board reboots, the gripper homes and the
            # IMU recalibrates every time the port is opened.
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baud
            ser.timeout = 0.1
            ser.open()
        except Exception as exc:
            self._warn(f'cannot open {self.port}: {exc}')
            return False
        with self._write_lock:
            self._ser = ser
            self._broken = False
        self._info(f'serial port {self.port} opened')
        return True

    def _close(self):
        with self._write_lock:
            ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _fail_all(self, reason: str):
        with self._pending_lock:
            pendings = list(self._pending.values())
        for p in pendings:
            p.error = reason
            p.event.set()

    def _safe(self, fn, *args):
        try:
            fn(*args)
        except Exception as exc:
            self._warn(f'callback error: {exc}')

    def _warn(self, msg):
        now = time.monotonic()
        if self._log and now - self._last_warn.get(msg, -1e9) > 5.0:
            self._last_warn[msg] = now
            self._log.warning(msg)

    def _info(self, msg):
        if self._log:
            self._log.info(msg)
