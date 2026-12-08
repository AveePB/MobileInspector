"""Serial link to the Cobra Flex controller: reader thread, locked writes, auto-reconnect."""
import threading
import time
from typing import Callable, Optional

from .protocol import parse_feedback

MAX_LINE = 1024


class SerialLink:
    def __init__(self, port: str, baud: int,
                 on_frame: Callable[[dict], None],
                 on_open: Optional[Callable[[], None]] = None,
                 log=None, reconnect_s: float = 1.0):
        self.port = port
        self.baud = baud
        self._on_frame = on_frame
        self._on_open = on_open
        self._log = log
        self._reconnect_s = reconnect_s

        self._ser = None
        self._write_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._broken = False
        self._last_warn = {}
        self.last_rx = 0.0          # time.monotonic() of the last valid feedback frame

    # ---- public API -------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._ser is not None and not self._broken

    def start(self):
        self._thread = threading.Thread(target=self._run, name='cobra_serial', daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self._close()

    def send(self, data: bytes) -> bool:
        """Write one frame. Returns False if the port is not available."""
        with self._write_lock:
            if not self.connected:
                return False
            try:
                self._ser.write(data)
                return True
            except Exception as exc:  # port unplugged, etc.
                self._warn(f'serial write failed: {exc}')
                self._broken = True
                return False

    # ---- internals ----------------------------------------------------------
    def _run(self):
        while not self._stop.is_set():
            if not self._open():
                self._stop.wait(self._reconnect_s)
                continue
            if self._on_open:
                try:
                    self._on_open()
                except Exception as exc:
                    self._warn(f'on_open failed: {exc}')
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
                if not buf.endswith(b'\n'):         # partial line (read timed out): wait for the rest
                    if len(buf) > 4 * MAX_LINE:
                        buf = b''                   # garbage without a newline
                    continue
                raw, buf = buf, b''
                frame = parse_feedback(raw)
                if frame is None:
                    continue
                self.last_rx = time.monotonic()
                try:
                    self._on_frame(frame)
                except Exception as exc:
                    self._warn(f'frame handler error: {exc}')
            self._close()

    def _open(self) -> bool:
        try:
            import serial  # imported lazily so the protocol/odometry can be tested without it
            ser = serial.Serial(self.port, self.baud, timeout=0.1)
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

    def _warn(self, msg):
        # throttle identical messages (the reconnect loop would otherwise spam the log)
        now = time.monotonic()
        if self._log and now - self._last_warn.get(msg, -1e9) > 5.0:
            self._last_warn[msg] = now
            self._log.warning(msg)

    def _info(self, msg):
        if self._log:
            self._log.info(msg)
