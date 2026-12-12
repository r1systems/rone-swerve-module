"""One-owner CAN transport interface. All receive times are host monotonic."""
from dataclasses import dataclass, field
import socket
import struct
import time
from .errors import TransportError


@dataclass(frozen=True)
class Frame:
    arbitration_id: int
    data: bytes = b''
    timestamp: float = field(default_factory=time.monotonic)
    is_extended_id: bool = False
    is_remote_frame: bool = False

    def __post_init__(self):
        if len(self.data) > 8 or not 0 <= self.arbitration_id <= (0x1fffffff if self.is_extended_id else 0x7ff):
            raise ValueError('Invalid classical CAN frame')

    @classmethod
    def native(cls, frame):
        if isinstance(frame, dict):
            return cls(frame['arbitration_id'], bytes(frame['data']), is_extended_id=frame['is_extended'])
        aid, data, extended = frame
        return cls(aid, bytes(data), is_extended_id=extended)


class CallbackTransport:
    """Adapt application-owned drivers; recv must return Frame or None."""
    def __init__(self, send, recv, open=None, close=None):
        self._send, self._recv, self._open, self._close = send, recv, open, close
    def open(self):
        if self._open: self._open()
    def close(self):
        if self._close: self._close()
    def send(self, frame): self._send(frame)
    def recv(self, timeout=0): return self._recv(timeout)


class SocketCANTransport:
    """Uses an already configured Linux CAN interface; never invokes sudo."""
    def __init__(self, channel='can0', **kwargs):
        self.channel, self.socket = channel, None
        self._lock = None
    def open(self):
        if not hasattr(socket, 'AF_CAN'):
            raise TransportError('SocketCAN requires Linux')
        try:
            import fcntl
            import re
            if not re.fullmatch(r'[A-Za-z0-9_.-]+',self.channel):
                raise TransportError('Invalid SocketCAN interface name')
            self._lock = open('/tmp/rone-swerve-'+self.channel+'.lock','a')
            fcntl.flock(self._lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.socket.bind((self.channel,))
        except OSError as exc:
            self.close()
            raise TransportError(f'Cannot open {self.channel}; configure its bitrate first: {exc}') from exc
    def close(self):
        if self.socket: self.socket.close()
        self.socket = None
        if self._lock: self._lock.close()
        self._lock = None
    def send(self, frame):
        if not self.socket: raise TransportError('SocketCAN is disconnected')
        aid = frame.arbitration_id | (0x80000000 if frame.is_extended_id else 0) | (0x40000000 if frame.is_remote_frame else 0)
        self.socket.send(struct.pack('=IB3x8s', aid, len(frame.data), frame.data))
    def recv(self, timeout=0):
        if not self.socket: return None
        self.socket.settimeout(max(timeout, 0))
        try: raw = self.socket.recv(16)
        except (BlockingIOError, TimeoutError): return None
        aid, size, data = struct.unpack('=IB3x8s', raw)
        if aid & 0x20000000:
            raise TransportError('SocketCAN error frame received')
        extended = bool(aid & 0x80000000)
        return Frame(aid & (0x1fffffff if extended else 0x7ff), data[:size], is_extended_id=extended,
                     is_remote_frame=bool(aid & 0x40000000))


class PythonCANTransport:
    """Optional python-can adapter for PCAN, Kvaser and other supported buses."""
    def __init__(self, interface, channel, bitrate=1000000, **options):
        self.options = dict(interface=interface, channel=channel, bitrate=bitrate, **options)
        self.bus = None
    def open(self):
        try: import can
        except ImportError as exc:
            raise TransportError('Install rone-swerve[can] to use python-can adapters') from exc
        try: self.bus = can.Bus(**self.options)
        except Exception as exc: raise TransportError(str(exc)) from exc
    def close(self):
        if self.bus: self.bus.shutdown()
        self.bus = None
    def send(self, frame):
        import can
        if self.bus is None: raise TransportError('CAN adapter is disconnected')
        self.bus.send(can.Message(arbitration_id=frame.arbitration_id, data=frame.data,
                                  is_extended_id=frame.is_extended_id, is_remote_frame=frame.is_remote_frame))
    def recv(self, timeout=0):
        message = self.bus.recv(timeout) if self.bus else None
        if message is None: return None
        if message.is_error_frame: raise TransportError('CAN adapter reported a bus error')
        return Frame(message.arbitration_id, bytes(message.data), is_extended_id=message.is_extended_id,
                     is_remote_frame=message.is_remote_frame)


class WaveshareTransport:
    def __init__(self, dll_path=None, channel=0, bitrate=1000000, device_index=0, **kwargs):
        self.options = dict(library_path=dll_path, channel_index=int(channel) if str(channel).isdigit() else 0,
                            arbitration_bitrate=bitrate, device_index=device_index)
        self.backend = None
    def open(self):
        from ._waveshare import WaveshareBackend
        self.backend = WaveshareBackend(**self.options)
    def close(self):
        if self.backend: self.backend.close()
        self.backend = None
    def send(self, frame):
        if self.backend is None: raise TransportError('Waveshare is disconnected')
        self.backend.send(frame)
    def recv(self, timeout=0):
        return self.backend.recv(timeout) if self.backend else None


def make_transport(config):
    c = dict(config['can'])
    backend = c.pop('backend')
    if backend == 'simulator':
        from .simulator import SimulatorTransport
        return SimulatorTransport(config)
    if backend == 'socketcan': return SocketCANTransport(**c)
    if backend == 'waveshare': return WaveshareTransport(**c)
    if backend == 'python-can': return PythonCANTransport(**c)
    raise TransportError('Pass an application-owned CallbackTransport explicitly')
