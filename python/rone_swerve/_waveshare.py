# Adapted from MCCD Motor Configuration Tools (MIT), robstride-rs04 Waveshare backend.
from __future__ import annotations

import ctypes
from pathlib import Path
import platform
import time

from .errors import TransportError as CanBackendError
from .transports import Frame as CanFrame


DEVICE_TYPE_USBCANFD_200U = 41
STATUS_OK = 1
TYPE_CAN = 0
TYPE_CANFD = 1
CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF


class _CanInitConfig(ctypes.Structure):
    _fields_ = [
        ("acc_code", ctypes.c_uint32),
        ("acc_mask", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32),
        ("filter", ctypes.c_ubyte),
        ("timing0", ctypes.c_ubyte),
        ("timing1", ctypes.c_ubyte),
        ("mode", ctypes.c_ubyte),
    ]


class _CanFdInitConfig(ctypes.Structure):
    _fields_ = [
        ("acc_code", ctypes.c_uint32),
        ("acc_mask", ctypes.c_uint32),
        ("abit_timing", ctypes.c_uint32),
        ("dbit_timing", ctypes.c_uint32),
        ("brp", ctypes.c_uint32),
        ("filter", ctypes.c_ubyte),
        ("mode", ctypes.c_ubyte),
        ("pad", ctypes.c_uint16),
        ("reserved", ctypes.c_uint32),
    ]


class _InitUnion(ctypes.Union):
    _fields_ = [("can", _CanInitConfig), ("canfd", _CanFdInitConfig)]


class _ChannelInitConfig(ctypes.Structure):
    _fields_ = [("can_type", ctypes.c_uint32), ("config", _InitUnion)]


class _CanFrame(ctypes.Structure):
    _fields_ = [
        ("can_id", ctypes.c_uint32),
        ("can_dlc", ctypes.c_ubyte),
        ("pad", ctypes.c_ubyte),
        ("res0", ctypes.c_ubyte),
        ("res1", ctypes.c_ubyte),
        ("data", ctypes.c_ubyte * 8),
    ]


class _TransmitData(ctypes.Structure):
    _fields_ = [("frame", _CanFrame), ("transmit_type", ctypes.c_uint32)]


class _ReceiveData(ctypes.Structure):
    _fields_ = [("frame", _CanFrame), ("timestamp", ctypes.c_uint64)]


class WaveshareBackend:
    """Waveshare USB-CAN-FD/USB-CAN-FD-B transport using ControlCANFD."""

    name = "Waveshare SDK"

    def __init__(
        self,
        library_path: str | Path | None = None,
        device_index: int = 0,
        channel_index: int = 0,
        arbitration_bitrate: int = 1_000_000,
        data_bitrate: int = 5_000_000,
    ) -> None:
        self.library_path = self._resolve_library(library_path)
        self.device_index = device_index
        self.channel_index = channel_index
        self.bitrate = arbitration_bitrate
        self.data_bitrate = data_bitrate
        self.closed = True
        self._device = None
        self._channel = None
        self._dll = self._load_library(self.library_path)
        self._bind_api()

        self._open_hardware(arbitration_bitrate)
        self.closed = False

    @staticmethod
    def _resolve_library(library_path: str | Path | None) -> Path:
        if library_path:
            path = Path(library_path).expanduser().resolve()
            if not path.exists():
                raise CanBackendError(f"Waveshare SDK library not found: {path}")
            return path
        vendor = Path(__file__).resolve().parents[2] / "vendor"
        names = ["ControlCANFD.dll"] if platform.system() == "Windows" else ["libcontrolcanfd.so"]
        for name in names:
            candidate = vendor / name
            if candidate.exists():
                return candidate
        expected = vendor / names[0]
        raise CanBackendError(
            f"Waveshare SDK library is missing ({expected}). Run the platform setup script or browse to the library."
        )

    @staticmethod
    def _load_library(path: Path):
        try:
            if platform.system() == "Windows":
                return ctypes.WinDLL(str(path))
            return ctypes.CDLL(str(path))
        except OSError as exc:
            raise CanBackendError(f"Could not load Waveshare SDK library {path}: {exc}") from exc

    def _bind_api(self) -> None:
        dll = self._dll
        dll.ZCAN_OpenDevice.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
        dll.ZCAN_OpenDevice.restype = ctypes.c_void_p
        dll.ZCAN_CloseDevice.argtypes = [ctypes.c_void_p]
        dll.ZCAN_CloseDevice.restype = ctypes.c_uint32
        dll.ZCAN_SetAbitBaud.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
        dll.ZCAN_SetAbitBaud.restype = ctypes.c_uint32
        dll.ZCAN_SetDbitBaud.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
        dll.ZCAN_SetDbitBaud.restype = ctypes.c_uint32
        dll.ZCAN_SetCANFDStandard.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32]
        dll.ZCAN_SetCANFDStandard.restype = ctypes.c_uint32
        dll.ZCAN_InitCAN.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_void_p]
        dll.ZCAN_InitCAN.restype = ctypes.c_void_p
        dll.ZCAN_StartCAN.argtypes = [ctypes.c_void_p]
        dll.ZCAN_StartCAN.restype = ctypes.c_uint32
        dll.ZCAN_ResetCAN.argtypes = [ctypes.c_void_p]
        dll.ZCAN_ResetCAN.restype = ctypes.c_uint32
        dll.ZCAN_ClearBuffer.argtypes = [ctypes.c_void_p]
        dll.ZCAN_ClearBuffer.restype = ctypes.c_uint32
        dll.ZCAN_Transmit.argtypes = [ctypes.c_void_p, ctypes.POINTER(_TransmitData), ctypes.c_uint32]
        dll.ZCAN_Transmit.restype = ctypes.c_uint32
        dll.ZCAN_GetReceiveNum.argtypes = [ctypes.c_void_p, ctypes.c_ubyte]
        dll.ZCAN_GetReceiveNum.restype = ctypes.c_uint32
        dll.ZCAN_Receive.argtypes = [ctypes.c_void_p, ctypes.POINTER(_ReceiveData), ctypes.c_uint32, ctypes.c_int]
        dll.ZCAN_Receive.restype = ctypes.c_uint32

    def _start_channel(self, bitrate: int) -> None:
        self._require_ok(
            self._dll.ZCAN_SetAbitBaud(self._device, self.channel_index, bitrate),
            f"set arbitration bitrate to {bitrate}",
        )
        # RS04 frames remain classical CAN 2.0 frames even though this adapter
        # channel is initialized through the CAN-FD-capable vendor API.
        self._require_ok(
            self._dll.ZCAN_SetDbitBaud(self._device, self.channel_index, self.data_bitrate),
            f"set data bitrate to {self.data_bitrate}",
        )
        self._require_ok(
            self._dll.ZCAN_SetCANFDStandard(self._device, self.channel_index, 0),
            "set ISO CAN-FD mode",
        )
        config = _ChannelInitConfig()
        config.can_type = TYPE_CANFD
        config.config.canfd.acc_code = 0
        config.config.canfd.acc_mask = 0xFFFFFFFF
        config.config.canfd.filter = 0
        config.config.canfd.mode = 0
        channel = self._dll.ZCAN_InitCAN(self._device, self.channel_index, ctypes.byref(config))
        if not channel:
            raise CanBackendError(f"Waveshare CAN{self.channel_index + 1} could not be initialized")
        try:
            self._require_ok(self._dll.ZCAN_StartCAN(channel), "start CAN channel")
        except Exception:
            self._dll.ZCAN_ResetCAN(channel)
            raise
        self._channel = channel
        self.bitrate = bitrate

    def _release_hardware(self) -> None:
        channel, device = self._channel, self._device
        self._channel = None
        self._device = None
        if channel:
            self._dll.ZCAN_ResetCAN(channel)
        if device:
            self._dll.ZCAN_CloseDevice(device)

    def _open_hardware(self, bitrate: int, attempts: int = 3) -> None:
        last_error: Exception | None = None
        for attempt in range(attempts):
            device = self._dll.ZCAN_OpenDevice(DEVICE_TYPE_USBCANFD_200U, self.device_index, 0)
            if not device:
                last_error = CanBackendError(
                    "Waveshare adapter could not be opened. Check the WinUSB driver, device index, and that CANFDTool is closed."
                )
            else:
                self._device = device
                try:
                    self._start_channel(bitrate)
                    return
                except Exception as exc:
                    last_error = exc
                    self._release_hardware()
            if attempt + 1 < attempts:
                time.sleep(0.05)
        assert last_error is not None
        raise CanBackendError(
            f"Waveshare could not open CAN{self.channel_index + 1} at {bitrate:,} bit/s after {attempts} attempts: "
            f"{last_error}"
        ) from last_error

    @staticmethod
    def _require_ok(result: int, operation: str) -> None:
        if result != STATUS_OK:
            raise CanBackendError(f"Waveshare SDK could not {operation} (status {result})")

    def send(self, frame: CanFrame) -> None:
        if self.closed:
            raise CanBackendError("Waveshare backend is closed")
        message = _TransmitData()
        message.transmit_type = 0
        message.frame.can_id = frame.arbitration_id | (CAN_EFF_FLAG if frame.is_extended_id else 0) | (0x40000000 if frame.is_remote_frame else 0)
        message.frame.can_dlc = len(frame.data)
        for index, value in enumerate(frame.data):
            message.frame.data[index] = value
        sent = self._dll.ZCAN_Transmit(self._channel, ctypes.byref(message), 1)
        if sent != 1:
            raise CanBackendError(
                f"Waveshare CAN transmit failed (sent {sent}/1). Check bus power, bitrate, CAN_H/CAN_L, and termination."
            )

    def recv(self, timeout: float) -> CanFrame | None:
        if self.closed:
            return None
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            available = self._dll.ZCAN_GetReceiveNum(self._channel, TYPE_CAN)
            if available:
                received = _ReceiveData()
                count = self._dll.ZCAN_Receive(self._channel, ctypes.byref(received), 1, 0)
                if count == 1:
                    raw_id = int(received.frame.can_id)
                    data = bytes(received.frame.data[: received.frame.can_dlc])
                    is_extended = bool(raw_id & CAN_EFF_FLAG)
                    mask = CAN_EFF_MASK if is_extended else 0x7FF
                    return CanFrame(raw_id & mask, data, time.monotonic(), is_extended)
            if time.monotonic() >= deadline:
                return None
            time.sleep(min(0.002, max(0.0, deadline - time.monotonic())))

    def set_bitrate(self, bitrate: int) -> None:
        if self.closed:
            raise CanBackendError("Waveshare backend is closed")
        if bitrate <= 0:
            raise ValueError("bitrate must be positive")
        if bitrate == self.bitrate:
            return
        previous = self.bitrate
        self.closed = True
        self._release_hardware()
        time.sleep(0.05)
        try:
            self._open_hardware(bitrate)
            self.closed = False
        except Exception as change_error:
            try:
                self._open_hardware(previous)
                self.closed = False
            except Exception as restore_error:
                raise CanBackendError(
                    f"could not select {bitrate} bit/s and could not restore {previous} bit/s: {restore_error}"
                ) from change_error
            raise CanBackendError(
                f"could not select {bitrate:,} bit/s; the adapter was restored to {previous:,} bit/s: {change_error}"
            ) from change_error

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            self._release_hardware()
