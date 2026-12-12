from __future__ import annotations

from abc import ABC, abstractmethod
import struct
import threading
import time
from typing import Protocol

from .config import CAN_BAUD_CODES, CAN_BAUD_FROM_CODE, ControllerConfig
from .models import ProgrammerTelemetry


START_BYTE = 0xF1
FUNCTION_VERSION = 0x90
FUNCTION_READ = 0x91
FUNCTION_SAVE = 0x92
VERSION_NAMES = {code: f"R1 motor driver (code {code})" for code in (1, 2, 50, 100, 101, 150, 200, 201)}
PROGRAMMER_BAUDRATES = (115_200, 38_400)


class ProgrammerError(RuntimeError):
    pass


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def add_crc(data: bytes) -> bytes:
    # The vendor writes the conventional Modbus wire order: low byte, high byte.
    return data + crc16_modbus(data).to_bytes(2, "little")


def validate_frame(frame: bytes, function: int | None = None, length: int | None = None) -> None:
    if length is not None and len(frame) != length:
        raise ProgrammerError(f"expected {length} serial bytes, received {len(frame)}")
    if len(frame) < 4 or frame[0] != START_BYTE:
        raise ProgrammerError("programmer response has an invalid frame header")
    if function is not None and frame[1] != function:
        raise ProgrammerError(f"expected function 0x{function:02X}, received 0x{frame[1]:02X}")
    expected = crc16_modbus(frame[:-2]).to_bytes(2, "little")
    if frame[-2:] != expected:
        raise ProgrammerError(
            f"programmer CRC mismatch: received {frame[-2:].hex(' ')}, expected {expected.hex(' ')}"
        )


def build_short_command(function: int, declared_length: int = 8) -> bytes:
    return add_crc(bytes([START_BYTE, function, declared_length, 0, 0, 0]))


def _u16(data: bytes, offset: int) -> int:
    return struct.unpack_from(">H", data, offset)[0]


def _u32(data: bytes, offset: int) -> int:
    return struct.unpack_from(">I", data, offset)[0]


def _f32(data: bytes, offset: int) -> float:
    return struct.unpack_from(">f", data, offset)[0]


def _put_u16(target: bytearray, offset: int, value: int) -> None:
    struct.pack_into(">H", target, offset, value)


def _put_u32(target: bytearray, offset: int, value: int) -> None:
    struct.pack_into(">I", target, offset, value)


def _put_f32(target: bytearray, offset: int, value: float) -> None:
    struct.pack_into(">f", target, offset, value)


def decode_read_response(frame: bytes) -> tuple[ControllerConfig, ProgrammerTelemetry]:
    validate_frame(frame, FUNCTION_READ, 200)
    if frame[2] != 200 or frame[22] not in CAN_BAUD_FROM_CODE:
        raise ProgrammerError("Unsupported driver configuration layout or CAN bitrate")
    sensor_types = frame[40]
    config = ControllerConfig(
        control_type=frame[8],
        rs485_address=frame[9],
        rs485_baud=_u32(frame, 10),
        can_send_id=_u32(frame, 14),
        can_receive_id=_u32(frame, 18),
        can_bitrate=CAN_BAUD_FROM_CODE[frame[22]],
        can_extended=bool(frame[23]),
        motor1_mode=frame[24],
        motor1_reverse=bool(frame[25]),
        motor2_mode=frame[26],
        motor2_reverse=bool(frame[27]),
        motor_pole_pairs=_u16(frame, 28),
        acceleration=_u16(frame, 30),
        deceleration=_u16(frame, 32),
        speed_kp=_u16(frame, 34),
        speed_ki=_u16(frame, 36),
        auto_hold=bool(frame[38]),
        encoder_ab_swap=bool(frame[39]),
        motor1_sensor=(sensor_types >> 4) & 0x0F,
        motor2_sensor=sensor_types & 0x0F,
        encoder_pole_pairs=frame[41],
        maximum_speed_rpm=_u16(frame, 42),
        brake_enabled=bool(frame[45] & 0x01),
        overcurrent_threshold_a=_u16(frame, 54),
        overcurrent_duration_s=_u16(frame, 56),
        maximum_current_duration_s=_u16(frame, 58),
        can_send_interval_ms=_u16(frame, 60),
        maximum_bus_current_a=_f32(frame, 110),
        maximum_phase_current_a=_f32(frame, 114),
        maximum_input_voltage_v=_f32(frame, 118),
        minimum_input_voltage_v=_f32(frame, 122),
        current_loop_kp=_f32(frame, 126),
        current_loop_ki=_f32(frame, 130),
        brake_pickup_voltage_v=_f32(frame, 134),
        brake_hold_voltage_v=_f32(frame, 138),
        brake_release_delay_s=_f32(frame, 142),
        communication_timeout_s=_f32(frame, 146),
        identification_rs_current_a=_f32(frame, 150),
        identification_ls_current_a=_f32(frame, 154),
        identification_frequency_hz=_f32(frame, 158),
        flux_v_per_hz=_f32(frame, 162),
        phase_resistance_ohm=_f32(frame, 166),
        lq_h=_f32(frame, 170),
        ld_h=_f32(frame, 174),
        analog_forward_limit=_f32(frame, 178),
        analog_reverse_limit=_f32(frame, 182),
        brake_resistor_voltage_v=_f32(frame, 186),
        post_peak_current_ratio=_f32(frame, 190),
    )
    telemetry = ProgrammerTelemetry(
        bus_voltage_v=_f32(frame, 70) * 1_000.0,
        bus_current_a=_f32(frame, 74),
        throttle_v=_f32(frame, 78),
        controller_temperature_c=_f32(frame, 82),
        motor1_speed_rpm=_f32(frame, 86),
        motor1_current_a=_f32(frame, 90),
        motor1_temperature_c=_f32(frame, 94),
        motor2_speed_rpm=_f32(frame, 98),
        motor2_current_a=_f32(frame, 102),
        motor2_temperature_c=_f32(frame, 106),
        fault_mask=int.from_bytes(frame[62:70], "big"),
    )
    return config, telemetry


def encode_save_request(config: ControllerConfig) -> bytes:
    config.validate()
    frame = bytearray(200)
    frame[0:8] = bytes([START_BYTE, FUNCTION_SAVE, 200, 0, 0, 0, 0, 0])
    frame[8] = config.control_type
    frame[9] = config.rs485_address
    _put_u32(frame, 10, config.rs485_baud)
    _put_u32(frame, 14, config.can_send_id)
    _put_u32(frame, 18, config.can_receive_id)
    frame[22] = CAN_BAUD_CODES[config.can_bitrate]
    frame[23] = int(config.can_extended)
    frame[24] = config.motor1_mode
    frame[25] = int(config.motor1_reverse)
    frame[26] = config.motor2_mode
    frame[27] = int(config.motor2_reverse)
    _put_u16(frame, 28, config.motor_pole_pairs)
    _put_u16(frame, 30, config.acceleration)
    _put_u16(frame, 32, config.deceleration)
    _put_u16(frame, 34, config.speed_kp)
    _put_u16(frame, 36, config.speed_ki)
    frame[38] = int(config.auto_hold)
    frame[39] = int(config.encoder_ab_swap)
    frame[40] = (config.motor1_sensor << 4) | config.motor2_sensor
    frame[41] = config.encoder_pole_pairs
    _put_u16(frame, 42, config.maximum_speed_rpm)
    frame[45] = int(config.brake_enabled)
    _put_u16(frame, 54, config.overcurrent_threshold_a)
    _put_u16(frame, 56, config.overcurrent_duration_s)
    _put_u16(frame, 58, config.maximum_current_duration_s)
    _put_u16(frame, 60, config.can_send_interval_ms)
    values = (
        config.maximum_bus_current_a,
        config.maximum_phase_current_a,
        config.maximum_input_voltage_v,
        config.minimum_input_voltage_v,
        config.current_loop_kp,
        config.current_loop_ki,
        config.brake_pickup_voltage_v,
        config.brake_hold_voltage_v,
        config.brake_release_delay_s,
        config.communication_timeout_s,
        config.identification_rs_current_a,
        config.identification_ls_current_a,
        config.identification_frequency_hz,
        config.flux_v_per_hz,
        config.phase_resistance_ohm,
        config.lq_h,
        config.ld_h,
        config.analog_forward_limit,
        config.analog_reverse_limit,
        config.brake_resistor_voltage_v,
        config.post_peak_current_ratio,
    )
    for index, value in enumerate(values):
        _put_f32(frame, 70 + index * 4, value)
    crc = crc16_modbus(frame[:198]).to_bytes(2, "little")
    frame[198:200] = crc
    return bytes(frame)


class Programmer(ABC):
    name = "R1 motor driver programmer"

    @abstractmethod
    def connect(self) -> tuple[int, str]:
        raise NotImplementedError

    @abstractmethod
    def read_config(self) -> tuple[ControllerConfig, ProgrammerTelemetry]:
        raise NotImplementedError

    @abstractmethod
    def save_config(self, config: ControllerConfig) -> None:
        raise NotImplementedError

    @abstractmethod
    def close(self) -> None:
        raise NotImplementedError


class SerialLike(Protocol):
    is_open: bool
    in_waiting: int
    baudrate: int

    def write(self, data: bytes) -> int: ...
    def read(self, size: int = 1) -> bytes: ...
    def reset_input_buffer(self) -> None: ...
    def close(self) -> None: ...


class SerialProgrammer(Programmer):
    name = "R1 USB programmer"

    def __init__(self, port: str, baudrate: int | None = None, timeout: float = 1.5) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise ProgrammerError("pyserial is required for the R1 USB programmer") from exc
        self._baudrates = PROGRAMMER_BAUDRATES if baudrate is None else (baudrate,)
        try:
            self.serial: SerialLike = serial.Serial(
                port=port,
                baudrate=self._baudrates[0],
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.05,
                write_timeout=timeout,
            )
        except Exception as exc:
            raise ProgrammerError(f"could not open programmer port {port}: {exc}") from exc
        self.timeout = timeout
        self._lock = threading.Lock()
        self.version_code: int | None = None
        self.detected_baudrate: int | None = None

    def _exchange(self, request: bytes, function: int, response_length: int, timeout: float | None = None) -> bytes:
        with self._lock:
            self.serial.reset_input_buffer()
            sent = self.serial.write(request)
            if sent != len(request):
                raise ProgrammerError(f"serial write stopped at {sent}/{len(request)} bytes")
            deadline = time.monotonic() + (timeout if timeout is not None else self.timeout)
            buffer = bytearray()
            while time.monotonic() < deadline:
                chunk = self.serial.read(max(1, response_length - len(buffer)))
                if chunk:
                    buffer.extend(chunk)
                    while buffer and buffer[0] != START_BYTE:
                        del buffer[0]
                    if len(buffer) >= response_length:
                        frame = bytes(buffer[:response_length])
                        validate_frame(frame, function, response_length)
                        return frame
                else:
                    time.sleep(0.01)
            raise ProgrammerError(
                f"timeout waiting for function 0x{function:02X} ({len(buffer)}/{response_length} bytes)"
            )

    def connect(self) -> tuple[int, str]:
        errors: list[str] = []
        for baudrate in self._baudrates:
            self.serial.baudrate = baudrate
            try:
                response = self._exchange(build_short_command(FUNCTION_VERSION), FUNCTION_VERSION, 8)
            except ProgrammerError as exc:
                errors.append(f"{baudrate}: {exc}")
                continue
            self.detected_baudrate = baudrate
            self.version_code = response[2]
            return self.version_code, VERSION_NAMES.get(
                self.version_code,
                f"Unknown R1 motor driver firmware code {self.version_code}",
            )
        attempted = ", ".join(str(value) for value in self._baudrates)
        detail = "; ".join(errors)
        raise ProgrammerError(
            f"controller did not respond on {attempted} baud"
            + (f" ({detail})" if detail else "")
        )

    def read_config(self) -> tuple[ControllerConfig, ProgrammerTelemetry]:
        response = self._exchange(build_short_command(FUNCTION_READ), FUNCTION_READ, 200, 2.5)
        return decode_read_response(response)

    def save_config(self, config: ControllerConfig) -> None:
        self._exchange(encode_save_request(config), FUNCTION_SAVE, 8, 3.0)

    def close(self) -> None:
        if getattr(self.serial, "is_open", False):
            self.serial.close()


class MockProgrammer(Programmer):
    name = "Simulation"

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.config = config or ControllerConfig()
        self.closed = False

    def connect(self) -> tuple[int, str]:
        if self.closed:
            raise ProgrammerError("simulation programmer is closed")
        return 200, VERSION_NAMES[200] + " (simulated)"

    def read_config(self) -> tuple[ControllerConfig, ProgrammerTelemetry]:
        if self.closed:
            raise ProgrammerError("simulation programmer is closed")
        config = ControllerConfig.from_dict(self.config.to_dict())
        telemetry = ProgrammerTelemetry(
            bus_voltage_v=48.2,
            bus_current_a=0.6,
            throttle_v=0.0,
            controller_temperature_c=28.0,
            motor1_speed_rpm=0.0,
            motor1_current_a=0.2,
            motor1_temperature_c=26.0,
            motor2_speed_rpm=0.0,
            motor2_current_a=0.2,
            motor2_temperature_c=26.0,
            fault_mask=0,
        )
        return config, telemetry

    def save_config(self, config: ControllerConfig) -> None:
        config.validate()
        self.config = ControllerConfig.from_dict(config.to_dict())

    def close(self) -> None:
        self.closed = True


def list_serial_ports() -> list[str]:
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError:
        raise ProgrammerError("Install pyserial for USB configuration")
    return [port.device for port in list_ports.comports()]
