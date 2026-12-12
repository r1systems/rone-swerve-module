from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import struct

DEFAULT_COMMAND_ID = 0x1801E600
DEFAULT_TELEMETRY_ID = 0x1801E001


CONTROL_TYPES = {0: "Analog", 1: "RS485", 2: "CAN", 3: "Remote", 4: "Joystick"}
CAN_BAUD_CODES = {100_000: 0, 250_000: 3, 500_000: 4}
CAN_BAUD_FROM_CODE = {value: key for key, value in CAN_BAUD_CODES.items()}
MOTOR_MODES = {0: "Torque", 1: "Speed", 2: "Position (reserved)"}
SENSOR_TYPES = {0: "Sensorless", 1: "Hall", 2: "Encoder"}
DIRECTIONS = {0: "Forward", 1: "Reverse"}


@dataclass(frozen=True, slots=True)
class CanAddressProfile:
    command_id: int
    telemetry_id: int


def address_profile(offset: int) -> CanAddressProfile:
    if type(offset) is not int or not 0 <= offset <= 62:
        raise ValueError("Select a corner or an integer offset from 0 to 62.")
    return CanAddressProfile(DEFAULT_COMMAND_ID + offset, DEFAULT_TELEMETRY_ID + 3 * offset)


@dataclass(slots=True)
class ControllerConfig:
    control_type: int = 2
    rs485_address: int = 1
    rs485_baud: int = 115_200
    can_send_id: int = DEFAULT_TELEMETRY_ID
    can_receive_id: int = DEFAULT_COMMAND_ID
    can_bitrate: int = 500_000
    can_extended: bool = True
    motor1_mode: int = 1
    motor1_reverse: bool = False
    motor2_mode: int = 1
    motor2_reverse: bool = False
    motor_pole_pairs: int = 10
    acceleration: int = 100
    deceleration: int = 100
    speed_kp: int = 1_000
    speed_ki: int = 2_000
    auto_hold: bool = False
    encoder_ab_swap: bool = False
    motor1_sensor: int = 1
    motor2_sensor: int = 1
    encoder_pole_pairs: int = 10
    maximum_speed_rpm: int = 1_500
    brake_enabled: bool = False
    overcurrent_threshold_a: int = 80
    overcurrent_duration_s: int = 60
    maximum_current_duration_s: int = 10
    can_send_interval_ms: int = 100
    maximum_bus_current_a: float = 100.0
    maximum_phase_current_a: float = 100.0
    maximum_input_voltage_v: float = 60.0
    minimum_input_voltage_v: float = 21.0
    current_loop_kp: float = 0.0
    current_loop_ki: float = 0.0
    brake_pickup_voltage_v: float = 20.0
    brake_hold_voltage_v: float = 12.0
    brake_release_delay_s: float = 2.0
    communication_timeout_s: float = 1.5
    identification_rs_current_a: float = 10.0
    identification_ls_current_a: float = -10.0
    identification_frequency_hz: float = 300.0
    flux_v_per_hz: float = 0.03595352
    phase_resistance_ohm: float = 0.04665003
    lq_h: float = 0.00007558933
    ld_h: float = 0.00007558933
    analog_forward_limit: float = 1.0
    analog_reverse_limit: float = 1.0
    brake_resistor_voltage_v: float = 55.0
    post_peak_current_ratio: float = 0.5

    def validate(self) -> None:
        for field_name, value in self.to_dict().items():
            if isinstance(value, float) and not math.isfinite(value):
                raise ValueError(f"{field_name.replace('_', ' ')} must be a finite number")
        if self.control_type not in CONTROL_TYPES:
            raise ValueError("control type is invalid")
        if not 0 <= self.rs485_address <= 255:
            raise ValueError("RS485 address must be between 0 and 255")
        if self.rs485_baud not in (4_800, 9_600, 19_200, 38_400, 57_600, 115_200):
            raise ValueError("RS485 baud rate is not supported by the vendor firmware")
        if self.can_bitrate not in CAN_BAUD_CODES:
            raise ValueError("CAN bitrate must be 100, 250, or 500 kbit/s")
        can_id_max = 0x1FFFFFFF if self.can_extended else 0x7FF
        for label, value in (
            ("CAN telemetry ID", self.can_send_id),
            ("CAN command ID", self.can_receive_id),
        ):
            if not 0 <= value <= can_id_max:
                raise ValueError(f"{label} must fit the selected CAN frame format")
        for label, value in (
            ("Motor 1 mode", self.motor1_mode),
            ("Motor 2 mode", self.motor2_mode),
        ):
            if value not in (0, 1):
                raise ValueError(f"{label}: position mode is reserved and cannot be saved")
        for label, value in (
            ("Motor 1 sensor", self.motor1_sensor),
            ("Motor 2 sensor", self.motor2_sensor),
        ):
            if value not in SENSOR_TYPES:
                raise ValueError(f"{label} is invalid")
        if not 1 <= self.motor_pole_pairs <= 65_535:
            raise ValueError("motor pole pairs must be between 1 and 65535")
        if not 0 <= self.encoder_pole_pairs <= 255:
            raise ValueError("encoder pole pairs must be between 0 and 255")
        for label, value in (("acceleration", self.acceleration), ("deceleration", self.deceleration)):
            if not 0 <= value <= 300:
                raise ValueError(f"{label} must be between 0 and 300%")
        for label, value in (
            ("speed Kp", self.speed_kp),
            ("speed Ki", self.speed_ki),
            ("maximum speed", self.maximum_speed_rpm),
            ("overcurrent threshold", self.overcurrent_threshold_a),
            ("overcurrent duration", self.overcurrent_duration_s),
            ("maximum current duration", self.maximum_current_duration_s),
        ):
            if not 0 <= value <= 60_000:
                raise ValueError(f"{label} must be between 0 and 60000")
        if self.overcurrent_threshold_a > 150:
            raise ValueError("over-current threshold cannot exceed the documented 150 A output rating")
        if not 1 <= self.can_send_interval_ms <= 5_000:
            raise ValueError("CAN telemetry interval must be between 1 and 5000 ms")
        for label, value in (
            ("maximum bus current", self.maximum_bus_current_a),
            ("maximum phase current", self.maximum_phase_current_a),
        ):
            if not 0 < value <= 150:
                raise ValueError(f"{label} must be greater than 0 and no more than 150 A")
        if not 20 <= self.minimum_input_voltage_v < self.maximum_input_voltage_v <= 60:
            raise ValueError("input voltage thresholds must satisfy 20 <= minimum < maximum <= 60 V")
        if self.communication_timeout_s <= 0:
            raise ValueError("communication timeout must be greater than zero")
        for label, value in (
            ("brake pickup voltage", self.brake_pickup_voltage_v),
            ("brake hold voltage", self.brake_hold_voltage_v),
            ("brake resistor threshold", self.brake_resistor_voltage_v),
        ):
            if not 0 <= value <= 60:
                raise ValueError(f"{label} must be between 0 and 60 V")
        if not 0 <= self.brake_release_delay_s <= 60:
            raise ValueError("brake release delay must be between 0 and 60 seconds")
        for label, value in (
            ("Rs identification current", self.identification_rs_current_a),
            ("Ls identification current", self.identification_ls_current_a),
        ):
            if not -150 <= value <= 150:
                raise ValueError(f"{label} must be between -150 and 150 A")
        if not 0 < self.identification_frequency_hz <= 10_000:
            raise ValueError("identification frequency must be greater than 0 and no more than 10000 Hz")
        if self.current_loop_kp < 0 or self.current_loop_ki < 0:
            raise ValueError("reserved current-loop gains cannot be negative")
        if not 0 <= self.post_peak_current_ratio <= 1:
            raise ValueError("post-peak current ratio must be between 0 and 1")
        required_motor_values = {
            "flux constant": self.flux_v_per_hz,
            "phase resistance": self.phase_resistance_ohm,
            "Lq": self.lq_h,
            "Ld": self.ld_h,
        }
        for label, value in required_motor_values.items():
            if value <= 0:
                raise ValueError(f"{label} must be greater than zero before saving")

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, values: dict) -> "ControllerConfig":
        allowed = cls.__dataclass_fields__.keys()
        return cls(**{key: value for key, value in values.items() if key in allowed})


def configuration_changes(
    baseline: ControllerConfig,
    current: ControllerConfig,
) -> list[tuple[str, object, object]]:
    """Return values that would produce different persistent wire data."""
    old_values = baseline.to_dict()
    new_values = current.to_dict()
    changes: list[tuple[str, object, object]] = []
    for key, new_value in new_values.items():
        old_value = old_values[key]
        if isinstance(old_value, float) and isinstance(new_value, float):
            equal = struct.pack(">f", old_value) == struct.pack(">f", new_value)
        else:
            equal = old_value == new_value
        if not equal:
            changes.append((key, old_value, new_value))
    return changes
