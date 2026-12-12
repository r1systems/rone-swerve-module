from dataclasses import asdict, dataclass


@dataclass(slots=True)
class ProgrammerTelemetry:
    bus_voltage_v: float
    bus_current_a: float
    throttle_v: float
    controller_temperature_c: float
    motor1_speed_rpm: float
    motor1_current_a: float
    motor1_temperature_c: float
    motor2_speed_rpm: float
    motor2_current_a: float
    motor2_temperature_c: float
    fault_mask: int = 0

    def to_dict(self) -> dict:
        return asdict(self)
