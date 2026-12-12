"""USB setup for one isolated R1 driver. The workbench serializes access."""
from contextlib import closing
from dataclasses import replace
import math
import secrets
import time

from .config import (CAN_BAUD_CODES, address_profile,
                     ControllerConfig, configuration_changes)
from .programmer import (MockProgrammer, ProgrammerError, SerialProgrammer,
                         list_serial_ports)

SIMULATED = "Simulated driver"


class DriverSetup:
    def __init__(self):
        self.pending = None
        self.simulated = ControllerConfig()

    def cancel(self):
        self.pending = None

    def ports(self, simulation):
        return [SIMULATED] if simulation else list_serial_ports()

    def _open(self, port, simulation):
        if port not in self.ports(simulation):
            raise ValueError("Refresh the USB port list and select a driver.")
        return MockProgrammer(self.simulated) if simulation else SerialProgrammer(port)

    @staticmethod
    def _read(device):
        config, telemetry = device.read_config()
        config.validate()
        speeds = (telemetry.motor1_speed_rpm, telemetry.motor2_speed_rpm)
        if telemetry.fault_mask or any(not math.isfinite(v) or v != 0 for v in speeds):
            raise ProgrammerError("Stop both motors and clear driver faults before setup.")
        return config

    def preview(self, simulation, port, offset, bitrate=None):
        self.cancel()
        address = address_profile(offset)
        if bitrate is not None and (type(bitrate) is not int or bitrate not in CAN_BAUD_CODES):
            raise ValueError("Unsupported USB driver bitrate.")
        with closing(self._open(port, simulation)) as device:
            code, name = device.connect()
            if not simulation and code != 101:
                raise ProgrammerError(f"Unsupported driver code {code}. Expected 101.")
            current = self._read(device)
        proposed = replace(current, control_type=2, can_extended=True,
                           can_bitrate=bitrate or current.can_bitrate,
                           can_receive_id=address.command_id,
                           can_send_id=address.telemetry_id)
        proposed.validate()
        changes = configuration_changes(current, proposed)
        ticket = secrets.token_urlsafe(24) if changes else None
        if ticket:
            self.pending = (ticket, time.monotonic() + 120, simulation, port, code, current, proposed)
        return dict(ticket=ticket, driver=name, current=current.to_dict(),
                    proposed=proposed.to_dict(), changes=changes)

    def save(self, simulation, ticket):
        pending, self.pending = self.pending, None
        if not pending or pending[0] != ticket or pending[1] < time.monotonic() or pending[2] != simulation:
            raise ValueError("Read the driver again before saving.")
        _, _, _, port, code, baseline, proposed = pending
        with closing(self._open(port, simulation)) as device:
            if device.connect()[0] != code or configuration_changes(baseline, self._read(device)):
                raise ProgrammerError("Driver or settings changed. Read again before saving.")
            device.save_config(proposed)
            if simulation:
                self.simulated = proposed
            if configuration_changes(proposed, self._read(device)):
                raise ProgrammerError("Readback differs from the requested settings. Check the driver.")
        return dict(verified=True, simulated=simulation)
