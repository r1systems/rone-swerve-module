from __future__ import annotations

import struct
import unittest
from unittest.mock import patch

from rone_swerve.usb.config import ControllerConfig, address_profile
from rone_swerve.usb.programmer import (
    FUNCTION_READ,
    ProgrammerError,
    SerialProgrammer,
    add_crc,
    build_short_command,
    decode_read_response,
    encode_save_request,
    validate_frame,
)


class BaudSensitiveSerial:
    def __init__(self, working_baudrate: int) -> None:
        self.working_baudrate = working_baudrate
        self.baudrate = 115_200
        self.is_open = True
        self.in_waiting = 0
        self._response = b""

    def reset_input_buffer(self) -> None:
        self._response = b""

    def write(self, data: bytes) -> int:
        if self.baudrate == self.working_baudrate:
            self._response = add_crc(bytes([0xF1, 0x90, 101, 0, 0, 0]))
        return len(data)

    def read(self, size: int = 1) -> bytes:
        chunk, self._response = self._response[:size], self._response[size:]
        return chunk

    def close(self) -> None:
        self.is_open = False


def make_read_response(config: ControllerConfig) -> bytes:
    frame = bytearray(200)
    frame[:8] = bytes([0xF1, FUNCTION_READ, 200, 0, 0, 0, 0, 0])
    frame[8] = config.control_type
    frame[9] = config.rs485_address
    struct.pack_into(">I", frame, 10, config.rs485_baud)
    struct.pack_into(">I", frame, 14, config.can_send_id)
    struct.pack_into(">I", frame, 18, config.can_receive_id)
    frame[22] = 4
    frame[23] = 1
    frame[24] = config.motor1_mode
    frame[25] = int(config.motor1_reverse)
    frame[26] = config.motor2_mode
    frame[27] = int(config.motor2_reverse)
    struct.pack_into(">H", frame, 28, config.motor_pole_pairs)
    struct.pack_into(">H", frame, 30, config.acceleration)
    struct.pack_into(">H", frame, 32, config.deceleration)
    struct.pack_into(">H", frame, 34, config.speed_kp)
    struct.pack_into(">H", frame, 36, config.speed_ki)
    frame[38] = int(config.auto_hold)
    frame[39] = int(config.encoder_ab_swap)
    frame[40] = (config.motor1_sensor << 4) | config.motor2_sensor
    frame[41] = config.encoder_pole_pairs
    struct.pack_into(">H", frame, 42, config.maximum_speed_rpm)
    frame[45] = int(config.brake_enabled)
    struct.pack_into(">H", frame, 54, config.overcurrent_threshold_a)
    struct.pack_into(">H", frame, 56, config.overcurrent_duration_s)
    struct.pack_into(">H", frame, 58, config.maximum_current_duration_s)
    struct.pack_into(">H", frame, 60, config.can_send_interval_ms)
    telemetry = (0.0482, 1.25, 0.2, 31.0, 10.0, 2.0, 25.0, -20.0, 3.0, 26.0)
    for index, value in enumerate(telemetry):
        struct.pack_into(">f", frame, 70 + index * 4, value)
    config_values = (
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
    for index, value in enumerate(config_values):
        struct.pack_into(">f", frame, 110 + index * 4, value)
    return add_crc(bytes(frame[:198]))


class ProgrammerProtocolTests(unittest.TestCase):
    def test_rone_corner_packets(self) -> None:
        ids = set()
        for offset in range(4):
            profile = address_profile(offset)
            config = ControllerConfig(can_send_id=profile.telemetry_id, can_receive_id=profile.command_id)
            packet = encode_save_request(config)
            validate_frame(packet, 0x92, 200)
            tx, rx = struct.unpack_from(">II", packet, 14)
            self.assertEqual((tx, rx), (0x1801E001 + 3 * offset, 0x1801E600 + offset))
            decoded, _ = decode_read_response(make_read_response(config))
            self.assertEqual((decoded.can_send_id, decoded.can_receive_id), (tx, rx))
            ids.update((rx, tx, tx + 1, tx + 2))
        self.assertEqual(len(ids), 16)

    def test_known_version_packet_crc(self) -> None:
        self.assertEqual(build_short_command(0x90), bytes.fromhex("F1 90 08 00 00 00 D7 47"))

    def test_save_packet_layout_and_crc(self) -> None:
        config = ControllerConfig(can_send_id=0x1801E001, can_receive_id=0x1801E600)
        packet = encode_save_request(config)
        self.assertEqual(len(packet), 200)
        validate_frame(packet, 0x92, 200)
        self.assertEqual(struct.unpack_from(">I", packet, 14)[0], 0x1801E001)
        self.assertEqual(struct.unpack_from(">I", packet, 18)[0], 0x1801E600)
        self.assertAlmostEqual(struct.unpack_from(">f", packet, 70)[0], 100.0)
        self.assertAlmostEqual(struct.unpack_from(">f", packet, 122)[0], config.flux_v_per_hz)

    def test_read_packet_uses_shifted_configuration_offsets(self) -> None:
        expected = ControllerConfig()
        packet = make_read_response(expected)
        decoded, telemetry = decode_read_response(packet)
        self.assertEqual(decoded.can_receive_id, expected.can_receive_id)
        self.assertAlmostEqual(decoded.maximum_bus_current_a, expected.maximum_bus_current_a)
        self.assertAlmostEqual(decoded.flux_v_per_hz, expected.flux_v_per_hz, places=7)
        self.assertAlmostEqual(telemetry.bus_voltage_v, 48.2, places=3)
        self.assertAlmostEqual(telemetry.motor2_speed_rpm, -20.0)

    def test_auto_baud_falls_back_to_38400(self) -> None:
        serial_port = BaudSensitiveSerial(38_400)
        with patch("serial.Serial", return_value=serial_port):
            programmer = SerialProgrammer("COM6", None, timeout=0.01)
            code, name = programmer.connect()
        self.assertEqual(code, 101)
        self.assertEqual(name, "R1 motor driver (code 101)")
        self.assertEqual(programmer.detected_baudrate, 38_400)
        self.assertEqual(serial_port.baudrate, 38_400)

    def test_explicit_baud_does_not_try_another_rate(self) -> None:
        serial_port = BaudSensitiveSerial(38_400)
        with patch("serial.Serial", return_value=serial_port):
            programmer = SerialProgrammer("COM6", 115_200, timeout=0.01)
            with self.assertRaisesRegex(ProgrammerError, "did not respond on 115200 baud"):
                programmer.connect()
        self.assertEqual(serial_port.baudrate, 115_200)


if __name__ == "__main__":
    unittest.main()


def test_unknown_bitrate_is_not_silently_replaced():
    import pytest
    packet = bytearray(make_read_response(ControllerConfig()))
    packet[22] = 0xff
    with pytest.raises(ProgrammerError, match="bitrate"):
        decode_read_response(add_crc(bytes(packet[:-2])))


def test_physical_readback_mismatch_and_fault_guard(monkeypatch):
    import pytest
    from rone_swerve import usb
    from rone_swerve.usb.programmer import MockProgrammer

    class FakeCable(MockProgrammer):
        def connect(self):
            return 101, 'Test driver'

        def save_config(self, config):
            pass  # Simulate an acknowledgement without persistence.

    setup = usb.DriverSetup()
    monkeypatch.setattr(usb, 'list_serial_ports', lambda: ['COM1'])
    monkeypatch.setattr(usb, 'SerialProgrammer', lambda port: FakeCable())
    review = setup.preview(False, 'COM1', 2)
    with pytest.raises(ProgrammerError, match='Readback'):
        setup.save(False, review['ticket'])
    for key in ('fault_mask', 'motor1_speed_rpm', 'motor2_speed_rpm'):
        cable = FakeCable()
        config, telemetry = cable.read_config()
        setattr(telemetry, key, 1)
        monkeypatch.setattr(cable, 'read_config', lambda: (config, telemetry))
        monkeypatch.setattr(usb, 'SerialProgrammer', lambda port: cable)
        with pytest.raises(ProgrammerError, match='Stop'):
            setup.preview(False, 'COM1', 2)
        assert cable.closed
