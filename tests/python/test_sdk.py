"""Software-only lifecycle, commissioning and export integration tests."""
import json
import math
from pathlib import Path
import struct
import tempfile
import time
import threading
import unittest
from unittest.mock import patch

from rone_swerve import Config,SwerveSystem,SimulatorTransport,CallbackTransport,Frame,ConfigError,SDKError,CommissioningError
from rone_swerve.export import export_bundle,c_header


class ConfigTests(unittest.TestCase):
    def test_roundtrip_excludes_session_reference(self):
        config=Config.default_module()
        config.modules[0]['steering'].update(reference_confirmed=True,reference_shift_rad=2*math.pi)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'profile.json'; config.save(path)
            result=Config.load(path)
            self.assertFalse(result.modules[0]['steering']['reference_confirmed'])
            self.assertNotIn('reference_shift_rad',result.modules[0]['steering'])
            self.assertTrue(config.modules[0]['steering']['reference_confirmed'])

    def test_nonfinite_and_invalid_dimensions_rejected(self):
        for key,value in [('wheel_radius_m',0),('drive_gear_ratio',-1),('x_m',float('nan')),('y_m',float('inf'))]:
            config=Config.default_module().to_dict(); config['modules'][0][key]=value
            with self.subTest(key=key),self.assertRaises(ConfigError): Config.from_dict(config)

    def test_duplicate_geometry_and_protocol_id_rejected(self):
        for kind in ('geometry','drive','steering','name'):
            config=Config.default_vehicle().to_dict(); a,b=config['modules'][:2]
            if kind=='geometry': b['x_m'],b['y_m']=a['x_m'],a['y_m']
            elif kind=='name': b['name']=a['name']
            else: b[kind]['node_id']=a[kind]['node_id']
            with self.subTest(kind=kind),self.assertRaises(ConfigError): Config.from_dict(config)

    def test_same_numeric_id_across_protocols_allowed(self):
        config=Config.default_module(); config.modules[0]['drive']['node_id']=1; config.validate()

    def test_invalid_schema_types_and_limits(self):
        for key,value in [('schema_version',True),('schema_version',2),('modules',[]),('can',[]),('limits',[])]:
            config=Config.default_module().to_dict(); config[key]=value
            with self.subTest(key=key,value=value),self.assertRaises(ConfigError): Config(config)

    def test_extended_travel_requires_optin(self):
        config=Config.default_module(); config.modules[0]['steering']['max_angle_rad']=math.radians(225)
        with self.assertRaises(ConfigError): config.validate()
        config.modules[0]['steering']['experimental_extended_range']=True; config.validate()

    def test_atomic_failure_preserves_old_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'profile.json'; config=Config.default_module(); config.save(path)
            before=path.read_bytes(); config.data['name']='changed'
            with patch('rone_swerve.config.os.replace',side_effect=OSError('disk fault')):
                with self.assertRaises(OSError): config.save(path)
            self.assertEqual(path.read_bytes(),before)
            self.assertEqual(len(list(Path(directory).iterdir())),1)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.system=SwerveSystem(Config.default_module())
        self.system.connect()
    def tearDown(self): self.system.disconnect()

    def test_connect_does_not_enable_and_sim_is_immediately_usable(self):
        self.assertFalse(self.system.running)
        self.assertTrue(self.system.snapshot()['modules'][0]['ready'])
        for frame in self.system.transport.sent:
            if frame.is_extended_id: self.assertNotEqual((frame.arbitration_id>>24)&31,3)
            if frame.arbitration_id == 0x1801E600:
                self.assertEqual(frame.data[0] & 3, 0)
        self.system.start(); self.assertTrue(self.system.running)

    def test_chassis_and_manual_control_use_native_core(self):
        self.system.start(); self.system.command(.2,.1,.1); time.sleep(.025)
        self.assertTrue(self.system.tick()['running'])
        self.system.command_module('module',.2,.1); time.sleep(.025)
        snapshot=self.system.tick()
        self.assertIsNone(snapshot['fault'])
        self.assertGreater(snapshot['modules'][0]['steering_target_rad'],0)
        self.assertLessEqual(abs(snapshot['modules'][0]['drive_target_mps']),.1)

    def test_command_timeout_stops_both_axes(self):
        self.system.start(); self.system.command(.1,0,0)
        snapshot=self.system.tick(self.system._last_command+1.)
        self.assertFalse(snapshot['running']); self.assertIn('Command timeout',snapshot['fault'])
        self.assertEqual(self.system.transport.drive[0]['rpm'], [0, 0])
        self.assertEqual(self.system.transport.steering[1]['mode'],0)

    def test_stale_r1_driver_telemetry_stops(self):
        self.system.start(); self.system.command(.1,0,0)
        self.system.transport.missing.add(('r1_driver',0)); self.system.transport.queue.clear()
        self.system._feedback['module']['drive_received_at']=time.monotonic()-2
        snapshot=self.system.tick()
        self.assertFalse(snapshot['running']); self.assertIn('drive_received_at',snapshot['fault'])

    def test_missing_device_prevents_start(self):
        self.system.disconnect(); self.system.transport.missing.add(('rs04',1)); self.system.connect()
        with self.assertRaises(SDKError): self.system.start()
        self.assertFalse(self.system.running)

    def test_fault_and_reset_stop(self):
        self.system.start(); self.system.command(.1,0,0)
        self.system.transport.faults[('r1_driver',0)]=8
        self.system.transport.advance(time.monotonic(),force=True)
        self.assertFalse(self.system.tick()['running'])
        self.assertIn('R1 motor driver',self.system.fault)

    def test_rs04_fault_report_is_not_ignored(self):
        self.system.start(); self.system.command(.1,0,0)
        self.system.transport.queue.append(Frame((21<<24)|(1<<8)|253,struct.pack('<II',4,0),is_extended_id=True))
        self.assertFalse(self.system.tick()['running']); self.assertIn('RS04',self.system.fault)

    def test_steering_reset_clears_reference_and_stops(self):
        self.system.confirm_reference('module',0.)
        self.system.start(); self.system.command(.1,0,0)
        self.system.transport.steering[1]['mode']=0
        self.system.transport.advance(time.monotonic(),force=True)
        self.assertFalse(self.system.tick()['running'])
        self.assertFalse(self.system.config.modules[0]['steering']['reference_confirmed'])

    def test_replacement_controller_at_saved_id_cannot_start(self):
        self.system.commission('identify','module')
        self.system.disconnect()
        self.system.transport.steering[1]['serial'] += 1
        self.system.connect()
        with self.assertRaises(SDKError): self.system.start()
        self.assertIn('serial',self.system.snapshot()['modules'][0]['fault'])

    def test_reconnect_never_resumes_motion(self):
        self.system.start(); self.system.command(.1,0,0); self.system.disconnect(); self.system.connect()
        self.assertFalse(self.system.running)
        with self.assertRaises(SDKError): self.system.command(.1,0,0)

    def test_extended_range_requires_new_session_reference(self):
        self.system.disconnect()
        s=self.system.config.modules[0]['steering']
        s.update(min_angle_rad=-math.radians(225),max_angle_rad=math.radians(225),experimental_extended_range=True)
        self.system.connect()
        with self.assertRaises(SDKError): self.system.start()
        self.system.confirm_reference('module',0.); self.system.start(); self.system.stop()
        self.system.disconnect(); self.system.connect()
        with self.assertRaises(SDKError): self.system.start()

    def test_nonfinite_command_is_rejected_without_motion(self):
        self.system.start()
        with self.assertRaises(SDKError): self.system.command(float('nan'),0,0)
        with self.assertRaises(SDKError): self.system.command_module('module',0,float('inf'))

    def test_drive_conversion_applies_direction_and_ratio_once(self):
        m=self.system.config.modules[0]; m['drive']['direction']=-1; m['drive_gear_ratio']=10
        stamp = time.monotonic()
        data = struct.pack('>BBhhH', 0, 32, -120, 300, 481)
        self.system._route(Frame(0x1801E001, data, stamp, True))
        counts = struct.pack('>ii', -4096, 14336)
        self.system._route(Frame(0x1801E003, counts, stamp, True))
        state = self.system.snapshot()['modules'][0]
        self.assertAlmostEqual(state['drive_position_rad'], -.7 * math.pi)
        self.assertAlmostEqual(state['bus_voltage_v'], 48.1)
        self.assertAlmostEqual(state['drive_velocity_rad_s'],-math.pi)

    def test_motor_two_feedback_and_outage(self):
        drive = self.system.config.modules[0]['drive']
        drive['axis'] = 2
        data = struct.pack('>BBhhH', 0, 30, -600, 120, 485)
        row = self.system._feedback['module']
        row['drive_received_at'] = time.monotonic() - 1
        row['drive_position_rad'] = 2.
        self.system._route(Frame(0x1801E001, data, time.monotonic(), True))
        self.assertAlmostEqual(row['drive_velocity_rad_s'], -math.tau)
        self.assertEqual(row['drive_position_rad'], 2.)
        self.assertEqual(row['drive_temperature_c'], 30)

    def test_encoder_status_and_signed_multiturn(self):
        self.system.config.modules[0]['drive']['axis'] = 2
        stamp = time.monotonic()
        row = self.system._feedback['module']
        self.system._route(Frame(0x1801E001, bytes.fromhex('ff 19 00 00 00 00 01 e0'), stamp, True))
        self.assertIsNone(row['fault'])
        self.system._route(Frame(0x1801E003, struct.pack('>ii', -14336, 0), stamp, True))
        self.assertAlmostEqual(row['drive_position_rad'], -.7 * math.pi)
        self.system._route(Frame(0x1801E002, struct.pack('>HHI', 2048, 12, 0x10002), stamp, True))
        self.assertEqual(row['encoder_phase'], 2048)
        self.assertEqual(row['fault'], 'R1 motor driver fault 65538')

    def test_fresh_rpm_cannot_mask_missing_status_or_position(self):
        self.system.start()
        self.system._feedback['module']['status_received_at'] -= 2
        self.system.transport.missing.add(('r1_driver', 0))
        self.system.transport.queue.clear()
        self.assertFalse(self.system.tick()['running'])
        self.assertIn('status_received_at', self.system.fault)

    def test_snapshot_and_journal_are_json_serializable(self):
        json.dumps(self.system.snapshot(),allow_nan=False); json.dumps(list(self.system.journal),allow_nan=False)


class CommissioningTests(unittest.TestCase):
    def setUp(self):
        self.system=SwerveSystem(Config.default_module()); self.system.connect()
    def tearDown(self): self.system.disconnect()

    def test_identification_zero_readback_and_save(self):
        result=self.system.commission('identify','module')
        self.assertTrue(result['steering_serial']); self.assertEqual(result['drive_id'], 0)
        self.system.commission('steering_setup','module')
        self.system.commission('set_zero','module')
        values=self.system.commission('readback','module')
        self.assertEqual(values['steering']['run_mode'],5)
        self.assertFalse(self.system.commission('save','module')['persistence_verified'])

    def test_simulation_cannot_verify_hardware(self):
        self.system.commission('drive_setup', 'module', setup_verified=True, watchdog_verified=True)
        self.assertFalse(self.system.config.modules[0]['drive']['watchdog_verified'])

    def test_id_change_updates_mapping_only_after_response(self):
        result=self.system.commission('assign_ids','module',steering_id=3)
        self.assertEqual(result['steering_id'],3); self.assertFalse(result['persisted'])
        self.system.discover(); self.assertTrue(self.system.snapshot()['modules'][0]['ready'])

    def test_r1_driver_ids_require_external_programming(self):
        with self.assertRaises(CommissioningError):
            self.system.commission('assign_ids', 'module', drive_id=4)

    def test_motor_two_command_and_disable(self):
        from rone_swerve import _native
        command = _native.r1_driver_speed(1, 2, -120, True)
        self.assertEqual(command['arbitration_id'], 0x1801E601)
        self.assertEqual(command['data'], bytes.fromhex('c1 ff 88 14 00 00 14 00'))
        self.assertEqual(_native.r1_driver_speed(1, 2, 120, False)['data'], bytes.fromhex('c0 00 00 14 00 00 14 00'))

    def test_operations_block_while_running(self):
        self.system.start()
        with self.assertRaises(CommissioningError): self.system.commission('set_zero','module')

    def test_pending_cancel_cannot_be_erased_by_worker_start(self):
        self.system.request_cancel()
        before=len(self.system.transport.sent)
        with self.assertRaisesRegex(CommissioningError,'cancelled'):
            self.system.commission('readback','module',_preserve_cancel=True)
        self.assertTrue(self.system.cancel_event.is_set())
        self.assertFalse(self.system.running)
        self.assertGreater(len(self.system.transport.sent),before) # receive owner issued stop

    def test_legacy_profile_reverts_to_simulation(self):
        data = Config.default_module().to_dict()
        data['can'].update(backend='socketcan', bitrate=500000)
        data['modules'][0]['drive'].update(model='S1', calibrated=True, node_id=11)
        migrated = Config(data)
        self.assertEqual(migrated['can']['backend'], 'simulator')
        self.assertEqual(migrated['can']['bitrate'], 500000)
        self.assertFalse(migrated.modules[0]['drive']['calibrated'])
        self.assertEqual(migrated.modules[0]['drive']['node_id'], 0)

    def test_parameter_changes_invalidate_only_affected_setup(self):
        config=Config.default_module(); config.modules[0]['steering']['configured']=True; config.modules[0]['drive']['calibrated']=True
        data=config.to_dict(); data['modules'][0]['x_m']=.3
        geometry=config.updated(data)
        self.assertTrue(geometry.modules[0]['drive']['calibrated']); self.assertTrue(geometry.modules[0]['steering']['configured'])
        data=config.to_dict(); data['modules'][0]['encoder']['ppr']=2048
        drive=config.updated(data)
        self.assertFalse(drive.modules[0]['drive']['calibrated']); self.assertTrue(drive.modules[0]['steering']['configured'])
        data=config.to_dict(); data['modules'][0]['steering']['direction']=-1
        steering=config.updated(data)
        self.assertFalse(steering.modules[0]['steering']['configured']); self.assertTrue(steering.modules[0]['drive']['calibrated'])

class ExportTests(unittest.TestCase):
    def test_export_preserves_geometry_ids_and_generates_parseable_description(self):
        import xml.etree.ElementTree as ET
        config=Config.default_vehicle()
        with tempfile.TemporaryDirectory() as directory:
            paths=export_bundle(config,directory)
            restored=Config.load(paths['rone.json'])
            self.assertEqual(restored.modules,config.modules)
            tree=ET.parse(paths['rone.urdf'])
            self.assertEqual(tree.getroot().tag,'robot')
            header=Path(paths['rone_config.h']).read_text()
            self.assertIn('#define RONE_CONFIG_MODULE_COUNT 4',header)
            self.assertIn('#include <rone/rone.h>',header)
            self.assertIn('controller_manager',json.loads(Path(paths['rone.yaml']).read_text()))


if __name__=='__main__': unittest.main()
