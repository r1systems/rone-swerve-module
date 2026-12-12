"""Canonical SI configuration; session reference is deliberately never persisted."""
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import tempfile
from .errors import ConfigError


def _number(value, path, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ConfigError(f"{path} must be a finite number")
    if positive and value <= 0:
        raise ConfigError(f"{path} must be positive")
    return value


def _integer(value, path, low, high):
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ConfigError(f"{path} must be an integer in {low}..{high}")


def _module(name='module', x=0.0, y=0.0, index=0):
    return {'name': name, 'x_m': x, 'y_m': y, 'wheel_radius_m': 0.2032,
            'drive_gear_ratio': 10.0,
            'steering': {'node_id': index + 1, 'serial': None, 'direction': 1,
                         'zero_offset_rad': 0.0, 'min_angle_rad': -math.pi,
                         'max_angle_rad': math.pi, 'experimental_extended_range': False,
                         'current_limit_a': None, 'speed_limit_rad_s': None,
                         'configured': False, 'reference_confirmed': False},
            'drive': {'node_id': index, 'serial': None, 'direction': 1,
                      'model': 'R1 motor driver', 'axis': 1, 'firmware': '', 'watchdog_verified': False, 'calibrated': False},
            'encoder': {'ppr': 1024, 'quadrature': 4, 'index_present': None, 'spec_confirmed': False},
            'motor': {'model': 'R1 motor', 'pole_pairs': None, 'torque_constant_nm_a': None,
                      'calibration_current_a': None, 'resistance_calib_max_voltage': None,
                      'current_limit_a': None, 'voltage_v': 48}}


class Config:
    def __init__(self, data):
        self.data = deepcopy(data)
        # Legacy controller addresses and calibration flags cannot identify an R1 motor driver.
        if isinstance(self.data, dict) and isinstance(self.data.get('modules'), list):
            for index, module in enumerate(self.data['modules']):
                drive = module.get('drive') if isinstance(module, dict) else None
                if isinstance(drive, dict) and drive.get('model') in ('S1', 'Pro'):
                    module['drive'] = _module(index=index)['drive']
                    module['drive']['direction'] = drive.get('direction', 1)
                    if isinstance(self.data.get('can'), dict):
                        self.data['can']['backend'] = 'simulator'
        self.validate()

    @classmethod
    def from_dict(cls, data):
        return cls(data)

    @property
    def modules(self):
        return self.data['modules']

    def __getitem__(self, key):
        return self.data[key]

    def to_dict(self):
        return deepcopy(self.data)

    def updated(self,data):
        """Validate an edited profile and invalidate setup affected by actual changes."""
        result=Config.from_dict(data)
        previous={m['name']:m for m in self.modules}
        for m in result.modules:
            old=previous.get(m['name'])
            if old is None:
                m['steering']['configured']=False; m['drive']['calibrated']=False
            else:
                steering_keys=('node_id','serial','direction','zero_offset_rad','min_angle_rad','max_angle_rad',
                               'experimental_extended_range','current_limit_a','speed_limit_rad_s')
                if any(m['steering'].get(k)!=old['steering'].get(k) for k in steering_keys):
                    m['steering']['configured']=False
                drive_keys=('node_id','serial','direction','model','firmware','axis')
                if (self.data['can'] != result.data['can']
                        or any(m['drive'].get(k)!=old['drive'].get(k) for k in drive_keys)
                        or m['motor']!=old['motor'] or m['encoder']!=old['encoder']
                        or m['drive_gear_ratio']!=old['drive_gear_ratio'] or m['wheel_radius_m']!=old['wheel_radius_m']):
                    m['drive']['calibrated']=False
                    m['drive']['watchdog_verified']=False
            m['steering']['reference_confirmed']=False
            m['steering'].pop('reference_shift_rad',None)
        return result

    @classmethod
    def default_module(cls):
        return cls._default([_module()], 'RONE module')

    @classmethod
    def default_vehicle(cls):
        return cls._default([_module(n, x, y, i) for i, (n, x, y) in enumerate([
            ('front_left', .35, .30), ('front_right', .35, -.30),
            ('rear_left', -.35, .30), ('rear_right', -.35, -.30)])], 'RONE vehicle')

    @classmethod
    def _default(cls, modules, name):
        return cls({'schema_version': 1, 'name': name,
                    'can': {'backend': 'simulator', 'channel': 'can0', 'bitrate': 1000000},
                    'limits': {'max_speed_mps': .5, 'max_acceleration_mps2': 1.,
                               'max_yaw_rate_rad_s': 1., 'max_steering_rate_rad_s': 1.,
                               'command_timeout_s': .5, 'feedback_timeout_s': .5},
                    'modules': modules})

    def validate(self):
        d = self.data
        if not isinstance(d, dict) or type(d.get('schema_version')) is not int or d.get('schema_version') != 1:
            raise ConfigError('Unsupported schema_version; expected 1')
        for key in ('name', 'can', 'limits', 'modules'):
            if key not in d:
                raise ConfigError(f'Missing {key}')
        if not isinstance(d['name'], str) or not d['name'].strip():
            raise ConfigError('name must be a nonempty string')
        if not isinstance(d['can'],dict) or d['can'].get('backend') not in ('simulator', 'socketcan', 'waveshare', 'python-can', 'callback'):
            raise ConfigError('Unknown CAN backend')
        _integer(d['can'].get('bitrate'), 'can.bitrate', 10000, 1000000)
        if not isinstance(d['limits'],dict): raise ConfigError('limits must be an object')
        for key in ('max_speed_mps','max_acceleration_mps2','max_yaw_rate_rad_s',
                    'max_steering_rate_rad_s','command_timeout_s','feedback_timeout_s'):
            _number(d['limits'].get(key), f'limits.{key}', True)
        if not isinstance(d['modules'], list) or not 1 <= len(d['modules']) <= 16:
            raise ConfigError('modules must contain between 1 and 16 modules')
        names, positions, steer_ids, drive_ids = set(), set(), set(), set()
        for m in d['modules']:
            if not isinstance(m,dict): raise ConfigError('Each module must be an object')
            name = m.get('name')
            if not isinstance(name, str) or not name or name in names:
                raise ConfigError('Module names must be nonempty and unique')
            names.add(name)
            for key in ('x_m','y_m','wheel_radius_m','drive_gear_ratio'):
                _number(m.get(key), f'{name}.{key}', key not in ('x_m','y_m'))
            position = (m['x_m'], m['y_m'])
            if position in positions:
                raise ConfigError('Vehicle module positions overlap')
            positions.add(position)
            for part, seen, low, high in [('steering',steer_ids,1,127),('drive',drive_ids,0,62)]:
                if not isinstance(m.get(part), dict):
                    raise ConfigError(f'Missing {name}.{part}')
                p = m[part]
                _integer(p.get('node_id'), f'{name}.{part}.node_id', low, high)
                if p['node_id'] in seen:
                    raise ConfigError(f'Duplicate {part} node ID')
                seen.add(p['node_id'])
                if p.get('direction') not in (-1, 1) or isinstance(p.get('direction'), bool):
                    raise ConfigError(f'{name}.{part}.direction must be +1 or -1')
            s = m['steering']
            for key in ('zero_offset_rad','min_angle_rad','max_angle_rad'):
                _number(s.get(key), f'{name}.steering.{key}')
            lo, hi = s['min_angle_rad'], s['max_angle_rad']
            if not lo < hi or lo < -math.radians(225) or hi > math.radians(225):
                raise ConfigError(f'{name}: steering bounds must be ordered within +/-225 degrees')
            if (lo < -math.pi or hi > math.pi) and s.get('experimental_extended_range') is not True:
                raise ConfigError(f'{name}: extended steering travel requires experimental_extended_range')
            for key,maximum in [('current_limit_a',90),('speed_limit_rad_s',20)]:
                if s.get(key) is not None:
                    _number(s[key],f'{name}.steering.{key}',True)
                    if s[key]>maximum: raise ConfigError(f'{name}.steering.{key} exceeds controller range')
            for part, fields in [('steering',('configured','experimental_extended_range','reference_confirmed')),
                                 ('drive',('calibrated',)), ('encoder',('spec_confirmed',))]:
                for key in fields:
                    if not isinstance(m.get(part, {}).get(key), bool):
                        raise ConfigError(f'{name}.{part}.{key} must be boolean')
            _integer(m['drive'].get('axis'), f'{name}.drive.axis', 1, 2)
            if type(m['drive'].get('watchdog_verified')) is not bool:
                raise ConfigError('R1 motor driver watchdog verification must be boolean')
            if m['drive'].get('model') != 'R1 motor driver':
                raise ConfigError(f'{name}: expected R1 motor driver')
            if not isinstance(m['drive'].get('firmware'), str):
                raise ConfigError(f'{name}: drive firmware must be a version string')
            enc = m.get('encoder', {})
            _integer(enc.get('ppr'), f'{name}.encoder.ppr', 1, 100000000)
            if type(enc.get('quadrature')) is not int or enc.get('quadrature') not in (1,2,4):
                raise ConfigError('encoder.quadrature must be 1, 2, or 4')
            if enc.get('index_present') is not None and type(enc.get('index_present')) is not bool:
                raise ConfigError('encoder.index_present must be boolean or null')
            motor = m.get('motor', {})
            for key in ('pole_pairs','torque_constant_nm_a','calibration_current_a',
                        'resistance_calib_max_voltage','current_limit_a','voltage_v'):
                if key not in motor:
                    raise ConfigError(f'Missing {name}.motor.{key}')
                if motor[key] is not None:
                    _number(motor[key], f'{name}.motor.{key}', True)
            if motor['pole_pairs'] is not None:
                _integer(motor['pole_pairs'], f'{name}.motor.pole_pairs', 1, 1000)
            _number(motor['voltage_v'], f'{name}.motor.voltage_v', True)
        return self

    @classmethod
    def load(cls, path):
        try:
            data = json.loads(Path(path).read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise ConfigError(f'Could not load configuration: {exc}') from exc
        for m in data.get('modules', []):
            m.get('steering', {})['reference_confirmed'] = False
            m.get('steering', {}).pop('reference_shift_rad',None)
        return cls(data)

    def save(self, path):
        self.validate()
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        data = self.to_dict()
        for m in data['modules']:
            m['steering']['reference_confirmed'] = False
            m['steering'].pop('reference_shift_rad',None)
        fd, temporary = tempfile.mkstemp(prefix=path.name + '.', dir=path.parent)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8', newline='\n') as handle:
                json.dump(data, handle, indent=2, allow_nan=False)
                handle.write('\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)


default_module = Config.default_module
default_vehicle = Config.default_vehicle
