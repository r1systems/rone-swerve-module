"""Export a canonical profile, allocation-free C config and ROS artifacts."""
import json
from pathlib import Path
from .config import Config


def c_header(config):
    config.validate()
    lines=['/* Generated RONE configuration. Session references are never exported. */',
           '#ifndef RONE_GENERATED_CONFIG_H','#define RONE_GENERATED_CONFIG_H',
           '#include <rone/rone.h>','/* Check external R1 motor driver setup and timeout before starting. */',f'#define RONE_CONFIG_MODULE_COUNT {len(config.modules)}',
           'static const rone_module_config rone_config_modules[RONE_CONFIG_MODULE_COUNT] = {']
    for m in config.modules:
        s,d=m['steering'],m['drive']
        values=[m['x_m'],m['y_m'],m['wheel_radius_m'],m['drive_gear_ratio'],s['min_angle_rad'],s['max_angle_rad'],
                s['zero_offset_rad'],s['direction'],d['direction'],s['node_id'],d['node_id'],
                int(s['configured']),int(d['calibrated']),int(s['experimental_extended_range']),int(d['watchdog_verified']),d['axis'] - 1]
        lines.append('  {'+', '.join(str(v) for v in values)+'},')
    lines += ['};','static const rone_limits rone_config_limits = {'+', '.join(str(config['limits'][k]) for k in
              ('max_speed_mps','max_acceleration_mps2','max_yaw_rate_rad_s','max_steering_rate_rad_s','command_timeout_s','feedback_timeout_s'))+'};',
              '#endif','']
    return '\n'.join(lines)


def export_bundle(config,directory):
    if not isinstance(config,Config): config=Config.from_dict(config)
    root=Path(directory); root.mkdir(parents=True,exist_ok=True)
    config.save(root/'rone.json')
    (root/'rone_config.h').write_text(c_header(config),encoding='utf-8')
    from .ros_generation import robot_description, controller_parameters
    (root/'rone.urdf').write_text(robot_description(config.to_dict()),encoding='utf-8')
    parameters=controller_parameters(config.to_dict())
    # JSON is a YAML 1.2 subset and accepted by ROS parameter parsers.
    (root/'rone.yaml').write_text(parameters if isinstance(parameters,str) else json.dumps(parameters,indent=2)+'\n',encoding='utf-8')
    return {name:str((root/name).resolve()) for name in ('rone.json','rone_config.h','rone.yaml','rone.urdf')}
