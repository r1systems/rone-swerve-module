"""Resumable embedded device setup with readback; no repeated acknowledgment gates."""
import math
import time
from .config import Config
from .errors import CommissioningError
from .transports import Frame


def _positive(params,key,upper=None):
    value=params.get(key)
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0 or (upper and value>upper):
        raise CommissioningError(f'Provide a positive {key}'+(f' <= {upper}' if upper else ''),{'missing':[key]})
    return value


def commission(system,action,module_name,**params):
    from .system import native
    if not system.connected: raise CommissioningError('Connect CAN before commissioning')
    if system.running: raise CommissioningError('Stop the motion session before commissioning')
    m=system._module(module_name); s,d=m['steering'],m['drive']; f=system._feedback[module_name]
    sid,did=s['node_id'],d['node_id']
    if action=='bind':
        node = params.get('steering_source_id')
        serial = params.get('steering_serial')
        matches = [device for device in system.devices
                   if device['protocol'] == 'rs04' and device['node_id'] == node
                   and (serial is None or device['serial'].lower() == str(serial).lower())]
        if len(matches) != 1:
            raise CommissioningError('Select one discovered steering device by node ID and serial')
        bound = {'steering_source_id': node, 'steering_serial': matches[0]['serial']}
        system.bindings[module_name] = bound
        return {'bound': bound, 'next': 'Assign the selected steering controller to the module'}
    if action=='identify':
        frame=system._request(Frame.native(native().rs04_frame(sid,0)),lambda r: len(r.data)==8 and
                              ((r.is_extended_id and (r.arbitration_id>>24)&31==0 and r.arbitration_id&255==254)
                               or (not r.is_extended_id and r.arbitration_id==254)))
        steering_serial=frame.data.hex().upper()
        if s.get('serial') and s['serial'].upper() != steering_serial:
            raise CommissioningError('Connected steering serial differs from saved identity')
        s['serial'] = steering_serial
        return {'steering_serial': steering_serial, 'drive_id': did, 'simulated': system.simulated}
    if action=='assign_ids':
        binding={**system.bindings.get(module_name,{}),**params}
        source_sid=binding.get('steering_source_id',sid)
        if not isinstance(source_sid, int) or not 1 <= source_sid <= 127:
            raise CommissioningError('Invalid steering ID')
        if params.get('drive_id', did) != did:
            raise CommissioningError('Program R1 motor driver CAN IDs via USB, then update the disconnected profile')
        candidate=system.config.to_dict(); cm=next(x for x in candidate['modules'] if x['name']==module_name)
        ns=params.get('steering_id',sid); nd=params.get('drive_id',did)
        cm['steering']['node_id']=ns; cm['drive']['node_id']=nd; Config(candidate)
        if ns != source_sid:
            try:
                system._request(Frame.native(native().rs04_frame(ns,0)),
                                lambda r: len(r.data)==8 and r.arbitration_id&255==254, .12)
            except CommissioningError:
                system._check_cancel()
            else:
                raise CommissioningError('Destination steering ID is occupied')
            system._send(native().rs04_set_id(source_sid,ns))
            reply=system._request(Frame.native(native().rs04_frame(ns,0)),lambda r: len(r.data)==8 and r.arbitration_id&255==254)
            if binding.get('steering_serial') and reply.data.hex().lower()!=binding['steering_serial'].lower():
                raise CommissioningError('Steering identity changed during ID assignment')
            s['node_id']=ns; s['configured']=False
        if binding.get('steering_serial'):
            s['serial'] = binding['steering_serial']
        system.bindings.pop(module_name, None)
        return {'steering_id':ns,'drive_id':nd,'persisted':False,'next':'Save, power-cycle, and read back IDs'}
    if action=='steering_setup':
        candidate=system.config.to_dict(); cm=next(x for x in candidate['modules'] if x['name']==module_name)
        for key in ('direction','zero_offset_rad','min_angle_rad','max_angle_rad','experimental_extended_range'):
            if key in params: cm['steering'][key]=params[key]
        Config(candidate)
        if system.simulated:
            current=params.get('current_limit_a',1.); speed=params.get('speed_limit_rad_s',1.)
        else:
            current=_positive({**s,**params},'current_limit_a',90); speed=_positive({**s,**params},'speed_limit_rad_s',20)
        system._send(native().rs04_disable(sid))
        for index,value,fmt in [(0x7005,5,'B'),(0x7029,1,'B'),(0x7018,current,'f'),(0x7017,speed,'f'),
                                (0x7028,round(system.config['limits']['command_timeout_s']*20000),'I')]:
            system._rs_write(sid,index,value,fmt)
        s.update(cm['steering']); s['configured']=not system.simulated; s['reference_confirmed']=False
        s['current_limit_a']=current; s['speed_limit_rad_s']=speed
        return {'configured':True,'persisted':False,'simulated':system.simulated}
    if action in ('reference','set_zero'):
        if f['steering_received_at'] is None or time.monotonic()-f['steering_received_at']>system.config['limits']['feedback_timeout_s']:
            raise CommissioningError('Obtain fresh steering feedback first')
        if action=='set_zero':
            system._send(native().rs04_disable(sid))
            system._send(native().rs04_zero(sid))
            position=system._rs_read(sid,0x7019)
            if abs(position)>.02: raise CommissioningError('Mechanical zero readback is not near zero')
            s['zero_offset_rad']=0.; s['reference_shift_rad']=0.; f['steering_angle_rad']=0.
        else:
            angle=params.get('angle_rad')
            if not isinstance(angle,(int,float)) or not math.isfinite(angle) or not s['min_angle_rad']<=angle<=s['max_angle_rad']:
                raise CommissioningError('Provide physical angle_rad within steering travel')
            raw=system._rs_read(sid,0x7019)
            base=(raw-s['zero_offset_rad'])*s['direction']
            shift=round((angle-base)/(2*math.pi))*2*math.pi
            if abs(base+shift-angle)>.05:
                raise CommissioningError('Reference disagrees with encoder phase; set mechanical zero or correct mounting offset')
            s['reference_shift_rad']=shift; f['steering_angle_rad']=base+shift
        s['reference_confirmed']=True
        return {'reference_confirmed':True,'session_only':True,'angle_rad':f['steering_angle_rad']}
    if action == 'drive_setup':
        system._pump()
        from .system import DRIVE_TIMES
        now = time.monotonic()
        if f['fault'] or any(f[key] is None or now - f[key] > system.config['limits']['feedback_timeout_s']
                             for key in DRIVE_TIMES):
            raise CommissioningError('Require fresh, fault-free R1 motor driver telemetry')
        if not system.simulated:
            if params.get('setup_verified') is not True or params.get('watchdog_verified') is not True:
                raise CommissioningError('Verify R1 motor driver setup and communication timeout externally')
            d.update(calibrated=True, watchdog_verified=True)
        return {'simulated': system.simulated, 'drive_id': did, 'axis': d['axis']}
    if action=='readback':
        values={'steering':{key:system._rs_read(sid,index,fmt) for key,index,fmt in
                            [('run_mode',0x7005,'B'),('watchdog_ticks',0x7028,'I'),('position_rad',0x7019,'f'),
                             ('zero_range',0x7029,'B'),('current_limit_a',0x7018,'f'),('speed_limit_rad_s',0x7017,'f')]}}
        values['drive'] = {key: f[key] for key in ('drive_velocity_rad_s', 'bus_voltage_v', 'drive_temperature_c', 'drive_received_at')}
        return values
    if action=='save':
        system._request(Frame.native(native().rs04_save(sid)),lambda r: r.is_extended_id and
                        ((r.arbitration_id>>24)&31==2 and (r.arbitration_id>>8)&255==sid or (r.arbitration_id>>24)&31==0 and r.arbitration_id&255==254))
        s['reference_confirmed']=False
        return {'save_requested':True,'persistence_verified':False,'next':'Power-cycle controllers, reconnect, identify and read back settings'}
    raise CommissioningError(f'Unknown commissioning action {action}')
