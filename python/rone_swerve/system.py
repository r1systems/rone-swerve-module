"""One receive owner, bounded native kinematics and explicit motion lifecycle."""
from collections import deque
from copy import deepcopy
import math
import struct
import time
import threading
from .config import Config
from .errors import SDKError, CommissioningError
from .transports import Frame, make_transport


DRIVE_TIMES = ('drive_received_at', 'speed_received_at', 'status_received_at')


def native():
    try: from . import _native
    except ImportError as exc: raise SDKError('Build/install RONE native core: python -m pip install -e .') from exc
    return _native


class SwerveSystem:
    def __init__(self, config, transport=None):
        self.config=config if isinstance(config,Config) else Config.from_dict(config)
        self.transport=transport or make_transport(self.config)
        self.connected=self.running=False
        self.fault=None
        self.journal=deque(maxlen=5000)
        self._last_tick=self._last_command=self._last_poll=None
        self._twist=(0.,0.,0.)
        self._manual={}
        self.devices=[]
        self.bindings={}
        self.cancel_event=threading.Event()
        self._feedback={m['name']:self._blank(m) for m in self.config.modules}

    @staticmethod
    def _blank(m):
        return {'name':m['name'],'steering_angle_rad':None,'steering_target_rad':0.,
                'drive_position_rad':None,'drive_velocity_rad_s':None,'drive_target_mps':0.,
                'steering_received_at':None,'drive_received_at':None,
                'status_received_at':None, 'speed_received_at':None, 'encoder_phase':None,
                'ready':False,'fault':None,'temperature_c':None,'bus_voltage_v':None,
                'drive_temperature_c':None,'steering_mode':None}

    @property
    def simulated(self):
        from .simulator import SimulatorTransport
        return isinstance(self.transport,SimulatorTransport)

    def _module(self,name):
        for m in self.config.modules:
            if m['name']==name: return m
        raise SDKError(f'Unknown module {name}')

    def request_cancel(self):
        """Thread-safe cancellation signal; only the receive owner performs CAN I/O."""
        self.cancel_event.set()

    def _check_cancel(self):
        if self.cancel_event.is_set(): raise CommissioningError('Operation cancelled')

    def _send(self,frame):
        if not isinstance(frame,Frame): frame=Frame.native(frame)
        self.transport.send(frame)
        self.journal.append({'direction':'tx','timestamp':time.monotonic(),'id':frame.arbitration_id,
                             'extended':frame.is_extended_id,'data':frame.data.hex(),'rtr':frame.is_remote_frame})

    def _receive(self,timeout=0):
        self._check_cancel()
        frame=self.transport.recv(timeout)
        self._check_cancel()
        if frame is not None:
            self.journal.append({'direction':'rx','timestamp':time.monotonic(),'id':frame.arbitration_id,
                                 'extended':frame.is_extended_id,'data':frame.data.hex(),'rtr':frame.is_remote_frame})
            self._route(frame)
        return frame

    def _pump(self,maximum=512):
        for _ in range(maximum):
            if self._receive(0) is None: break

    def _request(self,frame,predicate,timeout=.5):
        self._check_cancel()
        self._pump() # stale replies cannot satisfy a new transaction
        self._send(frame)
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            response=self._receive(min(.01,max(0,deadline-time.monotonic())))
            if response is not None and predicate(response): return response
        raise CommissioningError('Device response timed out',{'can_id':frame.arbitration_id})

    def _route(self,frame):
        if frame.is_remote_frame: return
        now=frame.timestamp
        if not isinstance(now,(int,float)) or not math.isfinite(now) or now>time.monotonic()+.1:
            raise SDKError('CAN frame has invalid monotonic receipt time')
        decoded=native().decode(frame.arbitration_id,frame.data,frame.is_extended_id,now)
        if not decoded: return
        for m in self.config.modules:
            protocol=decoded.get('protocol')
            p=m['steering'] if protocol=='rs04' else m['drive']
            if p['node_id']!=decoded.get('node_id'): continue
            f=self._feedback[m['name']]
            kind=decoded.get('kind')
            if protocol=='rs04' and kind=='feedback':
                angle=(decoded['position_rad']-p['zero_offset_rad'])*p['direction']
                if not math.isfinite(angle): f['fault']='Nonfinite steering feedback'; continue
                # Physical turn reference for extended steering is explicit, never restored from disk.
                if p.get('reference_confirmed') and 'reference_shift_rad' in p:
                    angle += p['reference_shift_rad']
                f.update(steering_angle_rad=angle,steering_received_at=now,
                         temperature_c=decoded.get('temperature_c'),steering_mode=decoded.get('mode'))
                if decoded.get('faults'): f['fault']=f"RS04 fault {decoded['faults']}"
                if self.running and decoded.get('mode')!=2:
                    p['reference_confirmed']=False
                    p.pop('reference_shift_rad',None)
                    f['fault']='Steering reset or left run mode; establish reference again'
            elif protocol == 'r1_driver':
                field = {'position': 'drive_received_at', 'status': 'status_received_at',
                         'telemetry': 'speed_received_at'}[kind]
                if f[field] is not None and now < f[field]:
                    continue
                f[field] = now
                motor = f"motor{p['axis']}"
                scale = math.tau * p['direction'] / m['drive_gear_ratio']
                if kind == 'position':
                    f['drive_position_rad'] = decoded[motor + '_counts'] * scale / 4096
                elif kind == 'status':
                    f['encoder_phase'] = int(decoded[motor + '_counts'])
                    if decoded['faults']:
                        f['fault'] = f"R1 motor driver fault {decoded['faults']}"
                else:
                    f.update(drive_velocity_rad_s=decoded[motor + '_rpm'] * scale / 60,
                             bus_voltage_v=decoded['bus_voltage_v'],
                             drive_temperature_c=decoded['temperature_c'])
            elif protocol=='rs04' and kind=='error' and (decoded.get('faults') or decoded.get('warnings')):
                f['fault']=f"RS04 fault {decoded.get('faults')}/{decoded.get('warnings')}"
            elif kind=='identity':
                actual=decoded.get('serial')
                if p.get('serial') and actual!=p['serial']: f['fault']='Device serial differs from configuration'

    def connect(self):
        if self.connected: return self.snapshot()
        self.cancel_event.clear()
        self.config.validate()
        self._feedback={m['name']:self._blank(m) for m in self.config.modules}
        for m in self.config.modules:
            m['steering']['reference_confirmed']=False
            m['steering'].pop('reference_shift_rad',None)
        self.transport.open()
        self.connected=True
        self.running=False
        self.fault=None
        self._last_tick=time.monotonic()
        try:
            self.stop()
            self.discover(scan=False)
        except Exception:
            self.disconnect()
            raise
        return self.snapshot()

    def disconnect(self):
        try:
            if self.connected: self.stop()
        finally:
            self.transport.close()
            self.connected=self.running=False
            for m in self.config.modules: m['steering']['reference_confirmed']=False

    def discover(self,scan=True):
        if not self.connected: raise SDKError('Connect the CAN adapter first')
        if self.running: raise SDKError('Stop motion before rediscovering controllers')
        if scan:
            self.cancel_event.clear()
            devices=[]
            # RS04 identity responses do not reliably carry their source ID. Only one
            # request is outstanding; duplicate factory IDs need individual attachment.
            for node in range(1,128):
                self._check_cancel()
                try:
                    response=self._request(Frame.native(native().rs04_frame(node,0)),lambda r:
                        len(r.data)==8 and ((r.is_extended_id and (r.arbitration_id>>24)&31==0 and r.arbitration_id&255==254)
                                          or (not r.is_extended_id and r.arbitration_id==254)),
                        .002 if self.simulated else .05)
                    devices.append({'protocol':'rs04','node_id':node,'serial':response.data.hex().upper()})
                except CommissioningError:
                    pass
            self._pump()
            deadline = time.monotonic() + (.04 if self.simulated else .35)
            seen = set()
            while time.monotonic() < deadline:
                response = self._receive(.005)
                if response is None or response.is_remote_frame or not response.is_extended_id:
                    continue
                node, part = divmod(response.arbitration_id - 0x1801E001, 3)
                if part == 0 and 0 <= node <= 62 and len(response.data) == 8 and node not in seen:
                    devices.append({'protocol': 'r1_driver', 'node_id': node})
                    seen.add(node)
            self.devices=devices
        for m in self.config.modules:
            sid = m['steering']['node_id']
            if m['steering'].get('serial'):
                try:
                    self.commission('identify', m['name'], _preserve_cancel=True)
                except CommissioningError:
                    self._check_cancel()
                    self._feedback[m['name']]['fault'] = 'Steering serial could not be verified'
            self._send(native().rs04_read(sid,0x7019))
            self._send(native().rs04_disable(sid))
        deadline=time.monotonic()+(.03 if self.simulated else .35)
        while time.monotonic()<deadline: self._receive(.005)
        return self.snapshot()

    def requirements(self,module_name):
        m=self._module(module_name); f=self._feedback[module_name]; missing=[]
        if not self.connected: missing.append('Connect CAN adapter')
        now=time.monotonic(); timeout=self.config['limits']['feedback_timeout_s']
        for label,key in [('steering','steering_received_at'),('R1 motor driver position','drive_received_at'),
                          ('R1 motor driver speed','speed_received_at'), ('R1 motor driver status','status_received_at')]:
            if f[key] is None or now-f[key]>timeout: missing.append(f'Fresh {label} feedback')
        if f['fault']: missing.append(f['fault'])
        if not self.simulated:
            if not m['steering']['configured']: missing.append('Complete steering setup')
            if not m['drive']['calibrated']: missing.append('Confirm R1 motor setup')
            if not m['drive']['watchdog_verified']: missing.append('Verify R1 motor driver communication timeout')
        s = m['steering']
        angle = f['steering_angle_rad']
        extended=s['min_angle_rad'] < -math.pi or s['max_angle_rad'] > math.pi
        ambiguous=angle is not None and abs(abs(angle)-math.pi)<.01
        if (extended or ambiguous) and not s['reference_confirmed']: missing.append('Confirm physical steering reference for this session')
        if angle is not None and not s['min_angle_rad']-.01 <= angle <= s['max_angle_rad']+.01:
            missing.append('Measured steering is outside configured travel')
        return missing

    def _wait(self,predicate,timeout=1.):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            self._receive(.005)
            if predicate(): return
        raise CommissioningError('Timed out waiting for controller state')

    def start(self):
        if self.running: return self.snapshot()
        self.cancel_event.clear()
        if not self.connected: raise SDKError('Connect CAN adapter first')
        self._pump()
        missing={m['name']:self.requirements(m['name']) for m in self.config.modules}
        missing={n:v for n,v in missing.items() if v}
        if missing: raise SDKError('Complete required setup before motion',missing)
        self.fault=None
        try:
            for m in self.config.modules:
                sid = m['steering']['node_id']
                self._rs_write(sid,0x7005,5,'B')
                self._rs_write(sid,0x7028,round(self.config['limits']['command_timeout_s']*20000),'I')
                f=self._feedback[m['name']]
                self._send(native().rs04_position(sid,self._raw_angle(m,f['steering_angle_rad'])))
            for m in self.config.modules:
                sid,did=m['steering']['node_id'],m['drive']['node_id']
                f=self._feedback[m['name']]
                self._send(native().rs04_enable(sid))
                self._send(native().r1_driver_speed(did, m['drive']['axis'], 0., True))
                self._wait(lambda: f['steering_mode'] == 2)
                if f['fault']: raise SDKError(f['fault'])
                f['steering_target_rad']=f['steering_angle_rad']; f['drive_target_mps']=0.
            started = time.monotonic()
            self._wait(lambda: all(row[key] >= started for row in self._feedback.values()
                                   for key in DRIVE_TIMES))
            for module in self.config.modules:
                missing = self.requirements(module['name'])
                if missing:
                    raise SDKError('Startup feedback failed', missing)
                if self._feedback[module['name']]['steering_mode'] != 2:
                    raise SDKError('Steering left run mode during startup')
            self._last_command=self._last_tick=time.monotonic()
            self._twist=(0.,0.,0.); self._manual={}; self.running=True
        except Exception:
            self.stop(); raise
        return self.snapshot()

    def stop(self):
        self.running=False
        self._twist=(0.,0.,0.); self._manual={}; failures=[]
        for m in self.config.modules:
            self._feedback[m['name']]['drive_target_mps']=0.
            if self.connected:
                drive = m['drive']
                disable = native().r1_driver_speed(drive['node_id'], drive['axis'], 0., False)
                for frame in (disable, disable, disable, native().rs04_disable(m['steering']['node_id'])):
                    try: self._send(frame)
                    except Exception as exc: failures.append(str(exc))
        if failures: self.fault='Stop transmission failed: '+'; '.join(failures)
        return self.snapshot()

    def command(self,vx,vy,wz):
        if not self.running: raise SDKError('Start the motion session first')
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (vx,vy,wz)):
            raise SDKError('Command values must be finite')
        limit=self.config['limits']['max_yaw_rate_rad_s']
        self._twist=(float(vx),float(vy),max(-limit,min(limit,float(wz))))
        self._manual={}; self._last_command=time.monotonic()

    def command_module(self,name,angle_rad,speed_mps):
        m=self._module(name)
        if not self.running: raise SDKError('Start the motion session first')
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in (angle_rad,speed_mps)):
            raise SDKError('Module command values must be finite')
        if not m['steering']['min_angle_rad'] <= angle_rad <= m['steering']['max_angle_rad']:
            raise SDKError('Requested steering angle is outside physical travel')
        if abs(speed_mps)>self.config['limits']['max_speed_mps']: raise SDKError('Requested wheel speed exceeds configured limit')
        self._manual={name:(angle_rad,speed_mps)}; self._twist=(0.,0.,0.); self._last_command=time.monotonic()

    def _raw_angle(self,m,angle):
        s=m['steering']
        return (angle-s.get('reference_shift_rad',0.))*s['direction']+s['zero_offset_rad']

    def tick(self,now=None):
        if not self.connected: return self.snapshot()
        now=time.monotonic() if now is None else now
        try:
            if self.simulated: self.transport.advance(now)
            self._pump()
            dt=max(0.,min(.1,now-(self._last_tick if self._last_tick is not None else now)))
            self._last_tick=now
            if self.running:
                if now-self._last_command>self.config['limits']['command_timeout_s']: raise SDKError('Command timeout')
                for m in self.config.modules:
                    f=self._feedback[m['name']]
                    if f['fault']: raise SDKError(f"{m['name']}: {f['fault']}")
                    for key in ('steering_received_at', *DRIVE_TIMES):
                        if f[key] is None or now-f[key]>self.config['limits']['feedback_timeout_s']:
                            raise SDKError(f"{m['name']}: stale {key}")
                modules=self.config.modules; limits=self.config['limits']
                measured=[self._feedback[m['name']]['steering_angle_rad'] for m in modules]
                previous=[(self._feedback[m['name']]['steering_target_rad'],self._feedback[m['name']]['drive_target_mps']) for m in modules]
                geometries=[dict(x_m=m['x_m'],y_m=m['y_m'],**{k:m['steering'][k] for k in ('min_angle_rad','max_angle_rad')}) for m in modules]
                targets=native().solve(geometries,measured,previous,*self._twist,dt,
                                       limits['max_speed_mps'],limits['max_acceleration_mps2'],limits['max_steering_rate_rad_s'])
                if self._manual:
                    requested=[self._manual.get(m['name'],(previous[i][0],0.)) for i,m in enumerate(modules)]
                    targets=native().shape(geometries,measured,previous,requested,dt,limits['max_speed_mps'],
                                           limits['max_acceleration_mps2'],limits['max_steering_rate_rad_s'])
                for i,m in enumerate(modules):
                    angle,speed=targets[i]
                    f=self._feedback[m['name']]
                    f.update(steering_target_rad=angle,drive_target_mps=speed)
                    sid=m['steering']['node_id']
                    self._request(Frame.native(native().rs04_position(sid,self._raw_angle(m,angle))),
                                  lambda frame: frame.is_extended_id and (frame.arbitration_id>>24)&31==2 and (frame.arbitration_id>>8)&255==sid,
                                  timeout=min(.15,limits['feedback_timeout_s']))
                    turns=speed/(2*math.pi*m['wheel_radius_m'])*m['drive_gear_ratio']*m['drive']['direction']
                    # Steering replies can deliver a fault from any corner while we wait.
                    for row in self._feedback.values():
                        if row['fault']:
                            raise SDKError(row['fault'])
                    if time.monotonic() - self._last_command > limits['command_timeout_s']:
                        raise SDKError('Command timeout')
                    self._send(native().r1_driver_speed(m['drive']['node_id'], m['drive']['axis'], turns * 60, True))
            if self._last_poll is None or now-self._last_poll>.1:
                self._last_poll=now
                for m in self.config.modules:
                    if not self.running: self._send(native().rs04_disable(m['steering']['node_id']))

        except Exception as exc:
            self.fault=str(exc)
            self.stop()
        return self.snapshot()

    def _rs_read(self,node,index,kind='f'):
        frame=self._request(Frame.native(native().rs04_read(node,index)),
                            lambda f: f.is_extended_id and (f.arbitration_id>>24)&31==17 and (f.arbitration_id>>8)&255==node
                            and len(f.data)==8 and struct.unpack_from('<H',f.data)[0]==index)
        return struct.unpack_from('<'+kind,frame.data,4)[0]

    def _rs_write(self,node,index,value,kind='f'):
        self._send(native().rs04_write(node,index,value,kind))
        actual=self._rs_read(node,index,kind)
        equal=math.isclose(actual,value,rel_tol=1e-5,abs_tol=1e-6) if kind=='f' else actual==value
        if not equal: raise CommissioningError(f'RS04 {index:#x} readback mismatch')
        return actual

    def commission(self,action,module_name,_preserve_cancel=False,**params):
        from .commissioning import commission
        if not self.running and not _preserve_cancel: self.cancel_event.clear()
        try:
            return commission(self,action,module_name,**params)
        except Exception:
            if self.cancel_event.is_set(): self.stop()
            raise

    def confirm_reference(self,name,angle_rad):
        return self.commission('reference',name,angle_rad=angle_rad)

    def snapshot(self):
        rows=[]
        for m in self.config.modules:
            f=deepcopy(self._feedback[m['name']]); f['ready']=not self.requirements(m['name'])
            rows.append(f)
        return {'connected':self.connected,'running':self.running,'backend':self.config['can']['backend'],
                'fault':self.fault,'modules':rows,'config':self.config.to_dict(),'simulated':self.simulated,
                'devices':deepcopy(self.devices),'bindings':deepcopy(self.bindings)}

    def __enter__(self): self.connect(); return self
    def __exit__(self,*args): self.disconnect()
