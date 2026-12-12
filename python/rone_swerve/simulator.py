"""Deterministic CAN-level simulator; never asserts hardware qualification."""
from collections import deque
import math
import struct
import time
from .transports import Frame
from .errors import TransportError


class SimulatorTransport:
    def __init__(self, config):
        self.config = config
        self.queue, self.sent = deque(), []
        self.connected = False
        self.missing = set()  # ('rs04'|'r1_driver', node_id)
        self.faults = {}
        self.steering, self.drive, self.params = {}, {}, {}
        self.last = None
        for m in config.modules:
            sid, did = m['steering']['node_id'], m['drive']['node_id']
            self.steering[sid] = {'position': 0., 'target': 0., 'mode': 0, 'serial':0x524f4e450000+sid}
            self.drive[did] = {'rpm': [0, 0], 'counts': [0., 0.]}
            self.params[sid] = {0x7005: ('B',5), 0x7019: ('f',0.), 0x7028: ('I',20000),
                                0x7029: ('B',1), 0x7017: ('f',1.), 0x7018: ('f',1.)}

    def open(self):
        self.connected = True
        self.last = None
        self.queue.clear()
        for s in self.steering.values(): s['mode'] = 0
        for d in self.drive.values(): d['rpm'] = [0, 0]
        self.advance(time.monotonic(), force=True)

    def close(self):
        self.connected = False
        self.queue.clear()

    def _add(self, protocol, node, aid, data, extended=False):
        if (protocol, node) not in self.missing:
            self.queue.append(Frame(aid, data, time.monotonic(), extended))

    def _rs_feedback(self, node):
        s = self.steering[node]
        def u(v, lo, hi): return max(0, min(65535, round((v-lo)/(hi-lo)*65535)))
        aid = (2 << 24) | (s['mode'] << 22) | ((self.faults.get(('rs04',node),0)&63) << 16) | (node << 8) | 253
        self._add('rs04',node,aid,struct.pack('>HHHH',u(s['position'],-4*math.pi,4*math.pi),32768,32768,250),True)

    def advance(self, now, force=False):
        if not self.connected: return
        dt = 0. if self.last is None else max(0., min(now-self.last,.1))
        if self.last is not None and dt < .01 and not force: return
        self.last = now
        for node,s in self.steering.items():
            if s['mode'] == 2:
                delta = s['target']-s['position']
                s['position'] += max(-dt*2,min(dt*2,delta))
            self._rs_feedback(node)
        for node, drive in self.drive.items():
            first, second = drive['rpm']
            for axis, rpm in enumerate(drive['rpm']):
                drive['counts'][axis] += dt * rpm * 4096 / 60
            a, b = (round(value) for value in drive['counts'])
            start = 0x1801E001 + 3 * node
            fault = self.faults.get(('r1_driver', node), 0)
            speed = struct.pack('>BBhhH', 0, 25, second, first, 480)
            status = struct.pack('>HHI', b % 4096, a % 4096, fault)
            position = struct.pack('>II', b & 0xffffffff, a & 0xffffffff)
            for offset, payload in enumerate((speed, status, position)):
                self._add('r1_driver', node, start + offset, payload, True)

    def send(self, frame):
        if not self.connected: raise TransportError('Simulator disconnected')
        self.sent.append(frame)
        self.sent[:] = self.sent[-5000:]
        aid, data = frame.arbitration_id, frame.data
        if frame.is_extended_id and aid - 0x1801E600 in self.drive:
            node = aid - 0x1801E600
            flags, second, _, first, _, _ = struct.unpack('>BhBhBB', data)
            self.drive[node]['rpm'] = [first if flags & 2 else 0, second if flags & 1 else 0]
            return
        if frame.is_extended_id:
            node, cmd = aid&255, (aid>>24)&31
            if node not in self.steering or ('rs04',node) in self.missing: return
            s = self.steering[node]
            if cmd==0: self._add('rs04',node,(node<<8)|254,struct.pack('<Q',s['serial']),True)
            elif cmd==3: s['mode']=2; self._rs_feedback(node)
            elif cmd==4: s['mode']=0; self._rs_feedback(node)
            elif cmd==6: s['position']=s['target']=0.; self._rs_feedback(node)
            elif cmd==7:
                new = (aid>>16)&255
                self.steering[new] = self.steering.pop(node)
                self.params[new] = self.params.pop(node)
            elif cmd==17 and len(data)>=2:
                idx=struct.unpack_from('<H',data)[0]
                fmt,value = self.params[node].get(idx,('f',0.))
                if idx==0x7019: value=s['position']
                self._add('rs04',node,(17<<24)|(node<<8)|253,
                          struct.pack('<H',idx)+b'\0\0'+struct.pack('<'+fmt,value).ljust(4,b'\0'),True)
            elif cmd==18 and len(data)==8:
                idx=struct.unpack_from('<H',data)[0]
                fmt=self.params[node].get(idx,('f',0.))[0]
                value=struct.unpack_from('<'+fmt,data,4)[0]
                self.params[node][idx]=(fmt,value)
                if idx==0x7016: s['target']=value
                self._rs_feedback(node)
            elif cmd==22: self._rs_feedback(node)
            return
    def recv(self, timeout=0):
        deadline=time.monotonic()+timeout
        while self.connected:
            if self.queue: return self.queue.popleft()
            self.advance(time.monotonic())
            if self.queue: return self.queue.popleft()
            if time.monotonic() >= deadline: return None
            time.sleep(min(.002,max(0,deadline-time.monotonic())))
        return None
