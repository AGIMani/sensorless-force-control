"""Acknowledged linear-motor gravity lifecycle. The motion worker owns all sends."""
import math
import secrets
import struct
import threading
import time

LINEAR_IDS = tuple(f'S{i:02d}' for i in range(18) if i not in (6, 7, 14, 15))


def motor_address(mid):
    if mid not in LINEAR_IDS:
        raise ValueError('当前前馈固件仅支持已核验的直线关节：' + str(mid))
    slot = int(mid[1:])
    return slot // 8, slot % 8 + 1


class GravityMotorLink:
    def __init__(self, send, pack, *, clock=time.monotonic, wait=time.sleep,
                 cancelled=lambda: False, connected=lambda: True, record=lambda *args: None):
        self.send, self.pack = send, pack
        self.clock, self.wait = clock, wait
        self.cancelled, self.connected, self.record = cancelled, connected, record
        self.lock = threading.RLock()
        self.pending = None
        self.token = secrets.randbelow(256)
        self.motors, self.values = [], {}
        self.next_poll, self.index = 0., 0
        self.first_frame_deadline = None

    def _begin(self, mid, cmd):
        if not self.connected():
            raise RuntimeError('前馈连接已切换或升级占用')
        bus, node = motor_address(mid)
        with self.lock:
            self.token = (self.token + 1) & 255
            self.pending = dict(mid=mid, bus=bus, node=node, cmd=cmd, token=self.token,
                                deadline=self.clock()+.15, reply=None)
            payload = bytes((bus, node, cmd, self.token))
        self.send(self.pack(0x2D, payload))

    def observe(self, payload):
        if len(payload) != 18:
            return
        bus, node, physical, source, version, status, token, cmd, g, r = payload[:10]
        received, applied = struct.unpack_from('<2f', payload, 10)
        if source != 2 or version != 1 or (g, r) != (71, 82):
            return
        expected = 5 if (bus, node) == (2, 2) else node
        if physical != expected or not all(math.isfinite(x) and abs(x) <= 1.001 for x in (received, applied)):
            return
        with self.lock:
            p = self.pending
            if p is None or self.clock() > p['deadline'] or (bus,node,cmd,token) != (p['bus'],p['node'],p['cmd'],p['token']):
                return
            p['reply'] = dict(status=status, received_a=received, applied_a=applied,
                              received_at=self.clock(), protocol_version=version)

    def _finish(self, require_armed):
        with self.lock:
            p = self.pending
            if p is None or p['reply'] is None:
                return None
            reply = p['reply']
            self.pending = None
            self.values[p['mid']] = reply
        self.record('gravity_motor_status', dict(motor=p['mid'], command=p['cmd'], **reply))
        if require_armed and (reply['status'] & 1 == 0 or reply['status'] & (4 | 8 | 32)):
            raise RuntimeError(f"{p['mid']} 未启用或已撤销重力前馈（状态 {reply['status']}）；请确认回零、位置模式和电机固件")
        if reply['status'] & 64 and (reply['status'] & 2 or abs(reply['applied_a']) > 1e-6):
            raise RuntimeError(p['mid'] + ' 短接暂停状态仍报告主动前馈电流，已停止发送')
        if p['cmd'] == 2 and (reply['status'] & 1 or abs(reply['received_a']) > 1e-6 or abs(reply['applied_a']) > 1e-6):
            raise RuntimeError(p['mid'] + ' 未确认重力电流清零')
        return reply

    def _request(self, mid, cmd):
        self._begin(mid, cmd)
        while True:
            if not self.connected() or (cmd != 2 and self.cancelled()):
                raise InterruptedError('前馈电机握手已停止或连接已切换')
            result = self._finish(cmd == 3)
            if result is not None:
                return result
            if self.clock() >= self.pending['deadline']:
                raise TimeoutError(mid + ' 未应答重力前馈接口；请更新对应电机固件')
            self.wait(.001)

    def arm(self, motors):
        self.motors = list(motors)  # Includes potentially armed axes even on partial handshake failure.
        # Motor lease is 150 ms from ARM receipt, not from the last acknowledgement.
        # Reserve at least 50 ms for sender/transport latency and fail before any motion.
        self.first_frame_deadline = self.clock() + .100
        for mid in self.motors:
            self._request(mid, 3)
        self.before_frame()
        self.next_poll = self.clock()
        return dict(self.values)

    def before_frame(self):
        if self.first_frame_deadline is not None and self.clock() >= self.first_frame_deadline:
            raise TimeoutError('电机确认或首次发包准备超过 100 ms，已撤销启动；请检查通信，不会自动恢复')

    def frame_sent(self):
        self.first_frame_deadline = None

    def poll(self):
        self._finish(True)
        stamp = self.clock()
        if self.pending is not None and stamp >= self.pending['deadline']:
            raise TimeoutError(self.pending['mid'] + ' 重力状态回读超时，已停止前馈')
        if self.pending is None and self.motors and stamp >= self.next_poll:
            self._begin(self.motors[self.index % len(self.motors)], 0)
            self.index += 1
            self.next_poll = stamp + .02
            self._finish(True)
        with self.lock:
            return {mid: dict(value, age_ms=max(0., stamp-value['received_at'])*1000.) for mid,value in self.values.items()}

    def clear(self):
        errors = []
        for mid in self.motors:
            try:
                self._request(mid, 2)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError('；'.join(errors))
        return True
