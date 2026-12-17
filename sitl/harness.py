"""
Test harness for ArduCopter SITL - Dassault UAV Challenge team.

Starts a fresh SITL instance, connects as the ground station (GCS),
logs telemetry at 10 Hz (sim time), uploads missions and fences,
and offers small helpers to run scripted flight tests.
"""
import csv
import math
import os
import shutil
import subprocess
import threading
import time

from pymavlink import mavutil

AP = os.environ.get('ARDUPILOT_DIR', os.path.expanduser('~/ardupilot'))
RESULTS = os.environ.get('SIM_RESULTS', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'results', 'sitl_runs'))
RUNS = os.environ.get('SIM_RUNS', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'runs'))
BIN = f'{AP}/build/sitl/bin/arducopter'
DEFAULTS = f'{AP}/Tools/autotest/default_params/copter.parm'
HOME = (48.8490, 2.3945, 50.0, 0.0)   # arbitrary test field (lat, lon, alt AMSL, heading)
R_EARTH = 6378137.0
C = mavutil.mavlink

# Team parameters applied to every test (safety + payload + radio switches)
BASE_PARAMS = {
    # --- failsafes ---
    'FS_THR_ENABLE': 1,        # RC loss -> RTL
    'FS_GCS_ENABLE': 1,        # ground-station link loss -> RTL
    'FS_GCS_TIMEOUT': 5,
    'FS_EKF_ACTION': 1,        # navigation (EKF) failure -> LAND
    'BATT_LOW_VOLT': 10.5,     # SITL battery is 3S (12.6 V); thresholds scaled to it
    'BATT_CRT_VOLT': 10.0,
    'BATT_FS_LOW_ACT': 2,      # low battery -> RTL
    'BATT_FS_CRT_ACT': 1,      # critical battery -> LAND
    'BATT_LOW_TIMER': 5,
    # --- geofence (50 m x 100 m area, 30 m ceiling) ---
    'FENCE_ENABLE': 1,
    'FENCE_TYPE': 5,           # max altitude + polygon
    'FENCE_ALT_MAX': 30,
    'FENCE_ACTION': 1,         # breach -> RTL (or LAND if RTL impossible)
    'FENCE_MARGIN': 2,
    # --- return to launch ---
    'RTL_ALT': 1500,           # 15 m
    # --- payload release (servo gripper on output 9) ---
    'GRIP_ENABLE': 1,
    'GRIP_TYPE': 1,
    'SERVO9_FUNCTION': 28,
    # --- radio switches ---
    'RC6_OPTION': 31,          # pilot kill switch = motor emergency stop
    'FLTMODE_CH': 5,
    'FLTMODE1': 5,             # switch low  -> LOITER (pilot takeover)
    'FLTMODE4': 3,             # switch mid  -> AUTO
    'FLTMODE6': 3,             # switch high -> AUTO (default position in SITL)
}

# Flight area polygon (north, east) metres from home: 100 m N-S x 50 m E-W
AREA = [(-30, -25), (70, -25), (70, 25), (-30, 25)]


def offset(lat, lon, dn, de):
    return (lat + math.degrees(dn / R_EARTH),
            lon + math.degrees(de / (R_EARTH * math.cos(math.radians(lat)))))


def ne(lat, lon, lat0=HOME[0], lon0=HOME[1]):
    dn = math.radians(lat - lat0) * R_EARTH
    de = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return dn, de


class Sim:
    def __init__(self, name, params=None, speedup=5, outdir=RESULTS):
        self.name = name
        self.dir = f'{RUNS}/{name}'
        self.outdir = outdir
        os.makedirs(outdir, exist_ok=True)
        for suffix in ('.csv', '_events.csv'):
            if os.path.exists(f'{outdir}/{name}{suffix}'):
                os.remove(f'{outdir}/{name}{suffix}')
        shutil.rmtree(self.dir, ignore_errors=True)
        os.makedirs(self.dir)
        p = dict(BASE_PARAMS)
        p.update(params or {})
        with open(f'{self.dir}/team.parm', 'w') as f:
            for k, v in p.items():
                f.write(f'{k} {v}\n')
        cmd = [BIN, '-S', '--model', 'quad', '--speedup', str(speedup), '-I0', '-w',
               '--home', ','.join(str(x) for x in HOME),
               '--defaults', f'{DEFAULTS},{self.dir}/team.parm']
        self.proc = subprocess.Popen(cmd, cwd=self.dir, stdout=open(f'{self.dir}/sitl.out', 'w'),
                                     stderr=subprocess.STDOUT)
        time.sleep(2)
        for _ in range(30):
            try:
                self.m = mavutil.mavlink_connection('tcp:127.0.0.1:5760', source_system=255,
                                                    source_component=190)
                break
            except Exception:
                time.sleep(1)
        self.m.wait_heartbeat(timeout=30)
        self.rows = []
        self.events = []
        self.t = 0.0
        self.last_log = -1
        self.last_hb = 0
        self.send_hb = True
        self.override = None
        self.last_ovr = 0
        self.servo = {}
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            C.MAV_DATA_STREAM_ALL, 10, 1)
        self.interval('SERVO_OUTPUT_RAW', 50)
        # thread-safe writes + background thread for GCS heartbeat and RC override
        self._lock = threading.Lock()
        orig_write = self.m.write

        def locked_write(buf):
            with self._lock:
                return orig_write(buf)
        self.m.write = locked_write
        self._run = True
        self._th = threading.Thread(target=self._keepalive, daemon=True)
        self._th.start()

    def _keepalive(self):
        while self._run:
            try:
                if self.send_hb:
                    self.m.mav.heartbeat_send(C.MAV_TYPE_GCS, C.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                if self.override:
                    ch = self.override + [0] * (8 - len(self.override))
                    self.m.mav.rc_channels_override_send(self.m.target_system,
                                                         self.m.target_component, *ch[:8])
            except Exception:
                pass
            time.sleep(0.05)

    # ---------------------------------------------------------------- comms
    def interval(self, msg, hz):
        mid = getattr(C, f'MAVLINK_MSG_ID_{msg}')
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     C.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 1e6 / hz, 0, 0, 0, 0, 0)

    def pump(self, dt=0.05):
        """Receive messages, log at 10 Hz, keep GCS heartbeat and RC override alive."""
        end = time.time() + dt
        while time.time() < end:
            msg = self.m.recv_match(blocking=True, timeout=0.02)
            if msg is None:
                continue
            typ = msg.get_type()
            if typ == 'GLOBAL_POSITION_INT':
                self.t = msg.time_boot_ms / 1000.0
                if self.t - self.last_log >= 0.099:
                    self.log_row()
                    self.last_log = self.t
            elif typ == 'SYSTEM_TIME' and msg.time_boot_ms:
                self.t = max(self.t, msg.time_boot_ms / 1000.0)
            elif typ == 'STATUSTEXT':
                self.events.append((self.t, 'text', msg.text))
            elif typ == 'HEARTBEAT' and msg.get_srcComponent() == 1:
                mode = mavutil.mode_string_v10(msg)
                if not self.events or self.mode_now() != mode:
                    self.events.append((self.t, 'mode', mode))
            elif typ == 'SERVO_OUTPUT_RAW':
                self.servo = {i: getattr(msg, f'servo{i}_raw', 0) for i in range(1, 10)}
                self.servo['t'] = msg.time_usec / 1e6
                self.servo_log.append(dict(self.servo)) if hasattr(self, 'servo_log') else None

    def mode_now(self):
        for e in reversed(self.events):
            if e[1] == 'mode':
                return e[2]
        return ''

    def armed(self):
        return self.m.motors_armed()

    def log_row(self):
        g = self.m.messages.get('GLOBAL_POSITION_INT')
        s = self.m.messages.get('SIMSTATE')
        b = self.m.messages.get('SYS_STATUS')
        c = self.m.messages.get('MISSION_CURRENT')
        if g is None or s is None:
            return
        n, e = ne(g.lat / 1e7, g.lon / 1e7)
        tn, te = ne(s.lat / 1e7, s.lng / 1e7) if s else (float('nan'), float('nan'))
        self.rows.append(dict(t=round(self.t, 2), mode=self.mode_now(), armed=int(self.armed()),
                              n=round(n, 3), e=round(e, 3), alt=round(g.relative_alt / 1000, 3),
                              true_n=round(tn, 3), true_e=round(te, 3),
                              volt=round(b.voltage_battery / 1000, 2) if b else '',
                              seq=c.seq if c else '',
                              m1=self.servo.get(1, ''), grip=self.servo.get(9, '')))

    def wait(self, cond, timeout, what=''):
        t0 = self.t
        w0 = time.time()
        while True:
            self.pump()
            if cond():
                return True
            if self.t - t0 > timeout or time.time() - w0 > timeout + 60:
                raise TimeoutError(f'{self.name}: timeout waiting for {what}')

    def sleep(self, seconds):
        t0 = self.t
        self.wait(lambda: self.t - t0 >= seconds, seconds + 5, 'sleep')

    def mark(self, label):
        self.events.append((self.t, 'mark', label))

    # ---------------------------------------------------------------- params
    def set_param(self, name, value):
        """Set a parameter; return the sim time at which the autopilot confirmed it."""
        self.m.messages.pop('PARAM_VALUE', None)
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component,
                                  name.encode(), float(value), C.MAV_PARAM_TYPE_REAL32)
        def ack():
            pv = self.m.messages.get('PARAM_VALUE')
            return pv is not None and pv.param_id == name
        w0 = time.time()
        while not ack() and time.time() - w0 < 5:
            self.pump(0.005)
        return self.t

    # ---------------------------------------------------------------- setup
    def wait_ready(self):
        def ok():
            gps = self.m.messages.get('GPS_RAW_INT')
            ekf = self.m.messages.get('EKF_STATUS_REPORT')
            return (gps and gps.fix_type >= 3 and ekf and (ekf.flags & 0x10) and
                    self.m.messages.get('GLOBAL_POSITION_INT'))
        self.wait(ok, 120, 'GPS + EKF')

    def upload(self, items, mission_type=0):
        """items: list of (cmd, p1, p2, p3, p4, lat, lon, alt)."""
        m = self.m
        m.mav.mission_count_send(m.target_system, m.target_component, len(items), mission_type)
        sent = 0
        t0 = time.time()
        while time.time() - t0 < 20:
            req = m.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                               blocking=True, timeout=2)
            if req is None:
                continue
            if req.get_type() == 'MISSION_ACK':
                if req.mission_type == mission_type:
                    if req.type != 0:
                        raise RuntimeError(f'upload refused: {req.type}')
                    return
                continue
            seq = req.seq
            cmd, p1, p2, p3, p4, la, lo, alt = items[seq]
            m.mav.mission_item_int_send(m.target_system, m.target_component, seq,
                                        C.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1,
                                        p1, p2, p3, p4, int(la * 1e7), int(lo * 1e7), alt,
                                        mission_type)
            sent += 1
        raise RuntimeError('upload timeout')

    def upload_fence(self, polygon=AREA, circles=()):
        items = []
        for dn, de in polygon:
            la, lo = offset(HOME[0], HOME[1], dn, de)
            items.append((C.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, len(polygon), 0, 0, 0, la, lo, 0))
        for dn, de, r in circles:
            la, lo = offset(HOME[0], HOME[1], dn, de)
            items.append((C.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, r, 0, 0, 0, la, lo, 0))
        self.upload(items, mission_type=1)
        self.fence = dict(polygon=polygon, circles=circles)

    def set_mode(self, mode, timeout=10):
        self.m.set_mode(self.m.mode_mapping()[mode])
        self.wait(lambda: self.mode_now() == mode, timeout, f'mode {mode}')

    def arm(self):
        for _ in range(60):
            self.m.arducopter_arm()
            t0 = self.t
            try:
                self.wait(self.armed, 3, 'arm')
                self.mark('armed')
                return
            except TimeoutError:
                self.pump(0.5)
        raise RuntimeError('arming refused: ' + str([e for e in self.events if e[1] == 'text'][-5:]))

    def takeoff(self, alt):
        self.set_mode('GUIDED')
        self.arm()
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     C.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)
        self.wait(lambda: self.alt() > alt * 0.95, 60, 'takeoff')
        self.mark('takeoff done')

    def alt(self):
        g = self.m.messages.get('GLOBAL_POSITION_INT')
        return g.relative_alt / 1000 if g else 0

    def pos(self):
        g = self.m.messages.get('GLOBAL_POSITION_INT')
        return ne(g.lat / 1e7, g.lon / 1e7)

    def true_pos(self):
        s = self.m.messages.get('SIMSTATE')
        return ne(s.lat / 1e7, s.lng / 1e7)

    def goto(self, dn, de, alt):
        la, lo = offset(HOME[0], HOME[1], dn, de)
        self.m.mav.set_position_target_global_int_send(
            0, self.m.target_system, self.m.target_component,
            C.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b0000111111111000,
            int(la * 1e7), int(lo * 1e7), alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def wait_landed(self, timeout=300):
        self.wait(lambda: not self.armed(), timeout, 'landing + disarm')
        self.mark('disarmed')

    # ---------------------------------------------------------------- output
    def save(self, extra=None):
        path = f'{self.outdir}/{self.name}.csv'
        if self.rows:
            with open(path, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
                w.writeheader()
                w.writerows(self.rows)
        with open(f'{self.outdir}/{self.name}_events.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'kind', 'value'])
            for e in self.events:
                w.writerow([round(e[0], 2), e[1], e[2]])
        return path

    def close(self):
        self._run = False
        time.sleep(0.1)
        try:
            self.m.close()
        except Exception:
            pass
        self.proc.terminate()
        try:
            self.proc.wait(5)
        except Exception:
            self.proc.kill()
        time.sleep(1)


def mission_item(cmd, p1=0, p2=0, p3=0, p4=0, dn=0, de=0, alt=0, absolute_zero=False):
    if absolute_zero:
        return (cmd, p1, p2, p3, p4, 0, 0, alt)
    la, lo = offset(HOME[0], HOME[1], dn, de)
    return (cmd, p1, p2, p3, p4, la, lo, alt)
