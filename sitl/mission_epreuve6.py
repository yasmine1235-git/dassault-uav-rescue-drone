#!/usr/bin/env python3
"""
Dassault UAV Challenge - Epreuve 6 (vol autonome) en simulation ArduPilot SITL.

Mission : decollage auto a 10 m -> maintien 10 s sur le point de depart (point GPS)
          -> carre de 4 points GPS (cote 20 m) -> retour au point de depart (RTL) et atterrissage auto.

Le script :
  1. se connecte au drone (SITL ou vrai drone) en MAVLink,
  2. televerse la mission,
  3. arme, decolle, lance le mode AUTO,
  4. enregistre la telemetrie a 10 Hz dans un CSV (position estimee + position "vraie" en SITL),
     pour l'analyse de precision (analyse_precision.py).

Usage :
  python3 mission_epreuve6.py --connect tcp:127.0.0.1:5762 --out vol_sitl.csv
  (Mission Planner, onglet Simulation : SITL ecoute aussi en TCP 5762/5763)
"""
import argparse
import csv
import math
import time

from pymavlink import mavutil

ALT = 10.0          # altitude de mission (m)
COTE = 20.0         # cote du carre (m)
HOLD_S = 10         # maintien sur le point GPS (s)


def offset(lat, lon, dn, de):
    """Decale un point GPS de dn metres vers le nord et de metres vers l'est."""
    r = 6378137.0
    return (lat + math.degrees(dn / r),
            lon + math.degrees(de / (r * math.cos(math.radians(lat)))))


def build_mission(home_lat, home_lon):
    """Liste des items de mission (commande, lat, lon, alt, param1)."""
    C = mavutil.mavlink
    pts = [(0, 0), (COTE, 0), (COTE, COTE), (0, COTE), (0, 0)]   # carre N-E, retour au depart
    items = [(C.MAV_CMD_NAV_WAYPOINT, home_lat, home_lon, 0, 0)]  # item 0 = home (ignore)
    items.append((C.MAV_CMD_NAV_TAKEOFF, 0, 0, ALT, 0))
    items.append((C.MAV_CMD_NAV_WAYPOINT, home_lat, home_lon, ALT, HOLD_S))   # maintien 10 s
    for dn, de in pts[1:]:
        la, lo = offset(home_lat, home_lon, dn, de)
        items.append((C.MAV_CMD_NAV_WAYPOINT, la, lo, ALT, 0))
    items.append((C.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0))     # RTH + atterrissage auto
    return items


def upload_mission(m, items):
    C = mavutil.mavlink
    m.mav.mission_clear_all_send(m.target_system, m.target_component)
    time.sleep(0.5)
    m.mav.mission_count_send(m.target_system, m.target_component, len(items))
    sent = set()
    while len(sent) < len(items):
        req = m.recv_match(type=['MISSION_REQUEST_INT', 'MISSION_REQUEST'], blocking=True, timeout=10)
        if req is None:
            raise RuntimeError("Le drone n'a pas demande les points de mission")
        seq = req.seq
        cmd, la, lo, alt, p1 = items[seq]
        m.mav.mission_item_int_send(
            m.target_system, m.target_component, seq,
            C.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1,
            p1, 2.0, 0, 0,                   # param2 = rayon d'acceptation 2 m
            int(la * 1e7), int(lo * 1e7), alt)
        sent.add(seq)
    ack = m.recv_match(type='MISSION_ACK', blocking=True, timeout=10)
    print("Mission televersee :", len(items) - 1, "items, ACK =", ack.type if ack else None)


def set_mode(m, mode):
    m.set_mode(m.mode_mapping()[mode])
    t0 = time.time()
    while time.time() - t0 < 10:
        hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if hb and mavutil.mode_string_v10(hb) == mode:
            return
    raise RuntimeError(f"Impossible de passer en {mode}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--connect', default='tcp:127.0.0.1:5762')
    ap.add_argument('--out', default='vol_sitl.csv')
    ap.add_argument('--timeout', type=int, default=300)
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.connect)
    m.wait_heartbeat()
    print("Connecte au systeme", m.target_system)
    m.mav.request_data_stream_send(m.target_system, m.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    # Attendre un fix GPS + EKF pret (position home connue)
    home = None
    while home is None:
        msg = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=5)
        gps = m.messages.get('GPS_RAW_INT')
        if msg and gps and gps.fix_type >= 3 and msg.lat != 0:
            home = (msg.lat / 1e7, msg.lon / 1e7)
    print("Home :", home)

    upload_mission(m, build_mission(*home))

    set_mode(m, 'GUIDED')
    for _ in range(40):                      # l'EKF peut refuser l'armement au debut
        m.arducopter_arm()
        t_arm = time.time()
        while time.time() - t_arm < 3 and not m.motors_armed():
            msg = m.recv_match(type=['HEARTBEAT', 'STATUSTEXT'], blocking=True, timeout=1)
            if msg and msg.get_type() == 'STATUSTEXT' and 'PreArm' in msg.text:
                print("  ", msg.text)
        if m.motors_armed():
            break
    if not m.motors_armed():
        raise RuntimeError("Armement refuse")
    print("Arme")
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, ALT)
    set_mode(m, 'AUTO')
    print("Mode AUTO : mission lancee")

    t0 = time.time()
    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'mode', 'seq', 'lat', 'lon', 'alt_rel', 'true_lat', 'true_lon',
                    'true_alt', 'gps_lat', 'gps_lon', 'eph', 'sats', 'voltage', 'armed'])
        last = 0
        landed_once = False
        while time.time() - t0 < a.timeout:
            m.recv_match(blocking=True, timeout=1)
            now = time.time() - t0
            if now - last < 0.1:
                continue
            last = now
            g = m.messages.get('GLOBAL_POSITION_INT')
            s = m.messages.get('SIMSTATE')          # position "vraie" (SITL uniquement)
            r = m.messages.get('GPS_RAW_INT')
            b = m.messages.get('SYS_STATUS')
            c = m.messages.get('MISSION_CURRENT')
            hb = m.messages.get('HEARTBEAT')
            if g is None:
                continue
            w.writerow([round(now, 2), mavutil.mode_string_v10(hb) if hb else '',
                        c.seq if c else '', g.lat / 1e7, g.lon / 1e7, g.relative_alt / 1000,
                        s.lat / 1e7 if s else '', s.lng / 1e7 if s else '', '',
                        r.lat / 1e7 if r else '', r.lon / 1e7 if r else '',
                        r.eph / 100 if r else '', r.satellites_visible if r else '',
                        b.voltage_battery / 1000 if b else '', int(bool(m.motors_armed()))])
            if m.motors_armed():
                landed_once = True
            elif landed_once:
                print(f"Atterri et desarme apres {now:.0f} s")
                break
    print("Telemetrie enregistree dans", a.out)
    # mission sauvegardee pour l'analyse
    with open(a.out.replace('.csv', '_plan.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['seq', 'cmd', 'lat', 'lon', 'alt', 'hold_s'])
        for i, it in enumerate(build_mission(*home)):
            w.writerow([i, it[0], it[1], it[2], it[3], it[4]])


if __name__ == '__main__':
    main()
