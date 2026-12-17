#!/usr/bin/env python3
"""
Test E : le Raspberry Pi dans la boucle (« hardware-in-the-loop »).

ArduPilot SITL tourne sur un autre ordinateur (machine Ubuntu) et joue le contrôleur
de vol. Ce script tourne sur le Raspberry Pi 4 et joue NOTRE programme de mission :
  1. il fabrique l'image que verrait la caméra (960 x 720), à partir de la position
     et de l'inclinaison vraies du drone simulé (message SIM_STATE) : le marqueur ArUco
     y est dessiné en perspective, avec du bruit et un léger flou ;
  2. il analyse cette image avec le VRAI détecteur ArUco ;
  3. il calcule la position du marqueur avec l'attitude et la position estimées par
     ArduPilot (EKF), puis envoie des consignes de position (mode Guided) ;
  4. il descend à 3 m et décide du largage avec la règle du dossier :
     hauteur 3 m +- 0,2 m, écart estimé < 20 cm pendant 2 s, vitesse < 0,1 m/s.
Il mesure aussi : images traitées par seconde, temps de dessin et de détection,
délai aller-retour des messages MAVLink (TIMESYNC), température du Pi.

Utilisation (sur le Pi) :
  python3 hil_pi.py                 # 5 largages
  python3 hil_pi.py --drops 1 --crash 10
        # simule une panne du Pi 10 s après le début du centrage : le script s'arrête net
Résultats : resultats_hil/hil_largages.csv et hil_resume.txt
"""
import argparse, csv, math, os, random, sys, time
import numpy as np
import cv2
from pymavlink import mavutil

p = argparse.ArgumentParser()
p.add_argument("--connect", default="udpin:0.0.0.0:14550")
p.add_argument("--drops", type=int, default=5)
p.add_argument("--fps", type=float, default=15.0)
p.add_argument("--crash", type=float, default=0.0, help="s après le début du centrage : arrêt brutal")
p.add_argument("--seed", type=int, default=3)
p.add_argument("--cam-offset", type=float, default=0.08, help="caméra en avant du centre (m), modèle 3D : 0,08")
p.add_argument("--no-comp", action="store_true", help="le Pi ignore la place de la caméra (pour comparer)")
a = p.parse_args()
random.seed(a.seed); np.random.seed(a.seed)
CAM = np.array([a.cam_offset, 0.0, 0.05 if a.cam_offset else 0.0])   # caméra dans le repère du drone : x avant, z bas

# ------------------------------------------------------------------ caméra simulée
W, H = 960, 720
FX = (1456 / 2) / math.tan(math.radians(45.4 / 2)) * (W / 1456)   # même champ que la vraie caméra
CX, CY = W / 2, H / 2
SIDE = 0.40                    # carré noir du marqueur (m)
FULL = SIDE * 8 / 6            # avec la bordure blanche (m)
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, "ArucoDetector"):
    _det = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
    detect = lambda g: _det.detectMarkers(g)
    marker = cv2.aruco.generateImageMarker(DICT, 7, 240)
else:
    _par = cv2.aruco.DetectorParameters_create()
    detect = lambda g: cv2.aruco.detectMarkers(g, DICT, parameters=_par)
    marker = cv2.aruco.drawMarker(DICT, 7, 240)
TEX = np.full((320, 320), 255, np.uint8); TEX[40:280, 40:280] = marker
TEX_PTS = np.float32([[0, 0], [320, 0], [320, 320], [0, 320]])
rng = np.random.default_rng(a.seed)
GROUND = cv2.GaussianBlur(rng.normal(120, 25, (H, W)).clip(0, 255).astype(np.uint8), (3, 3), 0)
NOISES = [rng.normal(0, 6, (H, W)).astype(np.int16) for _ in range(8)]   # bruit précalculé (le dessin doit rester rapide)
_frame = [0]


def rot(r, pt, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(pt), math.sin(pt), math.cos(y), math.sin(y)
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])


def render(st, mn, me):
    """Image vue par la caméra (dirigée vers le bas) pour l'état vrai st."""
    R = rot(st["r"], st["p"], st["y"])
    pos = np.array([st["tn"], st["te"], -st["talt"]])
    h = FULL / 2
    corners = [(mn + h, me - h), (mn + h, me + h), (mn - h, me + h), (mn - h, me - h)]  # haut-gauche… (nord en haut)
    pts = []
    for cn, ce in corners:
        v = R.T @ (np.array([cn, ce, 0.0]) - pos) - CAM  # vu depuis la caméra : x avant, y droite, z bas
        if v[2] < 0.3:
            return GROUND.copy()
        pts.append([CX + FX * v[1] / v[2], CY - FX * v[0] / v[2]])
    img = GROUND.copy()
    M = cv2.getPerspectiveTransform(TEX_PTS, np.float32(pts))
    warped = cv2.warpPerspective(TEX, M, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
    mask = cv2.warpPerspective(np.full_like(TEX, 255), M, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
    img[mask > 0] = warped[mask > 0]
    img = cv2.GaussianBlur(img, (3, 3), 0)
    _frame[0] += 1
    return np.clip(img.astype(np.int16) + NOISES[_frame[0] % 8], 0, 255).astype(np.uint8)


def find_marker(gray):
    corners, ids, _ = detect(gray)
    if ids is None:
        return None
    for c, i in zip(corners, ids.flatten()):
        if i == 7:
            c = c.reshape(4, 2)
            side = np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)])
            return c.mean(axis=0), side, c
    return None


# ------------------------------------------------------------------ MAVLink
print(f"Connexion à ArduPilot ({a.connect})…")
m = mavutil.mavlink_connection(a.connect, source_system=1, source_component=191)
t0 = time.time()
while True:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
    if hb and hb.get_srcSystem() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
        break
    if time.time() - t0 > 300:
        sys.exit("Pas de message d'ArduPilot : vérifie l'adresse donnée à --out dans sim_vehicle.")
m.target_system, m.target_component = 1, 1
print("ArduPilot connecté.")


def interval(name, hz):
    mid = getattr(mavutil.mavlink, "MAVLINK_MSG_ID_" + name)
    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, int(1e6 / hz), 0, 0, 0, 0, 0)


for n in ("SIM_STATE", "ATTITUDE", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT"):
    interval(n, 50)
m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

S = {"mode": None, "armed": False, "home": None}
ACKS, RTT, LAST = {}, [], {}


_hb = [0.0]
SILENT = [False]


def pump(duration=0.0):
    t_end = time.time() + duration
    while True:
        if not SILENT[0] and time.time() - _hb[0] >= 1.0:   # message de présence du Pi, 1 fois par seconde
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            _hb[0] = time.time()
        msg = m.recv_msg()
        if msg is None:
            if time.time() >= t_end:
                return
            time.sleep(0.002)
            continue
        t = msg.get_type()
        if t == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
            S["mode"] = msg.custom_mode
            S["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif t == "COMMAND_ACK":
            ACKS[msg.command] = msg.result
        elif t == "TIMESYNC" and msg.tc1 != 0:
            RTT.append((time.time_ns() - msg.ts1) / 1e6)
        elif t == "STATUSTEXT":
            print("    AP:", msg.text)
        elif t == "HOME_POSITION":
            S["home"] = msg
        LAST[t] = msg


def state():
    st, at, lp, gp = (LAST.get(k) for k in ("SIM_STATE", "ATTITUDE", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT"))
    if not (st and at and lp and gp):
        return None
    if "origin" not in S:
        S["origin"] = (st.lat_int / 1e7, st.lon_int / 1e7, st.alt - gp.relative_alt / 1000)
    la0, lo0, alt0 = S["origin"]
    tn = (st.lat_int / 1e7 - la0) * 111319.5
    te = (st.lon_int / 1e7 - lo0) * 111319.5 * math.cos(math.radians(la0))
    return dict(tn=tn, te=te, talt=st.alt - alt0, vn=st.vn, ve=st.ve, r=st.roll, p=st.pitch, y=st.yaw,
                en=lp.x, ee=lp.y, er=at.roll, ep=at.pitch, ey=at.yaw, ralt=gp.relative_alt / 1000)


def set_mode(n):
    m.mav.set_mode_send(1, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, n)


def ensure_mode(n, timeout=10):
    t = time.time()
    while time.time() - t < timeout:
        set_mode(n); pump(1.0)
        if S["mode"] == n:
            return True
    return False


def wait_ack(cmd, timeout=5):
    ACKS.pop(cmd, None); t = time.time()
    while time.time() - t < timeout:
        pump(0.1)
        if cmd in ACKS:
            return ACKS[cmd]
    return None


def goto(n, e, alt):
    m.mav.set_position_target_local_ned_send(0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
                                             n, e, -alt, 0, 0, 0, 0, 0, 0, 0, 0)


GUIDED, LAND, RTL = 4, 9, 6
print("Armement et décollage (ArduPilot refuse tant que sa position GPS n'est pas prête)…")
took_off, t0 = False, time.time()
while not took_off and time.time() - t0 < 300:
    pump(0.5)
    if S["mode"] != GUIDED:
        if not ensure_mode(GUIDED):
            time.sleep(3); continue
    if not S["armed"]:
        m.arducopter_arm(); wait_ack(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM)
        for _ in range(8):
            pump(0.5)
            if S["armed"]:
                break
        if not S["armed"]:
            print("  armement refusé, nouvel essai dans 5 s"); time.sleep(5); continue
    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10)
    took_off = wait_ack(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF) == mavutil.mavlink.MAV_RESULT_ACCEPTED
if not took_off:
    sys.exit("Décollage impossible : envoie-moi le texte de cette fenêtre.")
print("Décollage accepté.")
t0 = time.time()
while time.time() - t0 < 60:
    pump(0.2); s = state()
    if s and s["ralt"] > 9.5:
        break

# ------------------------------------------------------------------ largages
os.makedirs("resultats_hil", exist_ok=True)
POINTS = [(15, 0), (25, 8), (15, -10), (30, -5), (20, 10), (10, 5), (25, -12), (12, -4)]
T_FALL = math.sqrt(2 * 3.0 / 9.81)
rows, t_rend, t_det = [], [], []
traj = []                                   # trajectoire de chaque largage (pour tracer une courbe)
os.makedirs("resultats_hil/images", exist_ok=True)


def capture(img, res, s, err, name):
    """Enregistre l'image vue par la caméra, avec le marqueur détecté entouré."""
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if res is not None:
        (u, v), side, c = res
        cv2.polylines(vis, [c.astype(np.int32)], True, (0, 90, 255), 2)
        cv2.drawMarker(vis, (int(u), int(v)), (0, 90, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.drawMarker(vis, (int(CX), int(CY)), (0, 220, 0), cv2.MARKER_TILTED_CROSS, 24, 2)   # centre de l'image = sous le drone
    txt = f"hauteur {s['ralt']:.1f} m   ecart estime {err * 100:.0f} cm" if err is not None else f"hauteur {s['ralt']:.1f} m"
    cv2.putText(vis, txt, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite(os.path.join("resultats_hil/images", name), vis)
for k in range(a.drops):
    gn, ge = POINTS[k % len(POINTS)]
    r_off, a_off = 3 * math.sqrt(random.random()), random.uniform(0, 2 * math.pi)
    mn, me = gn + r_off * math.cos(a_off), ge + r_off * math.sin(a_off)
    print(f"\nLargage {k + 1}/{a.drops} : point GPS ({gn}, {ge}) m, marqueur décalé de {r_off:.2f} m")
    goto(gn, ge, 10); t0 = time.time()
    while time.time() - t0 < 60:
        pump(0.1); s = state()
        if s and math.hypot(s["en"] - gn, s["ee"] - ge) < 0.5 and abs(s["ralt"] - 10) < 0.5:
            break
    est, alt_cmd, ok_since, release = None, 10.0, None, None
    shots = set()
    frames = seen = 0; t_align = time.time(); next_img = time.time(); last_cmd = (0.0, None)
    while time.time() - t_align < 120:
        pump(0.0)
        if a.crash and time.time() - t_align > a.crash:
            print(f"\n*** PANNE SIMULÉE DU PI, {a.crash:.0f} s après le début du centrage :")
            print("*** le Pi n'envoie plus rien (ni consignes, ni messages de présence).")
            print("*** Il écoute seulement, pour noter ce que fait ArduPilot pendant 60 s.")
            SILENT[0] = True
            names = {4: "GUIDED", 6: "RTL", 9: "LAND", 5: "LOITER", 17: "BRAKE"}
            t_c = time.time(); nxt = 0
            while time.time() - t_c < 60:
                pump(0.2); s = state()
                if s and time.time() - t_c >= nxt:
                    print(f"  t = {time.time() - t_c:4.0f} s   mode {names.get(S['mode'], S['mode'])}   "
                          f"hauteur {s['ralt']:5.1f} m   position ({s['en']:6.1f} ; {s['ee']:6.1f}) m")
                    nxt += 5
            open("resultats_hil/panne_pi.txt", "a").write(f"mode final {names.get(S['mode'], S['mode'])}\n")
            sys.exit(0)
        now = time.time()
        if now >= next_img:
            next_img = now + 1 / a.fps
            s = state()
            if s is None:
                continue
            frames += 1
            if frames % 30 == 0:
                m.mav.timesync_send(0, time.time_ns())
            t1 = time.perf_counter(); img = render(s, mn, me); t2 = time.perf_counter()
            res = find_marker(img); t3 = time.perf_counter()
            t_rend.append((t2 - t1) * 1000); t_det.append((t3 - t2) * 1000)
            if res is not None:
                (u, v), side, _ = res
                h_vis = FX * SIDE / side           # hauteur vue par la caméra (côté du carré noir détecté)
                R_e = rot(s["er"], s["ep"], s["ey"])
                los = R_e @ np.array([-(v - CY) / FX, (u - CX) / FX, 1.0])
                off = los * h_vis / los[2]
                cam_ned = np.zeros(3) if a.no_comp else R_e @ CAM   # la caméra n'est pas au centre du drone
                meas = (s["en"] + cam_ned[0] + off[0], s["ee"] + cam_ned[1] + off[1])
                est = meas if est is None else (0.6 * est[0] + 0.4 * meas[0], 0.6 * est[1] + 0.4 * meas[1])
                seen += 1
                err = math.hypot(est[0] - s["en"], est[1] - s["ee"])
                if "vu" not in shots:
                    capture(img, res, s, err, f"largage{k + 1}_1_premiere_detection.jpg"); shots.add("vu")
                if s["ralt"] < 6 and "descente" not in shots:
                    capture(img, res, s, err, f"largage{k + 1}_2_descente.jpg"); shots.add("descente")
                if alt_cmd > 3 and err < 1.0:
                    alt_cmd = 3.0
                prev = last_cmd[1]
                if prev is None or math.hypot(est[0] - prev[0], est[1] - prev[1]) > 0.10 or \
                        abs(alt_cmd - prev[2]) > 0.05 or now - last_cmd[0] >= 0.5:
                    goto(est[0], est[1], alt_cmd); last_cmd = (now, (est[0], est[1], alt_cmd))
            elif est is None and now - t_align > 5 and alt_cmd == 10.0:
                alt_cmd = 15.0; goto(gn, ge, 15)
            if est is not None:
                err = math.hypot(est[0] - s["en"], est[1] - s["ee"])
                speed = math.hypot(s["vn"], s["ve"])
                traj.append(dict(largage=k + 1, t=round(now - t_align, 2), hauteur_m=round(s["ralt"], 2),
                                 ecart_vrai_m=round(math.hypot(s["tn"] - mn, s["te"] - me), 3),
                                 ecart_estime_m=round(err, 3), vitesse_ms=round(speed, 3)))
                if alt_cmd == 3 and abs(s["ralt"] - 3) < 0.2 and err < 0.2 and speed < 0.1:
                    ok_since = ok_since or now
                    if now - ok_since >= 2.0:
                        capture(img, res, s, err, f"largage{k + 1}_3_largage.jpg")
                        release = s; break
                else:
                    ok_since = None
    timeout = release is None
    s = release or state()
    e_rel = math.hypot(s["tn"] - mn, s["te"] - me)
    e_imp = math.hypot(s["tn"] + s["vn"] * T_FALL - mn, s["te"] + s["ve"] * T_FALL - me)
    dur = time.time() - t_align
    row = dict(largage=k + 1, decalage_gps_m=round(r_off, 2), duree_s=round(dur, 1), images=frames,
               marqueur_vu=seen, images_par_s=round(frames / dur, 1), hauteur_m=round(s["talt"], 2),
               ecart_largage_m=round(e_rel, 3), ecart_impact_m=round(e_imp, 3), delai_depasse=int(timeout))
    rows.append(row)
    print("  ", row)
    goto(gn, ge, 10); pump(6)

# ------------------------------------------------------------------ fin
print("\nRetour au départ (RTL).")
ensure_mode(RTL, 10)
temp = os.popen("vcgencmd measure_temp 2>/dev/null").read().strip() or "?"
if traj:
    with open("resultats_hil/hil_trajectoire.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(traj[0])); w.writeheader(); w.writerows(traj)
with open("resultats_hil/hil_largages.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
imp = np.array([r["ecart_impact_m"] for r in rows])
summary = [
    f"Machine : {open('/proc/device-tree/model').read().strip(chr(0)) if os.path.exists('/proc/device-tree/model') else '?'}",
    f"Caméra à {a.cam_offset * 100:.0f} cm en avant du centre ; correction du décalage : {'non' if a.no_comp else 'oui'}",
    f"Largages : {len(rows)} ; règle respectée : {sum(1 - r['delai_depasse'] for r in rows)}",
    f"Écart d'impact : médiane {np.median(imp) * 100:.1f} cm, maximum {imp.max() * 100:.1f} cm",
    f"Images traitées : {np.mean([r['images_par_s'] for r in rows]):.1f} par seconde (objectif {a.fps:.0f})",
    f"Dessin de l'image simulée : {np.median(t_rend):.1f} ms ; détection du marqueur : {np.median(t_det):.1f} ms "
    f"(95 % sous {np.percentile(t_det, 95):.1f} ms)",
    f"Délai aller-retour MAVLink (Wi-Fi) : médiane {np.median(RTT):.1f} ms, 95 % sous {np.percentile(RTT, 95):.1f} ms"
    if RTT else "Délai aller-retour MAVLink : pas de mesure",
    f"Température du processeur : {temp}",
]
open("resultats_hil/hil_resume.txt", "w").write("\n".join(summary) + "\n")
print("\n".join(summary))
print("Résultats : resultats_hil/ (largages, trajectoire, résumé) ; images de la caméra : resultats_hil/images/")
