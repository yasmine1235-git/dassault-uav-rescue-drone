"""
Test B - précision du largage guidé par la caméra (ArduCopter SITL).

Le script joue le rôle du Raspberry Pi (option b du dossier : mode GUIDED,
consignes de position calculées à partir du marqueur).

Caméra simulée, à partir de l'état VRAI du simulateur (SIM_STATE) :
  - champ 45,4 x 34,6 degrés, 1456 x 1088 px, focale 1745 px ;
  - 15 images par seconde, 5 % d'images ratées ;
  - bruit de 2 px sur la position du marqueur dans l'image ;
  - délai de 100 ms entre la prise de vue et l'envoi de la mesure ;
  - hauteur calculée par la vision avec l'erreur mesurée dans PteroSim (test A) :
    h_vision = 0,987 h - 0,23 m, plus 3 % de bruit.
Le Pi convertit la mesure en position du marqueur avec l'attitude et la position
estimées par ArduPilot (EKF) au moment de la photo, puis envoie une consigne.

Pour chaque largage : vent tiré au hasard (0 à 5 m/s, direction quelconque,
turbulence), marqueur décalé de 0 à 3 m du point GPS (erreur de position).
Descente de 10 m à 3 m quand l'écart estimé est sous 1 m.
Largage quand : hauteur 3 m +- 0,2 m, écart estimé < 0,2 m pendant 2 s,
vitesse < 0,1 m/s. Point d'impact = position vraie + vitesse vraie x 0,78 s.
"""
import csv, json, math, os, random, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
from harness import Sim, C, ne, HOME

random.seed(7)
np.random.seed(7)
N_DROPS = int(os.environ.get("N_DROPS", 20))
W, H, FX = 1456, 1088, (1456 / 2) / math.tan(math.radians(45.4 / 2))
HALF_X, HALF_Y = math.atan(W / 2 / FX), math.atan(H / 2 / FX)
FPS, MISS, PIX_NOISE, LAG = 15.0, 0.05, 2.0, 0.10
T_FALL = math.sqrt(2 * 3.0 / 9.81)
OUT = os.environ.get("SIM_RESULTS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "sitl_runs"))


def rot(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])   # corps -> NED


def main():
    s = Sim("tB_precision", params={
        "WPNAV_SPEED": 250, "WPNAV_SPEED_DN": 100, "WPNAV_ACCEL": 150,
        "BATT_FS_LOW_ACT": 0, "BATT_FS_CRT_ACT": 0,
        "SIM_WIND_TURB": float(os.environ.get("TURB", 1.0)), "SIM_WIND_T": 1, "SIM_WIND_T_ALT": 30,
    }, speedup=2)
    rows = []; frames_log = []
    SYNC = os.environ.get("SYNC") == "1"
    CAM = np.array([float(os.environ.get("CAM_OFF", 0.0)), 0.0, 0.05 if os.environ.get("CAM_OFF") else 0.0])  # caméra dans le repère du drone (m)
    COMP = os.environ.get("COMP", "1") == "1"     # le Pi tient-il compte de la place de la caméra ?
    try:
        s.wait_ready()
        s.upload_fence()
        for msg in ("SIM_STATE", "ATTITUDE", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT"):
            s.interval(msg, 50)
        s.takeoff(10)
        buf = []          # (t, vrai n,e,alt, vn,ve, roll,pitch,yaw vrais, ekf n,e, ekf roll,pitch,yaw, rel_alt)
        last_att_t = [-1]

        def sample():
            a = s.m.messages.get("ATTITUDE"); st = s.m.messages.get("SIM_STATE")
            lp = s.m.messages.get("LOCAL_POSITION_NED"); g = s.m.messages.get("GLOBAL_POSITION_INT")
            if not (a and st and lp and g) or a.time_boot_ms == last_att_t[0]:
                return
            last_att_t[0] = a.time_boot_ms
            tn, te = ne(st.lat_int / 1e7, st.lon_int / 1e7)   # entiers (le champ float perd ~36 cm en latitude)
            buf.append(dict(t=a.time_boot_ms / 1000, tn=tn, te=te, talt=st.alt - HOME[2],
                            vn=st.vn, ve=st.ve, r=st.roll, p=st.pitch, y=st.yaw,
                            en=lp.x, ee=lp.y, er=a.roll, ep=a.pitch, ey=a.yaw, ralt=g.relative_alt / 1000))
            if len(buf) > 500:
                del buf[:100]

        def step(dt=0.01):
            s.pump(dt); sample()

        last_cmd = [0.0, None]

        def goto_local(n, e, alt, force=False):
            """Consigne dans le repère local de l'EKF ; au plus 2 fois par seconde,
            sauf si la cible a bougé de plus de 10 cm (évite un cycle d'oscillation)."""
            prev = last_cmd[1]
            moved = prev is None or math.hypot(n - prev[0], e - prev[1]) > 0.10 or abs(alt - prev[2]) > 0.05
            if force or moved or s.t - last_cmd[0] >= 0.5:
                s.m.mav.set_position_target_local_ned_send(0, s.m.target_system, s.m.target_component,
                                                           C.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
                                                           n, e, -alt, 0, 0, 0, 0, 0, 0, 0, 0)
                last_cmd[0] = s.t; last_cmd[1] = (n, e, alt)

        def at(t):
            for b in reversed(buf):
                if b["t"] <= t:
                    return b
            return buf[0] if buf else None

        targets = [(10 + 12 * (i % 4), -15 + 10 * ((i // 4) % 4)) for i in range(N_DROPS)]
        for k, (gn, ge) in enumerate(targets):
            wind = random.uniform(0, 5); wdir = random.uniform(0, 360)
            s.set_param("SIM_WIND_SPD", wind); s.set_param("SIM_WIND_DIR", wdir)
            r_off, a_off = 3 * math.sqrt(random.random()), random.uniform(0, 2 * math.pi)
            mn, me = gn + r_off * math.cos(a_off), ge + r_off * math.sin(a_off)   # vraie position du marqueur
            # vol vers le point GPS à 10 m
            s.goto(gn, ge, 10)
            t0 = s.t
            while True:
                step()
                b = buf[-1] if buf else None
                if b and math.hypot(b["en"] - gn, b["ee"] - ge) < 0.5 and abs(b["ralt"] - 10) < 0.5:
                    break
                if s.t - t0 > 90:
                    break
            # alignement et descente guidés par la caméra
            next_img = s.t; est = None; alt_cmd = 10.0; ok_since = None
            t_align = s.t; frames = seen = 0; release = None; queue = []
            while s.t - t_align < 120:
                step()
                if s.t >= next_img:
                    next_img += 1 / FPS
                    b = at(s.t)
                    frames += 1
                    if b and random.random() > MISS:
                        R_true = rot(b["r"], b["p"], b["y"])
                        v = R_true.T @ np.array([mn - b["tn"], me - b["te"], b["talt"]]) - CAM   # vers le marqueur, depuis la caméra
                        if v[2] > 0.5:
                            ax = math.atan2(v[1], v[2]) + np.random.normal(0, PIX_NOISE / FX)
                            ay = math.atan2(v[0], v[2]) + np.random.normal(0, PIX_NOISE / FX)
                            if abs(ax) < HALF_X and abs(ay) < HALF_Y:
                                h_cam = b["talt"] - (R_true @ CAM)[2]
                                h_vis = (0.987 * h_cam - 0.23) * (1 + np.random.normal(0, 0.03))
                                queue.append((s.t + LAG, b["t"], ax, ay, h_vis))
                # mesures dont le délai est écoulé -> le Pi calcule la position du marqueur
                while queue and queue[0][0] <= s.t:
                    _, t_img, ax, ay, h_vis = queue.pop(0)
                    e = at(t_img)
                    if SYNC:   # test : attitude et position parfaites (vraies) côté Pi
                        los = rot(e["r"], e["p"], e["y"]) @ np.array([math.tan(ay), math.tan(ax), 1.0])
                        off = los * h_vis / los[2]
                        meas = (e["tn"] + off[0] - (e["tn"] - e["en"]), e["te"] + off[1] - (e["te"] - e["ee"]))
                    else:
                        R_e = rot(e["er"], e["ep"], e["ey"])
                        los = R_e @ np.array([math.tan(ay), math.tan(ax), 1.0])
                        off = los * h_vis / los[2]
                        cam_ned = R_e @ CAM if COMP else np.zeros(3)      # position de la caméra par rapport au centre
                        meas = (e["en"] + cam_ned[0] + off[0], e["ee"] + cam_ned[1] + off[1])
                    est = meas if est is None else (0.6 * est[0] + 0.4 * meas[0], 0.6 * est[1] + 0.4 * meas[1])
                    seen += 1
                    cur = buf[-1]
                    err_est = math.hypot(est[0] - cur["en"], est[1] - cur["ee"])
                    if alt_cmd > 3 and err_est < 1.0:
                        alt_cmd = 3.0
                    goto_local(est[0], est[1], alt_cmd)
                if est is None:
                    if s.t - t_align > 5 and alt_cmd == 10.0:   # marqueur hors champ : on monte à 15 m pour voir plus large
                        alt_cmd = 15.0; s.goto(gn, ge, 15)
                    continue
                cur = buf[-1]
                err_est = math.hypot(est[0] - cur["en"], est[1] - cur["ee"])
                speed = math.hypot(cur["vn"], cur["ve"])
                frames_log.append(dict(drop=k + 1, t=round(s.t, 2), tn=round(cur["tn"], 3), te=round(cur["te"], 3),
                                       en=round(cur["en"], 3), ee=round(cur["ee"], 3), estn=round(est[0], 3),
                                       este=round(est[1], 3), mn=round(mn, 3), me=round(me, 3),
                                       alt=round(cur["ralt"], 2), speed=round(speed, 3),
                                       roll=round(math.degrees(cur["r"]), 2), pitch=round(math.degrees(cur["p"]), 2)))
                if alt_cmd == 3 and abs(cur["ralt"] - 3) < 0.2 and err_est < 0.2 and speed < 0.1:
                    ok_since = ok_since or s.t
                    if s.t - ok_since >= 2.0:
                        release = cur; break
                else:
                    ok_since = None
            timeout = release is None
            if release is None:
                release = buf[-1]
            err_rel = math.hypot(release["tn"] - mn, release["te"] - me)
            imp_n = release["tn"] + release["vn"] * T_FALL; imp_e = release["te"] + release["ve"] * T_FALL
            err_imp = math.hypot(imp_n - mn, imp_e - me)
            row = dict(largage=k + 1, vent_ms=round(wind, 1), vent_dir_deg=round(wdir),
                       decalage_gps_m=round(r_off, 2), duree_alignement_s=round(s.t - t_align, 1),
                       images=frames, mesures=seen, hauteur_vraie_m=round(release["talt"], 2),
                       vitesse_ms=round(math.hypot(release["vn"], release["ve"]), 3),
                       ecart_largage_m=round(err_rel, 3), ecart_impact_m=round(err_imp, 3),
                       delai_depasse=int(timeout))
            rows.append(row); print(row, flush=True)
            s.goto(gn, ge, 10)                      # remontée
            t0 = s.t
            while s.t - t0 < 6:
                step()
        s.set_mode("RTL")
    finally:
        s.save()
        s.close()
    tag = os.environ.get("TAG", "")
    with open(f"{OUT}/tB{tag}_frames.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(frames_log[0])); w.writeheader(); w.writerows(frames_log)
    with open(f"{OUT}/tB{tag}_precision_drops.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    imp = np.array([r["ecart_impact_m"] for r in rows]); rel = np.array([r["ecart_largage_m"] for r in rows])
    summ = dict(n=len(rows), impact_median_m=round(float(np.median(imp)), 3),
                impact_p95_m=round(float(np.percentile(imp, 95)), 3), impact_max_m=round(float(imp.max()), 3),
                largage_median_m=round(float(np.median(rel)), 3), largage_max_m=round(float(rel.max()), 3),
                sous_40cm=int((imp < 0.40).sum()), delais_depasses=int(sum(r["delai_depasse"] for r in rows)),
                alignement_median_s=float(np.median([r["duree_alignement_s"] for r in rows])))
    json.dump(dict(summary=summ, drops=rows), open(f"{OUT}/tB{tag}.json", "w"), indent=1)
    print(summ)


if __name__ == "__main__":
    main()
