"""
Test F - (1) obstacle sur le trajet du retour automatique (RTL), selon l'orientation du drone
             (WP_YAW_BEHAVIOR = 2, valeur par défaut, contre 1) ;
         (2) dérive pendant l'atterrissage forcé après une perte du GPS, avec du vent.

(1) Mission : décollage à 10 m, cap à l'est jusqu'à (0, 15), puis au nord jusqu'à (50, 15).
    Au dernier point, retour automatique (comme après une perte de liaison). Le retour va
    en diagonale vers le départ : un poteau (cylindre vertical de 0,3 m de rayon, de toute
    hauteur) est placé au milieu de ce trajet, en (25, 7,5), à 7,5 m du trajet aller.
    LiDAR simulé comme au test C : faisceau de 2° dans l'axe du drone, portée 8 m (clair)
    ou 2,5 m (sombre), évitement BendyRuler, arrêt demandé par le Pi (Brake) à la 1re mesure,
    PSC_JERK_XY = 20.
(2) Vol stationnaire à 10 m, vent constant de 3 puis 5 m/s ; GPS coupé ; ArduPilot passe en
    atterrissage ; on mesure la distance parcourue jusqu'au sol (position vraie).
"""
import json, math, os, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
from harness import Sim, C, ne, HOME, mission_item as mi

OUT = os.environ.get("SIM_RESULTS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "sitl_runs"))
POLE = (25.0, 7.5, 0.3)


def ray_pole(o, d, c, r):
    """Distance le long du rayon (NED) jusqu'à un cylindre vertical infini."""
    ox, oy = o[0] - c[0], o[1] - c[1]
    a = d[0] ** 2 + d[1] ** 2
    if a < 1e-9:
        return None
    b = 2 * (ox * d[0] + oy * d[1]); cc = ox * ox + oy * oy - r * r
    disc = b * b - 4 * a * cc
    if disc < 0:
        return None
    t = (-b - math.sqrt(disc)) / (2 * a)
    return t if t > 0 else None


def axis(pitch, yaw, dyaw, dpitch):
    p, y = pitch + dpitch, yaw + dyaw
    return np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])


def rtl_run(name, yaw_behavior, max_range):
    s = Sim(name, params={
        "RNGFND1_TYPE": 10, "RNGFND1_ORIENT": 0, "RNGFND1_MIN_CM": 20, "RNGFND1_MAX_CM": 800,
        "PRX1_TYPE": 4, "OA_TYPE": 1, "OA_MARGIN_MAX": 3, "AVOID_ENABLE": 3,
        "WPNAV_SPEED": 250, "PSC_JERK_XY": 20, "WP_YAW_BEHAVIOR": yaw_behavior,
    }, speedup=1)
    s.interval("SIM_STATE", 50)
    stop = [False]; hits = []; brake = []; yaw_rtl = []
    phase = {"rtl": False}

    def lidar():
        while not stop[0]:
            st = s.m.messages.get("SIM_STATE")
            if st:
                n, e = ne(st.lat_int / 1e7, st.lon_int / 1e7)
                o = np.array([n, e, -(st.alt - HOME[2])])
                best = None
                for dy in (-1, 0, 1):
                    for dp in (-1, 0, 1):
                        t = ray_pole(o, axis(st.pitch, st.yaw, math.radians(dy), math.radians(dp)), POLE, POLE[2])
                        if t is not None and (best is None or t < best):
                            best = t
                dist = best if best is not None and best <= max_range else None
                if phase["rtl"]:
                    yaw_rtl.append(math.degrees(st.yaw) % 360)
                if dist:
                    hits.append((s.t, round(dist, 2)))
                    if not brake:
                        brake.append((s.t, round(dist, 2)))
                        s.m.mav.set_mode_send(s.m.target_system, C.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 17)
                try:
                    s.m.mav.distance_sensor_send(int(time.time() * 1000) & 0xffffffff, 20, 800,
                                                 int(dist * 100) if dist else 900, C.MAV_DISTANCE_SENSOR_LASER, 1, 0, 0)
                except Exception:
                    pass
            time.sleep(0.01)

    th = threading.Thread(target=lidar, daemon=True)
    try:
        s.wait_ready(); s.upload_fence(); th.start()
        s.upload([mi(C.MAV_CMD_NAV_WAYPOINT), mi(C.MAV_CMD_NAV_TAKEOFF, alt=10, absolute_zero=True),
                  mi(C.MAV_CMD_NAV_WAYPOINT, dn=0, de=15, alt=10),
                  mi(C.MAV_CMD_NAV_WAYPOINT, dn=50, de=15, alt=10),
                  mi(C.MAV_CMD_NAV_LOITER_UNLIM, dn=50, de=15, alt=10)])
        s.takeoff(2); s.set_mode("AUTO")
        s.wait(lambda: s.pos()[0] > 49.3 and abs(s.pos()[1] - 15) < 1.5, 150, "dernier point")
        s.sleep(2)
        hits_before = len(hits)
        t_rtl = s.t; phase["rtl"] = True
        s.set_mode("RTL")
        s.wait(lambda: not s.armed() or (brake and s.t - brake[0][0] > 6), 150, "fin du retour")
        s.save()
        rows = [r for r in s.rows if r["t"] >= t_rtl and r["alt"] > 2]
        clear = min(math.hypot(r["true_n"] - POLE[0], r["true_e"] - POLE[1]) - POLE[2] for r in rows)
        # cap pendant la partie horizontale du retour, comparé à la direction du départ
        course = (math.degrees(math.atan2(-15.0, -50.0)) + 360) % 360
        yaw_med = float(np.median(yaw_rtl[len(yaw_rtl) // 3:])) if yaw_rtl else None
        return dict(essai=name, WP_YAW_BEHAVIOR=yaw_behavior, portee_m=max_range,
                    mesures_aller=hits_before, cap_median_retour_deg=round(yaw_med, 0) if yaw_med is not None else None,
                    direction_du_depart_deg=round(course, 0),
                    distance_premiere_detection_m=float(brake[0][1]) if brake else None,
                    marge_min_poteau_m=round(clear, 2), collision=clear < 0.3)
    finally:
        stop[0] = True
        s.close()


def gps_wind(name, wind):
    s = Sim(name, params={"SIM_WIND_SPD": wind, "SIM_WIND_DIR": 270, "SIM_WIND_TURB": 0}, speedup=1)
    try:
        s.wait_ready(); s.upload_fence()
        s.takeoff(10)
        s.goto(20, 0, 10)
        s.wait(lambda: s.pos()[0] > 19, 60, "position")
        s.sleep(8)
        p0 = s.true_pos()
        t_fail = s.set_param("SIM_GPS_DISABLE", 1)
        s.wait(lambda: s.mode_now() == "LAND", 60, "LAND")
        t_land = s.t
        s.wait_landed(240)
        s.save()
        n, e = s.true_pos()
        return dict(essai=name, vent_ms=wind, reaction_s=round(t_land - t_fail, 1),
                    derive_jusqu_au_sol_m=round(math.hypot(n - p0[0], e - p0[1]), 1),
                    duree_jusqu_au_sol_s=round(s.t - t_fail, 1))
    finally:
        s.close()


if __name__ == "__main__":
    part = sys.argv[1]
    res = []
    if part == "rtl":
        for args in (("tF_rtl_yaw2_r8", 2, 8.0), ("tF_rtl_yaw1_r8", 1, 8.0), ("tF_rtl_yaw1_r2.5", 1, 2.5)):
            r = rtl_run(*args); print(r, flush=True); res.append(r)
    else:
        for w in (0, 3, 5):
            r = gps_wind(f"tF_gps_vent{w}", w); print(r, flush=True); res.append(r)
    json.dump(res, open(f"{OUT}/tF_{part}.json", "w"), indent=1, ensure_ascii=False)
