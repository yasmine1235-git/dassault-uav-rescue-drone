"""
Test C - (1) obstacle vu par un seul faisceau vers l'avant (comme le TF-Luna),
         (2) perte de la station sol quand le Raspberry Pi envoie aussi des HEARTBEAT.

C1. Le script simule le TF-Luna : faisceau de 2 degrés dans l'axe du drone, 100 mesures/s,
    portée 8 m (surface claire) ou 2,5 m (surface sombre), envoyé à ArduPilot comme un
    télémètre MAVLink orienté vers l'avant (RNGFND1_TYPE=10, ORIENT=0), lu par
    l'évitement comme capteur de proximité (PRX1_TYPE=4), contournement BendyRuler.
    Obstacle : boule de 1 m de rayon centrée à 10 m de hauteur, sur la ligne droite.
    4 vols : 2,5 et 5 m/s, surface claire et sombre.

C2. Le Pi se connecte sur un second port (SERIAL1) et envoie des HEARTBEAT.
    On coupe les HEARTBEAT de la station sol (identifiant 255) et on mesure si le
    retour automatique se déclenche :
      a) Pi avec identifiant de composant 191 (notre réglage) ;
      b) Pi qui se présenterait comme une station sol (identifiant 255, type GCS).
"""
import json, math, os, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
from harness import Sim, C, ne, HOME, mission_item as mi
from pymavlink import mavutil

OUT = os.environ.get("SIM_RESULTS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", "sitl_runs"))
OBS = (25.0, 0.0, 10.0, 1.0)     # n, e, hauteur du centre, rayon (m)


def ray_sphere(o, d, c, r):
    oc = o - c
    b = np.dot(oc, d); cc = np.dot(oc, oc) - r * r
    disc = b * b - cc
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def body_axis(roll, pitch, yaw, dyaw=0.0, dpitch=0.0):
    p, y = pitch + dpitch, yaw + dyaw
    return np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])  # NED


def obstacle_run(name, speed, max_range, tilt_up_deg=0.0, pi_brake=False, extra=None):
    s = Sim(name, params={
        "RNGFND1_TYPE": 10, "RNGFND1_ORIENT": 0, "RNGFND1_MIN_CM": 20, "RNGFND1_MAX_CM": 800,
        "PRX1_TYPE": 4, "OA_TYPE": 1, "OA_MARGIN_MAX": 3, "AVOID_ENABLE": 3,
        "WPNAV_SPEED": speed * 100, **(extra or {}),
    }, speedup=1)
    s.interval("SIM_STATE", 50)
    stop = [False]; hits = []; pitches = []; brake = []

    def lidar():
        while not stop[0]:
            st = s.m.messages.get("SIM_STATE")
            if st:
                n, e = ne(st.lat_int / 1e7, st.lon_int / 1e7)
                if 5 < n < 18:
                    pitches.append(math.degrees(st.pitch))
                o = np.array([n, e, -(st.alt - HOME[2])])
                c = np.array([OBS[0], OBS[1], -OBS[2]])
                best = None
                for dy in (-1, 0, 1):
                    for dp in (-1, 0, 1):
                        d = body_axis(st.roll, st.pitch, st.yaw, math.radians(dy), math.radians(dp + tilt_up_deg))
                        t = ray_sphere(o, d, c, OBS[3])
                        if t is not None and (best is None or t < best):
                            best = t
                dist = best if best is not None and best <= max_range else None
                cm = int(dist * 100) if dist else 900   # > portée max = rien devant
                if dist:
                    hits.append((s.t, round(dist, 2)))
                    if pi_brake and not brake:          # le Pi arrête le drone dès la première mesure
                        brake.append((s.t, round(dist, 2)))
                        s.m.mav.set_mode_send(s.m.target_system, C.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 17)  # BRAKE
                try:
                    s.m.mav.distance_sensor_send(int(time.time() * 1000) & 0xffffffff, 20, 800, cm,
                                                 C.MAV_DISTANCE_SENSOR_LASER, 1, 0, 0)
                except Exception:
                    pass
            time.sleep(0.01)

    th = threading.Thread(target=lidar, daemon=True)
    try:
        s.wait_ready()
        s.upload_fence()
        th.start()
        items = [mi(C.MAV_CMD_NAV_WAYPOINT), mi(C.MAV_CMD_NAV_TAKEOFF, alt=10, absolute_zero=True),
                 mi(C.MAV_CMD_NAV_WAYPOINT, dn=50, de=0, alt=10),
                 mi(C.MAV_CMD_NAV_RETURN_TO_LAUNCH, absolute_zero=True)]
        s.upload(items)
        s.takeoff(2)
        s.set_mode("AUTO")
        t0 = s.t
        reached = False
        try:
            s.wait(lambda: not s.armed() or s.pos()[0] > 49 or (brake and s.t - brake[0][0] > 8), 120, "goal")
            reached = s.pos()[0] > 49
        except TimeoutError:
            pass
        s.set_mode("RTL")
        s.sleep(3)
        s.save()
        clear = min(math.hypot(r["true_n"] - OBS[0], r["true_e"] - OBS[1]) - OBS[3]
                    for r in s.rows if r["alt"] > 5)
        first = hits[0][1] if hits else None
        return dict(vitesse_ms=speed, portee_m=max_range, lidar_releve_deg=tilt_up_deg, arret_par_pi=pi_brake,
                    distance_au_freinage_m=brake[0][1] if brake else None,
                    tangage_croisiere_deg=round(float(np.median(pitches)), 1) if pitches else None, but_atteint=reached,
                    distance_premiere_detection_m=first, nb_mesures_obstacle=len(hits),
                    marge_min_m=round(clear, 2), collision=clear < 0.35,
                    ecart_lateral_max_m=round(max(abs(r["true_e"]) for r in s.rows), 2),
                    duree_s=round(s.t - t0, 1))
    finally:
        stop[0] = True
        s.close()


def gcs_loss(name, pi_sysid, pi_comp, pi_type):
    s = Sim(name, speedup=1)
    stop = [False]
    pi = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=pi_sysid, source_component=pi_comp)

    def pi_hb():
        while not stop[0]:
            try:
                pi.mav.heartbeat_send(pi_type, C.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                pi.recv_msg()
            except Exception:
                pass
            time.sleep(0.1)

    th = threading.Thread(target=pi_hb, daemon=True)
    th.start()
    try:
        s.wait_ready()
        s.upload_fence()
        s.takeoff(10)
        s.goto(30, 0, 10)
        s.sleep(15)
        s.send_hb = False                      # la station sol se tait
        t_cut = s.t
        s.mark("GCS heartbeat stopped")
        rtl = None
        try:
            s.wait(lambda: s.mode_now() == "RTL", 25, "RTL")
            rtl = s.t - t_cut
        except TimeoutError:
            pass
        s.save()
        return dict(pi=f"sysid {pi_sysid}, composant {pi_comp}, type {pi_type}",
                    retour_declenche=rtl is not None, delai_s=round(rtl, 1) if rtl else None)
    finally:
        stop[0] = True
        s.close()


if __name__ == "__main__":
    part = sys.argv[1] if len(sys.argv) > 1 else "all"
    res = {}
    if part in ("all", "c1"):
        res["obstacle"] = [obstacle_run(f"tC1_v{v}_r{r}", v, r) for v in (2.5, 5.0) for r in (8.0, 2.5)]
        for r in res["obstacle"]:
            print(r, flush=True)
    if part == "c1x":
        res["obstacle_extra"] = [obstacle_run("tC1x_v1.5_r2.5", 1.5, 2.5),
                                 obstacle_run("tC1x_v5.0_r8.0_tilt", 5.0, 8.0, tilt_up_deg=10.0),
                                 obstacle_run("tC1x_v2.5_r8.0_pitch", 2.5, 8.0)]
        for r in res["obstacle_extra"]:
            print(r, flush=True)
    if part == "c1b":
        res["obstacle_frein_pi"] = [obstacle_run("tC1b_v2.5_r2.5", 2.5, 2.5, pi_brake=True),
                                    obstacle_run("tC1b_v1.5_r2.5", 1.5, 2.5, pi_brake=True),
                                    obstacle_run("tC1b_v5.0_r8.0_tilt", 5.0, 8.0, tilt_up_deg=10.0, pi_brake=True)]
        for r in res["obstacle_frein_pi"]:
            print(r, flush=True)
    if part == "final":
        res["obstacle_final"] = [
            obstacle_run("tCf_v2.5_r8.0_BR", 2.5, 8.0),
            obstacle_run("tCf_v2.5_r2.5_BR", 2.5, 2.5),
            obstacle_run("tCf_v1.5_r2.5_BR", 1.5, 2.5),
            obstacle_run("tCf_v5.0_r8.0_tilt_BR", 5.0, 8.0, tilt_up_deg=10.0),
            obstacle_run("tCf_v2.5_r2.5_brake_def", 2.5, 2.5, pi_brake=True),
            obstacle_run("tCf_v2.5_r2.5_brake_j20", 2.5, 2.5, pi_brake=True, extra={"PSC_JERK_XY": 20}),
            obstacle_run("tCf_v5.0_r8.0_tilt_brake_j20", 5.0, 8.0, tilt_up_deg=10.0, pi_brake=True, extra={"PSC_JERK_XY": 20})]
        for r in res["obstacle_final"]:
            print(r, flush=True)
    if part == "c1j":
        res["obstacle_frein_regle"] = [obstacle_run("tC1j_v2.5_r2.5", 2.5, 2.5, pi_brake=True, extra={"PSC_JERK_XY": 20}),
                                       obstacle_run("tC1j_v2.5_r8.0", 2.5, 8.0, pi_brake=True, extra={"PSC_JERK_XY": 20})]
        for r in res["obstacle_frein_regle"]:
            print(r, flush=True)
    if part in ("all", "c2"):
        res["perte_station_sol"] = [
            gcs_loss("tC2a_pi_191", 1, 191, C.MAV_TYPE_ONBOARD_CONTROLLER),
            gcs_loss("tC2b_pi_as_gcs", 255, 190, C.MAV_TYPE_GCS)]
        for r in res["perte_station_sol"]:
            print(r, flush=True)
    json.dump(res, open(f"{OUT}/tC_{part}.json", "w"), indent=1, ensure_ascii=False)
