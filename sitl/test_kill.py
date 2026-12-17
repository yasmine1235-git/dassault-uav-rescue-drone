"""Test G - coupure des moteurs hors de la limite extérieure (script Lua boundary_kill.lua).
(a) le drone part vers l'est et franchit la limite (e = 25 m), geofence et arrêt devant la limite
    désactivés pour forcer la sortie ; (b) saut de GPS de 40 m pendant 0,6 s, drone à l'intérieur."""
import json, math, os, shutil, subprocess, sys
sys.path.insert(0, os.path.dirname(__file__))
import harness
from harness import Sim

LUA = os.path.join(os.path.dirname(__file__), "..", "flight_controller", "boundary_kill.lua")
_P = subprocess.Popen
def popen(cmd, cwd=None, **kw):
    os.makedirs(f"{cwd}/scripts", exist_ok=True)
    shutil.copy(LUA, f"{cwd}/scripts/")
    return _P(cmd, cwd=cwd, **kw)
harness.subprocess.Popen = popen
P = {"SCR_ENABLE": 1, "FENCE_ENABLE": 0, "AVOID_ENABLE": 0, "WPNAV_SPEED": 500}

def cross():
    s = Sim("tG_sortie", params=P, speedup=1)
    try:
        s.wait_ready(); s.takeoff(10)
        s.goto(0, 40, 10)
        t_out = None; e_kill = None
        t0 = s.t
        while s.t - t0 < 60:
            s.sleep(0.05)
            n, e = s.true_pos()
            if t_out is None and e > 25: t_out = s.t
            if not s.armed(): e_kill = e; break
        t_kill = s.t
        s.sleep(5); s.save()
        return dict(essai="sortie", coupe=e_kill is not None,
                    delai_apres_sortie_s=round(t_kill - t_out, 2) if t_out and e_kill is not None else None,
                    distance_hors_limite_a_la_coupure_m=round(e_kill - 25, 2) if e_kill is not None else None)
    finally:
        s.close()

def glitch():
    s = Sim("tG_saut_gps", params=P, speedup=1)
    try:
        s.wait_ready(); s.takeoff(10)
        s.goto(0, 15, 10); s.wait(lambda: s.pos()[1] > 14, 40, "pos"); s.sleep(3)
        s.set_param("SIM_GPS_GLITCH_Y", 40 / 111320 / math.cos(math.radians(harness.HOME[0])))
        s.sleep(0.6)
        s.set_param("SIM_GPS_GLITCH_Y", 0)
        s.sleep(15)
        armed = bool(s.armed()); s.save()
        return dict(essai="saut GPS 40 m pendant 0,6 s", toujours_arme=armed, mode=s.mode_now())
    finally:
        s.close()

if __name__ == "__main__":
    r = [cross(), glitch()]
    for x in r: print(x, flush=True)
    json.dump(r, open(os.path.join(harness.RESULTS, "tG_kill.json"), "w"), indent=1, ensure_ascii=False)
