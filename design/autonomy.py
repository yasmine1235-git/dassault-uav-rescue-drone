"""
Pre-flight autonomy check (requested by the supervisor):
before a mission is uploaded, estimate the energy it needs, including the
return home and landing, and refuse it if it exceeds the usable battery
energy minus a safety reserve.

Team figures (sizing, 4 Dec 2026): hover power ~315 W at ~2 010 g,
Li-ion 4S2P pack ~121 Wh nominal, ~97 Wh usable (80 %).
"""
import math

P_HOVER_W = 315.4          # bilan du 4 décembre (2 010 g, Pi 4, caméra Global Shutter, sans RTK)
USABLE_WH = 96.8          # 0,8 x 121 Wh (14,4 V x 8,4 Ah)
RESERVE = 0.20            # keep 20 % of the usable energy unused
K_CRUISE = 1.10           # forward flight at 5 m/s ~ +10 % vs hover (conservative)
K_CLIMB = 1.25
V_H = 5.0                 # WPNAV_SPEED 500 cm/s
V_UP = 2.5                # WPNAV_SPEED_UP
V_DN = 1.5                # WPNAV_SPEED_DN
V_LAND = 0.5              # LAND_SPEED below 10 m
RTL_ALT = 15.0


def _leg(p0, p1):
    """time (s) and energy (Wh) to go from p0=(n,e,alt) to p1=(n,e,alt)."""
    d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    dz = p1[2] - p0[2]
    t_h = d / V_H
    t_v = dz / V_UP if dz > 0 else -dz / V_DN
    t = max(t_h, t_v)                     # horizontal and vertical motion overlap
    k = K_CLIMB if dz > 0 and t_v >= t_h else K_CRUISE
    return t, P_HOVER_W * k * t / 3600


def check_mission(waypoints):
    """waypoints: list of (north, east, alt) or (north, east, alt, hold_s), from home (0,0,0)."""
    pos = (0.0, 0.0, 0.0)
    t_tot = e_tot = 0.0
    for w in waypoints:
        p = (w[0], w[1], w[2])
        t, e = _leg(pos, p)
        t_tot += t
        e_tot += e
        if len(w) > 3 and w[3]:
            t_tot += w[3]
            e_tot += P_HOVER_W * w[3] / 3600
        pos = p
    # return to launch: climb to RTL altitude, fly home, descend to 10 m, land at 0.5 m/s
    for p in [(pos[0], pos[1], max(pos[2], RTL_ALT)), (0, 0, max(pos[2], RTL_ALT)), (0, 0, 10)]:
        t, e = _leg(pos, p)
        t_tot += t
        e_tot += e
        pos = p
    t_land = 10 / V_LAND
    t_tot += t_land
    e_tot += P_HOVER_W * t_land / 3600
    budget = USABLE_WH * (1 - RESERVE)
    return dict(time_s=round(t_tot, 1), energy_wh=round(e_tot, 2), budget_wh=round(budget, 1),
                margin_pct=round(100 * (1 - e_tot / budget), 1),
                verdict='ACCEPT' if e_tot <= budget else 'REFUSE')


def max_radius_m(alt=10.0):
    """Largest out-and-back distance accepted by the check (straight line, no hold)."""
    lo, hi = 0.0, 20000.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if check_mission([(0, 0, alt), (mid, 0, alt)])['verdict'] == 'ACCEPT':
            lo = mid
        else:
            hi = mid
    return round(lo)


if __name__ == '__main__':
    import json
    cases = {
        'test 6 mission (20 m square)': [(0, 0, 10), (0, 0, 10, 10), (20, 0, 10), (20, 20, 10), (0, 20, 10), (0, 0, 10)],
        'delivery 41 m away': [(0, 0, 10), (40, 10, 10), (40, 10, 3, 5), (40, 10, 10)],
        'mountain delivery 1.5 km, 2 min search': [(0, 0, 30), (1500, 0, 30), (1500, 0, 30, 120), (1500, 0, 5, 5)],
        'too far: 3 km away, 2 min search': [(0, 0, 30), (3000, 0, 30), (3000, 0, 30, 120)],
    }
    out = {k: check_mission(v) for k, v in cases.items()}
    out['max_out_and_back_radius_m_at_10m'] = max_radius_m()
    print(json.dumps(out, indent=2))
