"""
Courbe autonomie en vol stationnaire en fonction de la masse de la batterie (4S).
Même modèle que calculs.py : P_moteurs = 285 W x (m / 1925 g)^1,5 ; + 11,35 W d'électronique ;
80 % de l'énergie nominale utilisable.
Li-ion : cellules 21700 « fort courant » de 4,2 Ah (~70 g) ; pack 4S nP = 4n cellules + 20 g (fils, nickel, gaine).
LiPo 4S : masse ~ 0,105 g/mAh x capacité + 30 g (ordre de grandeur relevé sur des packs 4S du commerce).
"""
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from calculs import p_motors, P_PI, P_AVIONICS, P_LIDAR, PAYLOAD_DESIGN, MASS, THRUST_PER_MOTOR

BATT_REF = 580
DRY = sum(m for _, m in MASS) - BATT_REF + PAYLOAD_DESIGN    # tout sauf la batterie, kit compris
P_ELEC = P_PI + P_AVIONICS + P_LIDAR
TW_MAX_MASS = 4 * THRUST_PER_MOTOR / 2.0                       # poussée/poids >= 2


def hover_min(batt_g, e_nom_wh):
    m = DRY + batt_g
    return 0.8 * e_nom_wh / (p_motors(m) + P_ELEC) * 60


liion = []
for n in (1, 2, 3):
    mass = 4 * n * 70 + 20
    e = 14.4 * 4.2 * n
    liion.append(dict(pack=f"4S{n}P", mass_g=mass, e_wh=round(e, 1), hover_min=round(hover_min(mass, e), 1),
                      total_g=DRY + mass, tw=round(4 * THRUST_PER_MOTOR / (DRY + mass), 2)))

caps = np.arange(3000, 10001, 250)
lipo_mass = 0.105 * caps + 30
lipo_e = 14.8 * caps / 1000
lipo_t = [hover_min(m, e) for m, e in zip(lipo_mass, lipo_e)]
lipo_pts = {int(c): dict(mass_g=round(0.105 * c + 30), hover_min=round(hover_min(0.105 * c + 30, 14.8 * c / 1000), 1))
            for c in (5000, 8000)}

# ---------------------------------------------------------------- figure
BLUE, ORANGE, INK, MUTED = "#257de0", "#f47230", "#1f2328", "#6b7280"
plt.rcParams.update({"font.size": 9, "font.family": "DejaVu Sans"})
fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=200)
xmax = 1150
ax.axvspan(TW_MAX_MASS - DRY, xmax, color="#e5e7eb", lw=0)
ax.text(TW_MAX_MASS - DRY + 12, 10.4, "poussée/poids\n< 2 : refusé", color=MUTED, fontsize=8, va="bottom")
ax.axhline(15, color=MUTED, lw=1, ls=(0, (4, 3)))
ax.text(205, 15.25, "exigence : 15 min", color=MUTED, fontsize=8)

ax.plot(lipo_mass, lipo_t, color=ORANGE, lw=2)
i = int(np.argmin(abs(lipo_mass - 700)))
ax.text(lipo_mass[i] + 10, lipo_t[i] - 1.0, "LiPo 4S", color=INK, fontsize=8.5, ha="left")
lx = [p["mass_g"] for p in liion]; ly = [p["hover_min"] for p in liion]
ax.plot(lx, ly, color=BLUE, lw=2)
ax.scatter(lx, ly, s=40, color=BLUE, edgecolor="white", linewidth=1.5, zorder=3)
for p in liion:
    ax.annotate(f"Li-ion {p['pack']}\n{p['hover_min']} min", (p["mass_g"], p["hover_min"]),
                textcoords="offset points", xytext=(0, 9), ha="center", fontsize=8, color=INK)
ax.scatter([liion[1]["mass_g"]], [liion[1]["hover_min"]], s=150, facecolor="none", edgecolor=INK, lw=1.2, zorder=4)

ax.set_xlim(200, xmax); ax.set_ylim(10, 25)
ax.set_xlabel("Masse de la batterie (g)", color=INK)
ax.set_ylabel("Vol stationnaire (min)", color=INK)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
for s in ("left", "bottom"):
    ax.spines[s].set_color("#9ca3af")
ax.tick_params(colors=MUTED)
ax.grid(axis="y", color="#e5e7eb", lw=0.8)
ax.set_axisbelow(True)
fig.tight_layout()
fig.savefig("fig/courbe_batterie.png")

out = dict(dry_mass_g=DRY, max_total_for_tw2_g=TW_MAX_MASS, max_battery_for_tw2_g=TW_MAX_MASS - DRY,
           liion=liion, lipo=lipo_pts,
           lipo_best=dict(cap=int(caps[int(np.argmax(lipo_t))]), hover_min=round(max(lipo_t), 1)))
print(json.dumps(out, indent=1, ensure_ascii=False))
json.dump(out, open("courbe_batterie.json", "w"), indent=1, ensure_ascii=False)
