#!/usr/bin/env python3
"""Genere une video MP4 de la mission simulee a partir du CSV de mission_epreuve6.py.
Usage : python3 video_mission.py vol_sitl.csv demo_epreuve6.mp4
"""
import sys
import math
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter

src, dst = sys.argv[1], sys.argv[2]
d = pd.read_csv(src)
d = d[d['lat'].notna()].reset_index(drop=True)
plan = pd.read_csv(src.replace('.csv', '_plan.csv'))
wp = plan[(plan['cmd'] == 16) & (plan['seq'] > 0)]
lat0, lon0 = wp.iloc[0]['lat'], wp.iloc[0]['lon']
R = 6378137.0
k = math.cos(math.radians(lat0))
d['n'] = np.radians(d['lat'] - lat0) * R
d['e'] = np.radians(d['lon'] - lon0) * R * k
wn = np.radians(wp['lat'] - lat0) * R
we = np.radians(wp['lon'] - lon0) * R * k

PHASES = {1: 'Décollage auto', 2: 'Maintien 10 s sur le point GPS', 3: 'Parcours : WP1',
          4: 'Parcours : WP2', 5: 'Parcours : WP3', 6: 'Parcours : retour au départ',
          7: 'Retour au point de départ (RTH) + atterrissage auto'}

INK, MUTED, BLUE, GRID = '#1f2328', '#6b7280', '#2563eb', '#e5e7eb'
fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
fig.patch.set_facecolor('white')
ax = fig.add_axes([0.05, 0.1, 0.5, 0.75])
ax2 = fig.add_axes([0.63, 0.5, 0.33, 0.35])
fig.text(0.05, 0.93, "Dassault UAV Challenge — Épreuve 6 en simulation (ArduPilot SITL, quadricoptère)",
         fontsize=15, color=INK, weight='bold')
fig.text(0.05, 0.895, "Mission envoyée par script Python (pymavlink) • vent simulé 4 m/s avec rafales",
         fontsize=10.5, color=MUTED)

ax.plot(we, wn, '--', color=MUTED, lw=1)
ax.scatter(we, wn, color=INK, s=30, zorder=4)
for i, (x, y) in enumerate(zip(we.values[:-1], wn.values[:-1])):
    ax.annotate('Départ' if i == 0 else f'WP{i}', (x, y), xytext=(6, 6), textcoords='offset points')
ax.set_xlim(-6, 26); ax.set_ylim(-6, 26); ax.set_aspect('equal')
ax.set_xlabel('Est (m)'); ax.set_ylabel('Nord (m)'); ax.grid(color=GRID)
for s in ('top', 'right'):
    ax.spines[s].set_visible(False); ax2.spines[s].set_visible(False)
trail, = ax.plot([], [], color=BLUE, lw=2)
dot, = ax.plot([], [], 'o', color=BLUE, ms=10)

ax2.set_xlim(0, d['t'].max()); ax2.set_ylim(0, 12)
ax2.set_xlabel('Temps (s)'); ax2.set_ylabel('Altitude (m)'); ax2.grid(color=GRID)
alt_line, = ax2.plot([], [], color=BLUE, lw=2)
phase_txt = fig.text(0.63, 0.36, '', fontsize=14, color=INK, weight='bold', wrap=True)
info_txt = fig.text(0.63, 0.22, '', fontsize=11.5, color=MUTED, family='monospace')

FPS = 20
times = np.arange(0, d['t'].max(), 1 / FPS * 1.0)   # temps reel (x1)


def frame(i):
    t = times[i]
    sub = d[d['t'] <= t]
    if sub.empty:
        return
    trail.set_data(sub['e'], sub['n'])
    dot.set_data([sub['e'].iloc[-1]], [sub['n'].iloc[-1]])
    alt_line.set_data(sub['t'], sub['alt_rel'])
    seq = sub['seq'].iloc[-1]
    armed = sub['armed'].iloc[-1]
    ph = PHASES.get(int(seq), '') if armed else ('Moteurs coupés — mission terminée' if t > 5 else 'Armement')
    phase_txt.set_text(ph)
    info_txt.set_text(f"Mode : {sub['mode'].iloc[-1]:<8}  t = {t:5.1f} s\n"
                      f"Alt  : {sub['alt_rel'].iloc[-1]:5.1f} m   Batt : {sub['voltage'].iloc[-1]:.1f} V\n"
                      f"Sats : {int(sub['sats'].iloc[-1])}        Armé : {'oui' if armed else 'non'}")


anim = FuncAnimation(fig, frame, frames=len(times))
anim.save(dst, writer=FFMpegWriter(fps=FPS, bitrate=2500))
print('Video :', dst)
