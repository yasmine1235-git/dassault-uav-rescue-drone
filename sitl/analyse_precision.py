#!/usr/bin/env python3
"""
Mesure de la precision de trajectoire et de l'incertitude de positionnement
a partir des logs de vol (Dassault UAV Challenge : enveloppes 3 m / 1 m / 50 cm,
"quantifier l'incertitude de positionnement").

Entrees acceptees :
  - un log de bord ArduPilot .BIN (carte SD du Pixhawk, ou dossier logs/ du SITL)
  - ou le CSV enregistre par mission_epreuve6.py (+ son fichier *_plan.csv)

Ce que le script calcule :
  A. Erreur de suivi : ecart entre la position estimee par le drone et la trajectoire prevue
     (ecart lateral a chaque segment du parcours).
  B. Dispersion en stationnaire : nuage de points pendant le maintien de 10 s sur le point GPS
     (ecarts-types N/E, CEP50, R95, 2DRMS).
  C. Erreur d'estimation : ecart entre la position estimee et la position vraie
     (en SITL : position simulee ; en vol reel : GPS RTK de reference ou repere au sol filme).
  D. Incertitude totale (p95) = combinaison quadratique A (+) C, comparee aux enveloppes du barème.

Usage :
  python3 analyse_precision.py logs/00000001.BIN --out resultats/
  python3 analyse_precision.py vol_sitl.csv --plan vol_sitl_plan.csv --out resultats/
"""
import argparse
import json
import math
import os

import numpy as np
import pandas as pd

R_EARTH = 6378137.0
ENVELOPPES = [3.0, 1.0, 0.5]          # m : epreuve 6, bonus 1 m, bonus 50 cm


# ---------------------------------------------------------------- chargement
def load_csv(path, plan_path):
    d = pd.read_csv(path)
    d = d[d['armed'] != 0].copy()
    df = pd.DataFrame({'t': d['t'], 'lat': d['lat'], 'lon': d['lon'], 'alt': d['alt_rel']})
    if d['true_lat'].notna().any():
        df['true_lat'], df['true_lon'] = d['true_lat'], d['true_lon']
    p = pd.read_csv(plan_path)
    wps = p[(p['cmd'] == 16) & (p['seq'] > 0)][['lat', 'lon', 'alt', 'hold_s']].values.tolist()
    return df.reset_index(drop=True), wps


def load_bin(path):
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(path)
    pos, sim, cmds, modes = [], [], {}, []
    while True:
        x = m.recv_match(type=['POS', 'SIM', 'CMD', 'MODE'])
        if x is None:
            break
        t = x.get_type()
        if t == 'POS':
            pos.append((x.TimeUS / 1e6, x.Lat, x.Lng, x.RelHomeAlt))
        elif t == 'SIM':
            sim.append((x.TimeUS / 1e6, x.Lat, x.Lng))
        elif t == 'CMD' and x.CId == 16 and x.CNum > 0:
            cmds[x.CNum] = (x.Lat, x.Lng, x.Alt, x.Prm1)
        elif t == 'MODE':
            modes.append((x.TimeUS / 1e6, x.Mode))
    df = pd.DataFrame(pos, columns=['t', 'lat', 'lon', 'alt'])
    # on garde la derniere periode en mode AUTO (Copter : mode 3)
    auto = [(t, md) for t, md in modes]
    starts = [t for t, md in auto if md == 3]
    if starts:
        t0 = starts[-1]
        after = [t for t, md in auto if t > t0 and md != 3]
        t1 = after[0] if after else df['t'].max()
        df = df[(df['t'] >= t0) & (df['t'] <= t1 + 60)]
    if sim:
        s = pd.DataFrame(sim, columns=['t', 'true_lat', 'true_lon'])
        df = pd.merge_asof(df.sort_values('t'), s.sort_values('t'), on='t', direction='nearest')
    wps = [cmds[k] for k in sorted(cmds)]
    return df.reset_index(drop=True), wps


# ---------------------------------------------------------------- geometrie
def to_ne(lat, lon, lat0, lon0):
    n = np.radians(np.asarray(lat) - lat0) * R_EARTH
    e = np.radians(np.asarray(lon) - lon0) * R_EARTH * math.cos(math.radians(lat0))
    return n, e


def dist_to_segment(p, a, b):
    ab, ap_ = b - a, p - a
    L2 = float(ab @ ab)
    if L2 < 1e-9:
        return np.linalg.norm(ap_, axis=1)
    u = np.clip(ap_ @ ab / L2, 0, 1)
    proj = a + np.outer(u, ab)
    return np.linalg.norm(p - proj, axis=1)


def radial_stats(n, e):
    n0, e0 = n - n.mean(), e - e.mean()
    r = np.hypot(n0, e0)
    return {
        'ecart_type_N_m': float(n.std()), 'ecart_type_E_m': float(e.std()),
        'CEP50_m': float(np.percentile(r, 50)), 'R95_m': float(np.percentile(r, 95)),
        '2DRMS_m': float(2 * math.sqrt(n.var() + e.var())), 'max_m': float(r.max()),
    }


# ---------------------------------------------------------------- analyse
def analyse(df, wps, out):
    os.makedirs(out, exist_ok=True)
    lat0, lon0 = wps[0][0], wps[0][1]
    df['n'], df['e'] = to_ne(df['lat'], df['lon'], lat0, lon0)
    W = np.array([to_ne(w[0], w[1], lat0, lon0) for w in wps])   # (k, 2) n, e
    alt_mission = wps[0][2]
    res = {'nb_echantillons': int(len(df)), 'duree_s': float(df['t'].max() - df['t'].min())}

    # B. stationnaire : premiers HOLD_S secondes a moins de 1,5 m du point et a l'altitude
    hold_s = wps[0][3] or 10
    d0 = np.hypot(df['n'] - W[0, 0], df['e'] - W[0, 1])
    ok = (d0 < 1.5) & (df['alt'] > alt_mission - 1)
    t_start = df.loc[ok, 't'].min()
    hold = df[(df['t'] >= t_start) & (df['t'] <= t_start + hold_s)]
    hs = radial_stats(hold['n'].values, hold['e'].values)
    hs['ecart_moyen_au_point_m'] = float(np.hypot(hold['n'] - W[0, 0], hold['e'] - W[0, 1]).mean())
    hs['ecart_type_alt_m'] = float(hold['alt'].std())
    res['stationnaire'] = hs

    # A. suivi de trajectoire : apres le maintien, en croisiere (alt > mission - 1 m)
    cruise = df[(df['t'] > t_start + hold_s) & (df['alt'] > alt_mission - 1)].copy()
    P = cruise[['n', 'e']].values
    dists = np.vstack([dist_to_segment(P, W[i], W[i + 1]) for i in range(len(W) - 1)])
    cruise['xtrack'] = dists.min(axis=0)
    x = cruise['xtrack'].values
    res['suivi_trajectoire'] = {
        'ecart_lateral_moyen_m': float(x.mean()), 'ecart_lateral_p95_m': float(np.percentile(x, 95)),
        'ecart_lateral_max_m': float(x.max()),
        **{f'pct_temps_dans_{int(v*100)}cm': float((x <= v).mean() * 100) for v in ENVELOPPES},
    }

    # C. erreur d'estimation (si une reference "vraie" existe)
    est_p95 = None
    if 'true_lat' in df and df['true_lat'].notna().any():
        tn, te = to_ne(df['true_lat'], df['true_lon'], lat0, lon0)
        err = np.hypot(df['n'] - tn, df['e'] - te)
        est_p95 = float(np.percentile(err, 95))
        res['erreur_estimation'] = {'moyenne_m': float(err.mean()), 'p95_m': est_p95,
                                    'max_m': float(err.max()),
                                    'reference': 'position simulee (SITL)'}
        df['true_n'], df['true_e'] = tn, te

    # D. incertitude totale
    trk = res['suivi_trajectoire']['ecart_lateral_p95_m']
    tot = math.hypot(trk, est_p95) if est_p95 is not None else None
    res['incertitude_totale_p95_m'] = tot
    if tot is not None:
        res['verdict_enveloppes'] = {f'{int(v*100)} cm': ('OK' if tot <= v else 'NON') for v in ENVELOPPES}

    with open(os.path.join(out, 'resultats_precision.json'), 'w') as f:
        json.dump(res, f, indent=2, ensure_ascii=False)
    plots(df, W, hold, cruise, res, out)
    return res


def plots(df, W, hold, cruise, res, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    INK, MUTED, BLUE, ORANGE, GREEN, GRID = '#1f2328', '#6b7280', '#2563eb', '#ea580c', '#16a34a', '#e5e7eb'
    plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK,
                         'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.spines.top': False,
                         'axes.spines.right': False})
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), gridspec_kw={'width_ratios': [1.2, 1, 1]})

    # 1. trajectoire vue de dessus + enveloppe 3 m
    ax = axes[0]
    for i in range(len(W) - 1):
        a, b = W[i], W[i + 1]
        v = (b - a) / (np.linalg.norm(b - a) + 1e-9)
        nrm = np.array([-v[1], v[0]]) * 3
        poly = np.array([a + nrm, b + nrm, b - nrm, a - nrm])
        ax.fill(poly[:, 1], poly[:, 0], color=GREEN, alpha=0.08, lw=0)
    ax.plot(W[:, 1], W[:, 0], '--', color=MUTED, lw=1, label='Trajectoire prévue')
    ax.plot(df['e'], df['n'], color=BLUE, lw=1.6, label='Trajectoire volée (estimée)')
    ax.scatter(W[:, 1], W[:, 0], color=INK, s=25, zorder=5)
    for i, w in enumerate(W[:-1]):
        lab = 'Départ / maintien 10 s' if i == 0 else f'WP{i}'
        ax.annotate(lab, (w[1], w[0]), textcoords='offset points', xytext=(6, 6), color=INK)
    ax.set_xlabel('Est (m)'); ax.set_ylabel('Nord (m)'); ax.set_aspect('equal')
    ax.set_title('Parcours épreuve 6 — enveloppe 3 m en vert', loc='left', color=INK)
    ax.legend(frameon=False, loc='lower right', fontsize=8)
    ax.grid(color=GRID, lw=0.6)

    # 2. dispersion en stationnaire
    ax = axes[1]
    hn, he = hold['n'] - W[0, 0], hold['e'] - W[0, 1]
    ax.scatter(he * 100, hn * 100, s=10, color=BLUE, alpha=0.7)
    s = res['stationnaire']
    for r, lab, c in [(s['CEP50_m'], 'CEP50', ORANGE), (s['R95_m'], 'R95', INK)]:
        ax.add_patch(Circle((he.mean() * 100, hn.mean() * 100), r * 100, fill=False, color=c, lw=1.2,
                            label=f'{lab} = {r*100:.0f} cm'))
    ax.scatter([0], [0], marker='+', s=120, color=INK)
    lim = max(60, float(np.abs(np.r_[hn, he]).max() * 100 * 1.4))
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_aspect('equal')
    ax.legend(frameon=False, loc='upper left')
    ax.set_xlabel('Est (cm)'); ax.set_ylabel('Nord (cm)')
    ax.set_title('Maintien 10 s sur le point GPS', loc='left', color=INK)
    ax.grid(color=GRID, lw=0.6)

    # 3. distribution de l'ecart lateral
    ax = axes[2]
    x = cruise['xtrack'].values * 100
    ax.hist(x, bins=30, color=BLUE, alpha=0.85)
    for v, lab in [(50, '50 cm'), (100, '1 m')]:
        ax.axvline(v, color=MUTED, ls='--', lw=1)
        ax.annotate(lab, (v, ax.get_ylim()[1] * 0.92), xytext=(4, 0), textcoords='offset points', color=MUTED)
    p95 = res['suivi_trajectoire']['ecart_lateral_p95_m'] * 100
    ax.axvline(p95, color=ORANGE, lw=1.5)
    ax.annotate(f'p95 = {p95:.0f} cm', (p95, ax.get_ylim()[1] * 0.75), xytext=(4, 0),
                textcoords='offset points', color=ORANGE)
    ax.set_xlabel('Écart latéral à la trajectoire (cm)'); ax.set_ylabel('Échantillons')
    ax.set_title('Suivi de trajectoire', loc='left', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'precision_trajectoire.png'), dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--plan')
    ap.add_argument('--out', default='resultats')
    a = ap.parse_args()
    if a.log.lower().endswith('.bin'):
        df, wps = load_bin(a.log)
    else:
        df, wps = load_csv(a.log, a.plan or a.log.replace('.csv', '_plan.csv'))
    r = analyse(df, wps, a.out)
    print(json.dumps(r, indent=2, ensure_ascii=False))
