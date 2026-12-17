"""
Bilans de masse, puissance, autonomie, courant et budget - configuration du 6 décembre 2026.
Décisions : GPS RTK retiré ; LiDAR à un point (TF-Luna, prêté) ; Raspberry Pi 4 (Jetson en option) ; caméra Global Shutter (prêtée) ;
kit de survie et de communication ; rien n'est acheté : toutes les valeurs sont des estimations.
"""
import json
import os

# ---------------------------------------------------------------- masse (g)
MASS = [
    ('Cadre S500', 400),
    ('4 moteurs 2216, 4 hélices 10x4,5, 4 ESC 30 A', 450),
    ('Batterie Li-ion 4S2P (21700)', 580),
    ('Contrôleur H743, GPS M10, récepteur ELRS, télémétrie SiK, distribution, BEC, balise', 145),
    ('LiDAR TF-Luna + support', 8),
    ('Raspberry Pi 4 + boîtier', 76),
    ('Caméra Global Shutter 34 g + objectif 6 mm 53 g', 87),
    ('Câblage et visserie', 80),
    ('Largage : servo 13,4 g + support ~17 g + goupille 0,9 g + fil + 4 vis M3', 34),
]
PAYLOAD_DESIGN = 150      # masse de calcul (règlement)
KIT_ESTIMATE = 131        # contenu proposé
empty = sum(m for _, m in MASS)
mtot = empty + PAYLOAD_DESIGN

# Option Jetson : Jetson Orin Nano sur carte porteuse pour drone (~120 g) à la place du Pi 4 (~50 g)
JETSON_DELTA_G = 120 - 50
# Option photo lisible : caméra HQ (~27 g) + objectif 35 mm (~78 g)
HQ_DELTA_G = 27 + 78   # en plus de la caméra Global Shutter

# ---------------------------------------------------------------- poussée
THRUST_PER_MOTOR = 1200   # g, 2216 ~900 KV, hélice 10", 4S (estimation)
tw = 4 * THRUST_PER_MOTOR / mtot

# ---------------------------------------------------------------- puissance (W)
P_MOT_REF, M_REF = 285.0, 1925.0      # eCalc : 285 W en stationnaire à 1 925 g


def p_motors(m):
    return P_MOT_REF * (m / M_REF) ** 1.5


P_PI = 8.0          # Pi 4 + caméra, valeur prudente (Pi 4 mesuré : 2,7 W au repos, 6,4 W à pleine charge)
P_JETSON = 15.0     # Jetson Orin Nano en mode 15 W
P_AVIONICS = 3.0    # contrôleur, GPS, récepteur, télémétrie, balise
P_LIDAR = 0.35      # TF-Luna (fiche technique : <= 0,35 W)

E_NOM = 14.4 * 8.4          # Wh
E_USABLE = 0.8 * E_NOM      # 80 % utilisables


def config(name, m, p_comp):
    pm = p_motors(m)
    p = pm + p_comp + P_AVIONICS + P_LIDAR
    t = E_USABLE / p * 60
    return dict(config=name, mass_g=round(m), tw=round(4 * THRUST_PER_MOTOR / m, 2),
                p_motors_w=round(pm, 1), p_total_w=round(p, 1), hover_min=round(t, 1),
                hover_min_low=round(t / 1.15, 1), hover_min_high=round(t / 0.85, 1),
                i_hover_a=round(p / 14.4, 1))


configs = [
    config('Référence : Raspberry Pi 4', mtot, P_PI),
    config('Option : Jetson Orin Nano', mtot + JETSON_DELTA_G, P_JETSON),
    config('Option : Pi 4 + caméra HQ 35 mm', mtot + HQ_DELTA_G, P_PI + 1.0),
    config('Sans charge (kit largué), Pi 4', empty, P_PI),
]

# ---------------------------------------------------------------- budget (EUR TTC, estimations)
BUDGET = [
    # (ligne, prix, prêté par l'école ?)
    ('Cadre S500', 45.00, False),
    ('4 moteurs 2216 ~900 KV', 80.00, False),
    ('Hélices 10x4,5 (3 jeux)', 20.00, False),
    ('4 ESC 30-35 A DShot', 48.00, False),
    ('2 batteries Li-ion 4S2P', 120.00, False),
    ('Largage : servo MG90S + filament PETG', 7.00, False),
    ('Contrôleur de vol H743', 85.00, False),
    ('GPS u-blox M10 + boussole', 35.00, True),
    ('Radiocommande ExpressLRS 2,4 GHz', 75.00, False),
    ('Récepteur ExpressLRS', 22.00, False),
    ('Télémétrie SiK 433 MHz (paire)', 45.00, False),
    ('Carte de distribution + capteur de courant', 20.00, False),
    ('BEC 5 V 5 A', 12.00, False),
    ('Balise de signalement ESP32 + GPS (faite par l\'équipe)', 20.00, False),
    ('Câblage, prises XT60, visserie', 40.00, False),
    ('LiDAR TF-Luna', 25.00, True),
    ('Raspberry Pi 4 4 Go + microSD + dissipateur', 106.50, True),
    ('Raspberry Pi Global Shutter Camera + objectif 6 mm CS', 83.00, True),
    ('Kit : balise Meshtastic SenseCAP T1000-E', 45.00, False),
    ('Kit : couverture, bâton lumineux, sifflet, pochette', 13.00, False),
    ('Nœud Meshtastic au sol (Heltec LoRa 32 V3)', 23.00, False),
    ('Chargeur équilibreur 4S', 40.00, True),
    ('Sac de charge ignifugé', 10.00, False),
    ('Pièces de rechange (2 bras, 1 moteur, 1 ESC)', 45.00, False),
]
total_new = sum(p for _, p, _ in BUDGET)
lent = sum(p for _, p, l in BUDGET if l)
cost60 = total_new - 0.4 * lent
cost100 = total_new


def pts(c):
    return round(20 - c / 50, 2) if c <= 1000 else None


cost100_lever = cost100 - 60.00 - 45.00   # une seule batterie + pièces de rechange achetées plus tard

out = dict(empty_g=empty, total_g=mtot, kit_estimate_g=KIT_ESTIMATE, tw=round(tw, 2),
           e_nom_wh=round(E_NOM, 1), e_usable_wh=round(E_USABLE, 1), configs=configs,
           budget_total_new=round(total_new, 2), lent_value=round(lent, 2),
           cost_lent60=round(cost60, 2), pts_lent60=pts(cost60),
           cost_lent100=round(cost100, 2), pts_lent100=pts(cost100),
           cost_lent100_one_battery=round(cost100_lever, 2), pts_lent100_one_battery=pts(cost100_lever),
           cost_lent60_one_battery=round(cost60 - 60, 2), pts_lent60_one_battery=pts(cost60 - 60))
if __name__ == '__main__':
    print(json.dumps(out, indent=1, ensure_ascii=False))
    json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'calculs.json'), 'w'), indent=1, ensure_ascii=False)
