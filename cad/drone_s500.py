"""
Modèle 3D de conception du drone complet (S500, Dassault UAV Challenge).
Modèle d'implantation : formes simplifiées aux dimensions des fiches techniques,
pour vérifier la place, les dégagements et les angles de vue. Ce n'est pas un plan
de fabrication. Les dimensions marquées (À MESURER) sont à vérifier sur les pièces.

Repère : X vers l'avant, Y vers la gauche, Z vers le haut ; mm.
Origine : centre de la face supérieure de la plaque inférieure du châssis.
Sorties : out/drone_s500.step (FreeCAD), out/drone_s500.glb (visionneuse 3D),
          out/drone_parts.json (pièces, couleurs, masses de calcul).
"""
import json, math, os
import cadquery as cq

os.makedirs("out", exist_ok=True)

# ---------------------------------------------------------------- paramètres
WHEELBASE = 480.0            # S500 : 480 mm entre moteurs opposés
ARM_R = WHEELBASE / 2        # distance centre -> axe moteur
PLATE = 130.0                # plaques centrales (À MESURER)
PLATE_T = 2.0
PLATE_GAP = 45.0             # hauteur entre plaque inférieure et supérieure (À MESURER)
ARM_W, ARM_H = 22.0, 14.0    # section des bras en polyamide (À MESURER)
MOTOR_D, MOTOR_H = 28.0, 26.0          # moteur 2216
PROP_D = 254.0                          # hélice 10 pouces
LEG_H = 150.0                # train haut : hauteur des pieds sous la plaque inférieure (À MESURER)
SKID_L = 260.0
BAT = (87.0, 46.0, 72.0)     # pack Li-ion 4S2P 21700 (8 cellules), L x l x h
PI4 = (88.0, 58.0, 24.0)     # Raspberry Pi 4 dans un boîtier ouvert (À MESURER)
FC = (38.0, 38.0, 12.0)      # contrôleur H743
GPS_D, GPS_H, MAST_H = 60.0, 15.0, 90.0
CAM_BOARD = (38.0, 38.0, 10.0)
LENS_D, LENS_L = 30.0, 36.0  # objectif 6 mm monture C
CAM_X = 80.0                 # caméra à l'avant, sur une petite équerre en PETG sous la plaque inférieure
LIDAR = (35.0, 21.0, 13.5)   # TF-Luna
KIT = (100.0, 70.0, 40.0)    # kit dans sa pochette (À MESURER)
KIT_DROP = 20.0              # boucle sous la goupille : kit + boucle = environ 6 cm (section largage)

parts = []   # (nom, solide, couleur RGB 0-1)


def add(name, solid, rgb):
    parts.append((name, solid, rgb))


# ---------------------------------------------------------------- châssis
lower = cq.Workplane("XY").rect(PLATE, PLATE).extrude(-PLATE_T).edges("|Z").chamfer(28)
upper = (cq.Workplane("XY").workplane(offset=PLATE_GAP).rect(PLATE * 0.8, PLATE * 0.8)
         .extrude(PLATE_T).edges("|Z").chamfer(20))
add("Plaque inférieure (fibre de verre)", lower, (0.85, 0.85, 0.80))
add("Plaque supérieure (fibre de verre)", upper, (0.85, 0.85, 0.80))
for k in range(4):
    ang = 45 + 90 * k
    r0 = 58.0                                   # les bras sont serrés entre les plaques, à leur bord
    arm = (cq.Workplane("XY").center((r0 + ARM_R) / 2, 0).rect(ARM_R - r0, ARM_W).extrude(ARM_H)
           .translate((0, 0, 4)).rotate((0, 0, 0), (0, 0, 1), ang))
    front = k in (0, 3)     # bras avant en rouge (repère d'orientation, comme sur le S500)
    add(f"Bras {k + 1} (polyamide)", arm, (0.75, 0.15, 0.12) if front else (0.12, 0.12, 0.14))
    cx, cy = ARM_R * math.cos(math.radians(ang)), ARM_R * math.sin(math.radians(ang))
    mot = cq.Workplane("XY").circle(MOTOR_D / 2).extrude(MOTOR_H).translate((cx, cy, 4 + ARM_H))
    add(f"Moteur 2216 n°{k + 1}", mot, (0.30, 0.30, 0.33))
    prop = cq.Workplane("XY").circle(PROP_D / 2).extrude(1.5).translate((cx, cy, 4 + ARM_H + MOTOR_H + 4))
    add(f"Disque de l'hélice 10 pouces n°{k + 1}", prop, (0.55, 0.70, 0.90))
    esc = (cq.Workplane("XY").center(ARM_R * 0.55, 0).rect(45, 18).extrude(7)
           .translate((0, 0, -3)).rotate((0, 0, 0), (0, 0, 1), ang))
    add(f"ESC n°{k + 1}", esc, (0.20, 0.45, 0.25))
# train d'atterrissage haut : 4 pieds + 2 patins
for sy in (-1, 1):
    for sx in (-1, 1):
        leg = (cq.Workplane("XY").circle(5).extrude(-LEG_H)
               .translate((sx * 45, sy * 60, -PLATE_T)))
        add("Pied du train", leg, (0.12, 0.12, 0.14))
    skid = (cq.Workplane("YZ").circle(6).extrude(SKID_L).translate((-SKID_L / 2, sy * 60, -PLATE_T - LEG_H)))
    add("Patin du train", skid, (0.12, 0.12, 0.14))

# ---------------------------------------------------------------- dessus
bat = cq.Workplane("XY").box(*BAT).translate((-5, 0, PLATE_GAP + PLATE_T + BAT[2] / 2))
add("Batterie Li-ion 4S2P (8 cellules 21700)", bat, (0.20, 0.40, 0.75))
mast = cq.Workplane("XY").circle(4).extrude(MAST_H).translate((-48, 0, PLATE_GAP + PLATE_T))
gps = cq.Workplane("XY").circle(GPS_D / 2).extrude(GPS_H).translate((-48, 0, PLATE_GAP + PLATE_T + MAST_H))
add("Mât du GPS (PETG)", mast, (0.95, 0.95, 0.95))
add("GPS + compas", gps, (0.15, 0.15, 0.17))

# ---------------------------------------------------------------- entre les plaques
fc = cq.Workplane("XY").box(*FC).translate((0, 0, PI4[2] + 6 + FC[2] / 2))   # au-dessus du Pi, au centre
add("Contrôleur de vol H743", fc, (0.15, 0.15, 0.17))
pi = cq.Workplane("XY").box(*PI4).translate((0, 0, PI4[2] / 2 + 3))
add("Raspberry Pi 4 (boîtier)", pi, (0.80, 0.10, 0.25))

# ---------------------------------------------------------------- avant : LiDAR
lid = cq.Workplane("XY").box(LIDAR[1], LIDAR[0], LIDAR[2]).translate((PLATE / 2 - 5, 0, PLATE_GAP / 2))
add("LiDAR TF-Luna (vers l'avant)", lid, (0.95, 0.55, 0.10))

# ---------------------------------------------------------------- dessous : caméra, largage, kit
cam = cq.Workplane("XY").box(*CAM_BOARD).translate((CAM_X, 0, -PLATE_T - CAM_BOARD[2] / 2 - 3))
lens = (cq.Workplane("XY").circle(LENS_D / 2).extrude(-LENS_L)
        .translate((CAM_X, 0, -PLATE_T - CAM_BOARD[2] - 3)))
bracket = cq.Workplane("XY").box(50, 46, 3).translate((CAM_X - 10, 0, -PLATE_T - 1.5))
add("Équerre de la caméra (PETG)", bracket, (0.95, 0.95, 0.95))
add("Caméra Global Shutter (vers le bas)", cam, (0.10, 0.45, 0.25))
add("Objectif 6 mm", lens, (0.10, 0.10, 0.10))
try:
    sup = cq.importers.importStep("out/support_largage.step")
    # pièce modélisée dans son sens d'impression : on la retourne, pattes vers le bas
    sup = sup.rotate((0, 0, 0), (1, 0, 0), 180).translate((-25, 0, -PLATE_T))
except Exception:
    sup = cq.Workplane("XY").box(92, 60, 26).translate((-25, 0, -PLATE_T - 13))
add("Support de largage (PETG) + servo", sup, (0.25, 0.35, 0.55))
kit_top = -PLATE_T - 26 - KIT_DROP
kit = cq.Workplane("XY").box(*KIT).translate((-5, 0, kit_top - KIT[2] / 2))
cord = cq.Workplane("XY").circle(1.5).extrude(-(KIT_DROP)).translate((-5, 0, -PLATE_T - 26))
add("Kit largué (150 g)", kit, (0.95, 0.75, 0.10))
add("Boucle du kit", cord, (0.40, 0.40, 0.40))

# champ de vue de la caméra (45,4 x 34,6 degrés), dessiné sur 250 mm sous l'objectif
z_lens = -PLATE_T - CAM_BOARD[2] - 3 - LENS_L
D = 250.0
hx, hy = D * math.tan(math.radians(34.6 / 2)), D * math.tan(math.radians(45.4 / 2))   # x : avant, y : côté
fov = (cq.Workplane("XY").workplane(offset=z_lens).rect(2, 2)
       .workplane(offset=-D).rect(2 * hx, 2 * hy).loft().translate((CAM_X, 0, 0)))
add("Champ de vue de la caméra", fov, (0.20, 0.80, 0.30))

# vérification : un objet du drone entre-t-il dans le champ de vue (jusqu'au sol) ?
import numpy as np
blocking = []
for name, solid, _ in parts:
    if name.startswith(("Champ", "Caméra", "Objectif", "Équerre", "Disque")):
        continue
    bb = solid.val().BoundingBox() if hasattr(solid, "val") else solid.BoundingBox()
    for zz in np.linspace(bb.zmin, bb.zmax, 6):
        d = z_lens - zz
        if d <= 0:
            continue
        ex, ey = d * math.tan(math.radians(34.6 / 2)), d * math.tan(math.radians(45.4 / 2))
        if bb.xmax > CAM_X - ex and bb.xmin < CAM_X + ex and bb.ymax > -ey and bb.ymin < ey:
            blocking.append(name); break
print("Champ de la caméra :", "dégagé" if not blocking else "gêné par " + ", ".join(sorted(set(blocking))))

# ---------------------------------------------------------------- export
assy = cq.Assembly(name="drone_s500")
for i, (name, solid, rgb) in enumerate(parts):
    assy.add(solid, name=f"{i:02d}_{name}", color=cq.Color(*rgb))
assy.save("out/drone_s500.step")
try:
    assy.save("out/drone_s500.glb")
except Exception as e:
    print("GLB non exporté :", e)
json.dump([{"nom": n, "rgb": c} for n, _, c in parts], open("out/drone_parts.json", "w"), ensure_ascii=False, indent=1)
for i, (name, solid, rgb) in enumerate(parts):
    cq.exporters.export(solid, f"out/_p{i:02d}.stl", tolerance=0.3, angularTolerance=0.3)
bb = assy.toCompound().BoundingBox()
print(f"{len(parts)} pièces ; encombrement {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm")
print("garde au sol sous le kit :", round(kit_top - KIT[2] - (-PLATE_T - LEG_H - 6), 1), "mm")
