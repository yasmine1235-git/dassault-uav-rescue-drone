"""
Système de largage du kit - Dassault UAV Challenge (équipe ESIEE-IT)
Modèle paramétrique CadQuery -> STEP (FreeCAD) + STL (impression 3D).

Principe : une goupille horizontale traverse 3 pattes. La boucle du kit est
accrochée sur la goupille, entre les pattes A et B. Le servo tire la goupille
(par un fil d'acier fixé au palonnier) : la goupille sort de la patte B, la
boucle n'est plus retenue et le kit tombe.

Pièce imprimée à plat (plaque sur le plateau). Une fois montée sous le drone,
les pattes pointent vers le bas.
Toutes les dimensions sont en mm. Les valeurs marquées (À MESURER) sont des
valeurs standard à vérifier sur les vraies pièces.
"""
import os
import cadquery as cq

# ---------------- paramètres -------------------------------------------------
# Plaque de fixation
PLATE_X0, PLATE_X1 = -50.0, 42.0     # longueur 92 mm
PLATE_W = 60.0                       # largeur
PLATE_T = 3.0                        # épaisseur
CORNER_R = 4.0
MOUNT_SPACING = 45.0                 # entraxe des trous M3 sous le S500 (À MESURER)
MOUNT_CENTER_X = -4.0
MOUNT_D = 3.4                        # trou de passage M3

# Servo MG90S (À MESURER)
SERVO_L, SERVO_W = 22.8, 12.2        # dimensions du corps
SERVO_CLEAR = 0.3                    # jeu de chaque côté
SERVO_CX = -32.0                     # centre du logement
WALL_T = 2.0
WALL_H = 10.0                        # hauteur des parois du logement
ZIP_W, ZIP_L = 2.2, 4.5              # fentes pour collier de serrage

# Goupille et pattes
PIN_Z = 20.0                         # hauteur de l'axe de goupille au-dessus de la plaque
PIN_D = 4.0                          # diamètre de goupille (imprimée ou tige acier 4 mm)
HOLE_D = 4.4                         # trou des pattes (jeu 0,2 mm)
LUG_T = 4.0                          # épaisseur d'une patte
LUG_W = 12.0                         # largeur d'une patte
LUG_C_X = 6.0                        # patte de guidage C (côté servo)
LUG_A_X = 20.0                       # patte A
GAP = 8.0                            # espace pour la boucle du kit
LUG_B_X = LUG_A_X + LUG_T + GAP      # patte B (la goupille en sort au largage)

# Goupille
PIN_X0 = -2.0                        # bout côté servo (position fermée)
PIN_X1 = LUG_B_X + LUG_T + 2.0       # dépasse de 2 mm après la patte B
RING_OD, RING_ID, RING_T = 10.0, 2.5, 3.0   # anneau pour le fil d'acier


def plate():
    p = (cq.Workplane('XY')
         .center((PLATE_X0 + PLATE_X1) / 2, 0)
         .rect(PLATE_X1 - PLATE_X0, PLATE_W).extrude(PLATE_T)
         .edges('|Z').fillet(CORNER_R))
    h = MOUNT_SPACING / 2
    p = (p.faces('>Z').workplane(origin=(0, 0, PLATE_T))
         .pushPoints([(MOUNT_CENTER_X + sx * h, sy * h) for sx in (-1, 1) for sy in (-1, 1)])
         .hole(MOUNT_D))
    return p


def servo_pocket():
    iw_x = SERVO_L + 2 * SERVO_CLEAR
    iw_y = SERVO_W + 2 * SERVO_CLEAR
    outer = (cq.Workplane('XY').workplane(offset=PLATE_T)
             .center(SERVO_CX, 0).rect(iw_x + 2 * WALL_T, iw_y + 2 * WALL_T).extrude(WALL_H))
    inner = (cq.Workplane('XY').workplane(offset=PLATE_T)
             .center(SERVO_CX, 0).rect(iw_x, iw_y).extrude(WALL_H))
    walls = outer.cut(inner)
    # ouverture côté +X pour le câble et le palonnier
    cut = (cq.Workplane('XY').workplane(offset=PLATE_T + 4)
           .center(SERVO_CX + iw_x / 2 + WALL_T / 2, 0).rect(WALL_T + 0.2, 7).extrude(WALL_H))
    return walls.cut(cut)


def zip_slots():
    y = (SERVO_W + 2 * SERVO_CLEAR) / 2 + WALL_T + ZIP_W / 2 + 1.0
    return (cq.Workplane('XY')
            .pushPoints([(SERVO_CX - 6, y), (SERVO_CX - 6, -y), (SERVO_CX + 6, y), (SERVO_CX + 6, -y)])
            .rect(ZIP_L, ZIP_W).extrude(PLATE_T))


def lug(x0):
    top = PIN_Z + LUG_W / 2
    body = (cq.Workplane('YZ').workplane(offset=x0)
            .moveTo(-LUG_W / 2, PLATE_T).lineTo(LUG_W / 2, PLATE_T).lineTo(LUG_W / 2, PIN_Z)
            .threePointArc((0, top), (-LUG_W / 2, PIN_Z)).close().extrude(LUG_T))
    hole = (cq.Workplane('YZ').workplane(offset=x0 - 1).center(0, PIN_Z)
            .circle(HOLE_D / 2).extrude(LUG_T + 2))
    # renfort triangulaire à la base
    rib = (cq.Workplane('XZ').workplane(offset=-1.5)
           .moveTo(x0 - 5, PLATE_T).lineTo(x0 + LUG_T + 5, PLATE_T).lineTo(x0 + LUG_T, PLATE_T + 8)
           .lineTo(x0, PLATE_T + 8).close().extrude(3))
    return body.union(rib).cut(hole)


def support():
    s = plate().union(servo_pocket())
    for x in (LUG_C_X, LUG_A_X, LUG_B_X):
        s = s.union(lug(x))
    s = s.cut(zip_slots())
    return s


def goupille():
    """Goupille imprimée à plat : la tige est taillée avec un méplat pour tenir sur le plateau."""
    L = PIN_X1 - PIN_X0
    rod = cq.Workplane('YZ').circle(PIN_D / 2).extrude(L).translate((PIN_X0, 0, PIN_D / 2))
    flat = cq.Workplane('XY').box(L + 2, PIN_D + 2, 0.6, centered=(False, True, False)).translate((PIN_X0 - 1, 0, 0))
    rod = rod.cut(flat)
    ring = (cq.Workplane('XY').center(PIN_X0 - RING_OD / 2 + 1.0, 0)
            .circle(RING_OD / 2).circle(RING_ID / 2).extrude(RING_T))
    tip = cq.Workplane('YZ').workplane(offset=PIN_X1).circle(PIN_D / 2).extrude(0.01)
    return rod.union(ring)


def stroke_needed():
    """Course de goupille nécessaire pour libérer la boucle (sortir de B et de l'espace)."""
    return (PIN_X1 - LUG_B_X) + GAP + 1.0


if __name__ == '__main__':
    import json
    import os
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
    os.makedirs(out, exist_ok=True)
    sup = support()
    pin = goupille()
    cq.exporters.export(sup, f'{out}/support_largage.step')
    cq.exporters.export(sup, f'{out}/support_largage.stl', tolerance=0.05, angularTolerance=0.1)
    cq.exporters.export(pin, f'{out}/goupille.step')
    cq.exporters.export(pin, f'{out}/goupille.stl', tolerance=0.02, angularTolerance=0.1)
    # assemblage (goupille en place, position fermée)
    pin_in_place = (cq.Workplane('YZ').circle(PIN_D / 2).extrude(PIN_X1 - PIN_X0)
                    .translate((PIN_X0, 0, PIN_Z)))
    asm = cq.Assembly()
    asm.add(sup, name='support', color=cq.Color(0.08, 0.13, 0.24))
    asm.add(pin_in_place, name='goupille', color=cq.Color(0.69, 0.31, 0.08))
    asm.save(f'{out}/assemblage_largage.step')
    rho = 1.27e-3  # PETG, g/mm3
    v_sup = sup.val().Volume()
    v_pin = pin.val().Volume()
    bb = sup.val().BoundingBox()
    info = dict(support_volume_cm3=round(v_sup / 1000, 2), support_mass_g_100pct=round(v_sup * rho, 1),
                pin_mass_g=round(v_pin * rho, 2),
                bbox_mm=[round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
                stroke_needed_mm=stroke_needed())
    print(json.dumps(info, indent=2))
    json.dump(info, open(f'{out}/infos.json', 'w'), indent=2)
