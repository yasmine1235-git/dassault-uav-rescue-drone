"""
Liste ce que le SDK PteroSim sait faire pour les capteurs de distance (LiDAR, télémètre).
À lancer sous Windows, PteroSim ouvert, simulation ARRÊTÉE :
    py -3.11 decouvrir_capteurs.py > capteurs.txt
puis m'envoyer capteurs.txt.
Ce script ne fait voler aucun drone et ne modifie rien de durable.
"""
import inspect
import pterosim
from pterosim import PteroSim

print("Version du SDK :", getattr(pterosim, "__version__", "?"))
print("Dossier du SDK :", pterosim.__file__)

# 1. Documentation des fonctions de capteurs
sim = PteroSim()
status = sim.aircraft_status()
print("\nAéronefs :", [(a.instance_id, a.aircraft_name, a.flight_stack) for a in status])
if status:
    drone = sim.get_aircraft(status[0].instance_id)
    for name in ("add_sensor", "set_sensor_param", "set_sensor_pose", "list_sensors", "remove_sensor"):
        f = getattr(drone, name, None)
        if f:
            print(f"\n===== {name}{inspect.signature(f)} =====")
            print(inspect.getdoc(f) or "(pas de documentation)")
    # toutes les méthodes de l'aéronef qui parlent de distance
    print("\n===== Méthodes de l'aéronef =====")
    print([m for m in dir(drone) if not m.startswith("_")])

# 2. Tout ce qui ressemble à un type de capteur dans le SDK
print("\n===== Mots-clés dans le SDK =====")
import os, re
root = os.path.dirname(pterosim.__file__)
for dirpath, _, files in os.walk(root):
    for fn in files:
        if fn.endswith((".py", ".pyi", ".proto", ".json", ".md", ".txt")):
            path = os.path.join(dirpath, fn)
            try:
                text = open(path, encoding="utf-8", errors="ignore").read()
            except Exception:
                continue
            for i, line in enumerate(text.splitlines()):
                if re.search(r"lidar|rangefinder|range_finder|distance|tof|sonar|raycast|reflect", line, re.I):
                    print(f"{os.path.relpath(path, root)}:{i + 1}: {line.strip()[:160]}")

# 3. Essai : ajouter un capteur de chaque type probable, puis le retirer
if status:
    print("\n===== Essais d'ajout =====")
    existing = [s.name for s in drone.list_sensors()]
    for typ in ("lidar", "rangefinder", "range_finder", "distance", "tof", "lidar_1d", "depth_camera"):
        name = "Test_" + typ
        try:
            drone.add_sensor(typ, name)
            info = [s for s in drone.list_sensors() if s.name == name]
            print(f"{typ:14s} : ACCEPTÉ -> {info[0] if info else ''}")
            try:
                drone.remove_sensor(name)
            except Exception as e:
                print("   (pas retiré :", e, ")")
        except Exception as e:
            print(f"{typ:14s} : refusé ({str(e)[:120]})")
sim.close()
print("\nTerminé.")
