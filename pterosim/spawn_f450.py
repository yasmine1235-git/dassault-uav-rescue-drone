"""
Fait apparaître le drone F450 dans PteroSim et le relie à ArduPilot.

À lancer sous Windows, PteroSim ouvert, simulation ARRÊTÉE (bouton Stop).
Commande :  python spawn_f450.py
"""
from pterosim import PteroSim

sim = PteroSim()  # se connecte à PteroSim sur localhost:10010

# 1. Liste des aéronefs disponibles (pour vérifier que "F450" existe)
print("Aéronefs disponibles :")
for c in sim.list_aircraft_classes():
    print("  ", c)

# 2. Supprimer Vehicle2 (véhicule fait à la main, identifiant 0)
try:
    sim.get_aircraft(0).remove()
    print("Vehicle2 supprimé.")
except Exception as e:
    print("Vehicle2 non supprimé (peut-être déjà absent) :", e)

# 3. Faire apparaître le F450 au même endroit que Vehicle2
#    (Location -217,1 m ; 21,4 m ; 1,6 m -> unités Unreal en cm)
f450 = sim.spawn("F450", x=-21710, y=2140, z=200)

# 4. Le relier à ArduPilot
f450.set_flight_stack("ArduPilot")
print("F450 créé : identifiant", f450.instance_id,
      "| pilote :", f450.flight_stack,
      "| port ArduPilot :", f450.link_port)

sim.close()
print("Terminé. Appuie maintenant sur Start dans PteroSim.")
