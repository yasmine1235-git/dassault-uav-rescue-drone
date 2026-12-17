"""
Test A : la caméra du drone voit-elle notre marqueur ? (PteroSim + ArduPilot SITL)

Ce script :
  1. ajoute au F450 une caméra qui regarde vers le bas, réglée comme notre objectif 6 mm
     (champ horizontal 45,4°, 1456 x 1088 pixels) ;
  2. pose notre marqueur ArUco de 40 cm au sol, à 70 cm du drone ;
  3. démarre la simulation, attend ArduPilot, fait décoller le drone et le place à 4, 10 et 20 m ;
  4. à chaque altitude, prend 20 images, détecte le marqueur, mesure sa taille en pixels,
     calcule la hauteur vue par la vision et la compare à la hauteur d'ArduPilot ;
  5. fait atterrir le drone, arrête la simulation et écrit les résultats.

Avant de lancer :
  - PteroSim ouvert, F450 dans la scène, simulation ARRÊTÉE (Stop) ;
  - marqueur_aruco_40cm.glb dans le même dossier que ce script (C:\\drone) ;
  - port UDP 14550 autorisé dans le pare-feu Windows (voir la fiche).

Lancement :  py -3.11 test_camera_pterosim.py
Résultats :  C:\\drone\\resultats_pterosim\\
"""
import csv, math, os, sys, time
import numpy as np
import cv2
from pterosim import PteroSim
from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "resultats_pterosim")
os.makedirs(OUT, exist_ok=True)
MARKER_GLB = os.path.join(HERE, "marqueur_aruco_40cm.glb")
ALTITUDES = [4, 10, 20]          # m ; la limite du règlement est 30 m
FRAMES = 20
W, H = 1456, 1088
HFOV = 45.4                       # degrés : capteur 5,02 mm de large, focale 6 mm
FX = (W / 2) / math.tan(math.radians(HFOV / 2))
K = np.array([[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1]], dtype=np.float64)
MARKER = 0.40
CAM = "CamDown"

# ---------------------------------------------------------------- détecteur ArUco
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, "ArucoDetector"):
    _det = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
    detect = lambda g: _det.detectMarkers(g)
else:
    _par = cv2.aruco.DetectorParameters_create()
    detect = lambda g: cv2.aruco.detectMarkers(g, DICT, parameters=_par)
s = MARKER / 2
OBJ = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)


def find_marker(gray):
    """Cherche l'identifiant 7, aussi dans l'image retournée (au cas où la texture serait en miroir)."""
    for mirrored in (False, True):
        g = cv2.flip(gray, 1) if mirrored else gray
        corners, ids, _ = detect(g)
        if ids is not None and 7 in ids.ravel():
            c = corners[list(ids.ravel()).index(7)].reshape(4, 2).astype(np.float64)
            if mirrored:
                c[:, 0] = W - 1 - c[:, 0]
            return c, mirrored
    return None, False


def to_bgr(frame):
    img = frame.image
    if isinstance(img, (bytes, bytearray)):
        img = np.frombuffer(img, dtype=np.uint8)
    img = np.asarray(img)
    if img.ndim == 1:
        ch = img.size // (frame.height * frame.width)
        img = img.reshape(frame.height, frame.width, ch)
    if img.ndim == 3 and img.shape[2] == 4:
        img = img[:, :, :3]
    return np.array(img, dtype=np.uint8, copy=True)  # copie modifiable (sinon dessin impossible)


# ---------------------------------------------------------------- 1. préparation dans PteroSim
import atexit
sim = PteroSim()
try:
    sim.stop()          # si un essai précédent a laissé la simulation tournée
    time.sleep(2)
except Exception:
    pass


def _arret_final():
    try:
        sim.stop()
        print("Simulation arrêtée.")
    except Exception:
        pass


atexit.register(_arret_final)   # arrête PteroSim même si le script plante

status = sim.aircraft_status()
st = next((a for a in status if a.flight_stack == "ArduPilot"), None)
if st is None:
    print("Pas de drone ArduPilot dans la scène : je fais apparaître le F450.")
    f = sim.spawn("F450", x=-21710, y=2140, z=200)
    f.set_flight_stack("ArduPilot")
    time.sleep(1)
    status = sim.aircraft_status()
    st = next(a for a in status if a.flight_stack == "ArduPilot")
drone = sim.get_aircraft(st.instance_id)
print(f"Drone : {st.aircraft_name} (identifiant {st.instance_id}), position UE {st.x:.0f}, {st.y:.0f}, {st.z:.0f} cm")

names = [si.name for si in drone.list_sensors()]
if CAM not in names:
    cam = drone.add_sensor("camera", CAM)
else:
    cam = CAM
drone.set_sensor_pose(cam, position=(0.0, 0.0, -0.08), orientation=(0.0, -90.0, 0.0))
try:
    drone.set_sensor_param(cam, enabled=True, update_hz=10, field_of_view=HFOV, image_width=W, image_height=H)
except Exception as e:
    print("Réglage caméra partiel :", e)
for si in drone.list_sensors():
    if si.name == cam:
        print("Caméra :", si)

prop = sim.spawn_prop(MARKER_GLB, x=st.x + 70, y=st.y, z=st.z + 30, mode="falls", mass_kg=0.3)
print("Marqueur posé (il tombera au sol au démarrage).")

sim.start()
print("Simulation démarrée.")
print("==> Lance maintenant ArduPilot dans Ubuntu, avec l'option --out=udp:<IP_DU_PC_WINDOWS>:14550")

# ---------------------------------------------------------------- 2. connexion à ArduPilot
m = mavutil.mavlink_connection("udpin:0.0.0.0:14550")
print("J'attends ArduPilot (jusqu'à 5 min)...")
t0 = time.time()
while True:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
    if hb is not None and hb.get_srcSystem() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
        break
    if time.time() - t0 > 300:
        sim.stop(); sys.exit("Pas de message d'ArduPilot : vérifie --out et le pare-feu (UDP 14550).")
m.target_system, m.target_component = 1, 1
if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
    sys.exit("ArduPilot tourne encore depuis l'essai précédent (drone déjà armé).\n"
             "Dans Ubuntu : Ctrl+C puis  pkill -f arducopter; pkill -f mavproxy\n"
             "Puis relance ce script, et relance ArduPilot quand il te le demande.")
m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)  # altitude, position...
print("ArduPilot connecté.")
COPTER_GUIDED, COPTER_LAND = 4, 9


def set_mode(mode_number):
    m.mav.set_mode_send(1, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_number)


ACKS = {}
CUR = {"mode": None, "armed": False}


def pump(duration=0.0):
    """Lit tous les messages en attente (et continue pendant `duration` s).
    Garde le mode et l'état armé lus dans le HEARTBEAT du drone (1:1),
    et affiche les messages texte d'ArduPilot (PreArm, refus de mode...)."""
    t_end = time.time() + duration
    while True:
        try:
            msg = m.recv_msg()
        except ConnectionResetError:   # Windows : ArduPilot arrêté ou redémarré de l'autre côté
            msg = None
        if msg is None:
            if time.time() >= t_end:
                return
            time.sleep(0.01)
            continue
        t = msg.get_type()
        if t == "COMMAND_ACK":
            ACKS[msg.command] = msg.result
        elif t == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
            CUR["mode"] = msg.custom_mode
            CUR["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif t == "STATUSTEXT":
            print("    AP:", msg.text)


def ensure_mode(mode_number, timeout=10.0):
    """Demande un mode et vérifie dans le HEARTBEAT qu'ArduPilot l'a vraiment pris."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        set_mode(mode_number)
        pump(2.0)
        if CUR["mode"] == mode_number:
            return True
    return False


def rel_alt():
    pump(0.1)
    msg = m.messages.get("GLOBAL_POSITION_INT")
    return (None, None) if msg is None else (msg.relative_alt / 1000.0, msg)


def wait_ack(command, timeout=5.0):
    ACKS.pop(command, None)
    t0 = time.time()
    while time.time() - t0 < timeout:
        pump(0.2)
        if command in ACKS:
            return ACKS[command]
    return None


print("Armement et décollage (ArduPilot refuse GUIDED tant que sa position GPS n'est pas prête)...")
t0 = time.time()
took_off = False
while time.time() - t0 < 300 and not took_off:
    pump(0.5)
    # 1. le mode GUIDED doit être confirmé AVANT d'armer (sinon le décollage est refusé)
    if CUR["mode"] != COPTER_GUIDED:
        if CUR["armed"]:
            m.arducopter_disarm(); wait_ack(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM); pump(1.0)
        if not ensure_mode(COPTER_GUIDED):
            print("  GUIDED refusé (position pas encore prête), nouvel essai dans 5 s")
            time.sleep(5)
            continue
        print("  mode GUIDED confirmé")
    # 2. armer
    if not CUR["armed"]:
        m.arducopter_arm()
        wait_ack(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM)
        for _ in range(8):
            pump(0.5)
            if CUR["armed"]:
                break
        if not CUR["armed"]:
            print("  armement refusé, nouvel essai dans 5 s")
            time.sleep(5)
            continue
        print("  armé")
    # 3. décoller tout de suite, avant le désarmement automatique
    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, ALTITUDES[0])
    res = wait_ack(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF)
    if res == mavutil.mavlink.MAV_RESULT_ACCEPTED:
        took_off = True
        print("Décollage accepté.")
    else:
        print("  décollage refusé (code", res, "), nouvel essai")
        time.sleep(2)
if not took_off:
    sim.stop(); sys.exit("Décollage impossible en 5 min : envoie-moi tout le texte de cette fenêtre.")


def goto_alt(alt):
    pump(0.2)
    lp = m.messages.get("LOCAL_POSITION_NED")
    x, y = (lp.x, lp.y) if lp else (0.0, 0.0)
    m.mav.set_position_target_local_ned_send(0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
                                             x, y, -alt, 0, 0, 0, 0, 0, 0, 0, 0)


def wait_stable(alt, timeout=300):
    t0 = time.time(); ok_since = None
    while time.time() - t0 < timeout:
        a, msg = rel_alt()
        if a is None:
            continue
        vz = abs(msg.vz) / 100.0
        if abs(a - alt) < 0.3 and vz < 0.2:
            ok_since = ok_since or time.time()
            if time.time() - ok_since > 3:
                return True
        else:
            ok_since = None
    return False


rows = []
for i, alt in enumerate(ALTITUDES):
    if i > 0:
        goto_alt(alt)
    print(f"Montée vers {alt} m...")
    if not wait_stable(alt):
        print(f"  {alt} m non atteint de façon stable ; je mesure quand même.")
    det, sides, dists, times, mir = 0, [], [], [], 0
    a_ref = []
    for k in range(FRAMES):
        a, _ = rel_alt()
        if a is not None:
            a_ref.append(a)
        img = to_bgr(drone.camera(CAM))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        t1 = time.perf_counter()
        c, mirrored = find_marker(gray)
        times.append((time.perf_counter() - t1) * 1000)
        if c is not None:
            det += 1; mir += int(mirrored)
            sides.append(float(np.mean([np.linalg.norm(c[j] - c[(j + 1) % 4]) for j in range(4)])))
            ok, rvec, tvec = cv2.solvePnP(OBJ, c, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                dists.append(float(tvec[2][0]))
            cv2.polylines(img, [c.astype(np.int32)], True, (21, 78, 176), 3)
        if k in (0, FRAMES - 1):
            cv2.imwrite(os.path.join(OUT, f"image_{alt:02d}m_{k:02d}.png"), img)
        time.sleep(0.2)
    h_ap = float(np.median(a_ref)) if a_ref else float("nan")
    row = dict(altitude_cible_m=alt, hauteur_ardupilot_m=round(h_ap, 2), images=FRAMES, detectees=det,
               taux_pct=round(100 * det / FRAMES, 1),
               cote_marqueur_px=round(float(np.median(sides)), 1) if sides else "",
               cote_attendu_px=round(FX * MARKER / h_ap, 1) if h_ap == h_ap and h_ap > 0 else "",
               hauteur_vision_m=round(float(np.median(dists)), 2) if dists else "",
               temps_detection_ms=round(float(np.median(times)), 1), images_en_miroir=mir)
    rows.append(row)
    print("  ", row)
    with open(os.path.join(OUT, "resultats_camera.csv"), "w", newline="") as f:   # sauvegarde au fur et à mesure
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)

if not ensure_mode(COPTER_LAND, 20):
    print("  LAND non confirmé, je continue d'attendre")
print("Atterrissage...")
t0 = time.time()
while time.time() - t0 < 180:
    pump(1.0)
    if not CUR["armed"]:
        break
_arret_final()
atexit.unregister(_arret_final)

with open(os.path.join(OUT, "resultats_camera.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader(); w.writerows(rows)
print("Résultats :", os.path.join(OUT, "resultats_camera.csv"))
print("Images :", OUT)
