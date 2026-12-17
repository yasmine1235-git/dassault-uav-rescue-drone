#!/usr/bin/env python3
"""
Mesure du temps de détection ArUco sur le Raspberry Pi, avec les 200 images de synthèse
de notre caméra (1 456 x 1 088, objectif 6 mm, marqueur de 40 cm) : 20 images par altitude
(2, 5, 10, 20, 30 m) et par condition (nominale, dégradée).

Chaque image est traitée en pleine résolution et réduite à 960 x 720, 3 fois chacune
pour stabiliser la mesure du temps.

Lancement :  python3 bench_pi.py
Résultats :  resultats/bench_pi.csv (et résumé à l'écran)
"""
import csv, glob, os, platform, subprocess, time
import numpy as np
import cv2

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, "ArucoDetector"):
    _det = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
    detect = lambda g: _det.detectMarkers(g)
else:
    _par = cv2.aruco.DetectorParameters_create()
    detect = lambda g: cv2.aruco.detectMarkers(g, DICT, parameters=_par)


def sh(cmd):
    try:
        return subprocess.check_output(cmd + " 2>/dev/null", shell=True, text=True).strip()
    except Exception:
        return ""


model = sh("tr -d '\\0' < /proc/device-tree/model") or platform.processor()
print(f"Machine : {model} | OpenCV {cv2.__version__} | Python {platform.python_version()}")

rows = []
for folder in sorted(glob.glob("images_synth/*")):
    alt, cond = os.path.basename(folder).split("_")
    files = sorted(glob.glob(os.path.join(folder, "*.jpg")))
    imgs = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in files]
    for size in [(1456, 1088), (960, 720)]:
        found, times = 0, []
        for g in imgs:
            g2 = g if g.shape[1] == size[0] else cv2.resize(g, size, interpolation=cv2.INTER_AREA)
            for rep in range(3):
                t0 = time.perf_counter()
                _, ids, _ = detect(g2)
                times.append((time.perf_counter() - t0) * 1000)
            found += int(ids is not None and 7 in ids.ravel())
        row = dict(machine=model, altitude=alt, condition=cond, resolution=f"{size[0]}x{size[1]}",
                   images=len(imgs), detectees=found, taux_pct=round(100 * found / len(imgs), 1),
                   temps_moyen_ms=round(float(np.mean(times)), 1),
                   temps_p95_ms=round(float(np.percentile(times, 95)), 1))
        rows.append(row)
        print(f"{alt:>4} {cond:9s} {row['resolution']:9s}  détecté {row['taux_pct']:5.1f} %   "
              f"temps moyen {row['temps_moyen_ms']:6.1f} ms   95 % sous {row['temps_p95_ms']:6.1f} ms")

temp = sh("vcgencmd measure_temp")
print(f"Température du processeur à la fin : {temp}")
os.makedirs("resultats", exist_ok=True)
with open("resultats/bench_pi.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader(); w.writerows(rows)
for res in ("1456x1088", "960x720"):
    t = [r["temps_moyen_ms"] for r in rows if r["resolution"] == res]
    print(f"Moyenne sur toutes les images en {res} : {np.mean(t):.1f} ms par image "
          f"(budget à 15 images/s : 67 ms)")
print("Résultats : resultats/bench_pi.csv")
