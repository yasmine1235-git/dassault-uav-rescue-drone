#!/usr/bin/env python3
"""
Lecture du LiDAR TF-Luna (mode série UART, 115 200 bauds) sur le Raspberry Pi 4.

Trame de 9 octets : 0x59 0x59, distance (cm, 2 octets), force du signal (2 octets),
température (2 octets), somme de contrôle.
Une force < 100 ou égale à 65535 signifie une mesure non fiable (fiche technique Benewake).

Exemple :
  python3 tfluna_read.py --label blanc --vraie-distance 2.0 --secondes 5

Résultats ajoutés à resultats/tfluna.csv.
"""
import argparse, csv, os, time, statistics

p = argparse.ArgumentParser()
p.add_argument("--port", default="/dev/serial0")
p.add_argument("--label", required=True, help="surface visée : blanc, noir, ballon, mur...")
p.add_argument("--vraie-distance", type=float, required=True, help="distance mesurée au mètre ruban (m)")
p.add_argument("--secondes", type=float, default=5)
a = p.parse_args()


def parse(buf):
    """Extrait les trames valides d'un tampon d'octets. Renvoie (trames, reste)."""
    out = []
    i = 0
    while i + 9 <= len(buf):
        if buf[i] == 0x59 and buf[i + 1] == 0x59:
            fr = buf[i:i + 9]
            if sum(fr[:8]) & 0xFF == fr[8]:
                dist = fr[2] | fr[3] << 8
                strength = fr[4] | fr[5] << 8
                temp = (fr[6] | fr[7] << 8) / 8 - 256
                out.append((dist, strength, temp))
                i += 9
                continue
        i += 1
    return out, buf[i:]


if __name__ == "__main__":
    import serial
    ser = serial.Serial(a.port, 115200, timeout=0.1)
    buf, frames = b"", []
    t_end = time.time() + a.secondes
    while time.time() < t_end:
        buf += ser.read(256)
        fr, buf = parse(buf)
        frames += fr
    ser.close()
    if not frames:
        raise SystemExit("Aucune trame : vérifier le câblage (TX/RX croisés), le port série activé et l'alimentation 5 V.")
    good = [f for f in frames if 100 <= f[1] < 65535]
    d = [f[0] / 100 for f in good]
    row = dict(
        date=time.strftime("%Y-%m-%d %H:%M"), surface=a.label, vraie_distance_m=a.vraie_distance,
        trames=len(frames), trames_fiables=len(good), taux_fiable_pct=round(100 * len(good) / len(frames), 1),
        distance_mediane_m=round(statistics.median(d), 3) if d else "",
        ecart_cm=round((statistics.median(d) - a.vraie_distance) * 100, 1) if d else "",
        ecart_type_cm=round(statistics.pstdev(d) * 100, 1) if len(d) > 1 else "",
        force_mediane=int(statistics.median(f[1] for f in frames)),
        temperature_c=round(statistics.median(f[2] for f in frames), 1),
    )
    os.makedirs("resultats", exist_ok=True)
    path = "resultats/tfluna.csv"
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)
    for k, v in row.items():
        print(f"{k:22s} {v}")
