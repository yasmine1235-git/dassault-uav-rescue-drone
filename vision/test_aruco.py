"""
Test de détection du marqueur ArUco sur des images de synthèse.

Caméra : Raspberry Pi Global Shutter Camera (IMX296, 1456 x 1088 px, pixel 3,45 µm) + objectif 6 mm.
Marqueur : ArUco DICT_4X4_50, id 7, côté 40 cm (bord noir compris), imprimé sur une feuille mate
avec une marge blanche d'une case. Sol : texture d'herbe synthétique (bruit multi-échelle).

Pour chaque image : position et cap du drone tirés au hasard, inclinaison (vent), éclairage,
flou de mise au point, flou de bougé (vitesse x temps de pose), bruit du capteur, compression JPEG.
Deux conditions : « nominale » et « dégradée ».
Mesures : taux de détection (bon identifiant), faux positifs sur des images sans marqueur,
erreur de position du centre du marqueur au sol (attitude et altitude supposées connues),
temps de détection sur la machine de test.
"""
import json, time
import numpy as np
import cv2

rng = np.random.default_rng(2026)
W, H = 1456, 1088
F_PX = 6.0 / 3.45e-3                      # focale en pixels (1 739)
K = np.array([[F_PX, 0, W / 2], [0, F_PX, H / 2], [0, 0, 1]])
MARKER_SIDE = 0.40                         # m, bord noir compris (6 cases)
CELL = MARKER_SIDE / 6
PRINT_SIDE = MARKER_SIDE + 2 * CELL        # avec marge blanche
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
MARKER_ID = 7
DETECTOR = cv2.aruco.ArucoDetector(DICT, cv2.aruco.DetectorParameters())
ALTITUDES = [2, 5, 10, 20, 30]
N_PER = 150
N_EMPTY = 150

CONDS = {
    "nominale": dict(tilt=5, gain=(0.75, 1.25), defocus=0.6, speed=1.0, exp_ms=1.0, noise=2.0, jpeg=90, haze=0.0, shadow=0.0),
    "dégradée": dict(tilt=12, gain=(0.5, 1.4), defocus=1.3, speed=5.0, exp_ms=2.0, noise=5.0, jpeg=70, haze=0.35, shadow=0.5),
}


def gsd(h):
    return h * 3.45e-6 / 6e-3


def rot(ax, deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    if ax == "x": return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if ax == "y": return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def grass(size, res):
    """Texture d'herbe : bruit à plusieurs échelles (0,5 m, 5 cm, pixel) et taches sombres."""
    img = np.full((size, size), 115.0, np.float32)
    for scale_m, amp in ((2.0, 18), (0.5, 22), (0.05, 14)):
        n = max(4, int(size * res / scale_m))
        lo = rng.normal(0, 1, (n, n)).astype(np.float32)
        img += amp * cv2.resize(lo, (size, size), interpolation=cv2.INTER_CUBIC)
    img += rng.normal(0, 8, img.shape).astype(np.float32)
    return np.clip(img, 0, 255)


def marker_patch(res, yaw):
    """Marqueur imprimé (noir ~30, blanc mat ~200), tourné de yaw, à la résolution res (m/px)."""
    up = 8
    side = max(8, int(round(PRINT_SIDE / res)))
    big = side * up
    m = cv2.aruco.generateImageMarker(DICT, MARKER_ID, 600)            # 6 x 6 cases
    full = cv2.copyMakeBorder(m, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)  # + 1 case de marge
    full = cv2.resize(full, (big, big), interpolation=cv2.INTER_NEAREST).astype(np.float32)
    full = 30 + full / 255 * 170
    diag = int(np.ceil(big * 1.42)) + 2
    canvas = np.zeros((diag, diag), np.float32); mask = np.zeros_like(canvas)
    o = (diag - big) // 2
    canvas[o:o + big, o:o + big] = full; mask[o:o + big, o:o + big] = 1
    M = cv2.getRotationMatrix2D((diag / 2, diag / 2), yaw, 1)
    canvas = cv2.warpAffine(canvas, M, (diag, diag), flags=cv2.INTER_LINEAR)
    mask = cv2.warpAffine(mask, M, (diag, diag), flags=cv2.INTER_LINEAR)
    s = diag // up
    return (cv2.resize(canvas, (s, s), interpolation=cv2.INTER_AREA),
            cv2.resize(mask, (s, s), interpolation=cv2.INTER_AREA))


def camera(h, tilt_max, foot):
    C = np.array([rng.uniform(-0.35, 0.35) * foot[0], rng.uniform(-0.35, 0.35) * foot[1], h])
    R0 = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)
    R = rot("x", rng.uniform(-tilt_max, tilt_max)) @ rot("y", rng.uniform(-tilt_max, tilt_max)) @ rot("z", rng.uniform(0, 360)) @ R0
    Hg = K @ np.column_stack([R[:, 0], R[:, 1], -R @ C])               # sol (X, Y) -> image
    return Hg / Hg[2, 2]


def render(tex, res, Hg, c, h):
    n = tex.shape[0]
    A = np.array([[res, 0, -n / 2 * res], [0, -res, n / 2 * res], [0, 0, 1]])
    img = cv2.warpPerspective(tex, Hg @ A, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    img = img * rng.uniform(*c["gain"])
    if c["haze"]:
        img = (1 - c["haze"]) * img + c["haze"] * 200
    if c["defocus"]:
        img = cv2.GaussianBlur(img, (0, 0), c["defocus"])
    blur = c["speed"] * c["exp_ms"] * 1e-3 / gsd(h)                   # px de bougé
    if blur > 1:
        L = int(round(blur)); k = np.zeros((L, L), np.float32); k[L // 2, :] = 1 / L
        k = cv2.warpAffine(k, cv2.getRotationMatrix2D((L / 2 - .5, L / 2 - .5), rng.uniform(0, 180), 1), (L, L))
        img = cv2.filter2D(img, -1, k / k.sum())
    img = np.clip(img + rng.normal(0, c["noise"], img.shape), 0, 255).astype(np.uint8)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, c["jpeg"]])
    return cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)


def in_view(Hg, half):
    pts = np.array([[[-half, -half]], [[half, -half]], [[half, half]], [[-half, half]]], np.float64)
    p = cv2.perspectiveTransform(pts, Hg).reshape(-1, 2)
    return (p[:, 0] > 5).all() and (p[:, 0] < W - 5).all() and (p[:, 1] > 5).all() and (p[:, 1] < H - 5).all()


results, examples = [], {}
for h in ALTITUDES:
    res = gsd(h) / 1.5
    foot = (W * gsd(h), H * gsd(h))
    size = int(2.2 * max(foot) / res) // 2 * 2
    tex0 = grass(size, res)
    tex0 = cv2.GaussianBlur(tex0, (0, 0), 0.6)
    for cname, c in CONDS.items():
        det, err_cm, t_ms, wrong, px = 0, [], [], 0, []
        for i in range(N_PER):
            Hg = camera(h, c["tilt"], foot)
            while not in_view(Hg, PRINT_SIDE / 2 * 1.42):   # marge pour le marqueur tourné
                Hg = camera(h, c["tilt"], foot)
            patch, mask = marker_patch(res, rng.uniform(0, 360))
            s = patch.shape[0]; o0 = size // 2 - s // 2
            tex = tex0.copy() if False else tex0
            saved = tex[o0:o0 + s, o0:o0 + s].copy()
            region = saved * (1 - mask) + patch * mask
            if c["shadow"] and rng.random() < c["shadow"]:
                region[:, : s // 2] *= 0.55                               # ombre sur la moitié du marqueur
            tex[o0:o0 + s, o0:o0 + s] = region
            img = render(tex, res, Hg, c, h)
            tex[o0:o0 + s, o0:o0 + s] = saved
            t0 = time.perf_counter()
            corners, ids, _ = DETECTOR.detectMarkers(img)
            t_ms.append((time.perf_counter() - t0) * 1000)
            ctr = cv2.perspectiveTransform(np.zeros((1, 1, 2)), Hg).reshape(2)
            px.append(cv2.perspectiveTransform(np.array([[[MARKER_SIDE / 2, 0], [-MARKER_SIDE / 2, 0]]]), Hg).reshape(2, 2))
            if ids is not None and MARKER_ID in ids.ravel():
                det += 1
                k = list(ids.ravel()).index(MARKER_ID)
                cen = corners[k].reshape(4, 2).mean(axis=0)
                g = cv2.perspectiveTransform(cen.reshape(1, 1, 2), np.linalg.inv(Hg)).reshape(2)
                err_cm.append(float(np.hypot(*g)) * 100)
            if ids is not None and (ids.ravel() != MARKER_ID).any():
                wrong += 1
            if cname == "dégradée" and h in (10, 20, 30) and h not in examples:
                x, y = ctr.astype(int); r = int(max(40, 1.2 * PRINT_SIDE / gsd(h)))
                crop = cv2.cvtColor(img[max(0, y - r):y + r, max(0, x - r):x + r], cv2.COLOR_GRAY2BGR)
                if ids is not None and MARKER_ID in ids.ravel():
                    k = list(ids.ravel()).index(MARKER_ID)
                    pts = corners[k].reshape(4, 2) - [max(0, x - r), max(0, y - r)]
                    cv2.polylines(crop, [pts.astype(np.int32)], True, (21, 78, 176), max(1, r // 60))
                examples[h] = cv2.resize(crop, (300, 300), interpolation=cv2.INTER_NEAREST)
        side_px = float(np.median([np.linalg.norm(p[0] - p[1]) for p in px]))
        e = np.array(err_cm) if err_cm else np.array([np.nan])
        row = dict(alt_m=h, condition=cname, n=N_PER, detected=det, rate=round(det / N_PER * 100, 1),
                   marker_px=round(side_px, 1), err_med_cm=round(float(np.nanmedian(e)), 1),
                   err_p95_cm=round(float(np.nanpercentile(e, 95)), 1), images_with_wrong_id=wrong,
                   t_ms_mean=round(float(np.mean(t_ms)), 1))
        results.append(row); print(row, flush=True)
    # images sans marqueur : faux positifs
    if h in (10, 30):
        fp = 0
        for i in range(N_EMPTY):
            Hg = camera(h, CONDS["nominale"]["tilt"], foot)
            img = render(tex0, res, Hg, CONDS["dégradée"], h)
            _, ids, _ = DETECTOR.detectMarkers(img)
            fp += ids is not None
        results.append(dict(alt_m=h, condition="sans marqueur", n=N_EMPTY, false_positive_images=fp))
        print(results[-1], flush=True)

json.dump(results, open("aruco_results.json", "w"), indent=1, ensure_ascii=False)

# ---------------------------------------------------------------- figure 1 : exemples
strip = np.full((300, 3 * 300 + 2 * 12, 3), 255, np.uint8)
for j, h in enumerate((10, 20, 30)):
    if h in examples:
        strip[:, j * 312:j * 312 + 300] = examples[h]
cv2.imwrite("fig/aruco_exemples.png", strip)

# ---------------------------------------------------------------- figure 2 : taux de détection
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
BLUE, ORANGE, INK, MUTED = "#257de0", "#f47230", "#1f2328", "#6b7280"
plt.rcParams.update({"font.size": 9, "font.family": "DejaVu Sans"})
fig, ax = plt.subplots(figsize=(7.2, 3.0), dpi=200)
for cname, col, dy in (("nominale", BLUE, 7), ("dégradée", ORANGE, -14)):
    rows = [r for r in results if r.get("condition") == cname]
    x = [r["alt_m"] for r in rows]; y = [r["rate"] for r in rows]
    ax.plot(x, y, color=col, lw=2)
    ax.scatter(x, y, s=40, color=col, edgecolor="white", linewidth=1.5, zorder=3)
    for xi, yi in zip(x, y):
        ax.annotate(f"{yi:.0f} %", (xi, yi), textcoords="offset points", xytext=(0, dy), ha="center", fontsize=8, color=INK)
    ax.text(x[-1] + 0.6, y[-1], f"condition {cname}", color=INK, fontsize=8.5, va="center")
ax.set_xlim(0, 39); ax.set_ylim(-5, 112)
ax.set_xticks(ALTITUDES)
ax.set_xlabel("Altitude (m)", color=INK); ax.set_ylabel("Marqueur détecté (%)", color=INK)
for s in ("top", "right"): ax.spines[s].set_visible(False)
for s in ("left", "bottom"): ax.spines[s].set_color("#9ca3af")
ax.tick_params(colors=MUTED); ax.grid(axis="y", color="#e5e7eb", lw=0.8); ax.set_axisbelow(True)
fig.tight_layout(); fig.savefig("fig/aruco_taux.png")
