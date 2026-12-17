#!/usr/bin/env python3
"""
Banc d'essai YOLOv8n-pose sur Raspberry Pi 4, SANS PyTorch.

PyTorch récent plante sur le Pi 4 (« Illegal instruction ») : son processeur
(Cortex-A72) n'a pas certaines instructions utilisées par ces versions.
On utilise donc le modèle exporté au format ONNX, exécuté par onnxruntime
(ou, à défaut, par le module DNN d'OpenCV). C'est aussi la façon normale de
déployer un modèle sur une carte embarquée.

Mesure le temps de calcul par image à 320 et 640 pixels, et applique deux règles :
  - signal en « Y » : les deux poignets au-dessus du nez et plus écartés que les épaules ;
  - personne couchée : boîte plus large que haute (rapport > 1,3).

Exemple :
  python3 yolo_onnx_bench.py --images ~/yolo-env/lib/python3.13/site-packages/ultralytics/assets
Résultats : resultats/yolo_onnx.csv et images annotées dans resultats/pose_onnx/.
"""
import argparse, csv, glob, os, time
import numpy as np
import cv2

p = argparse.ArgumentParser()
p.add_argument("--images", required=True)
p.add_argument("--sizes", default="320,640")
p.add_argument("--runs", type=int, default=10, help="mesures par image (après 2 essais de chauffe)")
p.add_argument("--conf", type=float, default=0.4)
a = p.parse_args()

try:
    import onnxruntime as ort
    ENGINE = "onnxruntime " + ort.__version__
except Exception:
    ort = None
    ENGINE = "OpenCV DNN " + cv2.__version__


def load_model(size):
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"yolov8n-pose-{size}.onnx")
    if ort:
        so = ort.SessionOptions()
        so.intra_op_num_threads = 4
        sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        name = sess.get_inputs()[0].name
        return lambda x: sess.run(None, {name: x})[0]
    net = cv2.dnn.readNetFromONNX(path)
    def run(x):
        net.setInput(x)
        return net.forward()
    return run


def letterbox(img, size):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    canvas = np.full((size, size, 3), 114, np.uint8)
    top, left = (size - nh) // 2, (size - nw) // 2
    canvas[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh))
    x = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(x), r, left, top


def decode(out, r, left, top, conf):
    pred = out[0].T                      # (N, 56) : cx, cy, w, h, score, 17 x (x, y, v)
    keep = pred[:, 4] > conf
    pred = pred[keep]
    if len(pred) == 0:
        return []
    boxes = np.stack([pred[:, 0] - pred[:, 2] / 2, pred[:, 1] - pred[:, 3] / 2, pred[:, 2], pred[:, 3]], 1)
    idx = cv2.dnn.NMSBoxes(boxes.tolist(), pred[:, 4].tolist(), conf, 0.45)
    res = []
    for i in np.array(idx).flatten():
        b = boxes[i]
        x1, y1 = (b[0] - left) / r, (b[1] - top) / r
        x2, y2 = (b[0] + b[2] - left) / r, (b[1] + b[3] - top) / r
        kp = pred[i, 5:].reshape(17, 3).copy()
        kp[:, 0] = (kp[:, 0] - left) / r
        kp[:, 1] = (kp[:, 1] - top) / r
        res.append(((x1, y1, x2, y2), float(pred[i, 4]), kp))
    return res


def flags(kp, box):
    nose, ls, rs, lw, rw = kp[0], kp[5], kp[6], kp[9], kp[10]
    ok = lambda *pts: all(pt[2] > 0.4 for pt in pts)
    y_sign = bool(ok(nose, ls, rs, lw, rw) and lw[1] < nose[1] and rw[1] < nose[1]
                  and abs(lw[0] - rw[0]) > abs(ls[0] - rs[0]))
    x1, y1, x2, y2 = box
    return y_sign, bool((x2 - x1) > 1.3 * (y2 - y1))


files = sorted(glob.glob(os.path.join(os.path.expanduser(a.images), "*.jpg")) +
               glob.glob(os.path.join(os.path.expanduser(a.images), "*.png")))
if not files:
    raise SystemExit("Aucune image .jpg ou .png dans " + a.images)
model_name = open("/proc/device-tree/model").read().strip("\x00") if os.path.exists("/proc/device-tree/model") else "?"
print(f"Machine : {model_name} | moteur : {ENGINE} | {len(files)} images")
os.makedirs("resultats/pose_onnx", exist_ok=True)
rows = []
for size in [int(s) for s in a.sizes.split(",")]:
    run = load_model(size)
    times = []
    for f in files:
        img = cv2.imread(f)
        x, r, left, top = letterbox(img, size)
        for _ in range(2):
            run(x)                                    # chauffe
        t = []
        for _ in range(a.runs):
            t0 = time.perf_counter(); out = run(x); t.append((time.perf_counter() - t0) * 1000)
        times += t
        dets = decode(out, r, left, top, a.conf)
        vis = img.copy()
        for box, score, kp in dets:
            y_sign, lying = flags(kp, box)
            rows.append(dict(taille=size, image=os.path.basename(f), score=round(score, 2),
                             signal_Y=int(y_sign), couche=int(lying), temps_ms=round(float(np.median(t)), 1)))
            x1, y1, x2, y2 = map(int, box)
            cv2.rectangle(vis, (x1, y1), (x2, y2), (21, 78, 176), 2)
            for px, py, v in kp:
                if v > 0.4:
                    cv2.circle(vis, (int(px), int(py)), 3, (0, 200, 255), -1)
        cv2.imwrite(f"resultats/pose_onnx/{size}_{os.path.basename(f)}", vis)
        print(f"  {size:>3} px  {os.path.basename(f):12s} personnes {len(dets):2d}   "
              f"temps médian {np.median(t):6.1f} ms")
    tt = np.array(times)
    print(f"==> {size} px : {np.median(tt):.1f} ms par image en médiane "
          f"({1000 / np.median(tt):.1f} images/s), 95 % sous {np.percentile(tt, 95):.1f} ms")
temp = os.popen("vcgencmd measure_temp 2>/dev/null").read().strip()
print("Température du processeur à la fin :", temp or "?")
with open("resultats/yolo_onnx.csv", "w", newline="") as fh:
    if rows:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
print("Résultats : resultats/yolo_onnx.csv ; images annotées : resultats/pose_onnx/")
