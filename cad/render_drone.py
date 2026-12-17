import json, numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from mpl_toolkits.mplot3d import proj3d
info = json.load(open("out/drone_parts.json"))
meshes = [trimesh.load(f"out/_p{i:02d}.stl") for i in range(len(info))]
light = np.array([0.35, -0.5, 0.8]); light /= np.linalg.norm(light)
tris, cols = [], []
for m, p in zip(meshes, info):
    k = 0.40 + 0.60 * np.clip(m.face_normals @ light, 0, 1)
    rgb = np.clip(np.outer(k, p["rgb"]), 0, 1)
    a = 0.16 if "hélice" in p["nom"] else (0.22 if "Champ" in p["nom"] else 1.0)
    tris.append(m.triangles); cols.append(np.hstack([rgb, np.full((len(rgb), 1), a)]))
tris = np.vstack(tris); cols = np.vstack(cols)
CALL = {1: (-5, 0, 125), 2: (-48, 0, 160), 3: (40, 0, 15), 4: (0, 0, 40), 5: (65, 0, 22), 6: (80, 0, -55),
        7: (-25, 0, -18), 8: (-5, 0, -65), 9: (170, 170, 48), 10: (205, -120, 52), 11: (45, -60, -110), 12: (80, 0, -200)}
def draw(ax, elev, azim, title, lim, callouts, offs):
    ax.add_collection3d(Poly3DCollection(tris, facecolors=cols, edgecolors="none"))
    (x0, x1), (y0, y1), (z0, z1) = lim
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(z0, z1)
    ax.set_box_aspect((x1 - x0, y1 - y0, z1 - z0)); ax.view_init(elev, azim); ax.set_axis_off()
    ax.set_title(title, fontsize=11, color="#14213D")
    ax.figure.canvas.draw()
    for n in callouts:
        x, y, z = CALL[n]
        u, v, _ = proj3d.proj_transform(x, y, z, ax.get_proj())
        du, dv = offs.get(n, (0.02, 0.02))
        ax.annotate(str(n), xy=(u, v), xytext=(u + du, v + dv), fontsize=9, weight="bold", color="white",
                    bbox=dict(boxstyle="circle,pad=0.2", fc="#14213D", ec="none"),
                    arrowprops=dict(arrowstyle="-", color="#14213D", lw=0.8))
fig = plt.figure(figsize=(13, 6.6))
ax1 = fig.add_subplot(1, 2, 1, projection="3d")
draw(ax1, 22, -50, "Vue 3D (bras rouges à l'avant)", ((-260, 260), (-260, 260), (-300, 170)),
     [1, 2, 5, 6, 8, 9, 10, 11], {1: (0.03, 0.02), 2: (-0.03, 0.02), 5: (0.03, -0.01), 6: (0.03, -0.02), 8: (-0.04, -0.02), 11: (-0.03, -0.02)})
ax2 = fig.add_subplot(1, 2, 2, projection="3d")
draw(ax2, 3, -90, "Vue de côté : caméra, largage et kit sous le châssis", ((-170, 190), (-260, 260), (-300, 170)),
     [1, 2, 3, 4, 5, 6, 7, 8, 12], {12: (0.05, -0.02), 1: (0.03, 0.02), 2: (0.03, 0.02), 3: (0.05, 0.0), 4: (0.04, 0.03), 5: (0.03, 0.0), 6: (0.04, -0.01), 7: (-0.05, -0.01), 8: (0.04, 0.0)})
legend = ("1 batterie Li-ion 4S2P   2 GPS sur son mât   3 Raspberry Pi 4   4 contrôleur de vol   5 LiDAR TF-Luna vers l'avant\n"
          "6 caméra Global Shutter vers le bas   7 support de largage + servo   8 kit de 150 g   9 moteur 2216   "
          "10 hélice 10 pouces (disque transparent)   11 train haut   12 champ de vue de la caméra")
fig.text(0.5, 0.04, legend, ha="center", fontsize=9, color="#14213D")
plt.subplots_adjust(left=-0.05, right=1.05, top=0.95, bottom=0.08, wspace=-0.1)
plt.savefig("out/drone_s500.png", dpi=150, bbox_inches="tight")
