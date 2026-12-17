# Autonomous search-and-drop rescue drone — Dassault UAV Challenge 2026–2027

Design and validation code for an ArduPilot quadcopter that flies autonomously to a person in distress,
detects people from the air, drops a 150 g survival and communication kit with vision guidance, and returns.
Built for the Dassault UAV Challenge 2026–2027 (ESIEE-IT team entry).

> **Status (December 2026): design and validation phase.** No hardware has been bought or flown yet.
> All results below come from simulation (ArduPilot SITL, PteroSim) or from bench tests on the drone's
> Raspberry Pi 4. Masses, prices and thrust are estimates from datasheets and eCalc.

<p align="center">
  <img src="docs/figures/drone_3d.png" width="45%">
  <img src="docs/figures/hil_largage.jpg" width="45%">
</p>

## Highlights

- **Platform:** S500 frame, 2216 motors, 10" props, Li-ion 4S2P (121 Wh) → **2,010 g, thrust/weight ≈ 2.4,
  ≈ 18.4 min hover** (16.0–21.7 min). Bill of materials ≈ €949 (loaned parts at 60 %).
- **Vision guidance:** Raspberry Pi Global Shutter camera + ArUco marker. On 1,500 synthetic images:
  **100 % detection from 2 to 30 m, zero false detections**; confirmed in PteroSim (Unreal Engine 5) at
  4 / 10 / 20 m.
- **Vision-guided drop (SITL, 20 drops):** impact **4.1 cm median, 7.6 cm max** (requirement < 40 cm);
  camera 8 cm forward with offset correction: 6.7 cm max.
- **Hardware-in-the-loop:** the real **Raspberry Pi 4** flies ArduPilot SITL over MAVLink:
  **5/5 drops within 7.0 cm**, 5.6 processed frames/s.
- **Onboard AI:** YOLOv8n-pose (people + "Y" distress gesture) in ONNX on the Pi 4: **8.3 fps at 320 px**.
- **Safety, validated in SITL:** emergency stops in **0.26 s / 0.04 s**, failsafes, geofence, Lua watchdog
  on the flight controller (RTL **< 5 s** if the Pi goes silent), boundary kill (motors cut **0.9 s** after
  leaving the field, no cut on a 0.6 s GPS jump).
- **5 design defects found and fixed before the first flight**, e.g. braking too soft for a dark obstacle
  seen late by the single-beam LiDAR (stop distance 4.1 m → 1.7 m at 2.5 m/s), return-to-home flying
  backwards with the LiDAR blind (fixed with `WP_YAW_BEHAVIOR = 1`; issue first reported by a teammate).

## Repository layout

```
design/             mass, power, endurance, current and budget calculations; pre-flight energy check
cad/                CadQuery models: whole drone layout (STEP/GLB) and drop mechanism (STEP)
vision/             synthetic-image test of the ArUco marker (1,500 images, 5 heights, 2 conditions)
sitl/               ArduPilot SITL test harness and test scripts (mission, drops, obstacle, RTL, GPS loss, kill)
pterosim/           PteroSim (Unreal Engine 5) scripts: spawn the F450, camera test with ArduPilot
raspberry_pi/       scripts that run on the drone's Raspberry Pi 4: bench, YOLO ONNX bench, hardware-in-the-loop
flight_controller/  Lua scripts for ArduPilot: Pi watchdog, boundary kill
hardware_bench/     bench scripts for the real parts (drop servo, TF-Luna LiDAR) — prepared, not yet run
results/            raw results (CSV / JSON / TXT) of the tests
docs/figures/       figures and camera captures
```

Script comments and printed messages are in French.

## Tests and where to find them

| Test | What it checks | Script | Result file |
|---|---|---|---|
| Test-6 mission | autonomous mission, trajectory error | `sitl/mission_epreuve6.py`, `sitl/analyse_precision.py` | `results/epreuve6_*.csv` |
| Synthetic marker images | detection rate vs height and conditions | `vision/test_aruco.py` | `vision/aruco_results.json` |
| A — PteroSim camera | detection in a second renderer, ArduPilot flying | `pterosim/test_camera_pterosim.py` | `results/resultats_camera.csv` |
| B — guided drops | 20 vision-guided drops, camera offset correction | `sitl/test_b_precision.py` | `results/test_b_*`, `results/tB_*` |
| C — single-beam obstacle | TF-Luna-like LiDAR, braking, GCS loss with the Pi talking | `sitl/test_c.py` | `results/test_c_*` |
| D — Pi 4 bench | marker detection time, YOLOv8n-pose ONNX speed | `raspberry_pi/bench_pi.py`, `raspberry_pi/yolo_onnx_bench.py` | `results/test_d_*` |
| E — Pi in the loop | real Pi 4 guiding SITL, Pi crash + watchdog | `raspberry_pi/hil_pi.py`, `flight_controller/pi_watchdog.lua` | `results/test_e_*` |
| F — RTL obstacle, GPS loss in wind | `WP_YAW_BEHAVIOR`, `LAND_SPEED` | `sitl/test_retour.py` | `results/tF_*` |
| G — boundary kill | cut after leaving the field, robust to GPS jumps | `sitl/test_kill.py`, `flight_controller/boundary_kill.lua` | written to `results/sitl_runs/` |

## How to run

1. **Install:** `pip install -r requirements.txt`. Build ArduPilot SITL (ArduCopter 4.5) and set
   `ARDUPILOT_DIR` to the ArduPilot folder (default `~/ardupilot`).
2. **Design numbers:** `python3 design/calculs.py` (writes `design/calculs.json`),
   `python3 design/courbe_batterie.py`.
3. **Synthetic vision test:** `python3 vision/test_aruco.py`.
4. **SITL tests:** run from the repository root, e.g. `python3 sitl/test_b_precision.py`,
   `python3 sitl/test_c.py final`, `python3 sitl/test_retour.py rtl`, `python3 sitl/test_kill.py`.
   Runs go to `runs/`, results to `results/sitl_runs/` (override with `SIM_RUNS`, `SIM_RESULTS`).
5. **Hardware-in-the-loop (Raspberry Pi 4):**
   - on the PC (Ubuntu): start SITL with the watchdog in `ArduCopter/scripts/` and
     `--out=udp:<PI_IP>:14550`;
   - on the Pi: `python3 hil_pi.py` (options `--drops`, `--cam-offset`, `--no-comp`, `--crash`).
6. **PteroSim (Windows):** `python pterosim/spawn_f450.py`, then `python pterosim/test_camera_pterosim.py`
   with ArduPilot SITL running in an Ubuntu VM.

## Limits

- Simulation only: ideal sensors, a single obstacle, constant wind; camera images are drawn by the scripts
  (except test A in PteroSim). Real-flight validation is planned for January–May 2027.
- The YOLOv8n-pose model is not fine-tuned on drone images yet: only its speed was measured.
- The Pi 4 processes 5.6 frames/s in the loop, under the 15 fps target; detection will move to a separate
  process.
- The boundary polygon in `boundary_kill.lua` is a placeholder and must be set on the real field.

## Licence

MIT — see `LICENSE`.
