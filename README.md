# FCTX-Isaac_Sim-A

**English** | [日本語](README.ja.md)

A self-contained manufacturing process cell built purely in Python (OpenUSD `pxr` +
`PhysxSchema`) for NVIDIA Isaac Sim 6.0. No third-party meshes or Nucleus assets are
required. It models belt-conveyor transport, vision-inspection OK/NG sorting, and
6-DOF articulated robot pick-and-place into a 2×3 OK tray or a hollow NG reject bin.

> This sample is for education and simulation. It does not guarantee safety on real hardware.

![Automated Inspection & Pick-and-Place Demo](docs/media/demo.gif)

<sub>Real-time RTX capture from `Camera_Hero` showing conveyor transport, OK/NG inspection, and 6-DOF robotic sorting (2× speed-up).</sub>

## Process overview

![Cell Overview with Component Labels](docs/media/overview_labeled.png)

| Stage | Component | What it does |
|---:|---|---|
| 01 | `Conveyor` | Moves workpieces along `+X` using `PhysxSurfaceVelocityAPI` with guide rails, stopper gate, and photoelectric sensor |
| 02 | `InspectionStation` | Straddling gantry with downward camera, LED ring illumination, and status strip (green: OK, amber: NG) |
| 03 | `RobotCell` | 6-DOF articulated robot arm (`joint_1`–`joint_6`) with parallel jaw gripper (`finger_left_joint` / `finger_right_joint`) |
| 04 | `OutputStations` | Aluminum worktable with 2×3 `OK_Station` parts tray and hollow red `NG_Station` reject bin with chute collar |
| 05 | `ControlStation` | Industrial cabinet, tilted HMI screen, E-Stop button, and 3-tier Andon signal tower |

The scene also includes `Floor` with safety markings and glass guards, 5 dynamic
rigid-body workpieces (`0.35 kg`: 3 on the conveyor — 2 OK, 1 NG — and 2 pre-placed
in the OK tray), lighting, and 3 preset cameras (`Camera_Hero`, `Camera_Inspection`,
`Camera_RobotPickZone`).

![Preset Camera Views](docs/media/camera_views.png)

<sub>Three preset camera views captured during sorting: overview (`Camera_Hero`), top-down vision (`Camera_Inspection`), and grasp close-up (`Camera_RobotPickZone`).</sub>

## Verification results

Headless verification (`.\run.bat --headless --max-seconds 60`) passed with exit
code `0` (`PICK-AND-PLACE VERIFICATION PASSED`), sorting **3 / 3 (100%)** conveyor
workpieces accurately:

| Workpiece | Inspection | Destination | Final position `(X, Y, Z)` [m] | Error |
|---|---|---|---:|---:|
| `Workpiece_Conveyor_01` | OK | OK tray slot 1 `(0.956, 0.336)` | `(+0.9568, +0.3353, +0.7950)` | `1.1 mm` |
| `Workpiece_Conveyor_02` | NG | NG reject bin `(-0.380, 0.480)` | `(-0.3814, +0.4801, +0.0200)` | `1.4 mm` |
| `Workpiece_Conveyor_03` | OK | OK tray slot 2 `(1.120, 0.336)` | `(+1.1206, +0.3353, +0.7950)` | `0.9 mm` |
| `Workpiece_Tray_01` | Existing | Unchanged | `(+0.9600, +0.5000, +0.7950)` | `0.0 mm` |
| `Workpiece_Tray_02` | Existing | Unchanged | `(+1.1200, +0.5000, +0.7950)` | `0.0 mm` |

- `Workpiece_Conveyor_02` being judged `NG` is intentional: it is a defective
  (orange-red) workpiece correctly routed to the hollow reject bin.
- The two pre-placed workpieces in the OK tray stayed settled with `0.0 mm` drift.

![Result After Sorting](docs/media/result_after_sorting.png)

- [Note article draft (Japanese)](docs/note_article.md)

## Technical highlights

- **Analytical 6-DOF IK (no external IK library)**: elbow-up planar 2-link IK with
  level-wrist constraint (`q2 + q3 + q4 = 0`), verified to `<= 3.38e-16 m` FK error.
- **Stopper-gate clearance**: rotates `joint_6` by 90° so the parallel jaws enter
  along world `±Y` across the conveyor channel, clearing `StopperGate` (`X = 0.50 m`)
  and trailing workpieces.
- **Gantry-column avoidance**: tucks the arm radially inward before swinging to the
  NG reject bin, avoiding the inspection gantry column at `(-0.15, -0.06)`.
- **Sleep prevention on stop-and-go belt**: sets `sleepThreshold = 0.0` on conveyor
  workpieces so trailing parts resume cleanly after picking pauses.
- **Stable carry and release**: uses kinematic follow with temporary collision
  disable while carried, then re-enables dynamics and collision with zero velocity
  on release so parts drop naturally under gravity.

## Requirements

- NVIDIA Isaac Sim 6.0.1
- Tested on: Windows 11 / RTX 5070 Ti 16 GB / Core Ultra 7 265K / 64 GB RAM

## Getting started

1. Clone this repository:

```bash
git clone https://github.com/futurecortexlabs/FCTX-Isaac_Sim-A.git
cd FCTX-Isaac_Sim-A
```

2. Optionally check your environment (does not launch Isaac Sim):

```powershell
python .\check_env.py
```

3. Run the automated pick-and-place demo (auto-detects `ISAAC_PATH`, `ISAACSIM_PATH`,
   `C:\isaacsim` / `~/isaacsim`, or Omniverse package folders):

```powershell
# Windows (PowerShell) - GUI (you can also double-click run.bat)
.\run.bat
# Windows (PowerShell) - Headless verification
.\run.bat --headless --max-seconds 60
# Switch initial GUI camera (Camera_Hero / Camera_Inspection / Camera_RobotPickZone)
.\run.bat --camera Camera_RobotPickZone
```
```bash
# Linux
chmod +x ./run.sh
./run.sh
./run.sh --headless --max-seconds 60
```

If Isaac Sim is installed in a custom directory, set `ISAAC_PATH` first:

```powershell
# Windows (PowerShell)
$env:ISAAC_PATH = "D:\IsaacSim"
.\run.bat
```
```bash
# Linux
export ISAAC_PATH="/opt/isaacsim"
./run.sh
```

In GUI mode, the viewport opens on the selected camera and stays open after sorting
finishes.

4. If you edit dimensions, conveyor speed, or layout in `build_process_cell_usd.py`,
   regenerate `inspection_pick_place_cell.usd` (bundled `pxr` and `PhysxSchema` are
   auto-detected; supports `--output`):

```powershell
C:\isaacsim\kit\python\python.exe .\build_process_cell_usd.py
```

5. To inspect the USD scene standalone, launch Isaac Sim GUI and open
   `inspection_pick_place_cell.usd` via **File → Open**, then press **Play**.

## Layout

```text
FCTX-Isaac_Sim-A/
├── run.bat                         # One-command launcher (Windows)
├── run.sh                          # One-command launcher (Linux)
├── check_env.py                    # Stdlib-only environment checker
├── build_process_cell_usd.py       # Procedural OpenUSD + PhysX scene generator
├── inspection_pick_place_cell.usd  # Generated self-contained USD scene (~23 KB)
├── run_pick_and_place.py           # Inspection, analytical IK & sorting controller
├── docs/
│   ├── media/                      # Demo GIF and RTX documentation images
│   └── note_article.md             # Note article draft (Japanese)
├── README.md                       # Documentation (English)
├── README.ja.md                    # Documentation (Japanese)
├── LICENSE                         # MIT License
└── .gitignore
```

## License

The code is under the [MIT License](LICENSE).
