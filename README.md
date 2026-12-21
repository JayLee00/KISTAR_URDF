# KISTAR_URDF

> **CAD:** [**Sungwoo Park**](https://github.com/psw2939) (Korea University / KIST)  
> **URDF / MJCF / STL conversion:** **Jaesung Lee** ([KIST](https://www.kist.re.kr))

Open-source **URDF** and **MuJoCo MJCF** distribution of the KISTAR Hand family,
developed at [Korea Institute of Science and Technology](https://www.kist.re.kr).
Mesh geometry in this repository is derived from Sungwoo Park's mechanical CAD;
STEP source files are not distributed here.

This repository follows the structural convention of
[KIST-PRIME-Lab/dex-urdf](https://github.com/KIST-PRIME-Lab/dex-urdf), so
each robot lives under `robots/hands/<model_name>/` together with its meshes.

> Copyright © 2026 Korea Institute of Science and Technology &nbsp;·&nbsp; License: **BSD-3-Clause**

---

## Models

| Robot Model        | Animation                                                          | Still pose                                                   | Format       |
| ------------------ | ------------------------------------------------------------------ | ------------------------------------------------------------ | ------------ |
| **KISTAR Hand (R)** | ![kistar_hand_right animation](doc/kistar_hand_right.gif)          | ![kistar_hand_right still](doc/kistar_hand_right.png)        | URDF + MJCF  |
| **KISTAR Hand (L)** | ![kistar_hand_left animation](doc/kistar_hand_left.gif)            | ![kistar_hand_left still](doc/kistar_hand_left.png)          | URDF + MJCF  |
| **KISTAR-SON (R)** | ![kistar_son_right animation](doc/kistar_son_right.gif)            | ![kistar_son_right still](doc/kistar_son_right.png)          | URDF + MJCF  |
| **KISTAR-SON (L)** | ![kistar_son_left animation](doc/kistar_son_left.gif)              | ![kistar_son_left still](doc/kistar_son_left.png)            | URDF + MJCF  |

> The preview GIFs and PNGs above are generated directly from the MJCF files.
> Reproduce them any time with:
>
> ```bash
> python tools/render_previews.py
> ```
>
> See [`doc/RENDER.md`](doc/RENDER.md) for alternative rendering workflows
> (MuJoCo viewer screenshots, SAPIEN ray tracing, yourdfpy).

---

> **2026-12-21 — sim-to-real update.** Link inertias were repaired (SolidWorks export errors), the right hand's joint servo,
> friction, force limit and command delay were identified from real-hand recordings, a Paxini-fingertip variant
> (`kistar_hand_right_paxini*.urdf/.xml`) was added, and the Franka-bracket MJCF orientation bug was fixed.
> Details, values and validation: [`robots/hands/kistar_hand/SYSID.md`](robots/hands/kistar_hand/SYSID.md).

---

## Which KISTAR Hand file should I use?

There are **three KISTAR Hand models**. They share the same CAD, meshes, masses and (repaired) link inertia;
they differ in the fingertip and in whether the joint dynamics were identified on a real hand.

| | **1. Right hand — silicone / tactile tips** | **2. Right hand — Paxini tips** | **3. Left hand** |
|---|---|---|---|
| Files (`robots/hands/kistar_hand/`) | `kistar_hand_right.urdf / .xml` | `kistar_hand_right_paxini.urdf / .xml` | `kistar_hand_left.urdf / .xml` |
| Use it for | the hand with the silicone, 60-taxel or 1-DoF tactile fingertip (same tip shape, one file for all three) | the hand with Paxini PX6AX fingertip sensors | the left hand |
| Fingertip geometry | original KISTAR tip | Paxini PX6AX cap on all 4 fingertips | original KISTAR tip |
| Joint gains / friction | **identified on the real hand** (NMI ball-rotation recordings), per joint; kp 0.5–74 N·m/rad | **identified on the real hand** (RSS free-space recordings), per joint; kp 0.3–22 N·m/rad | placeholder `kp=30`, `kv=0.7`, ±100 N·m (no real-hand recordings) |
| Command delay (apply yourself) | 41–47 ms per finger | 33–48 ms per finger | — |
| Joint limits | widened to the measured real-hand range | widened to the measured real-hand range | CAD limits |
| Identified values | [`sysid/servo_right_tactile.json`](robots/hands/kistar_hand/sysid/servo_right_tactile.json) | [`sysid/servo_right_paxini.json`](robots/hands/kistar_hand/sysid/servo_right_paxini.json) | — |

Each one also comes as **`*_with_franka_bracket.urdf / .xml`**: the same hand on the Franka mounting bracket
(for mounting on a Franka arm; adds 199 g of bracket). Use the plain file for a hand-only simulation.

* MuJoCo → use the `.xml`; URDF parsers (Isaac, Gazebo, RViz, SAPIEN, PyBullet) → use the `.urdf`.
* Contacts are disabled in all `.xml` files (kinematic preview); enable them for manipulation.
* How the values were obtained, their accuracy and their limits: [`SYSID.md`](robots/hands/kistar_hand/SYSID.md).

**KISTAR-SON** (5-finger hand, `robots/hands/kistar_son/`) is a separate hand and unchanged by the 2026-12-21 update.

---

## Repository Layout

```
KISTAR_URDF/
├── LICENSE                        # BSD-3-Clause (Korea Institute of Science and Technology)
├── CITATION.cff
├── README.md                      # this file
├── doc/                           # preview GIF/PNG, inertia tables, render guide (RENDER.md)
├── tools/                         # converters, inertia repair, servo identification scripts
└── robots/
    └── hands/
        ├── kistar_hand/           # KISTAR Hand Ver2 (4 fingers)
        │   ├── kistar_hand_right[_with_franka_bracket].urdf / .xml          # 1. silicone / tactile tips
        │   ├── kistar_hand_right_paxini[_with_franka_bracket].urdf / .xml   # 2. Paxini tips
        │   ├── kistar_hand_left[_with_franka_bracket].urdf / .xml           # 3. left hand
        │   ├── SYSID.md           # real-hand dynamics identification
        │   ├── INERTIA.md         # link inertia table
        │   ├── sysid/             # identified servo values and joint ranges (JSON)
        │   ├── README.md
        │   └── 01_kistar_hand_stl/*.STL
        └── kistar_son/            # KISTAR-SON (5 fingers, left + right)
            ├── kistar_son_right_mockup.urdf
            ├── kistar_son_left_mockup.urdf
            ├── kistar_son_right.xml
            ├── kistar_son_left.xml
            ├── README.md
            └── 01_kistar_son_STL/*.STL
```

---

## Quick Start

### 1. Install dependencies

```bash
git clone https://github.com/JayLee00/KISTAR_URDF.git
cd KISTAR_URDF
conda create -n kistar-urdf python=3.11 -y
conda activate kistar-urdf
pip install mujoco yourdfpy numpy
```

### 2. Open a model in MuJoCo

```bash
# KISTAR Hand (Ver2, right)
python -m mujoco.viewer --mjcf=robots/hands/kistar_hand/kistar_hand_right.xml

# KISTAR Hand (Ver2, right, Paxini fingertips)
python -m mujoco.viewer --mjcf=robots/hands/kistar_hand/kistar_hand_right_paxini.xml

# KISTAR Hand (Ver2, left)
python -m mujoco.viewer --mjcf=robots/hands/kistar_hand/kistar_hand_left.xml

# KISTAR-SON (right)
python -m mujoco.viewer --mjcf=robots/hands/kistar_son/kistar_son_right.xml

# KISTAR-SON (left)
python -m mujoco.viewer --mjcf=robots/hands/kistar_son/kistar_son_left.xml
```

In the viewer:

- **Left panel "Control"** — move the sliders to drive each actuated joint
- **Mouse left-drag** — orbit the view
- **Mouse right-drag** — pan
- **Mouse wheel** — zoom
- **Space** — pause / resume
- **Backspace** — reset all joints to zero

### 3. Open a URDF in your favorite parser

URDF files are compatible with: `yourdfpy`, RViz, Gazebo, IsaacGym, IsaacSim, SAPIEN, PyBullet, ...

```python
import yourdfpy
robot = yourdfpy.URDF.load("robots/hands/kistar_hand/kistar_hand_right.urdf")
robot.show()
```

---

## Model Specifications

### KISTAR Hand (Ver2)

| Item              | Value                                                                |
| ----------------- | -------------------------------------------------------------------- |
| Fingers           | 4 (thumb, index, middle, ring)                                       |
| Total joints      | 16 hinge                                                             |
| Actuators         | 16 position actuators per hand                                       |
| Mimic / Coupling  | none (all joints independently actuated)                             |
| Sensors           | thumb 2 / index, middle, ring 3 each (modeled as welded bodies)      |
| PD gains (MJCF)   | right hand: **identified on the real hand** (per joint, see [`SYSID.md`](robots/hands/kistar_hand/SYSID.md)); left hand: preview `kp=30`, `kv=0.7`, ± 100 N·m |
| Contact (MJCF)    | disabled (kinematic preview by default)                              |

### KISTAR-SON

| Item              | Value                                                            |
| ----------------- | ---------------------------------------------------------------- |
| Fingers           | 5 (thumb, index, middle, ring, little)                           |
| Total joints      | 20 hinge per hand                                                |
| Actuators         | 15 position actuators per hand                                   |
| Mimic / Coupling  | `*_3_joint` ↔ `*_2_joint` (index, middle, ring), `thumb_4` ↔ `thumb_3`, `little_2` ↔ `little_1` |
| PD gains (MJCF)   | `kp=30`, `kv=0.7`, force range ± 100 N·m                         |
| Contact (MJCF)    | disabled (kinematic preview by default)                          |

---

## Robot Source

| Robot Model    | Author / Affiliation                                          | License | Origin                                                                                   |
| -------------- | ------------------------------------------------------------- | ------- | ---------------------------------------------------------------------------------------- |
| KISTAR Hand    | Jaesung Lee, Korea Institute of Science and Technology        | BSD-3   | [KIST-PRIME-Lab/Franka_Dual_Arm_PtoP](https://github.com/KIST-PRIME-Lab/Franka_Dual_Arm_PtoP) |
| KISTAR-SON     | Jaesung Lee, Korea Institute of Science and Technology        | BSD-3   | KIST internal                                                                            |

Reference repositories that inspired this layout:

- [KIST-PRIME-Lab/dex-urdf](https://github.com/KIST-PRIME-Lab/dex-urdf) — Dexterous robotic hands collection

---

## Citation

If you use these models, please cite:

```bibtex
@misc{kistar_urdf_2026,
  title  = {KISTAR Hand URDF / MJCF Distribution},
  author = {Jaesung Lee},
  year   = {2026},
  note   = {Korea Institute of Science and Technology},
  url    = {https://github.com/JayLee00/KISTAR_URDF}
}
```

---

## License

[BSD-3-Clause](LICENSE) © 2026 Korea Institute of Science and Technology.
Maintainer: **Jaesung Lee** &lt;jay.lee@kist.re.kr&gt;.
