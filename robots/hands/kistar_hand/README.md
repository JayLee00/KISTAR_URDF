# KISTAR Hand (Ver2)

4-finger anthropomorphic hand (left + right) developed at
[Korea Institute of Science and Technology](https://www.kist.re.kr).

| Field            | Value                                                       |
| ---------------- | ----------------------------------------------------------- |
| Author           | Jaesung Lee                                                 |
| Affiliation      | Korea Institute of Science and Technology                   |
| License          | BSD-3-Clause                                                |
| Last update      | 2026-12-21                                                  |
| Right URDF       | [`kistar_hand_right.urdf`](kistar_hand_right.urdf)          |
| Left URDF        | [`kistar_hand_left.urdf`](kistar_hand_left.urdf)            |
| Right MJCF       | [`kistar_hand_right.xml`](kistar_hand_right.xml)            |
| Left MJCF        | [`kistar_hand_left.xml`](kistar_hand_left.xml)              |
| Right URDF (Franka bracket) | [`kistar_hand_right_with_franka_bracket.urdf`](kistar_hand_right_with_franka_bracket.urdf) |
| Left URDF (Franka bracket)  | [`kistar_hand_left_with_franka_bracket.urdf`](kistar_hand_left_with_franka_bracket.urdf)   |
| Right MJCF (Franka bracket) | [`kistar_hand_right_with_franka_bracket.xml`](kistar_hand_right_with_franka_bracket.xml)   |
| Left MJCF (Franka bracket)  | [`kistar_hand_left_with_franka_bracket.xml`](kistar_hand_left_with_franka_bracket.xml)     |
| Right URDF / MJCF (Paxini fingertips) | [`kistar_hand_right_paxini.urdf`](kistar_hand_right_paxini.urdf) · [`.xml`](kistar_hand_right_paxini.xml) (+ `_with_franka_bracket`) |
| Real-hand dynamics | [`SYSID.md`](SYSID.md) · identified values in [`sysid/`](sysid/) |
| Mesh format      | binary STL (`01_kistar_hand_stl/`)                          |

---

## Which file?

Right hand with silicone / 60-taxel / 1-DoF tactile tips → `kistar_hand_right.*`; right hand with Paxini tips → `kistar_hand_right_paxini.*`; left hand → `kistar_hand_left.*` (placeholder gains). Add `_with_franka_bracket` when the hand is mounted on a Franka arm. Comparison table: [top-level README](../../../README.md#which-kistar-hand-file-should-i-use).

## Files

```
kistar_hand/
├── kistar_hand_right.urdf         # right URDF (Gazebo / RViz / Isaac Sim / SAPIEN)
├── kistar_hand_left.urdf          # left URDF
├── kistar_hand_right.xml          # MuJoCo MJCF, recommended for sim
├── kistar_hand_left.xml
├── kistar_hand_right_with_franka_bracket.urdf   # right URDF + Franka mount bracket
├── kistar_hand_left_with_franka_bracket.urdf    # left URDF + Franka mount bracket
├── kistar_hand_right_with_franka_bracket.xml    # MuJoCo MJCF (Franka bracket variant)
├── kistar_hand_left_with_franka_bracket.xml
├── kistar_hand_right_paxini.urdf / .xml         # right hand with Paxini PX6AX fingertips
├── kistar_hand_right_paxini_with_franka_bracket.urdf / .xml
├── SYSID.md                       # real-hand servo / friction identification
├── INERTIA.md                     # link inertia table
├── sysid/                         # identified values (JSON)
├── README.md
└── 01_kistar_hand_stl/            # all binary STL meshes (left + right + shared)
    ├── franka_bracket_round_link.STL
    ├── right_hand_base_bracket_15deg_link.STL
    └── left_hand_base_bracket_15deg_link.STL   # (+ existing hand meshes)
```

---

## Model Spec

| Item              | Value                                                                |
| ----------------- | -------------------------------------------------------------------- |
| Fingers           | 4 (thumb, index, middle, ring)                                     |
| Joints / hand     | 16 hinge                                                             |
| Actuators / hand  | 16 position actuators (all revolute joints independent)            |
| Mimic / Coupling  | none                                                                 |
| PD gains (MJCF)   | right hand: identified on the real hand, per joint ([`SYSID.md`](SYSID.md)); left hand: preview `kp=30`, `kv=0.7`, ± 100 N·m |
| Contact           | disabled (kinematic preview by default)                              |

---

## How to run in MuJoCo

```bash
pip install mujoco
python -m mujoco.viewer --mjcf=robots/hands/kistar_hand/kistar_hand_right.xml
python -m mujoco.viewer --mjcf=robots/hands/kistar_hand/kistar_hand_left.xml
```

Drive joints by moving the **Control** sliders in the left panel.

---

## How to run in any URDF parser

```python
import yourdfpy
robot = yourdfpy.URDF.load("robots/hands/kistar_hand/kistar_hand_right.urdf")
robot.show()
```

Compatible with: yourdfpy, RViz, Gazebo, IsaacGym, IsaacSim, SAPIEN, PyBullet.

---

## License

BSD-3-Clause © 2026 Korea Institute of Science and Technology.
Author: **Jaesung Lee** &lt;jay.lee@kist.re.kr&gt;.
