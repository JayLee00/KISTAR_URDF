# KISTAR Hand — corrected inertia and real-hand servo identification

2026-12-21 · Jaesung Lee (KIST). Everything here was derived from existing recordings; no new hardware experiment.

## What changed in this release

| Change | Files | Why |
|---|---|---|
| **Link inertia repaired** (`tools/fix_inertia.py`) | all `kistar_hand_*` URDF/MJCF | The SolidWorks export had three errors (below). Masses (measured) are unchanged. |
| **Joint servo + friction identified on the real hands** (`tools/sysid_servo.py`) | `kistar_hand_right*.urdf/.xml`, `kistar_hand_right_paxini*.urdf/.xml`, `sysid/*.json` | Replaces the placeholder gains (`kp=30, kv=0.7, ±100 N m`) and the vendor damping/friction values. |
| **Joint limits widened to what the real hand reaches** (`tools/widen_limits_from_data.py`) | right-hand URDF/MJCF | Distal joints reach about −45° and abduction about ±24° on the real hands, beyond the CAD limits. |
| **Paxini fingertip variant** (`tools/make_paxini_variant.py`) | `kistar_hand_right_paxini*.urdf/.xml`, `01_kistar_hand_stl/paxini_tip_visuals.stl` | Paxini PX6AX cap on all four fingertips (cap mesh and placement from [KIST-PRIME-Lab/dex-urdf](https://github.com/KIST-PRIME-Lab/dex-urdf), MIT); cap inertia from its mesh. |
| **MJCF converter fixed** (`tools/urdf_to_mjcf_hand.py`) | all `*_with_franka_bracket.xml` | Multi-axis URDF `rpy` was written as MuJoCo `euler` (intrinsic xyz), so the bracket variants had the hand rotated by **150°** (fingertips 306 mm off). Now written as `quat`; mesh `scale` and visual `origin` are carried over; `--servo` writes identified values. Models without multi-axis rotations are byte-identical to before. |

The 60-taxel and 1-DoF tactile fingertips have the same shape as the silicone tip, so `kistar_hand_right*.urdf/.xml` is used for both
(the 1-DoF version may be slightly lighter; the tip mass is still the CAD value 7.19 g). The left hand has no recordings: its files only got the inertia repair.

## Inertia repair

Each link's SolidWorks tensor was compared with the tensor of its mesh (uniform density at the measured mass) under four readings, each also with flipped products of inertia:

1. **Products of inertia had the SolidWorks sign** (+∫xy dm) instead of the tensor sign (−∫xy dm).
2. **Inertia taken about the link (joint) origin** instead of the centre of mass (palm side, `*_base_link`, `*_0_link`, `*_1_link`): shifted to the COM.
3. **g·mm² written as kg·mm² → 1000× too large** (`*_3_link`, `*_3_tip_link`): divided by 1000. Example: `index_3_link` 7.4e-4 → 7.5e-7 kg m², matching the mesh to 6 %.
4. Where no reading matched within 35 % the mesh tensor and mesh COM are used: thumb chain (COM axes were swapped relative to the mesh), `*_2_link` (6100× off), `*_2_motor_link` (COM z sign flipped).

The palm (`*_hand_base_link`) is left as it was: its SolidWorks part does not match the mesh and it is fixed in hand-only simulation. Per-link decisions: rerun `tools/fix_inertia.py … --report r.csv`.

## Servo and friction identification

**Model.** Every joint is a MuJoCo position actuator `kp, kv` with force limit `effort`, plus joint `armature` and `frictionloss`; each finger has one command delay.
**Data.** Recorded joint commands (`06_hand_r_j_cmd` / `04_hand_j_tar`) and encoder angles (`03`), 100 Hz, replayed in MuJoCo (gravity off, palm fixed, joint limits off), only on **contact-free** stretches:
fingertip sensor quiet (Paxini |F| < 0.3 N, or 1-DoF pressure at its resting level) **and** no joint *stuck* (moving < 15°/s while > 3° from its delayed command, ±0.3 s), which removes contacts on any phalanx.
Paxini hand: two free-space recordings (no object). Silicone/1-DoF hand: ball-rotation teleoperation, where most thumb and middle-finger time is in contact and is excluded.
**Fit.** Differential evolution per finger (20 parameters + delay), then the worst 20 % of training pieces are dropped and the fit is repeated. Alternate 4 s pieces of the training recordings are held out; other recordings are used for validation only.

Values are *effective* parameters that reproduce joint tracking in MuJoCo; they are not separate physical measurements (free-space data cannot separate friction, armature and gain well, and the abduction joints barely move in these recordings).


## Identified values

### Silicone / 60-taxel / 1-DoF fingertip hand — `kistar_hand_right*.xml` (NMI ball-rotation recordings, 2026-11-03/04)

Training recordings: `exp_20261103_220309_wt9011_imu_eco30_60mm_jaesung_z_zaxis_cw.h5`, `exp_20261103_221050_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261103_222521_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261103_223119_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261103_231850_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261103_232510_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261103_233445_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261103_234652_wt9011_imu_eco30_60mm_jaesung.h5`  
Other recordings (validation only): `exp_20261103_235747_wt9011_imu_eco30_60mm_jaesung.h5`, `exp_20261104_002714_wt9011_imu_eco30_60mm_jaesung.h5`

| joint | kp [N m/rad] | kv [N m s/rad] | armature [kg m²] | frictionloss [N m] | effort [N m] |
|---|---:|---:|---:|---:|---:|
| thumb_0 | 8.75 | 0.799 | 3.68e-03 | 2.68e-05 | 0.0915 |
| thumb_1 | 2.56 | 0.00607 | 3.40e-06 | 1.80e-02 | 0.0967 |
| thumb_2 | 3.58 | 0.00358 | 3.93e-05 | 1.02e-02 | 0.183 |
| thumb_3 | 0.518 | 0.00151 | 2.01e-05 | 2.18e-03 | 0.512 |
| index_0 | 2.71 | 0.00297 | 1.11e-06 | 2.46e-02 | 0.185 |
| index_1 | 2.33 | 0.00895 | 1.21e-05 | 2.42e-02 | 0.126 |
| index_2 | 11.4 | 0.0224 | 5.32e-06 | 5.22e-05 | 0.566 |
| index_3 | 36.6 | 0.313 | 2.83e-04 | 8.80e-03 | 0.42 |
| middle_0 | 6.12 | 0.128 | 1.01e-05 | 8.76e-03 | 0.585 |
| middle_1 | 74.4 | 1.2 | 1.13e-04 | 2.55e-03 | 0.962 |
| middle_2 | 24.6 | 0.0803 | 3.02e-05 | 1.97e-04 | 0.0537 |
| middle_3 | 2.56 | 0.00752 | 9.60e-05 | 1.69e-02 | 0.104 |
| ring_0 | 23.8 | 0.627 | 1.38e-04 | 1.56e-04 | 0.345 |
| ring_1 | 3.87 | 0.00599 | 2.25e-05 | 5.25e-02 | 0.334 |
| ring_2 | 3.23 | 0.0193 | 9.64e-05 | 1.29e-05 | 0.547 |
| ring_3 | 2.42 | 0.0037 | 5.47e-05 | 2.69e-02 | 0.345 |

Command delay per finger: thumb **46 ms**, index **47 ms**, middle **41 ms**, ring **43 ms**

Joint-angle RMS error [deg], joints 0 / 1 / 2 / 3, identified model vs. *command delayed only* (median over 4 s pieces):

| finger | held-out pieces (training recordings) | command delayed only | other recordings | command delayed only |
|---|---|---|---|---|
| thumb | 1.41 / 0.64 / 0.53 / 0.45 | 1.66 / 0.64 / 0.56 / 0.48 | 1.78 / 1.48 / 0.59 / 0.47 | 2.96 / 1.46 / 0.61 / 0.45 |
| index | 0.65 / 1.24 / 0.83 / 0.60 | 0.79 / 1.27 / 0.85 / 0.64 | 0.69 / 1.32 / 0.79 / 0.54 | 0.80 / 1.39 / 0.80 / 0.58 |
| middle | 1.43 / 1.43 / 0.62 / 0.75 | 1.62 / 1.57 / 0.72 / 1.05 | 2.10 / 1.69 / 0.56 / 0.82 | 2.43 / 1.75 / 0.74 / 1.03 |
| ring | 1.73 / 1.11 / 0.59 / 0.68 | 2.20 / 1.36 / 0.61 / 0.83 | 2.21 / 0.96 / 0.56 / 0.64 | 2.36 / 1.33 / 0.63 / 1.00 |

Joint limits widened to the measured range (p0.1–p99.9 + 2°):

| joint | URDF before [deg] | now [deg] |
|---|---|---|
| thumb_1 | -90.0 … 90.0 | -95.67 … 90.0 |
| thumb_2 | 0.0 … 90.0 | 0.0 … 90.42 |
| index_0 | -15.0 … 15.0 | -24.24 … 18.98 |
| index_1 | 0.0 … 90.0 | -4.04 … 90.0 |
| index_2 | 0.0 … 90.0 | -3.03 … 92.46 |
| index_3 | 0.0 … 90.0 | -43.11 … 90.0 |
| middle_0 | -15.0 … 15.0 | -19.42 … 26.28 |
| middle_1 | 0.0 … 90.0 | -10.48 … 90.0 |
| middle_2 | 0.0 … 90.0 | -2.44 … 92.26 |
| middle_3 | 0.0 … 90.0 | -29.36 … 90.0 |
| ring_0 | -15.0 … 15.0 | -21.38 … 24.08 |
| ring_1 | 0.0 … 90.0 | -2.33 … 90.0 |
| ring_2 | 0.0 … 90.0 | 0.0 … 92.81 |
| ring_3 | 0.0 … 90.0 | -37.55 … 90.0 |

### Paxini fingertip hand — `kistar_hand_right_paxini*.xml` (RSS recordings, 2026-11-26/27)

Training recordings: `07_RSS_exp_20261126_034204_t1_free_armhand_cube_jaesung.h5`, `07_RSS_exp_20261127_023714_t1_free_armhand_cube_jaesung.h5`  
Other recordings (validation only): `07_RSS_exp_20261127_033737_t3_rot_hand_cyl_jaesung.h5`, `07_RSS_exp_20261127_035558_t6_trans_hand_cube_jaesung.h5`, `07_RSS_exp_20261126_043358_t3_rot_hand_cyl_jaesung.h5`

| joint | kp [N m/rad] | kv [N m s/rad] | armature [kg m²] | frictionloss [N m] | effort [N m] |
|---|---:|---:|---:|---:|---:|
| thumb_0 | 0.478 | 1.24 | 1.00e-05 | 1.31e-03 | 0.323 |
| thumb_1 | 7.11 | 0.145 | 2.33e-05 | 1.49e-03 | 0.174 |
| thumb_2 | 19.1 | 0.178 | 2.30e-05 | 1.02e-04 | 0.213 |
| thumb_3 | 5.52 | 0.00988 | 2.54e-06 | 1.92e-04 | 0.142 |
| index_0 | 6.06 | 0.125 | 2.63e-05 | 7.01e-02 | 0.206 |
| index_1 | 20.3 | 0.395 | 5.80e-05 | 3.55e-02 | 0.358 |
| index_2 | 22.3 | 0.29 | 2.63e-04 | 5.01e-02 | 0.0878 |
| index_3 | 1.72 | 0.0311 | 2.29e-05 | 2.78e-05 | 0.0939 |
| middle_0 | 0.349 | 1.95 | 9.17e-05 | 1.83e-02 | 0.449 |
| middle_1 | 15.9 | 0.736 | 4.59e-04 | 2.07e-04 | 0.466 |
| middle_2 | 0.724 | 0.0136 | 1.65e-04 | 4.92e-05 | 0.183 |
| middle_3 | 2.35 | 0.0763 | 4.17e-05 | 2.57e-04 | 0.448 |
| ring_0 | 0.329 | 1.91 | 9.00e-05 | 2.06e-02 | 0.461 |
| ring_1 | 3.55 | 0.119 | 8.85e-04 | 1.96e-05 | 0.261 |
| ring_2 | 16.8 | 0.0172 | 2.94e-06 | 2.31e-04 | 0.162 |
| ring_3 | 21 | 0.0656 | 1.30e-05 | 1.74e-04 | 0.429 |

Command delay per finger: thumb **48 ms**, index **36 ms**, middle **33 ms**, ring **45 ms**

Joint-angle RMS error [deg], joints 0 / 1 / 2 / 3, identified model vs. *command delayed only* (median over 4 s pieces):

| finger | held-out pieces (training recordings) | command delayed only | other recordings | command delayed only |
|---|---|---|---|---|
| thumb | 2.25 / 1.84 / 0.70 / 0.44 | 1.90 / 1.92 / 0.71 / 0.44 | 1.56 / 2.42 / 0.39 / 0.35 | 3.48 / 2.48 / 0.41 / 0.35 |
| index | 0.67 / 1.31 / 0.74 / 0.50 | 0.73 / 1.33 / 1.02 / 0.77 | 0.57 / 1.29 / 0.67 / 0.43 | 0.59 / 1.41 / 0.78 / 0.54 |
| middle | 1.42 / 1.16 / 1.07 / 1.52 | 3.22 / 1.27 / 1.49 / 2.02 | 3.12 / 1.02 / 0.88 / 0.66 | 2.29 / 1.48 / 1.09 / 1.32 |
| ring | 2.11 / 1.24 / 0.79 / 0.51 | 3.25 / 1.29 / 0.84 / 0.58 | 2.72 / 1.12 / 0.68 / 0.38 | 2.34 / 1.00 / 0.81 / 0.50 |

Joint limits widened to the measured range (p0.1–p99.9 + 2°):

| joint | URDF before [deg] | now [deg] |
|---|---|---|
| thumb_1 | -90.0 … 90.0 | -91.91 … 90.0 |
| index_0 | -15.0 … 15.0 | -24.57 … 22.9 |
| index_1 | 0.0 … 90.0 | -0.29 … 90.0 |
| index_2 | 0.0 … 90.0 | -3.45 … 91.1 |
| index_3 | 0.0 … 90.0 | -47.18 … 90.0 |
| middle_0 | -15.0 … 15.0 | -15.0 … 23.29 |
| middle_1 | 0.0 … 90.0 | -3.52 … 90.0 |
| middle_2 | 0.0 … 90.0 | -2.29 … 90.81 |
| middle_3 | 0.0 … 90.0 | -39.32 … 90.0 |
| ring_0 | -15.0 … 15.0 | -18.48 … 19.07 |
| ring_1 | 0.0 … 90.0 | -1.37 … 90.0 |
| ring_2 | 0.0 … 90.0 | -1.32 … 90.22 |
| ring_3 | 0.0 … 90.0 | -38.58 … 90.0 |

## Using the values

* **MuJoCo**: the right-hand `.xml` files already carry the values (`kp`, `kv`, `forcerange` on the actuators; `armature`, `frictionloss`, `actuatorfrcrange` on the joints). Apply the per-finger **delay** yourself (buffer the target by that many seconds). Contacts are disabled in these preview files; enable them for manipulation.
  Keep the `implicitfast` integrator; time steps up to 2 ms were stable in step tests, explicit Euler at 2 ms chatters. The fit used 1 ms.
* **Send smooth targets.** The recordings contain only smooth glove/policy commands. A full-range target jump makes the light finger joints reach >100 rad/s in simulation, while the real hand never exceeded about 13 rad/s (750 deg/s; 99th percentile 0.7–7 rad/s per joint). Rate-limit targets as the real controller inputs are, or add a joint velocity limit in your simulator.
* **URDF users (Isaac, etc.)**: `<dynamics friction>` = frictionloss, `<limit effort>` = force limit, `damping="0"` (viscous damping lives in the servo `kv`). `kp`, `kv`, `armature` and the delay are in the comment above each joint and in `sysid/servo_right_*.json`; use them as drive stiffness / damping / armature.
* **Domain randomisation**: around these values, e.g. kp, kv ×0.5–2, friction and armature ×0.5–2, delay ±20 ms.

## Not modelled / open points

* **Backlash** (0.4–2.5° per joint from the 2026-12-01 RSS analysis) is not modelled; free-space data cannot tell it apart from friction. A two-stage joint (motor side + ±play) works in MuJoCo but needs loaded data to identify.
* **Non-backdrivable gearing (1:620)**: in simulation an external torque above `effort` back-drives the joint; the real hand does not. Contact-loaded data is needed.
* **Velocity saturation** is not identified (see *Send smooth targets*).
* **Motor current** is not used in the fit: its unit/torque constant is unknown. On the silicone/1-DoF hand the simulated actuator force does follow the measured current on several joints (correlation −0.66 to −0.89, opposite sign convention), which supports the contact-free selection; on the Paxini hand it does not.
* **Joint zero offsets**: some joints sit 1–4° from their command at rest (e.g. middle abduction −4°); not modelled. Whether the −45° distal-joint angles are real hyperextension or an encoder zero offset is not verified.
* Gravity was off during the fit (recordings move the arm); fingertip masses are CAD values (Paxini cap assumed 7.19 g).

## Reproduce

```bash
python tools/fix_inertia.py robots/hands/kistar_hand/kistar_hand_right.urdf -o robots/hands/kistar_hand/kistar_hand_right.urdf
python tools/sysid_servo.py --hand rss --mjcf robots/hands/kistar_hand/kistar_hand_right_paxini.xml --train <t1_free h5 ...> --test <h5 ...> --out robots/hands/kistar_hand/sysid/servo_right_paxini.json
python tools/sysid_servo.py --hand nmi --mjcf robots/hands/kistar_hand/kistar_hand_right.xml --train <h5 ...> --test <h5 ...> --out robots/hands/kistar_hand/sysid/servo_right_tactile.json
python tools/apply_servo_to_urdf.py <urdf> robots/hands/kistar_hand/sysid/servo_right_<hand>.json -o <urdf>
python tools/widen_limits_from_data.py <urdf> --hand <rss|nmi> --data <h5 ...> --json robots/hands/kistar_hand/sysid/joint_range_right_<hand>.json -o <urdf>
python tools/urdf_to_mjcf_hand.py <urdf> -o <xml> --servo robots/hands/kistar_hand/sysid/servo_right_<hand>.json
```
The recordings are KIST lab data (not in this repository).
