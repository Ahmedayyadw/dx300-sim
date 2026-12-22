# Arm pin distance: 2.97 m vs 3.10 m

B3 is the boom-arm pin, C4 the arm-bucket pin. Checked at 60b07ca. Geometry only, no simulation was rerun.

## Where each number comes from

| Number | Source | Status |
|---|---|---|
| 3.10 m | `dx300sim/flex8dof.py:31` `p['L']`; the front it belongs to is named at `flex8dof.py:23-24` (6.245 m boom / 3.1 m arm) | DX300 standard arm; `docs/engineering_review.md:43` records it as a manufacturer dimension |
| 2.970 m | B3, C4 in `dx300sim/flex8dof.py:61-65`; same values in `dx300sim/flex8dof_pins.py:28-33`; remark at `flex8dof.py:57-59` | Design A: MathWorks default arm/bucket pins, ESTIMATED |
| 3.100 m | B3, C4 in sheet `DX300 v3` of `Excavator_Pin_Locations_global.xlsx` | Design A end group moved along the arm axis; not measured |

## Which model uses which

| Quantity | Python 8-DOF plant | Simscape replay (v3) |
|---|---|---|
| Arm length in rigid-body dynamics (M, h, G, tip, soil Jacobian) | 3.10 | 3.10 |
| Arm cylinder geometry (B2, B3, C1) | same in A and v3 | same |
| Bucket cylinder and linkage (C2, C3, C4, E1, D1) | Design A, 2.970 | v3, 3.100 |
| Pin-force routine (`flex8dof_pins.py`) | Design A, 2.970 | not used |
| Bucket pivot to cutting edge | 1.802 (`p['L'][2]`); the Design A D2 pin gives 1.972 | 1.802 |

So the Python plant is inconsistent with itself: links at 3.10 m, linkage pins at 2.97 m.
`tests/test_flex8dof_pins.py:39-41` accepts the resulting ~1 kN m residual on the arm.

## What v3 pins in Python would change

v3 is Design A with C3, C4, E1 and D1 shifted by (+0.0822, -0.1001) m, 0.130 m along B3-C4.
C2 does not move.

1. Arm cylinder: no change (length differs by less than 0.04 mm, rounding).
2. Arm and bucket angles and `p['L']`: no change.
3. Bucket cylinder length: about 0.129 m longer (2.240 to 2.369 m at the reference pose).
   `L4_closed` is derived from that pose, so the stroke position moves by less than 1 mm on the old sand cycle.
4. Bucket moment arm: v3 / A = 0.992 to 1.002 for bucket angles -95 to 20 deg,
   0.998 to 1.002 on the old sand cycle. Expect bucket force, pressure and flow to change by the same ratio.
5. Pin forces (`flex8dof_pins._P`): C3, C4, E1, D1 must change too (and D2); the arm residual should vanish
   (expected, not run).
6. Recorded numbers that depend on exact bucket geometry (`tools/j1_verify.py`, pin tests, L23 tools)
   would need to be rerun.

Labs 15 onwards must stay reproducible, so make v3 an opt-in setting, not a new default.

## For the cross-check

Joint torques are compared, so each side uses its own cylinder geometry only to turn force into torque.
The Python link torque does not depend on the pin choice except through the small effects above.

For the paper: state that the linkage pins are estimated (Design A) and differ from the 3.10 m link length.
