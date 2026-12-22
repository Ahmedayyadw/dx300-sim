# J1 controller comparison (PD, LQR, ADRC)

Code: `dx300sim/j1_controllers.py`, hook `controller=` in `tools/j1_retime.simulate_cycle`,
gains `configs/j1_controllers.yaml`, cycle `configs/j1_ctrl_cycle.yaml`,
primary set `tools/j1_ctrl_primary.sh` (run on the frozen cycle).

- Driven joints: swing, boom, arm, outside the dig. The dig and the bucket use the common actuator loop.
  With direct torque and no payload feedforward, the bucket left its cylinder stroke (clay, ADRC).
- No payload feedforward: the steady payload error of PD and LQR is a result.
- Fairness rule: equal nominal -3 dB bandwidth per joint for the three laws.
- Per-joint LQR on a double-integrator joint model is a PD law with LQR-chosen gains, so near-identical PD/LQR results are expected.
- Gains were screened once on the no-soil cycle with all four joints driven (commit `35a8ea9`) and
  not retuned after the bucket change or on soil results. The selection rule was fixed after seeing
  the no-soil screen: best common rung, then one rung higher joint by joint (bucket, arm, boom, swing).
  The arm value (5.745 rad/s) was limited by the arm-bucket combination, so it may be conservative now.
