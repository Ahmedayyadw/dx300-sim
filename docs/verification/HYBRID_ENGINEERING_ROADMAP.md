# Conditional hybrid and fault studies

**Blocked by the conventional baseline.** Require a feasible tracked cycle, pump and relief dynamics, measured engine maps including idle and auxiliaries, independent checking and uncertainty bounds. Preserve the 18 s reference even when infeasible. Separate any retimed feasible case. A mechanical negative-work interval provides an opportunity bound only.

| Comparator | Additional states and constraints | Required evidence |
|---|---|---|
| Conventional diesel | Engine inertia, torque reserve, speed regulation, auxiliary demand, fuel mass | Shaft and pump power, independent fuel data by load and speed |
| Accumulator | Gas volume, state pressure, precharge, heat exchange, valve losses | Pressure-volume cycle and thermal hysteresis |
| Electric swing | Rotor, converter, brake blending and rejected energy | Braking torque, stopping accuracy, measured conversion maps |
| Battery pump assist | DC bus, motor speed, battery current, temperature and available capacity | Bidirectional limits and pump coupling |
| Parallel diesel-electric | Shared shaft speeds, clutch mode, assist torque, engine transients | Coupling losses and mode transitions |
| Combined recovery | All paths with explicit dispatch and fallback | End-to-end closure without counting internal transfers twice |

The proposed 55 kW continuous, 75 kW peak, 30.72 kWh and 614.4 V values are unverified sizing candidates. Size against measured peak duration, RMS heating, energy swing, current limits, DC voltage, cooling and aged capacity. Match useful output, initial storage, thermal state and duty. Require charge sustaining operation and equivalent terminal battery energy, accumulator state and rotating kinetic energy under preregistered tolerances. Reject energy borrowing. Report fuel mass independently of model-derived equivalent energy.

Across any boundary, conservation requires input minus exported work and heat to equal stored-energy change. Count internal losses as heat generation or as heat leaving a component, never twice. Integrate battery charge by current using measured capacity and sign convention, then compare energy from integrated voltage times current against stored-energy change and heating. Exercise full storage, empty storage, thermal derating, saturation, zero demand and braking. Require stable safe fallback in simulation before optimizing a supervisory policy.

## Diagnostic evidence

Compare physics residuals against statistical and ML baselines. Inject leakage through pressure-dependent flow, wear through volumetric loss, sticking through spool dynamics, seal changes through friction and aeration through effective compliance. Bias and drift belong in measurement paths. Require matching downstream pressure, heat, motion or flow effects. Freeze adaptation during fault scoring to prevent parameter fitting from hiding a fault.

Split by machine, experiment, complete cycle, condition and seed before windowing. Fit preprocessing only on training data. Freeze thresholds on validation data and evaluate unseen healthy payloads, soils, speed, temperature and noise, then isolated and simultaneous faults. Report precision, recall, confusion matrix, false alarms per healthy hour, event latency, undetected events and isolation errors with uncertainty by independent run. Historical synthetic waveform studies do not demonstrate physical diagnosis. Fleet transfer, autonomous assistance and commercialization remain separate feasibility studies pending cross-machine evidence, site approval and measured costs.
