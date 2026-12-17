# WORKSTREAM 04 — SCIENTIFIC AND MATHEMATICAL VERIFICATION AUDIT

## 1. Executive Summary & Audited State

| Field | Value |
|---|---|
| **Workstream** | 04 — Scientific & Mathematical Verification (Independent Academic Review) |
| **Repository** | `/home/ahmed/ahmed/dx300-sim` |
| **Branch** | `codex/j1-corrections` |
| **Audited Commit SHA** | `70163d6b0795e60c3447e6c9f85862e2fd86018e` |
| **Prior Specialist Baseline** | `199421d` (+ 7 Codex commits `38d7373..70163d6` summarized in `docs/j1_resolution.md`) |
| **Verification Environment** | Python `.venv` (SymPy, NumPy, SciPy, Pandas) — read-only repo inspection; scripts run from scratch workspace |
| **Inaccessible External Evidence** | External Thesis Hub / Google Drive documents (`R01–R09`), local quarry/OEM archive `/home/ahmed/ahmed/SETUPO/`, and local Zotero PDF storage `/home/ahmed/Zotero/storage/`. All claims relying solely on these are classified as unverified external evidence (`E4`/`E5`). |

### Evidence Classification Taxonomy
- **E1 (Analytical / First-Principles Proof):** Independently derived from governing physical laws (Lagrange, Newton–Euler, bulk-modulus continuity, Coulomb–Mohr limit equilibrium, discrete-time control theory) using SymPy and verified numerically to machine precision.
- **E2 (Numerical / Model-to-Model Verification):** Verified by deterministic simulation or cross-implementation comparison (no physical measurement).
- **E3 (Primary OEM / Peer-Reviewed Evidence):** Grounded in traceable OEM shop manuals/brochures (with verified hashes in `docs/j1_sources.csv`) or verified peer-reviewed literature.
- **E4 (Provisional / Secondary / Estimated):** Relies on non-peer-reviewed preprints, sibling-machine transfers (DX300LC-5 vs DX300LCA), drawing pixel measurements, or engineering placeholders (`ESTIMATED` / `[CHECK]` / `PH`).
- **E5 (Contradicted / Unverified / Missing):** Contradicted by first-principles mathematics, physical balance laws, or primary sources; or unsupported due to missing/inaccessible evidence.

### Headline Verdict

The **4-link rigid-body Lagrangian core** (`dx300sim/flex8dof_dyn.py`, `matlab/flex8dof/{Mmat,Gvec,hvec}.m`), the **discrete LQR Riccati gain** (`LQRBoom`), the **discrete ADRC triple-pole ESO** (`observe()`), and the **steady shared-supply dimensional algebra** (`j1_hydraulics.py`) are **mathematically exact** under their stated idealizations (independently verified with SymPy to $\le 1.11 \times 10^{-15}$ relative error).

However, independent first-principles verification uncovered **two P0/P1 mathematical defects in the core physics models**, **three P1/P2 numerical-consistency and modeling defects**, and **severe bibliographic/manuscript hygiene failures**:

1. **[P0 — W04-01] Fundamental Earthmoving Equation (FEE) Missing Direct Adhesion Force Vector (`dx300sim/soil.py:82`, `dx300sim/bucket_soil.py:156`):** Independent SymPy derivation of McKyes (1985) 2D passive wedge equilibrium proves that `N_g, N_c, N_a, N_q, D` match McKyes's normal+frictional resultant $P$ identically — **which explains why $N_a = (1 - \cot\alpha\cot(\beta+\phi))/D < 0$ for $\alpha+\beta+\phi < 90^\circ$**, resolving open mystery `MECH-08`/`CHK-1`. Because $P$ excludes the tangential blade-soil adhesion force $C_a = c_a w d/\sin\alpha$, Newton's 3rd law requires total blade forces $H = P\sin(\alpha+\delta) + c_a w d \cot\alpha$ and $V = P\cos(\alpha+\delta) - c_a w d$. Both `soil.py` and `bucket_soil.py` omit $C_a$, causing clay horizontal draft errors up to **$-89.3\%$** at $\alpha=10^\circ$, vertical force sign reversal at $\alpha=75^\circ$, $-1.5\%$ draft / $-2.09\text{ kN}$ magnitude / $-7.45\text{ kN}$ vertical error along the Lab 24/25 clay trajectory, and unphysical `ValueError` failures on sticky low-cohesion clay.
2. **[P1 — W04-02] Rotational Moment Balance Violation in `forces()`/`pin_forces()` When `elastic_gradient=True` (`dx300sim/flex8dof.py:259-266,291-324`, `dx300sim/flex8dof_pins.py:131-157`):** Enabling the conservative stiffness-gradient term (`elastic_gradient=True`, active in `j1_cycle_env.py`) subtracts `sg = 0.5*(dK/dq)*(th-q)^2` from link torques in `dyn()`, yet `forces()` still maps unadjusted `s[1:] / arms` into cylinder forces. Independent link-by-link Euler moment checks (`M_ext - I_c phdd - M_gyro`) confirm `pin_forces()` satisfies moment balance to $0.02\text{ N m}$ when `elastic_gradient=False`, but **violates rotational equilibrium by the exact gradient torque** ($+1,481.7\text{ N m}$ bucket, $-287.6\text{ N m}$ arm, $-4,681.6\text{ N m}$ boom at a representative dynamic state).
3. **[P1 — W04-03] Non-Smooth & Inaccurate Numerical Differentiation in `stiffness_gradient()` (`dx300sim/flex8dof.py:143-160,246-250`):** `stiffness_gradient` applies a `1e-6 rad` central difference over the `0.05 deg` (`8.73e-4 rad`) piecewise-linear `cyl_tab` table, producing `±0.183%` jump discontinuities across every arm knot and up to **`13.91%` relative error** on bucket $dK_4/dq_4$ near $q_4 = -11.95^\circ$. Outside the table (or when pins change), `step=1e-6` nests identically inside `e=1e-6` of `arm_cyl`/`bucket_cyl` (`0.13%–0.22%` error), whereas MATLAB `dyn_flex.m:20` widened to `e=1e-5`. Furthermore, `elastic_gradient` remains `False` by default, leaving all historical Labs 15–26, B1, P1, and L28 non-conservative, and static initialization `th0 = q0 + K(q0)^{-1}G(q0)` omits `-sg` (leaving `-182.4 N m` empty / `-940.4 N m` loaded initial imbalance).
4. **[P1 — W04-04] Severe Manuscript–Code Divergence & Bibliographic Contamination (`paper/*.tex`, `paper/refs.bib`):** `paper/` remains frozen at Nov 14, 2026 (`260de24`, 1-DOF boom-only, `330 bar`, `1450 mm` stroke, `P_ref = 271.7 kW`, `1120 kg` bucket falsely tagged `OFFICIAL`), contradicting `70163d6`. `paper/refs.bib` contains **11 unrelated autonomous-vehicle/GLOSA/V2X entries and 1 unrelated 1975 rat morphine-pharmacology paper** (`anderson_maturation_1975`), exposes local `/home/ahmed/Zotero/storage/` paths, retains broken key `noauthor_dynamical_2017`, and omits foundational citations used in code (`McKyes 1985`, `Reece 1964`, `Blouin 2001`, `Gao 2003`, `Spong 1987`, `Hemami 1994`, `Luengo 1998`, `Shahna 2026`).
5. **[P2 — W04-05 to W04-14]** Physical idealization gaps (boom dual-cylinder `Vh` halving convention inflating stiffness `1.15x–1.95x`; omitted `1,080 kg` cylinder masses = `24%` of empty front mass; omitted axial roll inertia `I_par` = `54.8%` of bucket `Ic`; L23 structural rank deficiency `4/6` and full-Jacobian $\kappa = 198.3$; Lab 18 `I1` zero-sensitivity artifact; complete absence of global Uncertainty Quantification; outdated `docs/engineering_review.md` ESO/estimator equations; outward-motion sign flip in `bucket_soil.cutting_vector`).

---

## 2. Equation Verification Matrix

All independent symbolic derivations and numerical checks were executed in `.venv/bin/python` using SymPy, NumPy, and SciPy.

| Eq ID | Subsystem | Code / Paper Location | Governing Equation Audited | Independent Derivation Result | Dimensional Check | Status | Evid. |
|---|---|---|---|---|---|---|---|
| **EQ-01** | 4-Link Rigid-Body Dynamics | `dx300sim/flex8dof_dyn.py:14-148`, `matlab/flex8dof/{Mmat,Gvec,hvec}.m`, `gen_fastdyn.py:12-40` | $M(q)\ddot q + h(q,\dot q) + G(q) = \tau_{\text{link}} + [0, J^T F_{\text{ext}}]^T$ with $T_{\text{rot},i} = \frac{1}{2}I_{c,i}(\dot\phi_i^2 + \dot q_1^2\cos^2\phi_i)$ | Independently derived in SymPy from 3D Cartesian CoM $(X_i,Y_i,Z_i)$ and 3D slender-rod inertia $\mathrm{diag}(0, I_{c,i}, I_{c,i})$. Over 100 random states: max rel err $M$: `3.51e-16`, $G$: `3.33e-16`, $h$: `1.11e-15`. Symbolic passivity $\dot q^T(\frac{1}{2}\dot M\dot q - h) \equiv 0$ exact. | $[\text{kg}\,\text{m}^2][\text{rad}/\text{s}^2] = \text{N}\cdot\text{m}$; $[J^T F] = \text{m}\cdot\text{N} = \text{N}\cdot\text{m}$. Exact. | **Verified** (under slender-rod idealization; see Assumption Register for omitted $I_\parallel$ & cylinder masses) | **E1** |
| **EQ-02** | Compliant Actuator Dynamics | `dx300sim/flex8dof.py:236-268`, `matlab/flex8dof/dyn_flex.m:4-29`, `docs/engineering_review.md:30-32` | $J_a\ddot\theta = \tau_{\text{lim}} - \tau_{\text{loss}} - B\dot\theta - s$, $s = K(q)(\theta - q) + D(\dot\theta - \dot q)$ | Matches Euler–Lagrange on $\theta$ with Rayleigh dissipation $\mathcal{F} = \frac{1}{2}(\dot\theta-\dot q)^T D(\dot\theta-\dot q) + \frac{1}{2}\dot\theta^T B\dot\theta$. Optional `relief_cap` clips $s$ symmetrically on both sides, breaking conservation (correctly forbidden when `elastic_gradient=True`). | $\text{N}\cdot\text{m}$ all terms. Exact. | **Verified** (constitutive small-deflection approximation of oil chambers) | **E1** |
| **EQ-03** | Pose-Dependent Elastic Potential Gradient | `dx300sim/flex8dof.py:246-264`, `matlab/flex8dof/dyn_flex.m:16-23`, `tests/test_j1_energy_audit.py:57-62` | $V_{\text{el}} = \frac{1}{2}\sum_{i=0}^3 K_i(q_i)(\theta_i-q_i)^2 \implies -\frac{\partial V_{\text{el}}}{\partial q_j} = K_j(\theta_j-q_j) - \frac{1}{2}\frac{\partial K_j}{\partial q_j}(\theta_j-q_j)^2$ | Sign verified (`-0.5*dK*(th-q)^2` on link RHS). Verified zero off-diagonal coupling: $K_0$ constant, $K_1(q_2)$, $K_2(q_3)$, $K_3(q_4)$ depend only on own relative joint angle. **Defects:** (1) `stiffness_gradient` FD on `0.05 deg` linear `cyl_tab` has `±0.183%` knot jumps (arm) and `13.91%` rel err (bucket at $-11.95^\circ$); (2) nested `1e-6` FD on fallback gives `0.13%–0.22%` error; (3) `elastic_gradient=False` default in all historical labs; (4) `th0` init ignores `-sg` (`-182` to `-940 N m` residual). | $[\text{N}\cdot\text{m}/\text{rad}^2][\text{rad}^2] = \text{N}\cdot\text{m}$. Exact. | **Partially Supported / Defective Implementation** (W04-02, W04-03) | **E1** |
| **EQ-04** | Hydraulic Oil-Spring Stiffness | `dx300sim/flex8dof.py:37-40,170-183`, `matlab/flex8dof/kvec.m:8-27`, `docs/engineering_review.md:75` | $K_i = \beta a_i^2 \left(\frac{A_i^2}{A_i x_i + V_h} + \frac{B_i^2}{B_i(S_i-x_i) + V_h}\right)$, $K_0 = \frac{2\beta D_m^2}{V_m} i_g^2$ | Derived from linearized continuity $dp_A = -\beta(A\,dx)/V_A$, $dp_B = +\beta(B\,dx)/V_B \implies dF = (A\,dp_A - B\,dp_B) = -\beta(A^2/V_A + B^2/V_B)\,dx$, mapped by $a = d\ell/dq \implies K = a^2 dF/dx$. **Defect:** Boom pair uses equivalent $A_{\text{pair}}=2A_1, B_{\text{pair}}=2B_1$ with single $V_h=0.003\text{ m}^3$ (implying $0.0015\text{ m}^3$ per cylinder, inflating boom $K_1$ by `1.145x` at mid-stroke to `1.951x` at $x=0$ vs $0.003\text{ m}^3$/cyl). | $[\text{Pa}][\text{m}^2/\text{rad}^2][\text{m}^4/\text{m}^3] = \text{N}\cdot\text{m}/\text{rad}$. Exact. | **Verified Formula / Ambiguous Boom $V_h$** (W04-06) | **E1** |
| **EQ-05** | Shared Supply Power & Flow Dispatch | `dx300sim/j1_hydraulics.py:5-81` | $P_{\text{kW}} = \frac{\sum p_{\text{bar}} Q_{\text{L/min}}}{600\,\eta}$, $p_{\text{bar}} = \frac{0.6\,P_{\text{W}}}{Q_{\text{L/min}}}$, $P_{\text{ref}} = Q_{\max} p_{\text{relief}}$ | Derived from $1\text{ bar}\cdot 1\text{ L/min} = 10^5\text{ Pa}\cdot \frac{10^{-3}}{60}\text{ m}^3/\text{s} = \frac{10}{6}\text{ W} = \frac{1}{600}\text{ kW}$. Matches code to `0.0` (`< 1e-16`). `POWER_REFERENCE_W = 266.447 kW` (at 323.62 bar) = `1.81x` LCA net engine power (`147 kW`); independent-branch pressure dispatch omits load-sensing highest-pressure throttling losses. | Exact SI–hydraulic conversions. | **Verified Algebra / Optimistic Bound** | **E1** |
| **EQ-06** | FEE Soil Cutting Equations (McKyes 1985) | `dx300sim/soil.py:51-82`, `dx300sim/bucket_soil.py:44-46,89-99,156`, `docs/engineering_review.md:142-158` | $P = w(\rho g d^2 N_\gamma + c d N_c + c_a d N_a + q d N_q)$; $H = P\sin(\alpha+\delta)$, $V = P\cos(\alpha+\delta)$ | **CONTRADICTED FOR $c_a > 0$ (W04-01).** SymPy FBD of 2D soil wedge confirms $N_\gamma, N_c, N_a, N_q, D$ match normal+frictional resultant $P$ identically (`diff == 0`), where $N_a = (1-\cot\alpha\cot(\beta+\phi))/D = -\cos(\alpha+\beta+\phi)/[\sin\alpha\sin(\alpha+\beta+\delta+\phi)]$ can be negative. **HOWEVER**, total blade force MUST include tangential adhesion $C_a$: $H_{\text{tot}} = P\sin(\alpha+\delta) + c_a w d \cot\alpha$ (adhesion coeff $\frac{\cos\delta\sin(\beta+\phi)}{\sin\alpha\sin(\alpha+\beta+\delta+\phi)} > 0$ always) and $V_{\text{tot}} = P\cos(\alpha+\delta) - c_a w d$. Code omits $C_a$ in `H, V` (up to **$-89.3\%$** error at $\alpha=10^\circ$). | $P, H, V$ in $[\text{N}]$; $N_\gamma, N_c, N_a, N_q, D$ dimensionless. Exact. | **CONTRADICTED** (Missing $C_a$ vector in $H, V$; W04-01) | **E5** |
| **EQ-07** | Boom Cylinder Kinematics | `dx300sim/flex8dof.py:97-104`, `dx300sim/boom_geometry.py:26-58`, `matlab/flex8dof/kvec.m:30-34` | $L(\theta) = \|R(\theta-\theta_{\text{ref}})C_{\text{ref}} - B\|$, $a(\theta) = \frac{dL}{d\theta} = \frac{B_x C_y - B_y C_x}{L}$ | Cross-checked closed-form `boom_cyl` against `boom_geometry.cylinder_length` and `moment_arm` across $[-45^\circ, 60^\circ]$: max $|\Delta L| = 8.88\times 10^{-16}\text{ m}$, max $|\Delta a| = 3.33\times 10^{-16}\text{ m/rad}$. | $L\ [\text{m}]$, $a\ [\text{m/rad}]$. Exact. | **Verified** | **E1** |
| **EQ-08** | Pin Reaction Force Balance | `dx300sim/flex8dof_pins.py:131-157`, `dx300sim/flex8dof.py:291-324` | $m_i(a_i - g) = \sum F_{\text{pins},i} + F_{\text{ext},i}$; $F_{\text{cyl}} = s_{1:3}/a$ | Translational Newton balance verified. **Rotational Euler moment check** ($\sum M_{\text{CoM}} = I_c \ddot\phi + I_c\dot q_1^2\sin\phi\cos\phi$): residual is `0.015–0.038 N m` (`elastic_gradient=False`), but **violates balance by exact `sg`** (`+1,481.7`, `-287.6`, `-4,681.6 N m`) when `elastic_gradient=True` because `forces()` uses `s/a` instead of `(s-sg)/a` (W04-02). | $[\text{N}]$ and $[\text{N}\cdot\text{m}]$. Exact. | **Contradicted under `elastic_gradient=True`** (W04-02) | **E1 / E5** |
| **EQ-09** | Economical PD & Online Payload Estimator | `dx300sim/flex8dof_ctrl.py:63-110`, `paper/sec5_method.tex:76-78` | $\tau_2 = K_{\text{ref}}(K_p e - K_d \dot q_2) + G_2(q, \hat m)$; $\hat m_{\text{raw}} = \frac{\tau_{\text{meas}} - M_{22}(\hat m)\frac{\Delta \dot q_2}{\Delta t} - G_2(0)}{\partial G_2/\partial m}$ | Dimensionally exact (`kg`). However, neglects inertial coupling $M_{23}\ddot q_3 + M_{24}\ddot q_4 + h_2$ (`1 rad/s²` arm accel biases $\hat m$ by `+666.9 kg`; bucket accel by `-72.9 kg`), stiffness gradient, and uses 1-step backward difference of $\dot q_2$. `docs/engineering_review.md:124-126` is stale vs `70163d6`. | $[\text{N}\cdot\text{m}] / [\text{N}\cdot\text{m/kg}] = \text{kg}$. Exact. | **Verified Algebra / Biased under Coupling** | **E1** |
| **EQ-10** | Discrete LQR Boom Controller | `dx300sim/flex8dof_ctrl.py:112-135`, `dx300sim/flex8dof_cycle.py:278-292` | $x_{k+1} = \begin{bmatrix}1 & \Delta t\\0 & 1\end{bmatrix}x_k + b_0\begin{bmatrix}\Delta t^2/2\\ \Delta t\end{bmatrix}u_k$, $b_0 = K_{\text{ref}}/J_b$, DARE $(Q,R)$ | Independently solved DARE by 5,000 Riccati iterations: $K = [1.527536, 1.276277]$ matches `LQRBoom.K` to `1.33e-15`. Nominal poles `[0.8964, 0.8677]`. **Caveat:** True $M_{22}$ varies `4.61x` across workspace (`87.6k–403.3k kg m²`), so actual $b_0 \in [2.22, 10.21]\text{ rad/s}^2$ vs design `3.59`. No closed-loop stability proof for saturated flexible plant. | $u$ dimensionless; $K_0\ [\text{rad}^{-1}]$, $K_1\ [\text{s/rad}]$. Exact. | **Verified Nominal Design / Unproven Nonlinear Stability** | **E1** |
| **EQ-11** | Linear ADRC & Discrete ESO | `dx300sim/flex8dof_ctrl.py:39-45,138-172`, `dx300sim/flex8dof_cycle.py:295-325` | $\hat z_{k|k-1} = \Phi \hat z_{k-1} + \Gamma b_0 u_{k-1}$; $\hat z_k = \hat z_{k|k-1} + L(y_k - C\hat z_{k|k-1})$, $L = [1-(1-d)^3,\, \frac{3}{2}d^2(2-d)/\Delta t,\, d^3/\Delta t^2]^T$, $d = 1-e^{-\omega_o\Delta t}$ | Independently proved in SymPy: $\det(\lambda I - (I - LC)\Phi) \equiv (\lambda - e^{-\omega_o \Delta t})^3$ identically! Exact steady-state rejection of constant disturbance $f$. `applied()` feeds post-relief average torque into `u_prev`. Nominal ZOH poles (`wc=1.7`): `[0.9308, 0.8956]`. **Minor risk:** `CycleADRC` retains stale `self.z` if a `stiff_boom` segment ever occurs after a controlled segment. | $z_1\ [\text{rad}]$, $z_2\ [\text{rad/s}]$, $z_3\ [\text{rad/s}^2]$; $L_1[1]$, $L_2[\text{s}^{-1}]$, $L_3[\text{s}^{-2}]$. Exact. | **Verified** (`docs/engineering_review.md:118-126` obsolete vs code) | **E1** |
| **EQ-12** | Pump Proxy & Cycle Energy Accounting | `dx300sim/flex8dof_pump.py:15-40`, `dx300sim/flex8dof_cycle.py:226-265`, `dx300sim/j1_cycle_env.py:126-129` | $W_{\text{pos}} = \int \max(\tau\dot q, 0)\,dt$, $V = \int A(v)|v|\,dt$; Cycle $E_{\text{drive}} = \int \max(\tau_i \dot\theta_i, 0)\,dt$ | Dimensional units exact (`J`, `kJ`, `m³`). Phase trapezoid partition in `phase_summary` exact for linear interpolation between samples. **Methodological gap:** `flex8dof_pump.py` uses link-side `s[1]*qd[1]` at 50 ms stride with uncalibrated `dp_valve=20 bar, eta=0.85` (understates Simscape by `13.8%` up / `54.9%` down in Lab 09b2), whereas `j1_cycle_env` uses pre-loss actuator `tau*thd` at 5 ms fine grid. | $[\text{N}\cdot\text{m}][\text{rad/s}][\text{s}] = \text{J}$. Exact. | **Verified Algebra / Uncalibrated Physical Proxy** | **E1 / E4** |
| **EQ-13** | Boom-Only Paper Equations | `paper/sec4_system_model.tex:28-50`, `paper/sec5_method.tex:9-24,76-78` | $J\ddot\theta = \tau_{\text{cyl}} - \tau_g(\theta) - \tau_f(\theta,\dot\theta)$, $\tau_g = g[m_b L_c \cos\theta + \sum m_i(x_i\cos\theta - y_i\sin\theta)]$ | Internally consistent with frozen commit `260de24` (`Q/A_cap = 0.2674 m/s`, `Q/A_ann = 0.4957 m/s`, moment arm `0.506–0.900 m`, torque up `514.5–913.9 kN m` at 330 bar). **Diverged from `70163d6`**: uses `330 bar` (not `323.62 bar`), `1450 mm` stroke (not `1440 mm`), `P_ref = 271.7 kW` (not `266.45 kW`), 1-DOF rigid boom (not 8-DOF flex), and tags `1120 kg` bucket as `OFFICIAL`. | Exact SI. | **Contradicted by Current Codebase `70163d6`** (W04-04) | **E2 / E5** |

---

## 3. Assumption Register

| ID | Subsystem | Modeling Assumption / Simplification | Code / Doc Reference | Validity Domain | Failure Mode / Quantitative Impact |
|---|---|---|---|---|---|
| **ASM-01** | Rigid-Body Inertia | Links modeled as 1D slender rods: $I_{\parallel,i} = 0$, $I_{\perp,i} = \frac{1}{12}m_i L_i^2$ about shifted CoM $l_{c,i} \neq L_i/2$; payload increases $m_3$ and $I_{c,3}$ at fixed $l_{c,3} = 0.70\text{ m}$ | `dx300sim/flex8dof.py:30-31`, `gen_fastdyn.py:28` | Planar slow motion without high-rate swing or wide-bucket roll | Omitted bucket axial roll inertia $I_\parallel \approx \frac{1}{12}m_3 w^2 = 505.1\text{ kg m}^2$ (full) is **`54.8%`** of modeled $I_{c,3} = 921.7\text{ kg m}^2$. Fixed $l_{c,3}$ shifts CoM error when bucket fills. |
| **ASM-02** | Front Mass Ledger | Hydraulic cylinder assemblies (`2×260` boom + `340` arm + `220` bucket = `1,080 kg`, SM SP002026 p.14) omitted from 8-DOF link masses (`2,330 + 1,050 + 1,120 = 4,500 kg`) | `dx300sim/flex8dof.py:31`, `docs/j1_parameters.csv:52-53` | Comparative controller studies on fixed surrogate | Omitted cylinder mass is **`24.0%`** of empty front structural mass; understates gravity torques, inertia, and pin reactions (whereas 1-DOF `paper/sec4_system_model.tex` Table 1 included `340 kg` arm-pin + cylinder masses). |
| **ASM-03** | Base & Structural Rigidity | Fixed rigid undercarriage, zero track/soil compliance, rigid boom/arm/bucket structures, zero pin clearances, planar in-plane loads only | `dx300sim/flex8dof.py`, `dx300sim/flex8dof_pins.py` | Nominal kinematic/dynamic surrogate | Cannot predict tipping stability, undercarriage pitch/roll, structural bending modes, or bearing stress/fatigue margins. |
| **ASM-04** | Oil-Spring Linearization | Compressible hydraulic chambers replaced by single scalar joint spring $V_{\text{el}} = \frac{1}{2}K(q)(\theta-q)^2$ with constant $\beta = 1.5\text{ GPa}$, dead volume $V_h = 0.003\text{ m}^3$, no chamber pressure states, no cavitation, no thermal/air-entrainment dependence | `dx300sim/flex8dof.py:24,170-183` | Small oil deflections without cavitation, overrunning relief, or entrained air | Effective $\beta$ with 0.5–1% entrained air drops from `1.5 GPa` to `0.5–1.0 GPa` (shifting modes by 20–40%). Fails on lowering cavitation (Lab 10c: `9.5%` slower / `11.8°` error vs Simscape). Single $V_h$ for 2 boom cylinders halves per-cylinder dead volume (`1.15x–1.95x` stiffness inflation). |
| **ASM-05** | Static Relief & Throttle Losses | Command torque clipped algebraically at static relief (`323.62 bar` implement / `275` or `269.68 bar` swing); no relief valve dynamics, crack-to-full-flow override, discharge work, or heat; only boom has friction (`Fc=1900 N, cv=2500 N s/m`) and flow limit; arm/bucket/swing have zero cylinder friction and zero individual flow limits | `dx300sim/flex8dof.py:48-54,186-225` | Quasi-steady motions within flow envelope | Uncapped oil spring exceeds relief on `42 PD / 157 LQR / 42 ADRC` moves (down to `-338.02 bar`). Zero friction/flow limits on arm, bucket, swing bias full-cycle energy and tracking comparisons. |
| **ASM-06** | Shared Pump Allocation | `j1_hydraulics.supply_state` pools positive inlet flows with independent branch pressures and proportional derating; no pump swashplate dynamics, load-sensing highest-pressure compensator throttling loss, or engine droop | `dx300sim/j1_hydraulics.py:11-81` | Steady-state feasibility lower bound | Optimistically underestimates pump power when low-pressure and high-pressure branches run simultaneously (e.g., overlapped lift+swing in Lab 24), where real load-sensing valves throttle the lower-pressure branch across the pressure difference. |
| **ASM-07** | Machine-Generation Mixing | Model mixes DX300LCA (`6.245 m` boom, `3.10 m` arm, `1440 mm` boom stroke, `330 kgf/cm²`), DX300LC-5 (`r0=0.120, z0=1.85 m`, joint limits, `1120 kg` bucket, `2.010 m` closed length), and MathWorks Design-A arm/bucket pins (`2.970 m` arm chord in Design-A vs `3.10 m` link model) | `dx300sim/flex8dof.py:21-68`, `docs/j1_parameters.csv` | Self-consistent research surrogate only | Connected stroke branch fails LCA working-range screen: $A (+2.24\%)$, $B (+2.62\%)$, $C (+3.38\%)$, and folded minimum reach $L = 2.576\text{ m}$ vs $0.625\text{ m}$ manual (`+312.2%`). |
| **ASM-08** | FEE Soil Cutting & Bucket Contact | 2D flat-blade passive failure wedge; rake angle $\alpha$ taken from `C4 -> tooth` chord (not bucket floor/lip plane); horizontal ground surface without terrain excavation/removal; swept volume $dV = w d \max(v\cdot \hat v_{\text{ref}}, 0)\,dt$; constant `SIGMA_PEN_PA` & `TEETH_AREA_M2 = 0.0075 m²`; held piecewise-constant over `dt` | `dx300sim/soil.py`, `dx300sim/bucket_soil.py` | Monotone inward level cuts in homogeneous soil (once $C_a$ bug fixed) | Real backhoe bucket floor differs by ~25°–40° from `C4->tooth` chord; omits 3D side-wall shear, soil mounding/surcharge growth, and terrain depletion; `cutting_vector` flips normal sign if `u_r > 0`; `50 -> 25 ms` hold period shifts contact peaks by up to `18.49%` (Lab 28). |
| **ASM-09** | Controller Linearization & Observability | LQR and ADRC design models assume fixed rigid 1-DOF double integrator at full-payload `q0` (`J_b = 249,134 kg m²`); CyclePD/LQR/ADRC in L21–26 (non-nominal mode) assume exact known segment payload; `j1_cycle_env` assumes zero-noise full link state `[q, qd]` | `dx300sim/flex8dof_ctrl.py:112-172`, `dx300sim/j1_cycle_env.py:50-53` | Small perturbations near design pose | True $M_{22}$ spans `87.6k–403.3k kg m²` (`4.61x`); coupled 8-DOF undamped modes lie at `27–115 Hz` (locked-actuator modes `1.4–27.1 Hz`); discrete `20 Hz` sampling (`dt=0.05 s`) aliases/undersamples bucket/actuator modes. |

---

## 4. Citation & Evidence Audit

Every citation in `paper/refs.bib`, `paper/*.tex`, `CITATION.cff`, `docs/j1_sources.csv`, `docs/j1_evidence.md`, and `dx300sim/` docstrings was audited.

### 4.1 Critical Contamination & Metadata Defects in `paper/refs.bib`
1. **12 Completely Unrelated / Garbage BibTeX Entries (Lines 2–217 of `paper/refs.bib`):** Exported wholesale from an unfiltered Zotero library:
   - 11 autonomous vehicle / GLOSA / V2X / traffic-light papers: `riedmaier_survey_2020`, `li_review_2024`, `sun_optimal_2020`, `stahlmann_exploring_2018`, `kloppel-gersdorf_evaluating_2020`, `lu_optimization-based_2022`, `zhong_survey_2021`, `wang_motion_2021`, `wu_autolights_2023`, `dong_enhanced_2021`, `noauthor_optimization-based_nodate` (duplicate HTML scrape of `lu_optimization-based_2022`).
   - **1 pharmacology paper on morphine in rat adrenal medulla (`anderson_maturation_1975`, lines 204–217):** Anderson & Slotkin (1975), *Biochemical Pharmacology* 24(16):1469–1474!
2. **Local Filesystem Privacy Leak:** 16 entries contain absolute local paths `file = {Full Text:/home/ahmed/Zotero/storage/...}`.
3. **Broken Key & Unresolved Draft Comments:**
   - `noauthor_dynamical_2017` (`paper/refs.bib:331`) has authors Mitrev, Janošević, and Marinković manually added later, while `paper/sec3_related.tex:27` still warns `% noauthor_dynamical_2017 has no author in Zotero: fix it there and re-export` and line 26 admits `% NOTE: sentences describe the cited papers at title level; read each abstract and sharpen.`
   - `paper/refs.bib:347` notes `% check pages of johannink2019residual and peng2018dr on IEEE Xplore`.
   - `paper/main.tex` contains unfinished `\todo{...}` blocks for affiliation, abstract, keywords, Section 8 Discussion, and Section 9 Conclusion.
4. **Missing BibTeX Entries for Core Scientific Foundations Cited in Code/Docs:** None of the following are in `paper/refs.bib`:
   - **Reece (1964)** (*Proc. IMechE* 179, FEE) — cited in `dx300sim/soil.py:15`
   - **McKyes (1985)** (*Soil Cutting and Tillage*, Elsevier) — cited in `dx300sim/soil.py:5,16`, never checked against the primary book (`CHK-1` still open, causing W04-01!)
   - **Blouin, Hemami & Lipsett (2001)** (*ASCE J. Aerosp. Eng.* 14(3):102–111, DOI `10.1061/(ASCE)0893-1321(2001)14:3(102)`) — verified real peer-reviewed review; cited in `docs/j1_execution.md:87`, absent from `refs.bib`
   - **Hemami (1994)** & **Luengo, Singh & Cannon (1998)** (IROS 1998) — cited in `dx300sim/soil.py:20`, `bucket_soil.py:3-4`, `docs/soil_sensitivity.md:12`, absent from `refs.bib`
   - **Gao (2003)** (*Proc. ACC 2003*, Vol. 6, pp. 4989–4996, DOI `10.1109/ACC.2003.1242516`, "Scaling and bandwidth-parameterization based controller tuning") — verified real foundational LADRC paper; cited in `dx300sim/flex8dof_ctrl.py:139`, absent from `refs.bib`
   - **Spong (1987)** (*ASME JDSMC* 109(4):310–319, DOI `10.1115/1.3143860`, "Modeling and Control of Elastic Joint Robots") — foundational flexible-joint framework conceptually mirrored here, not cited in `refs.bib` or code.

### 4.2 Audit of Key Cited Sources & Claim Attribution

| Citation | Location | Verification Result | Attribution Accuracy | Evid. |
|---|---|---|---|---|
| **Shahna et al. (2026)**, `Preprints.org 202610.1019` | `dx300sim/flex8dof.py:21`, `matlab/flex8dof/dx300_params.m:9-10`, `rl/23_working_range.py:4` | **Exists (Preprint v1):** M. H. Shahna (Tampere Univ.), *Graph-Based Modeling and Simulation of a Hydraulic Excavator Using RoboCompiler*, Oct 2026, DOI `10.20944/preprints202610.1019.v1`, evaluated on **Doosan DX300LC-5**. | **Partially Supported / Misapplied Generation:** Non-peer-reviewed preprint for a **different machine generation (DX300LC-5)** transferred onto a DX300LCA model for `(r0, z0)` and joint limits (`q3_lim_deg`, `q4_lim_deg`). | **E4** |
| **arXiv:2506.22579** (Abdolmohammadi et al.) & **arXiv:2505.19330** (Wagner 2025) | `dx300sim/soil.py:16-18`, `docs/j1_execution.md:79` | **Both Exist:** Abdolmohammadi, Mojahed, Nazari & Ravani (*Data-Efficient Excavation Force Estimation for Wheel Loaders*, IEEE Access); W. J. Wagner (*Deriving The Fundamental Equation of Earthmoving...*, arXiv:2505.19330). | **Incomplete Secondary Reliance:** Relying on secondary preprints for $N_c, N_a$ without checking McKyes (1985) primary book led directly to omitting $C_a$ from $H$ and $V$ (W04-01). | **E4** |
| **Li, Zhao & Zhang (2020)**, *Energies* 13(2):315 (`li_novel_2020`) | `paper/sec2_intro.tex:7`, `paper/sec3_related.tex:16`, `dx300sim/flex8dof.py:51` | **Verified Peer-Reviewed:** Valid DOI `10.3390/en13020315`. Models a **4-tonne** excavator boom energy recovery system in AMESim. | **Misapplied Parameter Scaling (`E4`):** Paper citation for flywheel+regeneration is accurate, **but** `dx300sim/flex8dof.py:51` scales boom friction (`Fc=1900 N, cv=2500 N s/m`) from a 4 t excavator to a 30 t DX300 without documented scaling law or validation. | **E3 / E4** |
| **Casoli et al. (2015, 2016)**, **Mitrev et al. (2017)**, **Xu & Yoon (2016)**, **Dang Tan (2020)**, **Sun et al. (2020)** | `paper/sec3_related.tex`, `paper/refs.bib:219-345` | **Verified Peer-Reviewed:** DOIs and titles valid; `noauthor_dynamical_2017` is Mitrev, Janošević & Marinković (2017). | **Shallow Attribution:** `sec3_related.tex:26` itself notes citations were written at title-level only. | **E3** |
| **Haarnoja (2018)**, **Raffin (2021)**, **Johannink (2019)**, **Peng (2018)**, **Kurinov (2020)**, **Egli & Hutter (2022)** | `paper/sec2_intro.tex`, `sec3_related.tex`, `sec5_method.tex`, `refs.bib:348-397` | **Verified Peer-Reviewed:** Real seminal RL/excavator papers with valid metadata (`johannink2019residual` and `peng2018dr` pages match ICRA proceedings). | **Accurate** for background/methodology attribution. | **E3** |
| **OEM PDFs (`docs/j1_sources.csv`)** | `docs/j1_sources.csv:1-8`, `docs/j1_parameters.csv`, `docs/j1_evidence.md` | **SHA-256 Audited:** 7 OEM brochures/manuals (Kawasaki K3V/K5V, DX300LC, DX300LCA, DX300LC-5, DX300LC-7, Shop Manual 950106-00075E). | **Accurate in `docs/j1_evidence.md`**, which rigorously separates generations, **but contradicted** by `paper/sec4_system_model.tex` and `paper/sec5_method.tex` (which tag `330 bar`, `1450 mm` stroke, and `1120 kg` bucket as `OFFICIAL` for DX300). | **E3** |
| **Karanfil et al. (2025)** (`figshare.28928213.v2`) | `docs/j1_evidence.md:55` | External wheel-loader dataset; correctly bounded in `j1_evidence.md` as sampling-rate test only (not DX300 validation). | **Accurate** (appropriately scoped). | **E3** |
| **CITATION.cff** | `CITATION.cff:1-22` | Metadata valid CFF 1.2.0, **but outdated**: title describes only "DX300 boom RL study" (`v0.1.0`, `2026-11-16`), omitting the 8-DOF digital twin, soil model, and cycle benchmarks. | **Outdated Scope** | **E2** |

---

## 5. Major Scientific Claims Classification

| # | Claim Summary | Source Location | Classification | Evid. | Justification |
|---|---|---|---|---|---|
| **C-01** | 8-DOF rigid-body dynamics `M(q)qdd + h + G` match the 4-link planar+swing Lagrangian and passivity identity $\dot q^T(\frac{1}{2}\dot M\dot q - h) = 0$. | `README.md:238-239`, `docs/engineering_review.md:30-39` | **Verified** | **E1** | Independently re-derived from 3D Cartesian CoMs + slender-rod rotational KE in SymPy; matches `flex8dof_dyn.py` to `1.11e-15` rel err. |
| **C-02** | Enabling `elastic_gradient=True` restores conservative elastic energy (drift `< 0.001 J` on release tests). | `docs/j1_resolution.md:22,31,43` (`MECH-04`, `HYD-001`, `SW-001`) | **Partially Supported** | **E1** | Energy conservation holds for the scalar potential $V_{\text{el}}=\frac{1}{2}K(q)(\theta-q)^2$ when unclipped (`< 0.001 J`), **but** (a) `stiffness_gradient` has `0.18%` knot jumps and up to `13.91%` bucket error, (b) `forces()`/`pin_forces()` violates rotational moment balance by `sg`, (c) `th0` init is not in static equilibrium, and (d) `elastic_gradient` is still `False` by default in historical labs. |
| **C-03** | FEE soil cutting law accurately computes cutting force $P$ and components $H, V$ with adhesion $c_a$. | `dx300sim/soil.py:1-14`, `docs/engineering_review.md:142-158` | **Contradicted** | **E5** | SymPy FBD proves $H$ and $V$ omit direct blade adhesion $C_a$: $H_{\text{tot}} = P\sin(\alpha+\delta) + c_a w d \cot\alpha$, $V_{\text{tot}} = P\cos(\alpha+\delta) - c_a w d$. Error reaches `-89.3%` at $\alpha=10^\circ$ and flips sign of $V$ at $75^\circ$. |
| **C-04** | Default `aligned_pins` and `pin_forces` satisfy mechanical link equilibrium. | `docs/j1_resolution.md:23,28` (`MECH-05`, `MECH-10`), `README.md:16` | **Partially Supported** | **E1 / E5** | Translational Newton balance holds (`0` error), and rotational Euler balance holds to `~0.02 N m` with `elastic_gradient=False`, **but fails by exact `sg` (kN·m scale) when `elastic_gradient=True`**. |
| **C-05** | Discrete LQR and discrete ADRC ESO are mathematically verified against design models. | `docs/j1_resolution.md:56-60` (`CTL-001..005`) | **Verified** (nominal linear design) / **Unverified** (nonlinear stability) | **E1** | DARE gain matches to `1.33e-15`; ESO error matrix has exact triple pole $(\lambda - e^{-\omega_o\Delta t})^3$. Closed-loop stability of saturated 8-DOF flexible plant remains unproven. |
| **C-06** | `docs/engineering_review.md` accurately describes current ADRC observer and B1 estimator. | `docs/engineering_review.md:118-127` | **Contradicted** | **E2** | Document still describes the pre-fix 5-substep Euler ESO, requested-input windup, and double-subtracted estimator — contradicted by `dx300sim/flex8dof_ctrl.py:39-45,93,160-168,228-232` at `70163d6`. |
| **C-07** | On the 1-DOF real-parameter plant, tuned PID with payload estimator dominates all tested SAC/TD3/PPO/BC/CQL/IQL policies in energy and misses. | `paper/sec7_results.tex:51-86`, `README.md:42,264` | **Partially Supported** | **E2** | Supported for the specific 1-DOF rigid simulation at `330 bar` / `1450 mm` stroke with `100k`-step default SB3/d3rlpy hyperparameters (paired Wilcoxon $p < 10^{-100}$). Does **not** prove physical dominance on a real hydraulic excavator or generalize to tuned RL/8-DOF full cycles. |
| **C-08** | Paper Section 4/5 parameters (`330 bar`, `1450 mm` stroke, `1120 kg` empty bucket, `P_ref = 271.7 kW`) are official DX300 parameters. | `paper/sec4_system_model.tex:22,41,84-86`, `paper/sec5_method.tex:24,67` | **Contradicted** | **E3 / E5** | DX300LCA official values are `330 kgf/cm² = 323.62 bar`, `1440 mm` boom stroke, `P_ref = 266.45 kW`; `1120 kg` matches DX300LC-5 brochure, not DX300LCA (per `docs/j1_parameters.csv:9,12,41-42`). |
| **C-09** | In Lab 23, six modeled working-range dimensions agree with the DX300LCA brochure within `-2.63%` to `+2.32%`. | `README.md:116`, `rl/23_working_range.csv` | **Contradicted** (for current J1 plant) | **E2 / E5** | Applies only to outdated `1.60 m` bucket + `2.000 m` closed boom + unconstrained LC-5 angle limits. On the connected-stroke J1 plant (`1.802 m`, `2.010 m`), $A/B/C$ miss by `+2.24/+2.62/+3.38%` and folded reach $L = 2.576\text{ m}$ vs `0.625 m` (`+312.2%`, `rl/j1_envelope.csv:86-97`). |
| **C-10** | In Lab 26 matched digging mode, LQR yields lowest cycle drive work and peak boom error (`438.2/504.3/499.8 kJ`) vs PD and ADRC. | `README.md:134-141`, `rl/26_cycle_controllers.csv` | **Partially Supported** | **E2** | Deterministic simulation result on one trajectory with `elastic_gradient=False`, uncalibrated/buggy clay FEE adhesion (W04-01), no arm/bucket/swing friction, no shared-pump allocation, and known segment payload; README appropriately disclaims real-world fuel savings. |
| **C-11** | Lab 18 proves PD performance is insensitive to `I1` (swing inertia) and bounded across ±20% parameter variations. | `README.md:86`, `rl/18_flex8dof_sensitivity.py`, `rl/18_flex8dof_sensitivity.csv` | **Contradicted** (for `I1`) / **Partially Supported** (for others) | **E2 / E5** | `I1` has literally `0.000000` change in `18_flex8dof_sensitivity.csv` because Lab 18 ran pure boom moves with $q_1 \equiv \dot q_1 \equiv 0$, so `I1` never enters the dynamics! Also run at obsolete `330 bar` (`max p = 332.42 bar`) without `elastic_gradient`. |
| **C-12** | Digital twin pressures, pin loads, soil forces, and cycle energy are physically validated for a real DX300LCA. | `README.md:10-11`, `docs/engineering_review.md:11-15`, `docs/j1_resolution.md:13` | **Unverified** (explicitly disclaimed by repo) | **E5** | Zero field measurements (pressures, joint angles, pin strains, pump flows, soil shear tests, fuel rate) exist in the repo. |

---

## 6. Identifiability, Sensitivity & Uncertainty Quantification Assessment

### 6.1 Parameter Identifiability (L23 Geometric Fit & System-Wide)
- **Exact Rank Deficiency (`rl/j1_rank.csv`):** `tools/j1_calibrate.py` fits **6** parameters (`boom_closed, arm_closed, bucket_closed, lip, radius, height`) against only **4** retained brochure dimensions (`A, C, G, L`, holding out `B, F`). The resulting `4 × 6` data Jacobian $J_{\text{data}}$ has exact rank **4 of 6** (`s = [14.793, 8.076, 1.991, 0.861, 0, 0]`), creating an exact 2-dimensional unidentifiable null space. The reported rank `6` in the `penalized` row (`s4 = 0.353, s5 = 0.103`) is purely an artifact of the Tikhonov ridge penalty `0.01 / span`, not information in the brochure data.
- **Ill-Conditioning Even Without Holdout:** Computing the SVD of the full `6 × 6` Jacobian from `rl/j1_sensitivity.csv` (`step = 1e-5`) yields singular values `[21.884, 8.370, 3.109, 1.145, 0.868, 0.110]`, condition number $\kappa = 198.3$. Dimensions `A` (max reach) and `B` (ground reach) are nearly collinear (`2 × 6` singular value ratio `32:1`). Crucially, the 16+ unknown 2D pin mount coordinates (`B2, B3, C1, C2, C3, C4, D1, E1`) are not even included in this parameter vector — confirming that brochure envelopes cannot uniquely identify the front-attachment linkage; physical pin coordinates and cylinder closed lengths must be measured directly.
- **Dynamic & Hydraulic Unidentifiability:** Without synchronized multi-axis pressure, flow, and strain measurements, `beta` vs `Vh` (which trade off in $K_i$), `Fc` vs `cv` vs `B`, and soil `(c, ca, phi, delta, sigma_pen)` are structurally confounded.

### 6.2 Sensitivity Analysis Audit (Lab 18 & Lab 28)
- **Lab 18 (`rl/18_flex8dof_sensitivity.py`):**
  1. **Zero-Excitation Bug (`I1`):** Varying `I1` by `±20%` produces identically `0.000000` change across all 20 moves because boom-only moves keep $q_1 \equiv \dot q_1 \equiv 0$, decoupling `I1` completely from the ODE.
  2. **One-at-a-Time (OAT) Limitation:** Fails to capture nonlinear interactions (e.g., simultaneous low $\beta$ + high $l_c$ + high friction, or coupled multi-axis swing-boom-arm motion).
  3. **Legacy Relief Setting:** `rl/18_flex8dof_sensitivity.csv` exhibits peak boom pressures up to `332.42 bar`, confirming it predates both the `323.62 bar` relief fix and `elastic_gradient=True`.
- **Lab 28 Soil Sweep (`docs/soil_sensitivity.md`, `rl/28_soil_sensitivity.csv`):**
  1. **Confounded Marginal Grid:** Sweeping $(c, \phi) \in \{0,10,20,30\}\text{ kPa} \times \{20,25,30,35,40\}^\circ$ while fixing $\delta = 13^\circ$, $c_a = 0$, $\rho = 1800\text{ kg/m}^3$, and $\sigma_{\text{pen}} = 1.5\text{ MPa}$ violates physical soil-steel correlations ($\delta \approx \frac{2}{3}\phi$, $c_a \propto c$) and only includes two adhesion reference rows (both affected by W04-01).
  2. **Numerical Sampling Sensitivity:** Halving the soil-contact hold from `50 ms` to `25 ms` alters peak contact force by up to **`18.49%`**, arm pressure by **`17.40%`**, and B3 pin load by **`17.07%`**. Only the single worst corner `(30 kPa, 40°)` was refined to `6.25 ms` (`rl/28_corner.csv`); grid-wide temporal convergence is not established.

### 6.3 Uncertainty Quantification (UQ) Assessment
- **Status: Absent (`E5`):** There is **no formal uncertainty propagation** anywhere in the 8-DOF codebase or manuscript:
  - No parameter probability distributions or interval bounds are propagated via Monte Carlo, Latin Hypercube, or Sobol global sensitivity analysis from the 20+ `ESTIMATED`/`PH` parameters (`lc`, `Ic`, `I1`, `beta`, `Vh`, `Fc`, `cv`, `J`, `B`, `D`, pins, soil parameters) to outputs (peak pressures, pin loads, cycle drive work, or controller rankings).
  - Statistical hypothesis testing (paired Wilcoxon) exists only for the legacy 1-DOF Lab 12e study; the 8-DOF benchmarks (P1, B1, L26) report deterministic single-trajectory comparisons or 3-seed RL means/stds without confidence intervals or robustness envelopes over plant uncertainty.

---

## 7. Scientific Limitations Register

| ID | Category | Limitation Description | Impact on Thesis / Publication Claims |
|---|---|---|---|
| **LIM-01** | Empirical Validation | Zero physical DX300LCA measurements (pressures, angles, flows, pin strains, soil shear parameters, fuel consumption). | Restricts all claims strictly to *numerical simulation verification* and *model-to-model comparison*; no physical validation or real-world fuel-saving claim is admissible. |
| **LIM-02** | Hydraulic Physics | Lumped oil-spring surrogate omits chamber pressure states, valve spool dynamics, cavitation, relief discharge/heat, load-sensing pressure compensation, pump swashplate dynamics, and arm/bucket/swing cylinder friction. | Cannot predict lowering cavitation transients, valve throttling losses during multi-axis overlap, thermal oil-modulus drift, or true diesel fuel consumption. |
| **LIM-03** | Mechanical Fidelity | Omits `1,080 kg` of cylinder assembly masses (`24%` of empty front mass), axial link roll inertias (`54.8%` of bucket $I_c$), structural flexibility, joint clearances, undercarriage compliance, and tipping/track reactions. | Pin forces are in-plane rigid-body estimates only; unsuitable for structural sizing, stress/fatigue safety factors, or machine stability certification. |
| **LIM-04** | Geometric Provenance | Mixed DX300LCA / DX300LC-5 / MathWorks Design-A pin geometry fails the connected-stroke LCA working range (`+312%` minimum folded reach error). | Arm/bucket moment arms and stroke margins are not certified for an actual DX300LCA front. |
| **LIM-05** | Soil-Tool Mechanics | 2D flat-blade passive wedge omits 3D bucket side-wall resistance, terrain deformation/removal, progressive surcharge buildup, bucket-floor-vs-chord angular offset, and currently omits direct blade adhesion $C_a$ in $H, V$. | Absolute dig forces and collected soil mass are uncalibrated order-of-magnitude estimates; adhesion effects in clay are mathematically wrong until W04-01 is fixed. |
| **LIM-06** | Control Theory | No Lyapunov / passivity / input-to-state stability proof for saturated, flexible-joint, variable-inertia (`4.61x` $M_{22}$) multi-axis closed loop under discrete `20 Hz` ZOH sampling. | Stability is demonstrated empirically only on tested scenarios, not guaranteed across the full operating envelope. |

---

## 8. Findings Register

### W04-01 — Missing Direct Adhesion Force Vector $C_a$ in FEE Soil Cutting Decomposition (`H`, `V`)
- **Severity:** **P0 (Critical — Governing Equation Error)**
- **Location:** `dx300sim/soil.py:82`, `dx300sim/bucket_soil.py:156`, `docs/engineering_review.md:146-158`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1 / E5** (SymPy first-principles proof contradicts code)
- **Technical Root Cause:** In McKyes (1985) 2D passive wedge equilibrium, two distinct blade-to-soil forces act on the wedge: the normal+frictional resultant $\mathbf{P} = P(\sin(\alpha+\delta), \cos(\alpha+\delta))$ and the tangential blade-soil adhesion $\mathbf{C}_a = c_a w (d/\sin\alpha)(\cos\alpha, -\sin\alpha) = c_a w d(\cot\alpha, -1)$. Solving $\sum F_x = \sum F_z = 0$ yields $P = w(\rho g d^2 N_\gamma + c d N_c + c_a d N_a + q d N_q)$ with $N_a = (1 - \cot\alpha\cot(\beta+\phi))/D = -\cos(\alpha+\beta+\phi)/[\sin\alpha\sin(\alpha+\beta+\delta+\phi)]$. Because $P$ excludes $\mathbf{C}_a$, $N_a$ is legitimately negative when $\alpha+\beta+\phi < 90^\circ$. However, Newton's 3rd law requires the total blade forces to sum BOTH $\mathbf{P}$ and $\mathbf{C}_a$:
  $$H_{\text{total}} = P\sin(\alpha+\delta) + c_a w d \cot\alpha, \qquad V_{\text{total}} = P\cos(\alpha+\delta) - c_a w d.$$
  `soil.py:82` and `bucket_soil.py:156` omit $+c_a w d \cot\alpha$ and $-c_a w d$.
- **Repro Steps:** Execute `.venv/bin/python` with `clay = SOILS["clay"]`, `d = 0.25`, `alpha_deg = 10..90`:
  - At $\alpha = 10^\circ$: `H_code = 3.39 kN` vs `H_true = 31.76 kN` (**$-89.3\%$**); `P(ca=15 kPa) = 8.67 kN < P(ca=0) = 15.63 kN`.
  - At $\alpha = 45^\circ$: `H_code = 17.13 kN` vs `H_true = 22.13 kN` (**$-22.6\%$**); `V_code = +10.70 kN` vs `V_true = +5.70 kN`.
  - At $\alpha = 75^\circ$: `V_code = +1.19 kN` vs `V_true = -3.81 kN` (**wrong vertical sign**).
  - Along Lab 24/25 clay dig ($\alpha \in [73.8^\circ, 90^\circ]$): peak `H` understated by `1.5%`, `|F_cut|` understated by `2.09 kN`, `V` off by up to `7.45 kN`.
  - Sticky clay (`c=10 kPa, ca=15 kPa`) at $\alpha = 10^\circ, 15^\circ$ raises `ValueError: No admissible nonnegative cutting force` even though $H_{\text{total}} > 0$.
- **Consequences:** All cohesive-adhesive soil results (Lab 22 clay, Lab 25 clay, Lab 25b clay pins, Lab 26 clay controller comparison, Lab 28 clay adhesion reference rows) violate blade-wedge Newton equilibrium and understate horizontal draft while biasing vertical cutting reaction. Also directly resolves open issue `MECH-08` / `CHK-1`.
- **Recommended Fix:** In `dx300sim/soil.py:82`, compute `H = P*sin(a + de) + soil.ca*depth_m*width_m/tan(a)` and `V = P*cos(a + de) - soil.ca*depth_m*width_m` (guarding $P \ge 0$ separately as the non-tensile blade-normal condition, where $P=0$ transitions to pure tangential adhesion). Apply the exact same $+C_a$ vector in `dx300sim/bucket_soil.py:156` (both `dig_forces` and `SoilContact.step`). Verify equation numbers directly against McKyes (1985) Ch. 4 and Blouin et al. (2001).
- **Acceptance Criteria:** SymPy symbolic test verifying $H_{\text{total}}$ adhesion coefficient equals $\cos\delta\sin(\beta+\phi)/[\sin\alpha\sin(\alpha+\beta+\delta+\phi)] > 0$ for all admissible $(\alpha,\beta,\phi,\delta)$ with $D>0$; monotonic increase of $H_{\text{total}}$ with $c_a$ for all $\alpha \in [10^\circ, 90^\circ]$; regenerated L22/L25/L25b/L26/L28 clay CSVs committed with runlog provenance.
- **Dependencies:** Blocks `CHK-1`, `MECH-08`, and final L26/L27/L28 clay benchmarks.
- **Responsible Agent:** Physics / Soil Modeling Engineer.

### W04-02 — `forces()` and `pin_forces()` Violate Link Rotational Moment Balance When `elastic_gradient=True`
- **Severity:** **P1 (High — Dynamical Inconsistency)**
- **Location:** `dx300sim/flex8dof.py:259-266,291-324`, `dx300sim/flex8dof_pins.py:131-157`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1 / E5**
- **Technical Root Cause:** When `elastic_gradient=True`, `dyn()` accelerates links using generalized torque $\tau_{\text{link}} = s - \mathrm{sg}$ where $\mathrm{sg} = \frac{1}{2}\frac{\partial K}{\partial q}(\theta - q)^2$. However, `forces()` computes cylinder forces as $F = s_{1:3} / a$ (excluding `sg`). When `pin_forces()` balances link inertia $m_i(a_i - g)$ (which uses $\ddot q$ from `dyn()`, i.e., including `-sg`) against cylinder forces $F = s/a$ (excluding `-sg`), rotational Euler balance about each link CoM fails by the exact stiffness-gradient torque.
- **Repro Steps:** At `q = deg2rad([15, 20, -85, -50])`, `qd = [0.4, 0.25, -0.3, 0.35]`, `th = q + [0.003, 0.015, -0.012, 0.018]`, `payload = 1000 kg`, `F_tip = [12, -8] kN`:
  - `elastic_gradient=False`: moment residuals = `+0.015` (bucket), `-0.038` (arm), `+0.023 N m` (boom).
  - `elastic_gradient=True`: moment residuals = **`+1,481.71 N m`** (bucket, equals `sg[3]`), **`-287.58 N m`** (arm, equals `sg[2]-sg[3]`), **`-4,681.53 N m`** (boom, equals `sg[1]-sg[2]`).
- **Consequences:** Pin force and cylinder pressure outputs under `elastic_gradient=True` (the J1 conservative mode) are mechanically inconsistent with the integrated link accelerations (`MECH-05` incomplete).
- **Recommended Fix:** In `forces()`, compute transmitted link-side torque `tau_link = s - stiffness_gradient(q, th, p)` when `p.get("elastic_gradient")` is enabled and map `F = tau_link[1:] / arms` (and `dps = tau_link[0] / ig / Dm`) — or transition the hydraulic model to cylinder-coordinate chamber states $(p_A, p_B)$ where $F_{\text{cyl}} = p_A A - p_B B$ satisfies both conservation and link equilibrium simultaneously without an asymmetric `sg` term.
- **Acceptance Criteria:** Independent moving-link Euler moment test (with nonzero swing `qd1`, soil tip load, and `elastic_gradient=True`) achieves `< 1.0 N m` moment residual on boom, arm, and bucket across the cycle.
- **Dependencies:** Resolves open scope of `MECH-05`; interacts with W04-03.
- **Responsible Agent:** Multibody Dynamics Engineer.

### W04-03 — Non-Smooth Piecewise-Linear `stiffness_gradient()` (`13.91%` Bucket Error), Nested `1e-6` FD, Default-Off Flag, and Static Equilibrium Residual
- **Severity:** **P1 (High — Numerical Accuracy & Consistency)**
- **Location:** `dx300sim/flex8dof.py:88,143-160,246-263`, `dx300sim/flex8dof_ctrl.py:201`, `dx300sim/flex8dof_cycle.py:144`, `dx300sim/j1_cycle_env.py:30,70`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1**
- **Technical Root Cause:**
  1. `stiffness_gradient` takes central differences (`step=1e-6 rad`) of `kvec(q, p)`, which interpolates `arm_cyl`/`bucket_cyl` linearly on a `0.05 deg` (`8.73e-4 rad`) grid (`cyl_tab`). Differentiating a piecewise-linear lookup produces jump discontinuities (`±0.183%` on arm across `-79.990°`) and up to **`13.91%` relative error** on bucket $dK_4/dq_4$ near `-11.95°` (`-1.691e5` vs exact `-1.965e5`).
  2. When `cyl_tab` falls back to direct `arm_cyl`/`bucket_cyl` (modified pins or $q_4 > q_{4,\text{ref}}+40^\circ$), `step=1e-6` nests identically inside `e=1e-6`, causing `0.13%` (arm) and `0.22%` (bucket) errors (unlike MATLAB `dyn_flex.m:20`, which widened to `e=1e-5`).
  3. At stroke clamping boundaries ($x=0, x=S$), `min(max(...))` introduces a $C^0$ kink where $dK/dq$ jumps discontinuously.
  4. `th0 = q0 + K(q0)^{-1} G(q0)` ignores `-0.5*dK/dq*(th0-q0)^2` when `elastic_gradient=True`, leaving `-182.4 N m` (empty `q0`) to `-940.4 N m` (loaded extended pose) initial imbalance (`qdd(0) != 0`).
  5. `elastic_gradient` defaults to `False`, so Labs 15–26, B1, P1, and L28 all ran non-conservatively.
- **Consequences:** Stiff Radau Jacobian degrades at every `0.05 deg` knot crossing; inaccurate `dK/dq` degrades both energy conservation and link forces; initial transient jump at $t=0$ in `j1_cycle_env`.
- **Recommended Fix:** Replace finite-differenced `cyl_tab` with exact analytical closed-form derivatives for `boom_cyl`, `arm_cyl`, and the 4-bar `bucket_cyl` (or cubic spline tables with analytical derivative `CubicSpline.derivative()`) so `K(q)` and `dK/dq` are $C^1$-smooth and exact to `< 1e-10`. Solve the scalar quadratic $K_i(\theta_i - q_i) - \frac{1}{2}K'_i(\theta_i - q_i)^2 = G_i(q_0)$ for static equilibrium `th0` when `elastic_gradient=True`.
- **Acceptance Criteria:** Max relative error of `stiffness_gradient` vs SymPy exact derivative `< 1e-8` across entire interior stroke for boom, arm, and bucket (both table and direct paths); `|qdd(t=0)| < 1e-12 rad/s²` at rest equilibrium.
- **Dependencies:** Prerequisite for W04-02 clean fix.
- **Responsible Agent:** Numerical & Dynamics Engineer.

### W04-04 — Manuscript–Code Divergence (`paper/*.tex`) and Bibliographic Contamination (`paper/refs.bib`)
- **Severity:** **P1 (High — Academic Integrity & Publication Blocker)**
- **Location:** `paper/refs.bib:2-217,331-345`, `paper/main.tex:22-62`, `paper/sec3_related.tex:26-27`, `paper/sec4_system_model.tex:22,41,84-86`, `paper/sec5_method.tex:24,67`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E3 / E5**
- **Technical Root Cause:**
  1. `paper/refs.bib` contains **11 unrelated autonomous-vehicle/V2X/GLOSA entries** and **1 rat morphine-pharmacology entry (`anderson_maturation_1975`)**, leaks local `/home/ahmed/Zotero/storage/` paths, keeps broken key `noauthor_dynamical_2017`, and omits core literature cited in code (`McKyes 1985`, `Reece 1964`, `Blouin 2001`, `Gao 2003`, `Spong 1987`, `Hemami 1994`, `Luengo 1998`).
  2. `paper/sec4_system_model.tex` and `sec5_method.tex` still reflect the Nov 2026 boom-only draft (`260de24`): `330 bar` (tagged `OFFICIAL`, contradicting LCA `330 kgf/cm² = 323.62 bar`), `1450 mm` boom stroke (tagged `OFFICIAL`, actually DX300LC-5/-7, not LCA `1440 mm`), `1120 kg` bucket (tagged `OFFICIAL`, actually DX300LC-5), and `P_ref = 271.7 kW` (vs `266.45 kW`).
- **Consequences:** Immediate desk-reject risk or academic credibility damage if submitted or archived as thesis material.
- **Recommended Fix:** Strip all 12 unrelated BibTeX entries and local `file = {...}` paths from `paper/refs.bib`; rename `noauthor_dynamical_2017` to `mitrev_dynamical_2017`; add verified BibTeX entries for all cited mechanics/control/soil works; reconcile every parameter tag in `paper/*.tex` with `docs/j1_parameters.csv` (explicitly separating historical 1-DOF boom-only paper values from J1 8-DOF LCA values); resolve all `\todo{}` blocks; update `CITATION.cff` scope.
- **Acceptance Criteria:** Zero unused/unrelated entries in `paper/refs.bib`; zero local paths; clean `bibtex`/`latexmk` build with zero undefined citations; 100% parameter concordance with `docs/j1_parameters.csv`.
- **Dependencies:** Independent of simulation code; blocks paper submission.
- **Responsible Agent:** Lead Author / Research Reviewer.

### W04-05 — Outward Motion Sign Flip & Blade-Chord Proxy in `bucket_soil.py`
- **Severity:** **P2 (Medium — Soil Contact Kinematics)**
- **Location:** `dx300sim/bucket_soil.py:44-46,66-68,152-156`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1**
- **Technical Root Cause:** `cutting_vector(u, drag, normal)` rotates `u` by $+90^\circ$ CCW (`[-u[1], u[0]]`), which points downward (`[0, -1]`) for inward backhoe digging (`u = [-1, 0]`) but flips **upward** (`[0, +1]`) if the bucket tip ever moves outward (`u_r > 0`), reversing the sign of the vertical soil cutting reaction. Additionally, `alpha = acos(bl @ -u)` uses the unsigned angle of the `C4 -> tooth` chord rather than the oriented bucket floor plane (offset ~25°–40° on a real backhoe bucket).
- **Consequences:** Unphysical vertical cutting force sign during any outward or backward-curling tip excursion; systematic rake-angle bias relative to physical bucket floor geometry.
- **Recommended Fix:** Define the blade normal explicitly from the oriented bucket floor vector (with a configurable floor-to-chord offset angle, documented as `ESTIMATED` until CAD/drawing verification) and resolve $H$ along $-\hat u$ and $V$ perpendicular to $\hat u$ on the soil-facing side of the blade; guard against cutting on the back face of the bucket.
- **Acceptance Criteria:** Unit test verifying correct inward, upward-curl, downward-plunge, and zero/outward-motion force directions against an explicit 2D FBD.
- **Dependencies:** Coordinate with W04-01.
- **Responsible Agent:** Physics / Soil Modeling Engineer.

### W04-06 — Equivalent Boom Cylinder Pair Dead-Volume ($V_h$) Convention Inflates Stiffness by `1.15x–1.95x`
- **Severity:** **P2 (Medium — Hydraulic Parameter Consistency)**
- **Location:** `dx300sim/flex8dof.py:32,38,176`, `matlab/flex8dof/dx300_params.m:23,29`, `matlab/flex8dof/kvec.m:14-16`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1**
- **Technical Root Cause:** Two parallel boom cylinders (`2 × 140×95×1440`) are collapsed into one equivalent cylinder of area $A_{\text{pair}} = 2A_1, B_{\text{pair}} = 2B_1$, then plugged into $A_{\text{pair}}^2/(A_{\text{pair}}x + V_h)$ with the **same** $V_h = 0.003\text{ m}^3$ used for single arm and bucket cylinders. Algebraically, $2 \cdot A_1^2/(A_1 x + V_{h,1}) = A_{\text{pair}}^2/(A_{\text{pair}}x + 2 V_{h,1})$, so using $V_h = 0.003\text{ m}^3$ implicitly assigns half the dead volume (`0.0015 m³`) per boom cylinder.
- **Repro Steps:** Comparing `k_code` vs `2 × single-cylinder(Vh=0.003)`: ratio is `1.951x` at $x/S=0$, `1.201x` at $x/S=0.25$, `1.145x` at $x/S=0.50$, and `1.728x` at $x/S=1.00$.
- **Consequences:** Overestimates boom hydraulic natural frequency (especially near stroke ends) and alters stiffness-gradient magnitude `dK_1/dq_2`.
- **Recommended Fix:** Explicitly parameterize per-cylinder dead volume (`Vh_cyl`) and cylinder count (`n_cyl=2` for boom) or document measured hose+manifold volume separately (resolving `HYD-012`).
- **Acceptance Criteria:** Explicit `n_cyl` handling in `kvec()` and `dx300_params.m` with documented hydraulic manifold volume provenance.
- **Dependencies:** Linked to `HYD-012`.
- **Responsible Agent:** Hydraulics Modeling Engineer.

### W04-07 — Omitted Cylinder Assembly Masses (`1,080 kg`) and Axial Roll Inertias (`I_par`) in 8-DOF Rigid-Body Model
- **Severity:** **P2 (Medium — Mechanical Model Fidelity)**
- **Location:** `dx300sim/flex8dof.py:30-31`, `matlab/flex8dof/gen_fastdyn.py:28`, `docs/j1_parameters.csv:52-53`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1 / E3**
- **Technical Root Cause:** Shop Manual SP002026 p.14 specifies cylinder assembly masses of `2×260` (boom) + `340` (arm) + `220` (bucket) = `1,080 kg` (`24.0%` of the `4,500 kg` modeled empty front mass), none of which are included in `flex8dof.py`. Additionally, the slender-rod assumption sets axial inertia $I_{\parallel,i} = 0$, omitting $\approx 505.1\text{ kg m}^2$ of full-bucket roll inertia (`54.8%` of $I_{c,3}$) during swing, and computes $I_{c,i} = m_i L_i^2/12$ about off-center CoMs $l_{c,i} \neq L_i/2$ while holding bucket CoM fixed at `0.70 m` as payload varies `0 -> 2,286 kg`.
- **Consequences:** Underestimates gravity torques, swing inertia, and pin loads relative to an actual DX300LCA; creates a mass-ledger mismatch with the 1-DOF Simscape boom model (`paper/sec4_system_model.tex` Table 1).
- **Recommended Fix:** Construct a reconciled CAD/manual mass-and-inertia ledger (including barrel/rod mass split and 3D inertia tensors $(I_{xx}, I_{yy}, I_{zz})$) and run a sensitivity comparison against the frozen surrogate before changing the baseline.
- **Acceptance Criteria:** Complete mass ledger reconciled with SP002026 p.14; quantified impact on cycle work, natural frequencies, and pin loads.
- **Dependencies:** Requires CAD/manual CoM and inertia breakdown (`MECH-07`, `MECH-09`).
- **Responsible Agent:** Multibody Dynamics Engineer.

### W04-08 — Stale Governing Equations in `docs/engineering_review.md` Relative to Commit `70163d6`
- **Severity:** **P2 (Medium — Documentation / Specification Drift)**
- **Location:** `docs/engineering_review.md:118-127,156-160`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Technical Root Cause:** After Codex's commits `38d7373..70163d6`, `docs/engineering_review.md` still states: (a) ADRC "uses five held-measurement Euler substeps" and "remembers the requested input even under saturation" (code now uses exact discrete ZOH+innovation `observe()` and post-relief `applied()`); (b) "The B1 estimator reconstructs raw spring torque even with the cap enabled and subtracts an approximate loss based on link speed" (code now uses `spring_torque()` without double subtraction); and (c) FEE applies `−P sin(α+δ)` along travel and `−P cos(α+δ)` vertically (code now uses orthogonal `cutting_vector()`, though still missing $C_a$).
- **Consequences:** Misleads reviewers, advisors, and downstream engineers reading `engineering_review.md` as the authoritative equation reference.
- **Recommended Fix:** Update `docs/engineering_review.md` to synchronize every equation with commit `70163d6` (and subsequent fixes for W04-01..03).
- **Acceptance Criteria:** Line-by-line audit confirms 100% agreement between `docs/engineering_review.md` and `dx300sim/*.py`.
- **Dependencies:** Apply after W04-01..03.
- **Responsible Agent:** Documentation / Verification Lead.

### W04-09 — Lab 18 Sensitivity Study Zero-Excitation Artifact (`I1`) and Obsolete Relief Setting
- **Severity:** **P2 (Medium — Experimental Validity)**
- **Location:** `rl/18_flex8dof_sensitivity.py:39-40,63-67`, `rl/18_flex8dof_sensitivity.csv:142-181`, `README.md:86`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2 / E5**
- **Technical Root Cause:** `rl/18_flex8dof_sensitivity.py` perturbs upper-structure swing inertia `I1` by `±20%` during pure boom-axis moves where $q_1 \equiv \dot q_1 \equiv 0$, yielding literally `0.000000` change in every output metric across all 20 moves. Additionally, `rl/18_flex8dof_sensitivity.csv` reaches `332.42 bar`, showing it reflects the obsolete `330 bar` relief setting and `elastic_gradient=False`.
- **Consequences:** Gives a false impression that `I1` sensitivity was tested when in fact swing inertia was never excited.
- **Recommended Fix:** Flag `I1` as unexcited in Lab 18 documentation; evaluate `I1` sensitivity on the full 4-axis working cycle (Lab 21/24/25) where swing accelerates to `0.25–0.28 rad/s²`, using the updated `323.62 bar` relief and `elastic_gradient=True`.
- **Acceptance Criteria:** Nonzero sensitivity indices for `I1` on a swing-active cycle; documented update to Lab 18 interpretation.
- **Dependencies:** None.
- **Responsible Agent:** Verification / Benchmark Engineer.

### W04-10 — Complete Absence of Global Uncertainty Quantification (UQ) Across 8-DOF Model & Controller Rankings
- **Severity:** **P2 (Medium — Scientific Rigor)**
- **Location:** Repo-wide (`rl/18_flex8dof_sensitivity.py`, `rl/26_cycle_controllers.csv`, `rl/28_soil_sensitivity.csv`, `rl/b1_summary*.csv`)
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E5**
- **Technical Root Cause:** Over 20 critical physical parameters (`lc`, `Ic`, `I1`, `beta`, `Vh`, `Fc`, `cv`, `J`, `B`, `D`, arm/bucket pins, closed lengths, soil `rho, c, ca, phi, delta, sigma_pen`) are `ESTIMATED`/`PH`, yet no Monte Carlo, Latin Hypercube, or Sobol global UQ propagates these uncertainties into pin-load safety margins, energy estimates, or controller ranking stability (PD vs LQR vs ADRC vs SAC).
- **Consequences:** Small deterministic energy margins between controllers (e.g., L26 LQR `504.3 kJ` vs PD `507.7 kJ`, a `0.67%` difference) cannot be distinguished from parametric and modeling uncertainty.
- **Recommended Fix:** Implement a lightweight Latin Hypercube / Sobol UQ study over documented plausible parameter intervals (e.g., $\beta \in [0.8, 1.5]\text{ GPa}$, friction `±50%`, CoM `±15%`, soil correlation bands) reporting 5th–95th percentile envelopes and rank-stability probabilities.
- **Acceptance Criteria:** Committed UQ script, CSV, and uncertainty intervals for energy, tracking error, and peak pin/pressure metrics.
- **Dependencies:** After W04-01..03.
- **Responsible Agent:** Applied Mathematics / UQ Engineer.

### W04-11 — L23 Geometric Fit Structural Rank Deficiency (`4/6`) and Unresolved Mixed-Generation Geometry
- **Severity:** **P2 (Medium — Identifiability & Kinematic Validity)**
- **Location:** `tools/j1_calibrate.py:28,57-62`, `rl/j1_rank.csv`, `rl/j1_sensitivity.csv`, `rl/j1_envelope.csv:86-97`, `README.md:116`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1 / E2**
- **Technical Root Cause:** `tools/j1_calibrate.py` fits 6 parameters to 4 brochure targets (`A, C, G, L`), producing exact rank `4/6` (2D null space); even all 6 targets give $\kappa = 198.3$ (32:1 collinearity between `A` and `B`) while omitting 16+ unknown pin coordinates. Meanwhile, `README.md:116` still headlines the obsolete `-2.63%..+2.32%` Lab 23 table (`1.60 m` bucket, unconstrained LC-5 limits), whereas the connected-stroke J1 model misses $A/B/C$ by `+2.24/+2.62/+3.38%` and folded reach $L$ by `+312.2%` (`2.576` vs `0.625 m`).
- **Consequences:** Conflicting headline claims in `README.md` vs `docs/j1_evidence.md`; unidentifiable kinematic surrogate until field pin measurements are acquired.
- **Recommended Fix:** Update `README.md:116` to clearly distinguish the legacy unconstrained L23 screen from the connected-stroke J1 envelope failure (`2.576 m`), and obtain physical pin/stroke measurements from the quarry DX300LCA (`MECH-01..03`).
- **Acceptance Criteria:** Consistent reporting in `README.md` and `docs/j1_evidence.md`; physical pin ledger added once measured.
- **Dependencies:** External field measurements (`MECH-01`, `MECH-02`, `MECH-03`).
- **Responsible Agent:** Mechanical Engineer / Lead Researcher.

### W04-12 — Reliance on Non-Peer-Reviewed Sibling-Machine Preprint (Shahna 2026) and Unjustified 4 t-to-30 t Friction Scaling (Li 2020)
- **Severity:** **P3 (Low-Medium — Parameter Provenance)**
- **Location:** `dx300sim/flex8dof.py:21-27,51`, `matlab/flex8dof/dx300_params.m:9-10`, `paper/sec4_system_model.tex:86`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E4**
- **Technical Root Cause:** Boom foot `(0.120, 1.85) m` and joint limits come from a non-peer-reviewed preprint (`10.20944/preprints202610.1019.v1`) for a **DX300LC-5** (different generation from DX300LCA). Boom cylinder friction (`Fc=1900 N, cv=2500 N s/m`) is scaled from Li et al. (2020) (a **4-tonne** excavator) without a documented geometric/seal scaling law.
- **Consequences:** Unquantified systematic parameter bias in workspace limits and friction dissipation.
- **Recommended Fix:** Clearly mark both as `ESTIMATED / PROVISIONAL` in all tables and thesis text; replace with direct DX300LCA measurements or derive seal-perimeter friction scaling with uncertainty bounds.
- **Acceptance Criteria:** Explicit provenance tags and uncertainty ranges in parameter table and UQ study.
- **Dependencies:** Linked to W04-10.
- **Responsible Agent:** Mechanical / Hydraulics Engineer.

### W04-13 — `CycleADRC` Observer State Staleness Risk After Intervening `stiff_boom` Segments
- **Severity:** **P3 (Low — Edge-Case Control Correctness)**
- **Location:** `dx300sim/flex8dof_cycle.py:174,179-180,316-325`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E1 / E2**
- **Technical Root Cause:** During `stiff_boom` segments (currently `('dig',)`), `ctrl.boom()` and `ctrl.applied()` are skipped. This works safely on single-cycle runs only because `'dig'` is segment 0 (`self.z` is still `None`). In multi-cycle runs (or if `stiff_boom` is ever enabled on a mid-cycle segment), `self.z` retains the stale observer state from before the stiff segment, causing a large innovation spike upon re-entry.
- **Consequences:** Transient torque spike / bump transfer if multi-cycle ADRC benchmarks are run.
- **Recommended Fix:** Either reset `self.z = None` whenever transitioning out of a `stiff_boom` segment (bumpless re-initialization) or continue updating `observe()` during `stiff_boom` using the actual applied boom torque.
- **Acceptance Criteria:** Multi-cycle (`2×` consecutive cycles) regression test for `CycleADRC` with `stiff_boom=('dig',)` confirming bumpless re-entry after the second dig.
- **Dependencies:** None.
- **Responsible Agent:** Control Engineer.

### W04-14 — Unconverged Soil Contact Peaks on Coarse `50 ms` Hold Period (`18.49%` Shift) & Single-Corner Refinement Only
- **Severity:** **P3 (Low-Medium — Numerical Discretization)**
- **Location:** `dx300sim/bucket_soil.py:136-169`, `docs/soil_sensitivity.md:53-72`, `rl/28_soil_sensitivity.csv`, `rl/28_corner.csv`
- **Audited SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
- **Evidence Class:** **E2**
- **Technical Root Cause:** `SoilContact.step()` holds cutting/friction/penetration forces constant over `dt = 50 ms` while Radau integrates the stiff 8-DOF plant continuously underneath. Lab 28 already proved that halving `dt` to `25 ms` shifts contact force peaks by `18.49%`, arm pressure by `17.40%`, and B3 pin load by `17.07%`; convergence to `< 1%` required `12.5–6.25 ms` on the single corner `(30 kPa, 40°)`. Yet Labs 25, 25b, and 26 still use `dt = 50 ms` for soil contact.
- **Consequences:** Reported dig peak forces and pin loads in Labs 25/25b/26 are under-resolved in time by up to ~15–20%.
- **Recommended Fix:** Decouple the soil contact evaluation rate (e.g., `10–12.5 ms` or continuous inside `dyn()`) from the `50 ms` boom controller ZOH period, or verify convergence across sand, clay, and gravel at `12.5 ms`.
- **Acceptance Criteria:** `< 1%` peak contact force and pin load change between `dt_soil` and `dt_soil / 2` across sand, clay, and gravel.
- **Dependencies:** Coordinate with W04-01.
- **Responsible Agent:** Physics / Numerical Engineer.

---

## 9. Verification Artifacts & Reproducibility

All independent verification scripts were executed cleanly against commit `70163d6b0795e60c3447e6c9f85862e2fd86018e` without modifying any repository files:
- `ws04_verify_rigid_and_elastic.py`: Independent 3D SymPy Lagrangian derivation of $M, G, h$, passivity proof, exact symbolic $dK/dq$ vs `stiffness_gradient` (table knots, midpoints, nested FD), static equilibrium residual, and moving-link Euler rotational moment balance (`elastic_gradient` False vs True).
- `ws04_verify_soil_fee.py`: Independent SymPy FBD derivation of McKyes (1985) 2D passive earth pressure wedge ($N_\gamma, N_c, N_a, N_q, D$), symbolic proof of omitted $C_a$ in $H, V$, quantitative error table across $\alpha \in [10^\circ, 90^\circ]$ and Lab 24/25 clay trajectory, sticky-clay `ValueError` repro, and `cutting_vector` orientation check.
- `ws04_verify_controllers_and_identifiability.py`: SymPy triple-pole proof for `observe()`, independent DARE Riccati iteration for `LQRBoom`, workspace $M_{22}$ variation (`4.61x`), 8-DOF modal frequencies, boom $V_h$ convention ratio, and payload estimator coupling bias.
- `ws04_verify_misc.py`: Dimensional checks on `j1_hydraulics.py`, `boom_cyl` vs `boom_geometry` parity, paper Table 1 / Eq. (2) numerical checks, Lab 18 `I1` zero-sensitivity verification, omitted cylinder mass & axial roll inertia quantification, and L23 full `6 × 6` Jacobian SVD ($\kappa = 198.3$).
