# J1 • honest limits (W-0) and Model section plan

> **Historical writing plan, 15 December.** Use the [engineering review](engineering_review.md),
> [soil sweep](soil_sensitivity.md), [Simscape replay](moving_arm.md) and current CSVs
> for numerical claims. Earlier force, pressure, timing and calibration statements
> below are superseded. In particular the prescribed-path clay arm ratio is 59.0%.
> Field validation is outstanding.

Status: 15 Dec 2026. Numbers come from the repo runs of 15 Dec 2026 (B1, P1 final, L22-L25). Anything not
yet verified against a primary source is marked [CHECK]. Ahmed writes the prose; this file is the plan.

---

## Part 1 - W-0: honest limits

| # | Limit | Numbers / source | Effect on the results | Fix / next step |
|---|---|---|---|---|
| 1 | Soil parameters are textbook estimates | sand rho 1600 kg/m3, c 0, phi 32 deg; clay 1800 kg/m3, c 30 kPa, phi 20 deg; gravel 1900 kg/m3, phi 40 deg; delta = 2/3 phi, c_a = c/2 (dx300sim/soil.py) | Absolute soil forces and dig energy (66 / 151 / 128 kJ with digging mode) are indicative, not site values | The soil sweep covers c and phi. Calibrate on measured cylinder pressures |
| 2 | Teeth area and penetration resistance estimated | 5 teeth x 50 x 30 mm = 0.0075 m2; sigma_pen 1.0 / 1.5 / 3.0 MPa (sand / clay / gravel) | Penetration term 7.5 / 11.3 / 22.5 kN; dominant in gravel at shallow depth | Cite a penetration-resistance source or show the sensitivity |
| 3 | FEE rake angle clipped to [10, 90] deg | Blade angle on the Lab 21 dig path 61-115 deg; values above 90 deg are clipped | Cutting force in the last part of the dig (bucket curled past vertical) is approximate | State it; option: switch to a curl-phase model (bucket rotation) |
| 4 | Soil force held over each 0.05 s control step | Lab 25 SoilContact (zero-order hold) | Soil sweep peak contact changes by up to 18.49% when halving the update period | Report paired periods and refinement |
| 5 | ~~Pin forces do not include the soil force yet~~ RESOLVED 16 Dec 2026 | flex8dof_pins.pin_forces now takes the soil force (tau_ext / F_tip_ext); tests/test_l25_pins_soil.py; results rl/25b_pin_loads_soil.csv | Dig-phase pin loads now include soil | Quote dig pin loads from rl/25b_pin_loads_soil.csv |
| 6 | Arm and bucket cylinder mounting pins are MathWorks defaults | Excavator-Simscape Design A; arm pins give only ~115 deg of arm travel from the 1.755 m stroke (DX300 needs ~130 deg) | Joint limits cannot come from the cylinder strokes; arm / bucket cylinder moment arms approximate | Joint limits taken from the literature (item 7); real pins from the dealer drawing |
| 7 | Joint limits and boom foot from a non-peer-reviewed sibling-machine preprint | Shahna et al. 2026, Preprints.org 202610.1019, DX300LC-5: boom foot (0.120, 1.85) m, arm -160..-30 deg, bucket -145..47 deg | Working range depends on these | Independent check: own identification from the brochure gave (0.101, 1.761) m and arm -163..-26 deg -> agreement 2-9 cm, 3-4 deg |
| 8 | Cylinder closed lengths only reported, not verified | DX300LCA: boom 2000 / 1440, arm 2345 / 1755, bucket 1710 / 1150 mm (Scribd spec sheet via Gemini) [CHECK]; the dynamics still use boom closed 2.010 m (DX300LC-5) | Boom range 1 % different between L23 (2.000) and the dynamics (2.010) | Verify on the spec sheet; then use one value everywhere |
| 9 | Bucket width ambiguity | 1.334 m (Dx300.pdf shipping-weight line, used now) vs 1.376 m (preprint) vs 1.442 m (attachment book, 230104-00580C) [CHECK] | Fill factor and cutting force scale with width before saturation at capacity | Confirm the column meaning; report sensitivity |
| 10 | Bucket mass | Model 1120 kg vs 1100 kg (DX300LC-5 OEM sheet) [CHECK: 1090 kg in an unlabelled DX300LCA table] | ~2 % on bucket gravity torque | Switch to the OEM value when confirmed |
| 11 | Uncapped oil torque | Both directions above the magnitude limit in aggregate (either side counted once per move) — PD 42/400, ADRC 42/400, LQR 157/400. Capped runs have zero | Algebraic limiting cannot validate transient relief | See engineering review |
| 12 | Swing pressure | Lab 24 peak 256.5 bar versus 275 bar assumed | Shared flow absent | Verify relief units and supply |
| 13 | Quasi-static vs closed-loop clay result differ | Corrected planned-path arm demand 59.0% of relief. Closed-loop digging mode gives 2.04 deg peak arm error, 0.262 m depth and 138.8 bar dig arm peak | The planned path is not exactly what the machine does under load | Discuss as a finding, not hide it |
| 14 | No real-machine data | Validation is against the DX300LCA working-range brochure (Dx300.pdf p.12) and ISO 6015 digging forces only | Report geometry checks and calibration separately. Physical validation remains open | Quarry or dealer data later; say it plainly in title/abstract wording |
| 15 | L23 working-range errors | A +0.35 %, B +0.66 %, C +1.60 %, F -1.36 %, G -2.63 %, L +2.32 % | G and L slightly outside the 2 % target | Real pins from the dealer; else state the band |
| 16 | Free-space controllers vs digging | Economical boom PD: soil lifts the bucket (sand 0.086 m, clay 0.014 m, gravel 0.026 m depth); digging mode (valve-like loop) 0.338 / 0.262 / 0.293 m | The dig result depends on the controller in the dig phase | This is a contribution; keep both rows in the paper |
| 17 | Arm / bucket / swing flow sharing not modelled | Only the boom has the pump-flow limit; lift + swing overlap in Lab 24 assumes enough flow | Cycle time 18.0 s may be slightly optimistic | Shared-pump model (Simscape 3D-2 / later lab) |

---

## Part 2 - Model section plan (format: per paragraph -> number of sentences; per sentence Meaning -> Words -> Skeleton -> Pattern)

### 2.1 Machine and geometry - 2 paragraphs

**Paragraph 2.1.1 (4 sentences): the machine and what is official**

S1
- Meaning: the case machine is a 30 t class crawler excavator, Doosan DX300LCA; standard front.
- Words: crawler excavator, standard front attachment, mono boom, arm, bucket.
- Skeleton: case study + DX300LCA + boom 6.245 m + arm 3.10 m + bucket 1.27 m3.
```latex
The case study is a Doosan DX300LCA crawler excavator with the standard front attachment: a $6.245\,\mathrm{m}$ mono boom, a $3.10\,\mathrm{m}$ arm and a $1.27\,\mathrm{m^3}$ bucket.
```
S2
- Meaning: masses and cylinder sizes from official documents.
- Words: boom mass, arm mass, bore, rod, stroke, official.
- Skeleton: masses 2330 / 1050 kg + boom cylinders 2 x 140/95 x 1440 + arm 150/105 x 1755 + bucket 140/90 x 1150 (official).
```latex
The boom and arm masses ($2330\,\mathrm{kg}$ and $1050\,\mathrm{kg}$) and the cylinder sizes (boom $2\times140/95\times1440\,\mathrm{mm}$, arm $150/105\times1755\,\mathrm{mm}$, bucket $140/90\times1150\,\mathrm{mm}$) are taken from the manufacturer documents.
```
S3
- Meaning: what is not public and where it comes from.
- Words: boom foot pin, joint limits, sibling machine, preprint.
- Skeleton: boom foot (0.120, 1.85) m + arm -160..-30 deg + bucket -145..47 deg + Shahna et al. DX300LC-5.
```latex
The boom-foot pin position $(0.120,\,1.85)\,\mathrm{m}$ and the arm and bucket joint ranges ($-160^\circ$ to $-30^\circ$ and $-145^\circ$ to $47^\circ$) are not published for the DX300LCA and are taken from a model of the sibling DX300LC-5 with the same front \cite{Shahna2026}.
```
S4
- Meaning: independent check of those values.
- Words: identified independently, working-range diagram, agree within.
- Skeleton: own identification from brochure (0.101, 1.761) m + arm -163..-26 deg + agree within 9 cm and 4 deg.
```latex
Identifying the same quantities independently from the official working-range diagram gave $(0.101,\,1.761)\,\mathrm{m}$ and an arm range of $-163^\circ$ to $-26^\circ$, which agrees with the literature values within $9\,\mathrm{cm}$ and $4^\circ$.
```

**Paragraph 2.1.2 (3 sentences): validation of the working range (Table X)**

S1
- Meaning: the model's working range is compared with the brochure, nothing fitted.
- Skeleton: six dimensions + Table X + no parameter fitted.
```latex
Table~\ref{tab:range} compares six working-range dimensions of the model with the DX300LCA specification; no parameter was fitted to these values.
```
S2
- Meaning: the numbers.
- Skeleton: reach 10.783 vs 10.745 (+0.35 %), ground reach +0.66 %, depth 7.498 vs 7.380 (+1.60 %), height -1.36 %, pin height -2.63 %, min reach 0.639 vs 0.625 (+2.32 %).
```latex
The maximum reach ($10.783$ vs.\ $10.745\,\mathrm{m}$, $+0.35\,\%$), the reach at ground level ($+0.66\,\%$), the digging depth ($7.498$ vs.\ $7.380\,\mathrm{m}$, $+1.60\,\%$) and the digging height ($-1.36\,\%$) agree within $2\,\%$, while the bucket-pin height ($-2.63\,\%$) and the minimum reach ($0.639$ vs.\ $0.625\,\mathrm{m}$, $+2.32\,\%$) are slightly outside this band.
```
S3
- Meaning: reason for the two outliers.
- Skeleton: arm/bucket cylinder mounting pins estimated -> limits from literature.
```latex
The two larger deviations are attributed to the estimated arm and bucket cylinder mounting pins, which are not published by the manufacturer.
```

Table X rows (from rl/23_working_range.csv): A max digging reach 10.745 / 10.783 / +0.35; B reach at ground 10.550 / 10.620 / +0.66; C max digging depth 7.380 / 7.498 / +1.60; F max digging height 10.310 / 10.169 / -1.36; G max bucket-pin height 8.855 / 8.622 / -2.63; L min digging reach at ground 0.625 / 0.639 / +2.32.

### 2.2 8-DOF flexible-joint dynamics - 1 paragraph (4 sentences)

S1
- Meaning: 4 link angles + 4 actuator angles = 8 DOF.
- Skeleton: swing, boom, arm, bucket + link q + actuator theta + 8 DOF.
```latex
The upper body is modelled with four link angles $\mathbf{q}=[q_1,q_2,q_3,q_4]^\top$ (swing, boom, arm, bucket) and four actuator angles $\boldsymbol{\theta}$, giving eight degrees of freedom.
```
S2
- Meaning: link equation.
- Skeleton: M qdd + h + G = spring + damper (+ external).
```latex
\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{h}(\mathbf{q},\dot{\mathbf{q}})+\mathbf{G}(\mathbf{q})=\mathbf{K}(\mathbf{q})(\boldsymbol{\theta}-\mathbf{q})+\mathbf{D}(\dot{\boldsymbol{\theta}}-\dot{\mathbf{q}})+\boldsymbol{\tau}_{\mathrm{ext}}
```
S3
- Meaning: actuator equation and oil stiffness from bulk modulus.
- Skeleton: J thdd + B thd + spring = tau; beta 1.5 GPa.
```latex
\mathbf{J}\ddot{\boldsymbol{\theta}}+\mathbf{B}\dot{\boldsymbol{\theta}}+\mathbf{K}(\mathbf{q})(\boldsymbol{\theta}-\mathbf{q})+\mathbf{D}(\dot{\boldsymbol{\theta}}-\dot{\mathbf{q}})=\boldsymbol{\tau}_{\mathrm{limited}}-\boldsymbol{\tau}_{\mathrm{loss}},\qquad \beta=1.5\,\mathrm{GPa}
```
(text: the joint stiffness $\mathbf{K}(\mathbf{q})$ comes from the oil column of each cylinder with bulk modulus $\beta=1.5\,\mathrm{GPa}$ and changes with the piston position.)
S4
- Meaning: external torque from soil enters through the Jacobian.
- Skeleton: tau_ext = J^T F_soil (dig phase only).
```latex
During digging the bucket-soil force acts through $\boldsymbol{\tau}_{\mathrm{ext}}=\mathbf{J}^\top(\mathbf{q})\,\mathbf{F}_{\mathrm{soil}}$, where $\mathbf{J}$ is the planar Jacobian of the tooth tip.
```

### 2.3 Hydraulic limits - 1 paragraph (3 sentences)

S1
- Meaning: main relief official.
- Skeleton: 330 kgf/cm2 = 323.6 bar + caps cylinder torque.
```latex
The main relief valve is set to $330\,\mathrm{kgf/cm^2}=323.6\,\mathrm{bar}$, which caps the torque each cylinder can apply at the current moment arm.
```
S2
- Meaning: swing relief and boom losses.
- Skeleton: swing motor relief 275 bar + boom friction + pump flow 494 L/min.
```latex
The swing motor is limited to $275\,\mathrm{bar}$, and the boom actuator includes cylinder friction and the pump-flow limit of $494\,\mathrm{L/min}$.
```
S3
- Meaning: limitation stated.
- Skeleton: command cap versus optional transmitted torque cap.
```latex
Command saturation alone permits transient excursions beyond the nominal pressure. The optional transmitted torque limit excludes these excursions by construction.
```
[CHECK: swing relief 275 bar source; pump flow 494 L/min marked OFFICIAL in flex8dof.py]

### 2.4 Bucket-soil model - 3 paragraphs

**Paragraph 2.4.1 (3 sentences): FEE cutting force**

S1
- Meaning: cutting force from the fundamental earthmoving equation.
- Skeleton: Reece 1964 + McKyes 1985 + wedge.
```latex
The cutting force of the bucket edge follows the fundamental earthmoving equation of Reece \cite{Reece1964} in the wedge form of McKyes \cite{McKyes1985}:
```
S2 (equation)
```latex
P=\left(\gamma g d^{2}N_{\gamma}+c\,d\,N_{c}+c_{a}d\,N_{a}+q\,d\,N_{q}\right)w
```
S3 (factors + critical angle)
```latex
N_{\gamma}=\frac{\cot\alpha+\cot\beta}{2D},\quad N_{c}=\frac{1+\cot\beta\cot(\beta+\phi)}{D},\quad N_{a}=\frac{1-\cot\alpha\cot(\beta+\phi)}{D},\quad N_{q}=\frac{\cot\alpha+\cot\beta}{D},
D=\cos(\alpha+\delta)+\sin(\alpha+\delta)\cot(\beta+\phi)
```
(text: the failure angle $\beta$ is the one that minimises $P$; $H=P\sin(\alpha+\delta)$, $V=P\cos(\alpha+\delta)$.) [CHECK equation numbers in McKyes 1985]

**Paragraph 2.4.2 (3 sentences): five components and fill**

S1
- Skeleton: five components after Hemami 1994, Luengo et al. 1998.
```latex
Following \cite{Hemami1994,Luengo1998}, the bucket load has five parts: cutting, the weight and inertia of the soil in the bucket, floor friction $\tan\delta\,m_s g$ and tooth penetration $\sigma_{\mathrm{pen}}A_{\mathrm{t}}$.
```
S2
- Skeleton: fill = swept volume capped at 1.27 m3, width 1.334 m.
```latex
The bucket collects the swept volume $\dot V=w\,d\,\lVert\mathbf{v}_{\mathrm{tip}}\rVert$ up to its heaped capacity of $1.27\,\mathrm{m^3}$, with $w=1.334\,\mathrm{m}$ and soil mass $m_s=\rho V$.
```
S3
- Skeleton: in closed loop the soil mass is added to the bucket each step (weight + inertia from physics).
```latex
In the closed-loop simulation $m_s$ is added to the bucket mass at every control step of $0.05\,\mathrm{s}$, so the weight and inertia of the soil follow from the dynamics.
```

**Paragraph 2.4.3 (2 sentences): soils and quasi-static check**

S1
- Skeleton: three soils + parameters (textbook, estimated).
```latex
Three soils are used: loose sand ($\rho=1600\,\mathrm{kg/m^3}$, $\phi=32^\circ$), medium clay ($1800\,\mathrm{kg/m^3}$, $c=30\,\mathrm{kPa}$, $\phi=20^\circ$) and dense gravel ($1900\,\mathrm{kg/m^3}$, $\phi=40^\circ$).
```
S2
- Skeleton: quasi-static on planned path: totals 28.101 / 75.022 / 47.254 kN, arm relief use 13.5 / 59.0 / 35.7 %.
```latex
Along the planned dig path the peak bucket loads are $28.101$, $75.022$ and $47.254\,\mathrm{kN}$, and the arm cylinder would need $13.5$, $59.0$ and $35.7\,\%$ of its relief pressure.
```

### 2.5 Working cycle - 1 paragraph (3 sentences)

S1
- Skeleton: dig -> lift+swing (overlapped) -> dump -> swing back; trapezoidal joint profiles.
```latex
The working cycle consists of digging, boom lift overlapped with a $90^\circ$ swing to the truck, dumping and swinging back, each joint following a synchronised trapezoidal profile.
```
S2
- Skeleton: 18.0 s vs 23.9 s sequential; dwell 0.2 s.
```latex
Overlapping the lift with the swing and holding each pose for $0.2\,\mathrm{s}$ shortens the cycle from $23.9\,\mathrm{s}$ to $18.0\,\mathrm{s}$, within the $18$--$20\,\mathrm{s}$ typical of this machine class.
```
S3
- Skeleton: energy without soil 441 kJ drive, 282 kJ recoverable; average power.
```latex
Without soil the cycle needs $440.6\,\mathrm{kJ}$ of actuator drive energy, of which $282.1\,\mathrm{kJ}$ is returned by lowering and braking motions and could be recovered.
```
[CHECK "18-20 s typical": needs a citation or a brochure cycle time]

---

## Action list for Ahmed
1. Write 2.1-2.5 in your own words from the patterns above (AI limit 20 %).
2. Verify the [CHECK] items: cylinder closed lengths (Scribd), bucket width column, bucket mass, swing relief source, McKyes equation numbers, 18-20 s citation.
3. Add the BibTeX entries: Reece1964, McKyes1985, Hemami1994, Luengo1998, Shahna2026.
4. Send each finished subsection for review (Claude checks facts, English and LaTeX).
