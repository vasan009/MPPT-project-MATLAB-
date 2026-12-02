# EV Traction Motor Requirements (1 kW – 50 kW)

This note states the requirements a traction machine in the light-EV band has to
meet, where each number comes from, and how the toolbox turns them into a design.

## 1. Vehicle classes covered

| Class | Example | Mass | Top speed | Peak power | Peak torque | DC link |
|---|---|---|---|---|---|---|
| L1e | E-scooter | 150–200 kg | 45–60 km/h | 1–3 kW | 15–30 Nm | 48 V |
| L5e | E-rickshaw | 600–900 kg | 40–55 km/h | 4–8 kW | 40–70 Nm | 72 V |
| L7e | Quadricycle | 500–800 kg | 80–100 km/h | 10–15 kW | 45–70 Nm | 96–144 V |
| M1 | A-segment city car | 1100–1400 kg | 120–150 km/h | 30–50 kW | 110–160 Nm | 350–400 V |

## 2. The four sizing duty points

Traction requirements are not a single rating. Four operating points size the
machine, and different ones bind in different vehicles:

1. **Top speed, level road.** Aerodynamic drag plus rolling resistance at
   `v_max`. Sets the *maximum speed* and usually the smallest torque, but at the
   highest speed — so it is the point that decides whether the machine can be
   flux weakened far enough.
   `F = ½·ρ·Cd·Af·v² + Crr·m·g`
2. **Gradeability at speed.** Holding a specified grade (typically 20 % for
   light EVs) at a specified speed. Usually sets *continuous* torque.
   `F = ½·ρ·Cd·Af·v² + Crr·m·g·cos θ + m·g·sin θ`
3. **Grade start.** Moving off on the same grade from standstill. Sets *peak
   torque at zero speed*, and therefore the peak current and the inverter rating.
   `F = Crr·m·g·cos θ + m·g·sin θ`
4. **Acceleration.** 0 → target speed in a target time. Sets *peak power*.
   `P ≈ (λ·m·v²/2t + resistive work)/η`

`λ` is the rotating-mass factor (1.03–1.10), `η` the driveline efficiency.
Wheel force becomes motor torque through `T = F·r_w/(gear·η)` and vehicle speed
becomes motor speed through `ω = v·gear/r_w`.

## 3. Derived ratings

- **Peak torque** — the largest of the four torques (normally grade start).
- **Peak power** — the largest of the four powers (normally acceleration).
- **Corner (base) speed** — `n_base = P_peak/T_peak`, where constant torque
  gives way to constant power.
- **Maximum speed** — the top-speed point.
- **CPSR** — `n_max/n_base`, the constant-power speed ratio; 2–4 is typical for
  a single-speed light EV.
- **Continuous ratings** — roughly 45 % of peak torque and 55 % of peak power
  for a 30-minute S1 rating; the drive-cycle RMS torque is the real check.

## 4. Requirements beyond the duty points

| Requirement | Typical target | Why |
|---|---|---|
| Peak efficiency | > 93 % | range |
| Cycle-average efficiency | > 88 % | range under real duty, not at one point |
| Torque density | 2–5 Nm/kg | unsprung/packaged mass |
| Power density | 0.5–2 kW/kg | packaging |
| Torque ripple | < 5 % of rated | NVH, driveline excitation |
| Overload | 2–3× continuous for 30 s | grade start, overtake |
| Max electrical frequency | < 1 kHz | core loss, switching frequency |
| Current density | 4–6 A/mm² natural, 6–9 forced air, 10–15 water | thermal |
| Airgap flux density | 0.75–0.95 T | saturation of teeth/yoke |
| Electric loading | 18–30 kA/m air, up to 45 kA/m water | thermal |
| Protection / insulation | IP67, class H (180 °C) | environment |
| Demagnetisation margin | no irreversible loss at 150 °C and peak current | magnet safety |

## 5. Machine type selection

| | IPM | SPM | Induction | SynRM |
|---|---|---|---|---|
| Torque density | high | highest | moderate | moderate |
| Field weakening | good (saliency helps) | limited | wide | wide |
| Efficiency at light load | high | high | lower (rotor loss) | high |
| Magnet cost / supply risk | medium | high | none | none |
| Spin (uncontrolled generation) risk | yes | yes | no | no |
| Control complexity | high (MTPA + FW) | medium | medium | high |

The toolbox models all four. The d axis is always taken as the *low-permeance*
axis, so `Ld ≤ Lq` for every type and a reluctance machine is simply the case
`λ_m = 0` — the same torque, MTPA and flux-weakening equations then apply
unchanged.

## 6. The flux-weakening constraint (and the toolbox's main honest limitation)

Deep flux weakening requires the characteristic current to be no larger than the
inverter current:

```
I_ch = λ_m / Ld ≤ I_max
```

For a machine sized by shear stress, the ratio turns out to be independent of the
number of turns:

```
I_max/I_ch  =  8·μ0·T / (π³ · B² · p · g_eff,d · D · L)
```

Turns therefore trade current against voltage and set the corner speed, but they
cannot buy flux-weakening range. Range comes only from higher shear stress
(better cooling), a larger diameter, fewer poles, or a larger effective d-axis
airgap.

Small, air-cooled machines in this band typically land at `I_max/I_ch ≈ 0.2–0.5`.
The consequence, which the toolbox reports rather than hides: the corner point is
pushed up towards maximum speed, the machine holds close to constant torque
instead of constant power, and the drive over-delivers peak power relative to the
acceleration requirement — meaning an oversized inverter. `evDesignReport` flags
this as `wideFieldWeakening` / `powerWellMatched`, and the levers are a higher
DC-link voltage, a higher-saliency rotor, better cooling, or a lower gear ratio.

## 7. How the toolbox sizes the machine

1. Cooling class fixes the electric loading `A` and current density `J`; machine
   type fixes the airgap flux density `B`. Shear stress follows from them:
   `σ = k_sig · kw · A · B / √2` — consistent by construction.
2. Rotor volume from `T = 2·σ·V_rotor`; aspect ratio splits it into `D` and `L`.
3. Pole count targets ≈ 150 Hz at the corner point; slot count is capped so the
   tooth stays manufacturable.
4. Stator current comes from the electric loading, **not** from the torque
   demand, so torque is an output of the geometry.
5. The winding is found by search: the highest turn count (lowest current, lowest
   loss) whose torque-speed envelope still covers all four duty points. If no
   winding works, the DC-link voltage escalates one standard level and the search
   repeats.
6. The rotor volume is then corrected against the torque actually produced and
   steps 2–5 repeat until the two agree within 5 %.

## 8. What this is and is not

It is a self-consistent analytical first pass: magnetic circuit at the
fundamental, linear iron, lumped dq parameters, Steinmetz core loss, no
saturation of `Ld`/`Lq` with current, no cross-coupling, no slot harmonics, no
thermal network, no rotor structural check. Use it to set the main dimensions,
winding and inverter ratings, and to seed an FEA study and the Simulink drive
model — not to sign off a design.
