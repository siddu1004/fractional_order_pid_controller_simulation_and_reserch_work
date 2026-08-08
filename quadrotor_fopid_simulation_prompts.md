# Quadrotor FOPID Simulation — Segregated Prompt Set

Source: synthesized from Delgado-Reyes et al. and Rosmadi/Devan et al. (Tello EDU FOPID paper),
cross-checked against the messy "analytical report" you got from ChatGPT deep research.

Each block below is a **self-contained prompt** you can feed one at a time (to Anigravity, MATLAB,
Python, or another LLM) to rebuild the simulation step by step. They're ordered so each one depends
only on the outputs of the ones before it.

---

## PROMPT 1 — Plant Model (nonlinear dynamics)

> Build a 6-DOF quadrotor model using Newton–Euler equations. Use these 12 states:
> `X = [φ, φ̇, θ, θ̇, ψ, ψ̇, x, ẋ, y, ẏ, z, ż]`
> (roll, pitch, yaw and their rates; x/y/z position and their rates).
>
> Inputs: `U = [u, τφ, τθ, τψ]` (total thrust, roll moment, pitch moment, yaw moment).
>
> Equations of motion:
> ```
> φ̈ = [(Iyy − Izz)·θ̇·ψ̇ + τφ] / Ixx
> θ̈ = [(Izz − Ixx)·φ̇·ψ̇ + τθ] / Iyy
> ψ̈ = [(Ixx − Iyy)·φ̇·θ̇ + τψ] / Izz
> ẍ = (u/m)·(cosψ·sinθ·cosφ + sinψ·sinφ)
> ÿ = (u/m)·(sinψ·sinθ·cosφ − cosψ·sinφ)
> z̈ = (u/m)·cosθ·cosφ − g
> ```
>
> Use parameters: mass m = 1.3 kg, Ixx = Iyy = 0.02 kg·m², Izz = 0.04 kg·m², arm length l = 0.25 m.

**Why this order:** everything downstream (linearization, controllers, allocation) needs this
nonlinear model defined first.

---

## PROMPT 2 — Linearize About Hover

> Linearize the nonlinear model above about the hover equilibrium (φ=θ=ψ=0, z=0) to get
> `Ẋ = AX + BU`, output `Y = X` (C = I₁₂ₓ₁₂, D = 0).
>
> Key structural facts to preserve:
> - A has gravity coupling terms: A(x,θ) = g, A(y,φ) = −g (pitch/roll leaning creates x/y acceleration).
> - B: τφ → φ̈ (gain l/Ixx), τθ → θ̈ (gain l/Iyy), τψ → ψ̈ (gain l/Izz), u → z̈ (gain 1/m).
> - All other off-diagonal terms are zero (roll/pitch/yaw are otherwise decoupled from each other).
>
> Output the explicit A and B matrices.

---

## PROMPT 3 — Justify Integer-Order Plant (Model A)

> Confirm the plant itself stays **integer-order** (standard Newtonian dynamics) — do NOT use
> fractional derivatives in the plant equations. Fractional calculus is only applied later,
> inside the *controller*, not the physical model. State this explicitly as a design decision
> before writing controller code.

---

## PROMPT 4 — Decoupled SISO FOPID Controllers (one per axis)

> Design four independent FOPID controllers, one each for roll (φ), pitch (θ), yaw (ψ), and
> altitude (z). Each has the form:
> ```
> U_c(s) = Kp + Ki·s^(−α) + Kd·s^β
> ```
> Fractional orders: α = 0.98, β = 0.02 (validated experimentally in the Tello EDU paper).
>
> Approximate each fractional term `s^(−α)` and `s^β` using a **refined Oustaloup filter**:
> - Filter order N = 5
> - Frequency range: 10⁻⁵ to 10⁵ rad/s
>
> Error signals:
> - Roll/pitch/yaw loops use angle error (e.g. `e_φ = φ_ref − φ`)
> - Altitude loop uses `e_z = z_ref − z`
>
> Gains to start from (per-axis, tune later): Kp ≈ 1.87–7.33, Ki ≈ 1.29–9.75, Kd ≈ 0.83–4.46
> (see Table 2 of the Tello paper for per-case values).

---

## PROMPT 5 — Control Allocation (thrust/moments → rotor speeds)

> Map the 4 controller outputs (u, τφ, τθ, τψ) to 4 individual rotor thrusts (f1–f4) for a "+"
> configuration:
> ```
> f1 = u/4 − τθ/(2l) + τψ/(4b)
> f2 = u/4 − τφ/(2l) − τψ/(4b)
> f3 = u/4 + τθ/(2l) + τψ/(4b)
> f4 = u/4 + τφ/(2l) − τψ/(4b)
> ```
> where l = arm length, b = rotor drag coefficient. Verify: Σfi = u, and the differential terms
> reproduce τφ, τθ, and yaw torque from differential rotor drag.

---

## PROMPT 6 — Stability Check

> Verify closed-loop stability using Matignon's fractional stability criterion: for a commensurate
> fractional system, all eigenvalues λ must satisfy `|arg(λ)| > α·π/2`, where α is the largest
> fractional order used (≈0.98 here). Compute and report closed-loop eigenvalues for both the
> PID and FOPID versions of each loop.

---

## PROMPT 7 — Simulation Settings

> Configure the solver:
> - Integration method: RK4 (fixed-step)
> - Time step: Δt = 0.025 s (25 ms)
> - Run length: 90 s for baseline hover tests, up to 300 s for long-duration runs
> - Initial conditions: φ=θ=ψ=0, x=y=z=0

---

## PROMPT 8 — Baseline Hover Test Cases (reproduce literature results)

> Run hover simulations at these exact setpoints, each for both PID and FOPID controllers,
> at yaw ψ = 0 rad and ψ = 0.5 rad:
> - **Pref1**: (x, y, z) ≈ (22.94, 22.65, 11.40) m
> - **Pref2**: (x, y, z) ≈ (19.93, 19.77, 9.43) m
>
> Record: overshoot, settling time, steady-state error, MSE of position error.
> Expect FOPID to show lower MSE and faster convergence than classical PID.

---

## PROMPT 9 — Fault & Disturbance Scenarios

> Add these test cases on top of the baseline model:
>
> | Scenario | Trigger | Details |
> |---|---|---|
> | Single-rotor failure | t = 30 s | Rotor 1 thrust → 0 |
> | Double-rotor failure | t = 30 s | Two opposite rotors (e.g. 1 & 3) disabled |
> | Rotor degradation | t = 30 s | One rotor loses 50% thrust (masking-tape analog) |
> | Lateral wind gust | t = 20 s, lasts 5 s | 2 N force along +x |
> | Sensor noise | continuous | Gaussian noise, std dev = 1° on attitude readings |
>
> For each, record: crash/no-crash, position drift, recovery time to stable hover, overshoot.
> Compare PID vs FOPID vs (optionally) a coupled fractional state-feedback controller.

---

## PROMPT 10 — Parameter Optimization

> Tune (Kp, Ki, Kd, α, β) per loop using Particle Swarm Optimization or Differential Evolution.
> Objective function: integral absolute error (IAE) + control effort penalty.
> Constraints: α, β ∈ (0, 2). Run separate optimizations for the PID-only case (tune Kp, Ki, Kd
> only) and the FOPID case (also tune α, β). Confirm the optimizer converges near α≈0.98, β≈0.02.

---

## PROMPT 11 — Outputs & Metrics to Plot

> Generate plots for: x, y, z, φ, θ, ψ time histories, and control error signals, for every
> scenario in Prompts 8–9. Compute and tabulate: MSE (x, y, z), max overshoot, settling time,
> rise time. Compare PID vs FOPID side by side in one table per scenario (mirror Table 1/2 style
> from the source report).

---

## PROMPT 12 (Optional/Advanced) — Coupled Fractional-State Controller

> Beyond the 4 decoupled SISO loops, design a MIMO fractional state-feedback law:
> ```
> u(t) = −Kp·X(t) − Ki·D_t^(−α)·X(t)
> ```
> where `D_t^(−α)` is a Riemann–Liouville fractional integral applied per state. This lets
> cross-axis errors (e.g. pitch error) influence roll input directly. This is a novel extension
> beyond both source papers — treat it as a stretch goal, not a required reproduction step.

---

### How to use this
Run Prompts 1–8 first to get a working baseline (nonlinear model → linearization → FOPID loops →
allocation → basic hover reproduction). Prompts 9–11 extend it into the fault-tolerance study.
Prompt 12 is the one genuinely new contribution beyond the two papers — save it for last since it
has no literature validation to check against.
