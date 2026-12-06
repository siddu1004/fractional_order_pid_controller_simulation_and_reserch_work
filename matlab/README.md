# MATLAB simulation reproduction of the Tello EDU FOPID paper

Paper: N. H. B. Rosmadi, K. Bingi, P. A. M. Devan, R. Korah, G. Kumar, B. R. Prusty, M. Omar,
*"Fractional-Order Control Algorithm for Tello EDU Quadrotor Drone Safe Landing during
Disturbance on Propeller"*, Drones 2024, 8, 566 (`../drones-08-00566-v2.pdf`).

## Why a "reproduction" has to be a simulation twin

The paper reports **hardware experiments only**: a Tello EDU follows a floor line with its
camera while masking tape on one or two propellers disturbs it. It runs no numerical
simulation. This folder rebuilds that experiment in simulation, using every equation, number
and test case the paper gives, so the claim "FOPID handles the propeller disturbance better
than PID" can be checked in a setting where the controller really closes the loop.

The authors' published code (`KishoreBingi/Fractional-Order-Control-Algorithm-for-Tello-EDU-Quadrotor-Drone`)
differs from the paper in three ways that matter. They are why this is a fresh build rather
than a port:

1. The PID/FOPID output (`lr`) is computed but never sent. `send_rc_control(0, fSpeed, 0, curve)`
   steers with a fixed lookup table, so in the experiments the controller did not act on the drone.
2. The FOPID uses a direct Grünwald-Letnikov / Riemann-Liouville sum, not the refined
   Oustaloup filter of Eq. (3).
3. Differential evolution scored candidate gains on `np.random.random()*480`, not on a model
   of the drone.

This simulation follows the **paper as written**: Fig. 4 architecture, Eqs. (1)-(3), Table 2
gains, DE tuning on the real closed loop.

## What maps to what

| Paper | Here |
|---|---|
| Eq. (1) PID `Kp + Ki/s + Kd s` | `build_controller('PID', ...)`, derivative filtered with Tf = 5 ms |
| Eq. (2) FOPID `Kp + Ki s^-λ + Kd s^μ`, λ = 0.98, μ = 0.02 | `build_controller('FOPID', ...)` |
| Eq. (3) refined Oustaloup, N = 5, [1e-5, 1e5] rad/s, b = 10, d = 9 | `oustaloup_refined.m`. `s^-λ` is built as `(1/s)·s^(1-λ)` because Eq. (3) only holds for positive orders |
| Fig. 4: trajectory planner → PID/FOPID on roll, pitch, yaw → rotational and motor dynamics | `closed_loop_rhs.m` (altitude has a loop too, so the drone holds height) |
| Table 2 gains, one set per case | `paper_cases.m`, applied to all four loops |
| Section 3.3.1 DE tuning, cost = sum of absolute errors, bounds (0, 10) | `tune_gains_de.m` (DE/rand/1/bin, 20 × 40, cost on a 40 s disturbed flight) |
| Section 4.1 cases 1-4 (one CCW, one CW, both CCW, both CW taped) | `make_scenario.m`. R1/R2 are CCW, R3/R4 are CW (diagonal pairs) |
| Section 4.2 / Fig. 7 line tracking, undisturbed vs case 2 | `fig_line_tracking_healthy_vs_case2.png` |
| Figs. 10-13 roll/pitch/yaw vs time + 3-D trajectory, PID top / FOPID bottom | `fig_caseN_paper.png`, `fig_caseN_de.png` |
| Table 3 completion time | "Table 3 equivalent" in `results/RESULTS.md` |
| Table 4 High/Low rating | "Table 4 equivalent": numeric RMS and peak values |

## Modelling decisions and assumptions (read before quoting numbers)

- **Plant parameters are estimates.** The paper gives none and no published Tello
  identification exists. Mass 80 g (DJI spec). Inertia, arm length, rotor torque ratio and
  motor lag are scaled from the Crazyflie 2.x. Everything is in `tello_params.m` and tagged
  `[EST]` or `[PAPER]`.
- **Tello onboard firmware.** The paper's controllers run on a PC and command the Tello over
  the SDK, so the drone's own proportional rate loops (and vertical-speed loop) sit between the
  controller and the motors. They are identical for PID and FOPID. Without them the FOPID could
  not stabilise the drone at all: with μ = 0.02 its "derivative" term adds only 1.8° of phase
  lead.
- **Gain units.** Table 2 gains were tuned on camera pixels. Here they map
  attitude error (rad) and altitude error (m) to the body-rate (rad/s) and climb-rate (m/s)
  setpoints the Tello accepts. Results are given for Table 2 used as-is **and** for DE-retuned gains.
- **Masking tape** = constant thrust loss on the taped rotor(s) (default 12 %) plus 24 % more
  reaction torque per unit of thrust, present from the moment the controller takes over at
  t = 0. A 0-50 % sweep shows how the conclusions depend on that choice.
  Propeller vibration and imbalance are not modelled.
- **Line-tracking task.** 15 m straight line at 1 m height. Forward speed follows the
  authors' `speedTab` (20 cm/s centred, 15 cm/s off-centre, creep at the extremes). Steering
  is by yaw toward the line, like their `curve` command.
- **Stability.** Both controllers become finite-dimensional state-space systems, so stability is
  checked directly from closed-loop eigenvalues (`check_stability.m`). Matignon's criterion
  applies to the ideal fractional system, not the implemented one.

## Interactive demo (for presentations)

```matlab
cd matlab
fopid_demo_app
```

A window opens with the controls on the left and six views on the right.

| Control | What it does |
|---|---|
| Disturbance case | Healthy, paper cases 1-4, or *Custom rotors* (tick any of R1-R4) |
| Tape thrust loss | 0-60 % thrust loss on each taped rotor (paper default 12 %) |
| Controllers | Compare PID vs FOPID side by side, or one at a time |
| Gains | Paper Table 2, DE-retuned, or *Custom* (edit Kp, Ki, Kd, λ, μ yourself) |
| Line length, animation speed | Task length (m) and playback speed (1x-40x) |
| Run / Replay / Stop / Export | Simulate (a few seconds), replay the 3-D flight, stop it, or save every tab as PNG to `results/demo_exports/` |

| View | Shows |
|---|---|
| Flight animation | 3-D drone(s) flying the line. PID orange, FOPID blue, taped propellers red, drone drawn 4x size |
| Roll / pitch / yaw | Attitude against time (the paper's Figs. 10-13) |
| Path & altitude | Top-view drift from the line, and height |
| Metrics | Completion time next to the paper's Table 3, RMS/peak attitude, drift, IAE, stability |
| Oustaloup filter | Bode plot of Eq. (3) against the ideal s^μ and s^-λ for the λ, μ you set |
| Stability | Closed-loop poles at hover for each controller |

A suggested sequence for showing it:

1. Case 2, Table 2 gains, Compare: the paper's claim. FOPID finishes sooner with less drift.
2. Case 4 with the same settings: two diagonal propellers. No difference, unlike the paper.
3. Case 2, DE-retuned gains: tuned fairly, the gap closes.
4. Custom: raise μ to 0.5 to give the FOPID real derivative action, or push the thrust loss to 40 % to see both controllers crash.

## Running the full batch

Requires MATLAB R2024b or newer and the Parallel Computing Toolbox (only for speed: replace
`parfor` with `for` to run without it). No other toolbox is needed.

```matlab
cd matlab
run_all            % everything, reusing results/de_gains.mat if it exists (~3 min)
run_all('retune')  % also rerun differential evolution (~10-15 min on 16 cores)
```

Single flight:

```matlab
P = tello_params(); C = paper_cases(P);
K = build_controller('FOPID', C(2).gains_paper, P);
o = simulate_flight(P, K, make_scenario(P, C(2).rotors));
M = compute_metrics(o, P)
```

## Files

| File | Purpose |
|---|---|
| `fopid_demo_app.m` | Interactive demo window (controls, 3-D animation, plots, metrics) |
| `run_all.m` | Master script: validation, tuning, stability, 4 cases, Fig. 7 analogue, sweep, report |
| `tello_params.m` | All parameters, tagged `[PAPER]` or `[EST]` |
| `paper_cases.m` | Cases 1-4 and Table 2 gains |
| `oustaloup_refined.m` | Eq. (3) as a cascade of first-order sections |
| `build_controller.m` | PID (Eq. 1) / FOPID (Eq. 2), four loops, one state-space system |
| `closed_loop_rhs.m` | Planner, controller, Tello firmware, mixer, motors, tape, rigid body |
| `simulate_flight.m` | `ode15s` integration (stiff: Oustaloup poles reach 1e5 rad/s), events, logging |
| `make_scenario.m` | Tape disturbance on chosen rotors |
| `tune_gains_de.m` | Differential evolution |
| `check_stability.m` | Closed-loop eigenvalues at hover |
| `compute_metrics.m` | Completion time, attitude RMS/peak, lateral deviation, IAE |
| `validate_oustaloup.m` | Bode check of Eq. (3) against ideal operators |
| `plot_case_figure.m`, `write_results_md.m` | Figures and the auto-generated report |
| `results/` | All generated figures, CSV tables and `RESULTS.md` |

## Findings

See `FINDINGS.md`.
