# Findings from the simulation reproduction

All numbers come from `results/RESULTS.md` (regenerate with `run_all`). Default tape
severity: 12 % thrust loss per taped rotor. Plant parameters are estimates (see README);
treat the numbers as trends, not as predictions for a specific drone.

## 1. The paper's fractional operators are implemented exactly and behave as intended

The refined Oustaloup filter of Eq. (3) (N = 5, 1e-5 to 1e5 rad/s, b = 10, d = 9) matches
the ideal s^0.02 and s^-0.98 within **0.15 dB and 1.0°** over [1e-4, 1e4] rad/s
(`fig_oustaloup_bode.png`). Each operator takes 7 states. The poles reach about 1e5 rad/s,
so the model is stiff and needs `ode15s`.

## 2. With λ = 0.98 and μ = 0.02 the FOPID is almost a PI controller

s^0.02 has a gain of 0.95 to 1.05 between 0.1 and 10 rad/s and only 1.8° of phase lead.
So `Kd·s^0.02` behaves like extra proportional gain, and `Ki·s^-0.98` behaves like an
integrator. In practice the paper's FOPID is **close to a PI controller with gain Kp + Kd**.
The integer PID, by contrast, has true derivative action. This explains most of what follows.

## 3. With the paper's Table 2 gains, FOPID wins on single-rotor cases only

| Case | Completion time PID → FOPID | Peak lateral offset PID → FOPID | IAE PID → FOPID |
|---|---|---|---|
| 1 (one CCW) | 102.3 → 101.5 s | 49.6 → 42.3 cm | 8.35 → 8.12 |
| 2 (one CW) | 112.0 → **100.6 s** | 52.4 → **38.5 cm** | 11.96 → **4.99** |
| 3 (both CCW) | 94.3 → 94.3 s | 0.4 → 0.4 cm | 0.08 → 0.07 |
| 4 (both CW) | 94.3 → 94.3 s | 0.8 → 0.6 cm | 0.34 → 0.36 |

- **Cases 1-2:** the FOPID settles faster and drifts less, which matches the paper's
  direction. Its first transient is sharper, though: peak roll 6.9° vs 4.7° and peak pitch
  8.5° vs 5.0° in case 2. The PID's "High variation" is a lightly damped oscillation that
  lasts about 20 s (closed-loop damping ratio 0.10-0.19 for PID vs 0.30-0.42 for FOPID).
- **Cases 3-4:** no meaningful difference. Two taped rotors on a diagonal cancel each other's
  roll and pitch torque, leaving only a yaw-torque imbalance, which both controllers reject.
  The paper reports its **largest** gap in case 4 (123 s vs 73 s). The simulation does not
  reproduce it.

## 4. Once both controllers are tuned the same way, the advantage disappears

Differential evolution as described in Section 3.3.1 (same cost, same bounds), run on the
simulated drone for each controller separately:

| Case | IAE PID / FOPID | Completion time PID / FOPID | Peak lateral PID / FOPID |
|---|---|---|---|
| 1-2 | **1.86** / 1.94 | 93.8 / 93.7 s | 26.0 / **19.8** cm |
| 3-4 | 0.05 / 0.05 | 94.3 / 94.3 s | 0.2 / 0.2 cm |

The PID has a slightly lower IAE (the paper's own tuning cost). The FOPID has a slightly
smaller peak deviation. Completion times are identical. **The Table 2 advantage comes mostly
from Table 2 being a poorly damped PID tuning, not from the fractional orders.**

Note: DE pushes Kp and Ki to the upper bound of 10 that the authors' code uses, so the
bound is limiting both controllers.

## 5. CW vs CCW makes no difference in simulation

With equal gains, case 1 ≡ case 2 and case 3 ≡ case 4 (DE rows above), because the
quadrotor is mirror-symmetric. The paper's differences between CW and CCW cases (e.g.
case 3 vs case 4: 91 s vs 73 s for FOPID) are more likely run-to-run experimental
variation (tape placement, battery, lighting, line detection) than a spin-direction effect.

## 6. Severity sweep (Table 2 gains, `fig_severity_sweep.png`)

- **One taped rotor:** both controllers complete up to 30 % thrust loss and both crash at
  40 % and above (with the estimated thrust margin). The FOPID drifts less at 10-20 %, but at
  30 % in case 2 it does worse (234 cm and 183 s vs 166 cm and 151 s).
- **Two diagonal rotors:** harmless up to 50 % for both. Lateral peak stays under 1.2 cm.

## What this means for the research

1. The simulation supports a **narrow** version of the paper's claim: with the paper's own
   gains, the FOPID handles a **single** taped propeller better (faster settling, less drift).
2. It does **not** support the general claim of better robustness. With both controllers
   tuned equally, PID and FOPID perform about the same. For two taped propellers the
   simulation shows no difference at all.
3. A stronger contribution would be a fair comparison: tune λ and μ too (Prompt 10 in the
   prompt file), not just fix them at 0.98 and 0.02. With μ = 0.02 the "fractional
   derivative" barely does anything.
4. Before trusting absolute numbers, measure the Tello's inertia and thrust curve and swap
   them into `tello_params.m`. The whole pipeline reruns in about 2 minutes.

## Limitations

- Estimated plant parameters and an estimated Tello firmware (proportional rate loops).
- Tape modelled as constant thrust loss plus extra drag. No vibration, imbalance or sensor noise.
- Ideal state feedback. The camera, the line detector and the Tello's ~30 Hz SDK update
  rate are not modelled.
