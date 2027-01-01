# AxisGuard — aerospace attitude dynamics and constrained control

## Studies

- [**UAV control benchmark**](UAV/README.md) — nonlinear planar multirotor with cascaded PD/PID/anti-windup, 201 paired and stress-test evaluation runs, independent numerical verification, trace exports and uncertainty analysis.
- **Spacecraft attitude dynamics** — the original reaction-wheel CAD and quaternion PD study documented below.

---

## Spacecraft attitude control

![Reaction-wheel CAD concept](CAD/preview.png)

A computational engineering reference study of spacecraft attitude stabilization. The original four-wheel model is **quaternion PD**, not PID; the separate one-axis experiment below compares PD, PID and PID with back-calculation.

**Status:** Externally assisted design and numerical reference model; not independently authored or an independently conducted experiment, flight software, or qualified hardware. Input inertias and wheel limits are assumed, not measured from this CAD.

## Four-wheel allocation

Four tetrahedral axes form the matrix G. For body angular velocity w, diagonal inertia I, wheel momentum h and commanded wheel torque u, the model integrates

$$ I\dot{\omega}=\tau_d-Gu-\omega\times(I\omega+Gh),\qquad \dot h=u. $$

A quaternion kinematic equation propagates the attitude. The allocation objective is the Euclidean norm of the difference between requested and allocated torque, under per-wheel torque and momentum limits. Compare pseudoinverse plus clipping with an enumerated active-set box least-squares solver. One wheel is disabled at a known time; the model retains its stored momentum.

| Verification | Result |
|---|---:|
| Allocator objective vs SciPy bounded least squares (40 demands) | 4.44e-10 N·m maximum absolute difference |
| Maximum torque, 32 simulations | 0.003 N·m |
| Maximum momentum, 32 simulations | 0.004393 N·m·s |
| Median integrated allocation residual, clipping / bounded | 0.00038654 / 0.00030379 N·m·s |

The constrained allocator reduces the median residual by about 21.4% in these sampled cases. Median tail pointing errors are essentially equal (~0.339°); better allocation is **not** proof of better pointing.

## One-axis PID and anti-windup

![Simulated attitude control response](RESULTS/pid-response.svg)

For a rigid body with one reaction wheel, the simulated body torque and wheel momentum obey

$$ I\ddot\theta=\tau+d,\qquad \dot h=-\tau. $$

The unsaturated command is `Kp*(target-theta)-Kd*rate+z`; in PID, `zdot=Ki*(target-theta)`. For anti-windup, add `Kaw*(actual_torque-raw_torque)` to the integrator derivative. The actuator torque is also restricted by the wheel's remaining momentum capacity at each step.

Assumptions: I = 0.025 kg·m²; Kp = 0.010 N·m/rad; Kd = 0.042 N·m·s/rad; Ki = 0.001 N·m/(rad·s); Kaw = 1 s⁻¹; peak torque 0.003 N·m; peak wheel momentum 0.018 N·m·s; a 60° demand at 1 s; constant disturbance 2.5e-5 N·m from 12 s; duration 45 s. Sampled, ideal actuator. No estimator.

| Mode | Overshoot | Absolute final angle error |
|---|---:|---:|
| PD | 0.143° | 0.143° |
| PID | 14.941° | 0.293° |
| PID + anti-windup | 6.144° | 0.109° |

Anti-windup reduces overshoot relative to the same gains without it. PD has the least overshoot in this test; this is not an assertion that PID is universally superior. The finite-time final error is not the steady-state error.

Checks: actuator and momentum constraints, angular momentum accounting, 0.01 → 0.005 s step refinement, stable unsaturated characteristic polynomial and separate SciPy continuous linear equilibrium test. All passed. Experimental validation, wheel speed dynamics, sensor noise, inertia identification and desaturation remain open.

## Reproduce

Python 3.12:

```sh
python -m pip install -r requirements.txt
python SOLVERS/control.py
python SOLVERS/summarize.py
python SOLVERS/pid_axis.py
```

- [Native FreeCAD assembly](CAD/AG04_Wheels.FCStd) · [STEP](CAD/AG04_Wheels.step) · [part list](CAD/AG04_Wheels_BOM.csv)
- [Quaternion solver](SOLVERS/control.py) · [PID solver](SOLVERS/pid_axis.py)
- [Allocation checks](RESULTS/allocation_checks.json) · [all 32 summaries](RESULTS/allocation_summary.csv) · [PID metrics](RESULTS/pid_metrics.csv)
- [MATLAB/Simulink builder](MATLAB/BUILD_AXIS.m) produces a separate editable **30° PD** model, not the 60° PID experiment. MATLAB/Simulink runtime was unavailable; previously parsed with MISS_HIT. No SLX is claimed.

The full quaternion time histories are regenerated locally. Saved summaries and PID plots are model outputs. The wheel CAD was previously reopened and checked in FreeCAD; it is a schematic assembly, not a manufacturing drawing.


### Reproducibility audit — 1 January 2027

Source revision `77bbd92ab4a30b29ea435b1f4e9b22948275c36b`: on Python 3.12.16, NumPy 2.3.5 and SciPy 1.17.0, the four-wheel solver, allocation summary, one-axis PID solver and all 201 UAV evaluation runs were rerun. All three spacecraft summary/check files and all 12 UAV numerical CSV/JSON artifacts reproduced byte-for-byte. The model's built-in actuator, momentum, conservation, equilibrium, refinement and local linearization checks passed. This is computational verification, not experimental validation; CAD and MATLAB/Simulink runtimes were not rechecked in this audit.

## References

- Cao, Yue, Liu & Wu (2016), [Time efficient spacecraft maneuver using constrained torque distribution](https://doi.org/10.1016/j.actaastro.2016.03.026). Method precedent, not a replication.
- Åström & Rundqwist (1989), [Integrator windup and how to avoid it](https://cse.lab.imtlucca.it/~bemporad/teaching/controllodigitale/pdf/Astrom-ACC89.pdf), American Control Conference. Primary reference for actuator saturation and back-calculation/tracking.
- MathWorks, [Anti-windup control using PID Controller block](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html). Standard back-calculation principle.

## Independent extension

Vary the inertia, gains and measurement noise; establish a pass/fail envelope with the same torque and momentum budgets. Document your own changes and unsuccessful trials before presenting this as your own work.
