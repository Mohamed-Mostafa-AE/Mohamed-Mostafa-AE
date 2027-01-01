# AxisGuard / UAV control benchmark
### Nonlinear planar flight dynamics, cascaded PID and constrained actuator allocation

This reproducible, simulation-only study compares PD, PID and PID with back-calculation anti-windup on an underactuated multirotor restricted to a vertical plane. It is an externally assisted engineering reference model, not independently authored, physical flight-test evidence or original independent research. The actuator and vehicle numbers are explicit assumptions, not identified hardware parameters.

![Coupled UAV response](RESULTS/coupled-response.svg)

## Research question

When a multirotor must change position against a changing wind, how do integral action and actuator-aware anti-windup influence tracking? Separate the effect of integral action from back-calculation by using the same proportional/derivative gains, plant, sample period and paired uncertainty realizations for all three controllers.

## Plant and coordinate conventions

The horizontal coordinate is x, altitude z, pitch angle θ (positive tilts thrust towards +x), pitch rate q, and aggregate left/right rotor-pair forces F_L and F_R. The eight plant states are position, velocity, pitch, pitch rate and two motor force states. Model the aerodynamic disturbance as linear translational drag plus specified horizontal wind force; include linear pitch-rate damping.

$$
m\ddot x=(F_L+F_R)\sin\theta-c_x\dot x+d_x(t)
$$

$$
m\ddot z=(F_L+F_R)\cos\theta-mg-c_z\dot z
$$

$$
J\dot q=\ell(F_R-F_L)-c_q q,\quad \dot\theta=q
$$

$$
\dot F_i=(u_i-F_i)/\tau_m,\qquad 0\le u_i\le F_{\max}.
$$

The sign of pitch and rotor labels is defined here; other references use an opposite angle convention. The model retains trigonometric nonlinearities, motor lag and bounded nonnegative thrust. It is not a 6-DOF airframe, aerodynamic CFD, propeller performance model or a real autopilot.

| Nominal quantity | Value |
|---|---:|
| Mass | 1.20 kg |
| Pitch inertia | 0.025 kg·m² |
| Effective moment arm | 0.18 m |
| Horizontal / vertical drag | 0.18 / 0.23 N·s/m |
| Pitch damping | 0.008 N·m·s/rad |
| Motor lag | 0.035 s |
| Maximum aggregate rotor-pair thrust | 10 N |
| Controller sample | 0.010 s |
| RK4 plant step | 0.005 s |
| Initial altitude | 1 m |

## Control architecture

Outer loops use derivative on measured velocity rather than setpoint derivative to avoid derivative kick. Define acceleration requests

$$
a_x=K_{px}(x_r-x)-K_{dx}\dot x+i_x,\quad
a_z=K_{pz}(z_r-z)-K_{dz}\dot z+i_z.
$$

Compute the desired thrust vector from nominal mass and gravity, limit commanded tilt to ±25°, and request enough aggregate thrust for the desired vertical component. An inner PID uses pitch error and measured pitch rate, with a torque-producing command. Mix total thrust and torque into two rotor-pair commands, clipping each separately to its known bounds. This is simple bounded mixing, not an optimal allocation algorithm. For the PID-AW case, feed the difference between the feasible acceleration/torque command and raw command back to the appropriate integral state. The controller has perfect state measurement, knows the assumed thrust bounds, and uses nominal mass/inertia despite the plant uncertainty.

| Loop | Kp | Kd | Ki |
|---|---:|---:|---:|
| Horizontal acceleration | 1.4 | 2.1 | 0.32 |
| Vertical acceleration | 3.0 | 3.0 | 0.75 |
| Pitch angular acceleration | 64 | 13 | 16 |

Position and pitch gains are normalized acceleration gains (Kp s⁻², Kd s⁻¹, Ki s⁻³). Integrator states are acceleration commands. Nominal inertia maps inner-loop acceleration to torque. Back-calculation gains are 1.5 s⁻¹ for the outer loops and 3.0 s⁻¹ for the pitch loop. PD disables all integral updates. These gains are study choices, not an optimal or flight-qualified tuning.

## Experiment design

- **Reference changes:** x,z = (0,1) m at start; (2,2) at 2 s; (-1,1.4) at 12 s; (0,1.6) at 21 s; stop at 28 s.
- **Fixed cases:** nominal hover-start and an explicitly specified heavier, gust-loaded case; three policies each.
- **Paired uncertainty ensemble:** 64 parameter draws from independent uniform intervals for mass 1.02–1.38 kg, inertia 0.020–0.033 kg·m², motor lag 0.025–0.055 s, pair-force limit 8.5–10 N, wind bias ±0.65 N, gust amplitude 0.3–2.2 N and drag/initial pitch. Random seed 20270101. Every controller receives the same realization. No reliability measured in flight.
- **Saturation stress:** 1 m → 7 m altitude demand at 2 s, then 2 m at 9 s, fixed 1.35 kg plant and pair-force cap 8.5 N. It deliberately stresses the integrator; no physical UAV or operation.
- **Evaluation:** 198 common-reference simulations + 3 saturation stress simulations = 201 evaluation runs, plus solver verification. Output traces saved every 0.1 s; metrics evaluated at controller rate.

The predefined pass criteria for the common-reference ensemble are max Euclidean position error during the final two seconds <0.40 m, peak absolute pitch <35°, and min altitude >0.25 m. The pass criteria are study thresholds, not safety standards. RMSE measures the Euclidean tracking error over the full 28 s including setpoint discontinuities.

## Results

| Policy | Uncertainty passes | Median position RMSE | 95th-percentile RMSE | Median final-two-second max error |
|---|---:|---:|---:|---:|
| PD | 37/64 | 0.8644 m | 0.9591 m | 0.3786 m |
| PID | 64/64 | 0.8439 m | 0.8755 m | 0.2183 m |
| PID + anti-windup | 64/64 | 0.8407 m | 0.8824 m | 0.2195 m |

The paired bootstrap mean RMSE difference (PID-AW minus PID) is -0.00494 m, 95% percentile interval [-0.00666, -0.00325] m using 4000 paired resamples (seed 20270102). This small effect does not imply broad flight robustness; ordinary PID's 95th-percentile RMSE is slightly better here. The Wilson 95% intervals for pass fractions are 0.456–0.691 (PD) and 0.943–1.000 (both PID variants), conditional on the assumed uncertainty sampling distribution. A 64/64 result is not a guarantee.

![Stress test and uncertainty analysis](RESULTS/stress-and-uncertainty.svg)

In the pre-specified saturation experiment the peak altitude is **8.934 m** with ordinary PID and **6.893 m** with anti-windup, relative to the maximum 7 m requested altitude. Peak vertical integral acceleration falls from 7.841 to 5.234 m/s², and the limited-command fraction falls from 6.89% to 4.14%. PD has smaller full-run RMSE in this case but retains the larger final altitude error (0.409 m). This is a trade-off, not universal PID superiority.

## Numerical verification

- Exact hover equilibrium with zero disturbance and total thrust mg: derivative zero.
- RK4 versus independent adaptive SciPy DOP853 for one held-command interval: max component discrepancy 5.76e-7 in SI coordinates.
- Exact exponential motor-response comparison: maximum discrepancy 5.76e-7 N.
- Plant time-step refinement 0.005 → 0.0025 s at the same 100 Hz controller rate: maximum component-wise difference 1.23e-6 over plant pose/velocity states in two test cases (mixed SI units).
- Finite-difference sampled closed-loop Jacobian around nominal hover, including motor dynamics and active integral states. Spectral radii PD 0.990230, PID 0.997508, PID-AW 0.997508. Local unsaturated linearization only, not a proof of global nonlinear or robust stability.
- All simulated commands and integrated motor forces obey the supplied nonnegative force bounds; all logged states are finite.

## Reproduce and inspect

Python 3.12, from this directory:

```sh
python -m pip install -r requirements.txt
python simulate.py
python plot_results.py
```

[Source model](simulate.py) · [Scenario definitions](RESULTS/scenario_inputs.csv) · [All common-reference metrics](RESULTS/trial_metrics.csv) · [Paired analysis](RESULTS/paired_analysis.json) · [Verification and discrete poles](RESULTS/verification.json) · [Stress summary](RESULTS/stress_summary.json).

[MATLAB view_results.m](view_results.m) reads the generated CSV stress-response data and creates four editable MATLAB plots; it is not a MATLAB solver or Simulink model. MATLAB was unavailable for runtime verification. The authoritative numerical tests were executed in Python. The companion spacecraft study has a separate Simulink builder for its single-axis PD example.

## References and scope

- Russ Tedrake, [Underactuated Robotics, Ch. 3: Quadrotors](https://underactuated.mit.edu/acrobot.html). Planar rigid-body modeling precedent; this implementation adds assumed drag, motor lag and saturation.
- D. Mellinger and V. Kumar, [Minimum snap trajectory generation and control for quadrotors](https://doi.org/10.1109/ICRA.2011.5980409), ICRA 2011. Context for nonlinear quadrotor dynamics and trajectory tracking; this study is not a replication of their minimum-snap method.
- Åström & Rundqwist (1989), [Integrator windup and how to avoid it](https://cse.lab.imtlucca.it/~bemporad/teaching/controllodigitale/pdf/Astrom-ACC89.pdf), American Control Conference. Primary reference for back-calculation; the cascaded gains and plant parameters here are assumed study choices.
- MathWorks, [Anti-windup control using a PID controller](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html). Standard back-calculation principle.

A genuinely independent follow-on study could identify mass, inertia and actuator dynamics from published benign test data; add sensor noise and estimator dynamics; compare alternative tuning methods on a disjoint evaluation set; and document failures. The present study is an inspectable starting point, not hardware validation or doctoral research.
