# Orbital phasing — model and verification

A small educational two-body mechanics exercise prepared for this profile with coding assistance. It is not a flight planner, operational guidance system, or independently authored research project.

## Assumptions

Planar, coplanar, prograde circular initial orbits; spherical Earth; point spacecraft; instantaneous tangential impulses; no J2, drag, finite burn, collision avoidance, navigation uncertainty, or terminal docking dynamics. Earth radius 6378.137 km; gravitational parameter 398600.4418 km³/s². Initial radius 7000 km; target initially 30° ahead; evaluate after three complete chaser revolutions in each choice.

## Derivation

For a circular reference orbit, Kepler's third law gives

$$
T_0=2\pi\sqrt{r^3/\mu}, \qquad v_c=\sqrt{\mu/r}.
$$

If the chaser returns after three shorter periods, the target must complete 2 + 11/12 revolutions:

$$
T_p=T_0(1-\phi/(2\pi N)),\qquad
a=(\mu(T_p/(2\pi))^2)^{1/3}.
$$

The vis-viva equation gives the speed at the common apsis:

$$
v_p=\sqrt{\mu(2/r-1/a)},\quad
\Delta v=v_c-v_p.
$$

For the other burn directions, solve the same equation for the resulting semi-major axis. The final target phase is the wrapped value of `phi + 2*pi*N*T/T0`. The chord distance is `2*r*abs(sin(phase/2))`.

## Verification

Run from this directory:

```sh
python3 verify.py
python3 make_diagrams.py
```

No third-party packages. The first script independently integrates the Cartesian two-body ODE using fixed-step fourth-order Runge–Kutta. It checks analytical endpoint separation, chaser period closure, refinement from 6,000 to 12,000 steps and spherical-Earth clearance. It is a numerical consistency check, not empirical validation. The plots are generated from the same analytical model.

| Case | Phase error | Endpoint miss | Min. altitude |
|---|---:|---:|---:|
| Retrograde | 0.000° | 0.000 km | 361.388 km |
| Prograde | 61.765° | 7185.874 km | 621.863 km |
| Coast | 30.000° | 3623.467 km | 621.863 km |

Reference: Bryan Weber, [Phasing Maneuvers](https://orbital-mechanics.space/orbital-maneuvers/phasing-maneuvers.html), *Orbital Mechanics & Astrodynamics*.

[Return to profile](../README.md)
