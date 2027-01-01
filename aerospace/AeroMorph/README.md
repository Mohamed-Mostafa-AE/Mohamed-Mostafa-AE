# AeroMorph — coupled wing-spar design and load sensitivity

![Native CAD wing skeleton preview](CAD/preview.png)

A reduced-order aerospace design reference study: size a tubular wing spar while accounting for the connection between spanwise loading, aerodynamic twist, structural stiffness and mass. Externally assisted reference prototype, not independently authored; no wind-tunnel, flight, or structural-test data.

## Model

Fixed reference area 1.2 m², speed 18 m/s, density 1.225 kg/m³, target lift coefficient 0.65, prescribed profile drag coefficient 0.012, aluminum-like density 2700 kg/m³, Young modulus 69 GPa, ideal beam. Root chord 310.38 mm, span 3866.22 mm, 5° tip washout, circular spar centered at 35% chord.

Classical unswept Fourier lifting-line solves circulation; integrate lift to obtain bending and torsion; update elastic twist until convergence. Use Euler–Bernoulli bending and circular-tube section properties:

$$ I=\frac{\pi}{4}(r_o^4-r_i^4),\qquad J=2I,\qquad m=\rho\pi(r_o^2-r_i^2)b. $$

The computed equivalent root stress is the combination of bending and torsional shear; the mass is **only the spar**, not the whole wing.

The nominal optimization minimizes drag plus a weighted spar mass subject to assumed stress, tip deflection, elastic twist and geometric fit constraints. A subsequent refinement study compares four thicknesses and three lift levels on four grid combinations.

![Stress vs thickness at three modeled lift multipliers](RESULTS/load-response.svg)

## Rerun results

159 Fourier terms and 641 semispan stations, unless otherwise noted:

| Wall and load | Spar mass | Root equivalent stress | Tip deflection | Within study budgets |
|---|---:|---:|---:|---|
| 0.80 mm, 1.00× | 0.845 kg | 100.166 MPa | 75.59 mm | No |
| 0.90 mm, 1.00× | 0.948 kg | 89.817 MPa | 67.77 mm | Yes |
| 0.90 mm, 1.10× | 0.948 kg | 99.695 MPa | 75.55 mm | Yes, little margin |
| 0.90 mm, 1.15× | 0.948 kg | 104.634 MPa | 79.44 mm | No |
| 1.00 mm, 1.15× | 1.050 kg | 95.005 MPa | 72.12 mm | No (mass cap) |

Budgets: 100 MPa stress, 80 mm deflection, 0.98 kg spar mass; assumptions, not airworthiness standards. The best sampled design is not necessarily globally optimal.

At the mass-cap wall of 0.931739 mm, interpolation by a root solve predicts an intersection at 1.1358221× nominal lift for 239 Fourier terms / 961 stations. Last two grid intersection values differ by 0.0000486 in lift multiplier. This is **numerical convergence**, not physical validation.

The CAD shipped with this study uses 0.90 mm wall. CAD volume previously agreed with the analytical spar mass (0.947554 kg), and the native file was checked for solid validity and reopened. Ribs have nominal bore clearance, but no connecting fittings; it is a packaging and structural concept.

## Reproduce

Python 3.12:

```sh
python -m pip install -r requirements.txt
python SOLVERS/aero.py
python SOLVERS/review_wing.py
python SOLVERS/load_study.py
python SOLVERS/limits.py
```

- [Editable FreeCAD wing](CAD/AM12_Wing.FCStd) · [part list](CAD/AM12_Wing_BOM.csv)
- [Coupled model](SOLVERS/aero.py) · [Optimization summary](RESULTS/optimization_summary.csv) · [Model checks](RESULTS/aero_checks.json) · [48-case load study](RESULTS/load_study.csv) · [constraint intersections](RESULTS/limit_intersection.txt)
- [Reference geometry input and earlier 79-point output](RESULTS/wing_release.json)

CAD edits do not automatically propagate into the numerical model. The solver excludes skin and rib mass, discrete joints, composite layups, stall, viscous effects beyond prescribed profile drag, flutter, and fatigue. No factor of safety or certification is claimed.


### Reproducibility audit — 1 January 2027

Source revision `6d57087e3110b1c8d5767650e01c252bf7b596af`: on Python 3.12.16, NumPy 2.3.5 and SciPy 1.17.0, reran the optimization, wing review, 48-case load study and constraint root solves. The generated `wing_release.json`, `wing_review.csv` and `load_study.csv` reproduced byte-for-byte. The fresh optimization and all four check values matched the published summaries. The finest-grid intersection again printed 1.1358221×. No CAD runtime or physical test was performed in this audit.

## References

- Phillips & Snyder (2000), [Modern adaptation of Prandtl's classic lifting-line theory](https://doi.org/10.2514/2.2649). Literature context: this reference generalizes lifting-line theory; this repository implements a simpler classical unswept Fourier formulation, not the generalized method.
- Jasa, Hwang & Martins (2018), [Open-source coupled aerostructural optimization using Python](https://doi.org/10.1007/s00158-018-1912-8). This study uses classical Fourier lifting-line and beam integration, not OpenAeroStruct's VLM/FEA or coupled adjoint.

## Independent extension

Introduce load/material uncertainty and joint compliance; preserve rejected designs, choose a safety margin, justify assumptions, and record what you personally modified and tested.
