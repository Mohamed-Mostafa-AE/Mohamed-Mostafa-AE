# Aerospace engineering reference library

This index links to the current, dedicated repositories. Each study includes model assumptions, source code, engineering outputs, numerical checks and explicit limits. They are externally assisted reference studies for inspection and independent extension, not independently authored research or qualified flight hardware.

## Current repositories

| Study | Engineering question | Inspectable evidence |
|---|---|---|
| [AxisGuard](https://github.com/Mohamed-Mostafa-AE/AxisGuard) | How do actuation constraints and controller choices affect simulated attitude and UAV tracking? | [Nonlinear UAV benchmark](https://github.com/Mohamed-Mostafa-AE/AxisGuard/tree/main/UAV), [numerical verification](https://github.com/Mohamed-Mostafa-AE/AxisGuard/blob/main/UAV/RESULTS/verification.json), [MATLAB/Simulink builder and scope](https://github.com/Mohamed-Mostafa-AE/AxisGuard#reproduce) |
| [AeroMorph](https://github.com/Mohamed-Mostafa-AE/AeroMorph) | How do wing loads, twist, spar thickness and mass interact? | [Load study](https://github.com/Mohamed-Mostafa-AE/AeroMorph/blob/main/RESULTS/load_study.csv), [optimization and limitations](https://github.com/Mohamed-Mostafa-AE/AeroMorph#model), [CAD](https://github.com/Mohamed-Mostafa-AE/AeroMorph/tree/main/CAD) |
| [AeroCAD](https://github.com/Mohamed-Mostafa-AE/AeroCAD) | How can spacecraft packaging, lightweight frames and wing structure be documented and checked? | [Six native CAD assemblies and STEP exports](https://github.com/Mohamed-Mostafa-AE/AeroCAD/tree/main/CAD), [verification record](https://github.com/Mohamed-Mostafa-AE/AeroCAD#verification-record), [executable tests](https://github.com/Mohamed-Mostafa-AE/AeroCAD/tree/main/TESTS) |

## Verification levels

- **Analytical checks:** compare numerical predictions with closed-form mechanics or dynamics where applicable.
- **Numerical checks:** refine discretization, test invariants, compare independent solver formulations and reproduce saved outputs.
- **Geometry checks:** reopen native CAD, match STEP solid counts and volumes, and check selected interference pairs.
- **Physical validation:** not established for these reference designs. Model assumptions and conceptual geometry are not flight qualification.

## Independent investigation

The next step is to choose a baseline, change a justified engineering parameter, predict its impact, reproduce the result, and document the discrepancy if the prediction fails. Distinguish personal changes and experiments from supplied reference material. Preserve unsuccessful iterations and explain the design trade-offs.

## Earlier snapshots

The [earlier AxisGuard](AxisGuard/README.md) and [earlier AeroMorph](AeroMorph/README.md) copies remain for historical continuity. Use the dedicated repositories above for current documentation and test results. [Orbital phasing exercise](../rendezvous/README.md) is a separate educational two-body model.

[Return to profile](../README.md)
