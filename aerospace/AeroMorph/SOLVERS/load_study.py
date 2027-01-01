"""Two-axis refinement study and load sensitivity. No CAD edits."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
from common import OUT
import csv, json
import aero
from itertools import product


def run():
    source = json.loads((OUT / "wing_release.json").read_text())
    rows = []
    for factor, wall, (N, stations) in product(
        (1.0, 1.10, 1.15),
        (0.8, 0.85, 0.9, 1.0),
        ((79, 161), (159, 161), (79, 641), (159, 641)),
    ):
        x = source["x"][:]
        x[-1] = wall
        r = aero.model(x, N=N, stations=stations, load_factor=factor)
        assert r["coupling_residual"] < 1e-8 and r["lift_error"] < 0.003
        meets = r["stress_MPa"] <= 100 and r["tip_mm"] <= 80 and r["mass_kg"] <= 0.98
        row = [
            factor,
            wall,
            N,
            stations,
            r["mass_kg"],
            r["stress_MPa"],
            r["tip_mm"],
            r["elastic_twist_tip_deg"],
            r["lift_error"],
            r["coupling_residual"],
            meets,
        ]
        rows.append(row)
        if N == 159 and stations == 641:
            print(
                "%4.2f x lift, %4.2f mm wall, %7.3f MPa, %6.2f mm tip, %6.3f kg"
                % (factor, wall, row[5], row[6], row[4]),
                "PASS" if meets else "MISS",
            )
    with (OUT / "load_study.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "lift_scale",
                "wall_mm",
                "Fourier_terms",
                "semispan_stations",
                "spar_mass_kg",
                "stress_MPa",
                "tip_mm",
                "elastic_tip_degrees",
                "relative_lift_error",
                "coupling_residual_rad",
                "within_study_budgets",
            ]
        )
        w.writerows(rows)


if __name__ == "__main__":
    run()
