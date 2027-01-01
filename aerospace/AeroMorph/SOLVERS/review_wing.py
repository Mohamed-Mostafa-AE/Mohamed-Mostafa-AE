"""Independent resolution sweep using the same model. Preserve failures."""

from common import *
import aero, csv


def main():
    opt = json.loads((OUT / "aero.json").read_text())["designs"][2]
    rows = []
    for wall in [0.8, 0.85, 0.9, 1.0]:
        for n in [19, 39, 79]:
            x = opt["x"][:]
            x[-1] = wall
            s = aero.model(x, N=n)
            ok = (
                s["stress_MPa"] <= 100 + 1e-6
                and s["tip_mm"] <= 80 + 1e-6
                and abs(s["elastic_twist_tip_deg"]) <= 5
                and aero.fit_mm(x) > -1e-6
            )
            rows.append(
                [wall, n, s["stress_MPa"], s["tip_mm"], s["mass_kg"], s["drag_N"], ok]
            )
            if wall == 0.9 and n == 79:
                release = s
    with (OUT / "wing_review.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "wall_mm",
                "collocation",
                "root_equiv_MPa",
                "tip_mm",
                "spar_kg",
                "drag_N",
                "meets_model_limits",
            ]
        )
        w.writerows(rows)
    assert rows[2][2] > 100 and rows[8][-1] and rows[8][2] < 90
    release.update(
        collocation=79,
        source_weight_N_per_kg=3,
        selection="0.90 mm wall added after refinement of optimum",
    )
    save("wing_release", release)
    print("Wing review, first and final at N79:", rows[2], rows[8])


if __name__ == "__main__":
    main()
