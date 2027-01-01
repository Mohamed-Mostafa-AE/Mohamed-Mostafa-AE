"""Find the intersection of the mass and stress constraints for the selected wing."""

import os

os.environ["OPENBLAS_NUM_THREADS"] = "1"
import math, json
from scipy.optimize import brentq
from common import OUT
import aero

d = json.loads((OUT / "wing_release.json").read_text())
R = d["x"][3] / 1000
cap = 1000 * (R - math.sqrt(R * R - 0.98 / (2700 * math.pi * d["span_m"])))
for n, m in [(79, 161), (159, 641), (239, 961)]:

    def run(t, lift):
        x = d["x"][:]
        x[-1] = t
        r = aero.model(x, N=n, stations=m, load_factor=lift)
        assert r["coupling_residual"] < 1e-8 and r["lift_error"] < 0.003
        return r

    def needed(lift):
        return brentq(lambda t: run(t, lift)["stress_MPa"] - 100, 0.8, 1.2)

    load = brentq(lambda f: run(cap, f)["stress_MPa"] - 100, 1, 1.2)
    r = run(cap, load)
    assert (
        abs(r["mass_kg"] - 0.98) < 1e-8
        and r["tip_mm"] < 80
        and abs(r["stress_MPa"] - 100) < 1e-6
    )
    print(
        "N=%d stations=%d  mass-cap wall %.6f mm  stress boundary at 1.10x %.6f mm  at 1.15x %.6f mm  intersection %.7fx  tip %.4f mm"
        % (n, m, cap, needed(1.1), needed(1.15), load, r["tip_mm"])
    )
