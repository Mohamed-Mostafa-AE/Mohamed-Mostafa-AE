"""Reduced-order coupled lifting-line/torsion model and constrained design optimization.
Inspiration: Phillips & Snyder (2000), doi:10.2514/2.2649; Jasa et al. (2018), doi:10.1007/s00158-018-1912-8.
Uses classical unswept Fourier lifting-line, not their general VLM or adjoint implementation.
"""

from common import *
from scipy.integrate import cumulative_trapezoid, trapezoid
from scipy.optimize import minimize

S = 1.2
CL = 0.65
V = 18.0
rho = 1.225
q = 0.5 * rho * V * V
E = 69e9
G = E / (2 * 1.33)


def model(x, N=19, elastic=True, elliptic=False, stations=161, load_factor=1.0):
    target_cl = CL * load_factor
    AR, taper, geom_deg, ro_mm, wall_mm = x
    b = np.sqrt(S * AR)
    half = b / 2
    root = 2 * S / (b * (1 + taper))
    ro = ro_mm / 1000
    ri = ro - wall_mm / 1000
    I = np.pi / 4 * (ro**4 - ri**4)
    J = 2 * I
    A = np.pi * (ro**2 - ri**2)
    y = np.linspace(0, half, stations)
    theta = np.arange(1, N + 1) * np.pi / (N + 1)
    n = np.arange(1, N + 1)
    yc = np.abs(half * np.cos(theta))

    def chord(z):
        return (
            4 * S / (np.pi * b) * np.sqrt(np.maximum(0, 1 - (z / half) ** 2))
            if elliptic
            else root * (1 - (1 - taper) * z / half)
        )

    C = chord(yc)
    B = np.sin(theta[:, None] * n) * (
        4 * b / (2 * np.pi * C[:, None]) + n / np.sin(theta[:, None])
    )
    ai = np.linalg.solve(B, np.ones(N))
    lift_basis = np.sin(np.arccos(y / half)[:, None] * n)
    twist = y / half * np.deg2rad(geom_deg)
    elastic_twist = np.zeros_like(y)
    for j in range(80):
        twist_at = np.interp(yc, y, twist + elastic_twist)
        w = np.linalg.solve(B, twist_at)
        alpha = (target_cl / (np.pi * AR) - w[0]) / ai[0]
        coeff = alpha * ai + w
        lift = 2 * rho * V**2 * b * (lift_basis @ coeff)
        # Force acts at 25% chord, spar at 35%; prescribed positive twist convention.
        moment_density = 0.10 * chord(y) * lift if elastic else np.zeros_like(y)
        torque = -cumulative_trapezoid(moment_density[::-1], y[::-1], initial=0)[::-1]
        new = cumulative_trapezoid(torque / (G * J), y, initial=0)
        err = np.max(np.abs(new - elastic_twist))
        elastic_twist = 0.5 * elastic_twist + 0.5 * new
        if err < 1e-9:
            break
    # Calculate all structural loads from converged lift distribution.
    M = np.array([trapezoid(lift[i:] * (y[i:] - y[i]), y[i:]) for i in range(len(y))])
    slope = cumulative_trapezoid(M / (E * I), y, initial=0)
    defl = cumulative_trapezoid(slope, y, initial=0)
    CDi = np.pi * AR * np.sum(n * coeff**2)
    stress = np.sqrt((M[0] * ro / I) ** 2 + 3 * (torque[0] * ro / J) ** 2) / 1e6
    return dict(
        x=np.array(x),
        span_m=b,
        root_chord_m=root,
        drag_N=q * S * (0.012 + CDi),
        induced_CD=CDi,
        span_efficiency=target_cl * target_cl / (np.pi * AR * CDi),
        mass_kg=2700 * A * b,
        stress_MPa=stress,
        tip_mm=defl[-1] * 1000,
        elastic_twist_tip_deg=np.rad2deg(elastic_twist[-1]),
        iterations=j + 1,
        coupling_residual=err,
        lift_error=abs(2 * trapezoid(lift, y) / (q * S * target_cl) - 1),
        curve=np.c_[y, lift, M, defl * 1000, np.rad2deg(twist + elastic_twist), torque],
    )


def fit_mm(x):
    # Straight tube centered on the 35 percent line. Conservative disk
    # inscribed in a symmetric 12 percent section. Reserve 1.5 mm for bore
    # clearance, rib web and numerical margin, at the smallest section.
    AR, taper, geom_deg, ro, wall = x
    tip_mm = 2000 * S * taper / (np.sqrt(S * AR) * (1 + taper))
    return 0.058 * tip_mm - ro - 1.5


def main():
    base = np.array([9, 0.6, -2, 15, 1.2])
    rigid = model(base, elastic=False)
    coupled = model(base)
    ell = model([9, 1, 0, 15, 1.2], elastic=False, elliptic=True)
    bounds = [(5, 15), (0.35, 1), (-5, 0), (10, 24), (0.8, 3)]
    designs = []
    for weight in [0.3, 1.0, 3.0, 8.0]:
        # Explicit units: drag [N] plus weight [N/kg] times spar mass [kg].
        def objective(x):
            z = model(x)
            return z["drag_N"] + weight * z["mass_kg"]

        def gate(x):
            z = model(x)
            return np.array(
                [
                    1 - z["stress_MPa"] / 100,
                    1 - z["tip_mm"] / 80,
                    1 - abs(z["elastic_twist_tip_deg"]) / 5,
                    fit_mm(x) / 10,
                ]
            )

        sol = minimize(
            objective,
            base,
            method="SLSQP",
            bounds=bounds,
            constraints={"type": "ineq", "fun": gate},
            options={"maxiter": 100, "ftol": 1e-7},
        )
        z = model(sol.x)
        z.update(
            fit_reserve_mm=fit_mm(sol.x),
            weight_N_per_kg=weight,
            success=bool(sol.success and min(gate(sol.x)) >= -1e-6),
            message=str(sol.message),
        )
        assert z["success"] and z["fit_reserve_mm"] > -1e-5
        designs.append(z)
    fine = model(base, N=39)
    err = abs(fine["induced_CD"] / coupled["induced_CD"] - 1)
    checks = [
        check(
            "Elliptical-planform ideal efficiency",
            abs(ell["span_efficiency"] - 1),
            "absolute difference < 1e-10",
            abs(ell["span_efficiency"] - 1) < 1e-10,
        ),
        check(
            "Coupled lifting-line collocation refinement",
            err,
            "relative induced drag change < 0.02",
            err < 0.02,
        ),
        check(
            "Spanwise integrated lift vs target",
            coupled["lift_error"],
            "relative error < 0.003",
            coupled["lift_error"] < 0.003,
        ),
        check(
            "Aeroelastic fixed-point convergence",
            coupled["coupling_residual"],
            "twist residual < 1e-8 rad",
            coupled["coupling_residual"] < 1e-8,
        ),
    ]
    save(
        "aero",
        dict(
            rigid=rigid,
            coupled=coupled,
            fine=fine,
            designs=designs,
            columns=[
                "span_m",
                "lift_N_m",
                "bending_Nm",
                "deflection_mm",
                "local_twist_deg",
                "torque_Nm",
            ],
            checks=checks,
        ),
    )
    print(
        "Aero",
        [
            (
                z["weight_N_per_kg"],
                z["success"],
                round(z["drag_N"], 2),
                round(z["mass_kg"], 2),
            )
            for z in designs
        ],
    )


if __name__ == "__main__":
    main()
