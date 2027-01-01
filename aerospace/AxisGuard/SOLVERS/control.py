"""Bound-constrained allocation, derived from standard box least squares; compare clipping.
Cao et al. 2016 doi:10.1016/j.actaastro.2016.03.026; Grotte et al. 2023 doi:10.1016/j.ifacol.2023.10.321.
Not a replication of either published controller.
"""

from common import *
from itertools import product
from scipy.optimize import lsq_linear

G = np.array([[1, -1, -1, 1], [1, -1, 1, -1], [1, 1, -1, -1]], float) / np.sqrt(3)
HMAX = 0.018
UMAX = 0.003
I0 = np.array([0.025, 0.031, 0.019])


class Allocator:
    def __init__(self, A):
        self.A = A
        n = A.shape[1]
        C = []
        for k in product([-1, 0, 1], repeat=n):
            k = np.array(k)
            f = np.where(k == 0)[0]
            b = np.where(k != 0)[0]
            m = np.zeros((n, 3 + 2 * n))
            for i in b:
                m[i, 3 + i + (n if k[i] > 0 else 0)] = 1
            if len(f):
                P = np.linalg.pinv(A[:, f])
                m[f, :3] = P
                m[f, 3:] = -P @ A @ m[:, 3:]
            C.append(m)
        self.C = np.array(C)

    def solve(self, y, lo, hi):
        X = self.C @ np.r_[y, lo, hi]
        valid = np.all((X >= lo - 1e-10) & (X <= hi + 1e-10), axis=1)
        res = np.linalg.norm(X @ self.A.T - y, axis=1)
        res[~valid] = np.inf
        return np.clip(X[np.argmin(res)], lo, hi)


cache = {m: Allocator(G[:, [i for i in range(4) if m != i]]) for m in [-1, 0, 1, 2, 3]}


def qmul(q, w):
    return np.r_[-np.dot(q[1:], w), q[0] * w + np.cross(q[1:], w)]


def sim(sc, policy, step=0.15):
    I = I0 * np.asarray(sc["inertia"])
    angle = np.deg2rad(sc["angle"])
    axis = np.asarray(sc["axis"])
    axis = axis / np.linalg.norm(axis)
    y = np.r_[
        np.cos(angle / 2), np.sin(angle / 2) * axis, [0.02, -0.012, 0.01], np.zeros(4)
    ]
    t = 0.0
    duration = 100.0
    log = []
    res = 0
    peak_u = 0
    peak_h = 0
    while True:
        q = y[:4]
        w = y[4:7]
        h = y[7:]
        err = 2 * np.arccos(np.clip(abs(q[0]), 0, 1)) * 180 / np.pi
        target = 0.010 * np.sign(q[0]) * q[1:] + 0.042 * w
        failed = int(sc["wheel"]) if t >= sc["fail"] else -1
        ids = [i for i in range(4) if i != failed]
        A = G[:, ids]
        hs = min(step, max(duration - t, 1e-9))
        lo = np.maximum(-UMAX, (-HMAX - h[ids]) / hs)
        hi = np.minimum(UMAX, (HMAX - h[ids]) / hs)
        u0 = (
            cache[failed].solve(target, lo, hi)
            if policy == "box"
            else np.clip(np.linalg.pinv(A) @ target, lo, hi)
        )
        u = np.zeros(4)
        u[ids] = u0
        residual = np.linalg.norm(G @ u - target)
        log.append([t, err, np.linalg.norm(w), residual, *h, *u])
        peak_u = max(peak_u, np.max(np.abs(u)))
        peak_h = max(peak_h, np.max(np.abs(h)))
        if t >= duration - 1e-9:
            break
        res += residual * hs

        def f(tt, Y):
            q = Y[:4]
            w = Y[4:7]
            h = Y[7:]
            dist = sc["dist"] * np.array([np.sin(0.12 * tt), np.cos(0.08 * tt), 0.3])
            return np.r_[
                0.5 * qmul(q, w), (dist - G @ u - np.cross(w, I * w + G @ h)) / I, u
            ]

        a = f(t, y)
        b = f(t + hs / 2, y + hs * a / 2)
        c = f(t + hs / 2, y + hs * b / 2)
        d = f(t + hs, y + hs * c)
        y += hs * (a + 2 * b + 2 * c + d) / 6
        y[:4] /= np.linalg.norm(y[:4])
        t += hs
    a = np.array(log)
    return dict(
        policy=policy,
        scenario=sc,
        curve=a,
        tail_deg=a[a[:, 0] >= 90, 1].max(),
        integrated_residual_Nms=res,
        peak_torque_Nm=peak_u,
        peak_momentum_Nms=peak_h,
    )


def main():
    rng = np.random.default_rng(4071)
    specs = [
        dict(
            angle=100,
            axis=[1, 1, -0.5],
            inertia=[1.0, 1.0, 1.0],
            wheel=0,
            fail=8,
            dist=2.5e-5,
        )
    ]
    for i in range(15):
        specs.append(
            dict(
                angle=float(rng.uniform(45, 145)),
                axis=rng.normal(size=3),
                inertia=rng.uniform(0.75, 1.25, 3),
                wheel=i % 4,
                fail=float(rng.uniform(3, 25)),
                dist=float(rng.uniform(1e-5, 7e-5)),
            )
        )
    cases = [sim(s, p) for s in specs for p in ["clip", "box"]]
    dif = []
    for k in range(40):
        failed = k % 5 - 1
        A = cache[failed].A
        n = A.shape[1]
        y = rng.uniform(-0.009, 0.009, 3)
        lo = rng.uniform(-0.003, -0.0005, n)
        hi = rng.uniform(0.0005, 0.003, n)
        u = cache[failed].solve(y, lo, hi)
        ref = lsq_linear(A, y, bounds=(lo, hi), tol=1e-12, lsmr_tol=1e-13)
        dif.append(abs(np.linalg.norm(A @ u - y) - np.linalg.norm(A @ ref.x - y)))
    checks = [
        check(
            "Active-set allocation vs SciPy lsq_linear, 40 demands",
            max(dif),
            "objective absolute difference < 1e-7",
            max(dif) < 1e-7,
        ),
        check(
            "Actuator torque bounds, 32 runs",
            max(x["peak_torque_Nm"] for x in cases),
            "peak ≤ 0.003 N m",
            max(x["peak_torque_Nm"] for x in cases) <= UMAX + 1e-10,
        ),
        check(
            "Wheel momentum bounds, 32 runs",
            max(x["peak_momentum_Nms"] for x in cases),
            "peak ≤ 0.018 N m s",
            max(x["peak_momentum_Nms"] for x in cases) <= HMAX + 1e-10,
        ),
    ]
    save(
        "control",
        dict(
            cases=cases,
            columns=[
                "time_s",
                "pointing_deg",
                "body_rate_rad_s",
                "allocation_residual_Nm",
                "h1",
                "h2",
                "h3",
                "h4",
                "u1",
                "u2",
                "u3",
                "u4",
            ],
            checks=checks,
        ),
    )
    print(
        "Control",
        [
            (
                p,
                round(
                    np.median(
                        [
                            x["integrated_residual_Nms"]
                            for x in cases
                            if x["policy"] == p
                        ]
                    ),
                    6,
                ),
            )
            for p in ["clip", "box"]
        ],
    )


if __name__ == "__main__":
    main()
