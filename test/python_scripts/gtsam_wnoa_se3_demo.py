#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Continuous-Time Gaussian-Process Trajectory Estimation on SE(3)
with a White-Noise-on-Acceleration (WNOA) prior.

Reference (all four sections of this page are reproduced here):
  https://borglab.github.io/gtsam/gaussianprocesswnoainterpolationse3/

The page uses the brand-new GTSAM API (StateData, WnoaMotionFactorPose3,
WnoaInterpFactorPose3, updateInterpValuesWithCovariancePose3,
interpolateFactorGraphPose3), which currently ships ONLY in `gtsam-develop`
and only has macOS / Linux wheels on PyPI.  Therefore this demo has two
backends:

  --backend gtsam  : the original API, verbatim (needs gtsam-develop, Linux/Mac)
  --backend numpy  : a self-contained NumPy reference implementation of the
                     same math (SE(3) Lie group, WNOA prior, GP interpolation,
                     arbitrary-time factors, LM optimization). Runs on Windows.

With no --backend, auto-detect: use GTSAM if the WNOA API is importable,
otherwise use NumPy.

Sections implemented (identical constants to the tutorial):
  1. Setup and Ground Truth       K=7, K_sample=5, tmax=10, seed=42
  2. Defining the Factor Graph    R_meas=1e-2*diag(.1,.1,.1,1,1,1), Qc=0.008*...
  3. Optimization                 initial guess = constant twist varpi_0
  4. GP interpolation             updateInterpValuesWithCovariancePose3 equivalent
  5. Arbitrary-time measurements  WnoaInterpFactorPose3 equivalent
  6. Convert standard graph       interpolateFactorGraphPose3 equivalent, seed=10

Run:
  python gtsam_wnoa_se3_demo.py                       # auto backend, all sections
  python gtsam_wnoa_se3_demo.py --backend numpy       # works on Windows
  python gtsam_wnoa_se3_demo.py --section 4 --no-plot
"""

from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Tutorial constants (do not change: they define the "all points" of the page)
# ---------------------------------------------------------------------------
K = 7
K_SAMPLE = 5
TMAX = 10.0
K_ALL = K_SAMPLE * K
SEED_GT = 42
SEED_GRAPH = 10

R_MEAS = 1e-2 * np.diag([0.1, 0.1, 0.1, 1.0, 1.0, 1.0])
QC_VEC = 0.008 * np.array([0.1, 0.1, 0.1, 1.0, 1.0, 1.0])
VARPI_0 = np.array([0.0, 0.0, 0.0, -1.0, 0.0, 0.0])

OUT_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "output")
)

Pose = Tuple[np.ndarray, np.ndarray]          # (R(3x3), t(3,))
State = Tuple[np.ndarray, np.ndarray, np.ndarray]  # (R, t, v(6,))


# ===========================================================================
# SE(3) Lie group helpers -- GTSAM convention: xi = [omega(3), v(3)]
# ===========================================================================
def skew(w: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -w[2], w[1]],
                     [w[2], 0.0, -w[0]],
                     [-w[1], w[0], 0.0]])


def vee(W: np.ndarray) -> np.ndarray:
    return np.array([W[2, 1], W[0, 2], W[1, 0]])


def so3_exp(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    W = skew(w)
    if th < 1e-8:
        return np.eye(3) + (1.0 - th * th / 6.0) * W + \
               (0.5 - th * th / 24.0) * (W @ W)
    A = np.sin(th) / th
    B = (1.0 - np.cos(th)) / (th * th)
    return np.eye(3) + A * W + B * (W @ W)


def so3_log(R: np.ndarray) -> np.ndarray:
    c = float(np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0))
    th = float(np.arccos(c))
    if th < 1e-8:
        return vee(R - R.T) * (0.5 + th * th / 12.0)
    return vee(R - R.T) * (th / (2.0 * np.sin(th)))


def se3_exp(xi: np.ndarray) -> Pose:
    w, v = xi[:3], xi[3:]
    th = float(np.linalg.norm(w))
    R = so3_exp(w)
    W = skew(w)
    if th < 1e-8:
        V = np.eye(3) + 0.5 * W + (1.0 / 6.0) * (W @ W)
    else:
        V = (np.eye(3) + (1.0 - np.cos(th)) / (th * th) * W +
             (th - np.sin(th)) / (th ** 3) * (W @ W))
    return R, V @ v


def se3_log(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    w = so3_log(R)
    th = float(np.linalg.norm(w))
    W = skew(w)
    if th < 1e-8:
        Vinv = np.eye(3) - 0.5 * W + (1.0 / 12.0) * (W @ W)
    else:
        a = 1.0 / (th * th) - (1.0 + np.cos(th)) / (2.0 * th * np.sin(th))
        Vinv = np.eye(3) - 0.5 * W + a * (W @ W)
    return np.concatenate([w, Vinv @ t])


def compose(a: Pose, b: Pose) -> Pose:
    return a[0] @ b[0], a[0] @ b[1] + a[1]


def inverse(a: Pose) -> Pose:
    return a[0].T, -a[0].T @ a[1]


def between(a: Pose, b: Pose) -> Pose:
    return compose(inverse(a), b)


def adjoint(a: Pose) -> np.ndarray:
    R, t = a
    A = np.zeros((6, 6))
    A[:3, :3] = R
    A[3:, 3:] = R
    A[3:, :3] = skew(t) @ R
    return A


def interp_with_dt(si: State, sj: State, tau: float, ti: float, tj: float) \
        -> Tuple[Pose, np.ndarray]:
    """Closed-form WNOA GP interpolation (cubic Hermite form).

    Conditioned on (x_i, v_i) and (x_j, v_j), the GP posterior mean at tau is
        x(tau) = x_i * Exp( (3s^2-2s^3) * Log(x_i^-1 x_j)
                            + dt*(s-2s^2+s^3) * v_i
                            + dt*(-s^2+s^3) * v_j_i )
    and v(tau) is the derivative w.r.t. tau.  v_j_i is v_j transported into
    frame i with Ad_(x_i^-1 x_j).
    """
    dt = tj - ti
    s = (tau - ti) / dt
    xi_rel = se3_log(*between((si[0], si[1]), (sj[0], sj[1])))
    vj_i = adjoint(between((sj[0], sj[1]), (si[0], si[1]))) @ sj[2]
    h = ((3 * s ** 2 - 2 * s ** 3) * xi_rel +
         dt * (s - 2 * s ** 2 + s ** 3) * si[2] +
         dt * (-s ** 2 + s ** 3) * vj_i)
    pose = compose((si[0], si[1]), se3_exp(h))
    vel = ((6 * s - 6 * s ** 2) / dt) * xi_rel + \
          (1 - 4 * s + 3 * s ** 2) * si[2] + \
          (-2 * s + 3 * s ** 2) * vj_i
    return pose, vel


def interp_covariance(ti: float, tj: float, tau: float,
                      Q: np.ndarray) -> np.ndarray:
    """Conditional covariance of (pose, velocity) at tau, given both endpoints.

    Uses the integrated-white-noise-on-acceleration covariance
        Cov(p(s),p(t)) = Q * (m^3/3 - (s+t)m^2/2 + s*t*m),  m = min(s,t)
        Cov(p(s),v(t)) = Q * (s*m - m^2/2)
        Cov(v(s),v(t)) = Q * m
    then conditions on (p(tj), v(tj)).  The result is a 12x12 covariance in
    local coordinates of x_i.  This is the numpy counterpart of the
    `cov_interp` returned by updateInterpValuesWithCovariancePose3().
    """
    t = tau - ti
    T = tj - ti

    def pp(s: float, u: float) -> float:
        m = min(s, u)
        return m ** 3 / 3.0 - (s + u) * m ** 2 / 2.0 + s * u * m

    def pv(s: float, u: float) -> float:
        m = min(s, u)
        return s * m - m ** 2 / 2.0

    C = np.zeros((12, 12))
    C[:6, :6] = Q * pp(t, t)
    C[:6, 6:] = Q * pv(t, t)
    C[6:, :6] = C[:6, 6:].T
    C[6:, 6:] = Q * t

    S = np.zeros((12, 12))
    S[:6, :6] = Q * pp(T, T)
    S[:6, 6:] = Q * pv(T, T)
    S[6:, :6] = S[:6, 6:].T
    S[6:, 6:] = Q * T

    X = np.zeros((12, 12))
    X[:6, :6] = Q * pp(t, T)
    X[:6, 6:] = Q * pv(t, T)
    X[6:, :6] = Q * pv(T, t)
    X[6:, 6:] = Q * t

    cov = C - X @ np.linalg.solve(S, X.T)
    return (cov + cov.T) * 0.5


# ===========================================================================
# Ground truth / states -- identical to tutorial blocks 2 and 3
# ===========================================================================
@dataclass
class StateData:
    """Equivalent of gtsam.StateData: pose key, velocity key, time."""
    pose: int
    vel: int
    time: float


def build_ground_truth() -> Tuple[List[State], np.ndarray]:
    np.random.seed(SEED_GT)
    times = np.linspace(0.0, TMAX, K_ALL + 1)
    states: List[State] = []
    pose: Pose = (np.eye(3), np.zeros(3))
    for k in range(K_ALL + 1):
        velocity = np.array([0.0, 0.0,
                             -0.3 * np.sin(2 * np.pi * times[k] / TMAX),
                             -1.0, 0.0, 0.0])
        if k == 0:
            pose = se3_exp(np.zeros(6))
        else:
            dt = times[k] - times[k - 1]
            rel = se3_exp(velocity * dt)
            pose = compose(rel, pose)
        states.append((pose[0], pose[1], velocity))
    return states, times


def make_states(times: np.ndarray) -> List[StateData]:
    """All K_all+1 StateData; k % K_SAMPLE == 0 are the estimated states."""
    # symbol_shorthand X(k)=pose key, V(k)=velocity key; use plain ints here
    return [StateData(2 * k, 2 * k + 1, float(times[k]))
            for k in range(K_ALL + 1)]


def noisy_measurement(gt_pose: Pose) -> Tuple[Pose, np.ndarray]:
    """Tutorial: xi_pert = sqrt(R)@randn(6); swap [3:]/[:3] for paper plot."""
    xi = np.linalg.cholesky(R_MEAS) @ np.random.randn(6)
    xi = np.concatenate([xi[3:], xi[:3]])
    pert = se3_exp(xi)
    return compose(pert, gt_pose), xi


# ===========================================================================
# NumPy reference implementation: factors + Levenberg-Marquardt
# ===========================================================================
class Factor:
    var_indices: Tuple[int, ...]
    rows: slice = slice(0, 0)

    def residual(self, states: Sequence[State]) -> np.ndarray:
        raise NotImplementedError


class PosePriorFactor(Factor):
    def __init__(self, idx: int, meas: Pose):
        self.idx = idx
        self.meas = meas
        self.var_indices = (idx,)
        self.Linv = np.linalg.inv(np.linalg.cholesky(R_MEAS))

    def residual(self, states):
        e = se3_log(*between(self.meas, (states[self.idx][0], states[self.idx][1])))
        return self.Linv @ e


class WnoaMotionFactor(Factor):
    def __init__(self, i: int, j: int, dt: float, Q: np.ndarray):
        self.i, self.j, self.dt = i, j, dt
        self.var_indices = (i, j)
        Sigma = np.zeros((12, 12))
        Sigma[:6, :6] = Q * (dt ** 3 / 3.0)
        Sigma[:6, 6:] = Q * (dt ** 2 / 2.0)
        Sigma[6:, :6] = Sigma[:6, 6:].T
        Sigma[6:, 6:] = Q * dt
        self.Linv = np.linalg.inv(np.linalg.cholesky(Sigma + 1e-14 * np.eye(12)))

    def residual(self, states):
        xi, xj = (states[self.i][0], states[self.i][1]), \
                 (states[self.j][0], states[self.j][1])
        rel = between(xi, xj)
        pred = se3_exp(self.dt * states[self.i][2])
        e_pose = se3_log(*between(pred, rel))
        vj_i = adjoint(inverse(rel)) @ states[self.j][2]
        e_vel = states[self.i][2] - vj_i
        return self.Linv @ np.concatenate([e_pose, e_vel])


class InterpPosePriorFactor(Factor):
    """Counterpart of gtsam.WnoaInterpFactorPose3.

    Inner factor: PriorFactorPose3 on an interpolated state.
    Mapped to the two bordering estimated states (x_i,v_i,x_j,v_j).
    """
    def __init__(self, i: int, j: int, ti: float, tj: float, tau: float,
                 meas: Pose, Q: np.ndarray):
        self.i, self.j = i, j
        self.ti, self.tj, self.tau = ti, tj, tau
        self.meas = meas
        self.Q = Q
        self.var_indices = (i, j)
        self.Linv = np.linalg.inv(np.linalg.cholesky(R_MEAS))

    def residual(self, states):
        pose, _ = interp_with_dt(states[self.i], states[self.j],
                                 self.tau, self.ti, self.tj)
        e = se3_log(*between(self.meas, pose))
        return self.Linv @ e


def retract(states: Sequence[State], dx: np.ndarray) -> List[State]:
    """Right perturbation on pose, additive on velocity."""
    out: List[State] = []
    for k, (R, t, v) in enumerate(states):
        dR, dt_ = se3_exp(dx[12 * k:12 * k + 6])
        out.append((R @ dR, R @ dt_ + t, v + dx[12 * k + 6:12 * k + 12]))
    return out


def optimize(factors: List[Factor], states0: List[State],
             max_iter: int = 30, verbose: bool = False) -> Tuple[List[State], np.ndarray]:
    states = [(R.copy(), t.copy(), v.copy()) for R, t, v in states0]
    n = 12 * len(states)
    lam = 1e-3
    eps = 1e-6

    def all_residual(st):
        return np.concatenate([f.residual(st) for f in factors])

    r = all_residual(states)
    cost = float(r @ r)
    for it in range(max_iter):
        m = r.size
        J = np.zeros((m, n))
        row = 0
        for f in factors:
            f.rows = slice(row, row + (12 if isinstance(f, WnoaMotionFactor) else 6))
            row = f.rows.stop
            base = f.residual(states)
            for gi in f.var_indices:
                for c in range(12):
                    dx = np.zeros(n)
                    dx[12 * gi + c] = eps
                    J[f.rows, 12 * gi + c] = \
                        (f.residual(retract(states, dx)) - base) / eps
        g = J.T @ r
        H = J.T @ J
        improved = False
        for _ in range(12):
            try:
                dx = np.linalg.solve(H + lam * np.diag(np.maximum(np.diag(H), 1e-9)),
                                     -g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            trial = retract(states, dx)
            rt = all_residual(trial)
            ct = float(rt @ rt)
            if ct < cost:
                states, r, cost = trial, rt, ct
                lam = max(lam / 3.0, 1e-9)
                improved = True
                break
            lam *= 10.0
        if verbose:
            print(f"    LM iter {it:02d}  cost={cost:.6e}  lambda={lam:.2e}")
        if not improved or cost < 1e-10:
            break
    # Gauss-Newton approximation of the marginal covariance
    cov = np.linalg.pinv(J.T @ J)
    return states, cov


# ===========================================================================
# Shared result container + plotting (matplotlib instead of pyvista)
# ===========================================================================
@dataclass
class PlotData:
    tag: str
    est: List[Tuple[float, Pose]]
    gt: List[Tuple[float, Pose]]
    meas: List[Tuple[float, Pose]]
    est_cov: List[np.ndarray]
    interp: List[Tuple[float, Pose]] = None
    interp_cov: List[np.ndarray] = None
    interp_gt: List[Tuple[float, Pose]] = None


def plot_results(d: PlotData, no_plot: bool = False) -> None:
    global Ellipse
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse

    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(14, 5.5))
    gtxy = np.array([p[1][1][:2] for p in
                     sorted(list(d.gt) + list(d.interp_gt or []),
                            key=lambda x: x[0])])
    estxy = np.array([p[1][1][:2] for p in d.est])
    ax.plot(gtxy[:, 0], gtxy[:, 1], "-o", color="#2ca02c", ms=4, label="ground truth")
    ax.plot(estxy[:, 0], estxy[:, 1], "-s", color="#1f77b4", ms=5, label="estimated")
    if d.meas:
        mxy = np.array([p[1][1][:2] for p in d.meas])
        ax.plot(mxy[:, 0], mxy[:, 1], "x", color="#d62728", ms=8, label="measurement")
    if d.interp:
        ixy = np.array([p[1][1][:2] for p in d.interp])
        ax.plot(ixy[:, 0], ixy[:, 1], ".", color="#17becf", ms=7, label="GP interpolated")
    for (_, p), C in zip(d.est, d.est_cov):
        _draw_ellipse(ax, p[1][:2], C[:2, :2], "#1f77b4")
    if d.interp and d.interp_cov:
        for (_, p), C in zip(d.interp, d.interp_cov):
            _draw_ellipse(ax, p[1][:2], C[:2, :2], "#17becf")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("SE(3) trajectory (XY) with 2-sigma position ellipses")
    ax.axis("equal")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    gtmap = {round(t, 9): p for t, p in
             (list(d.gt) + list(d.interp_gt or []))}
    estmap = {round(t, 9): p for t, p in
              (list(d.est) + list(d.interp or []))}
    times = sorted(set(round(t, 9) for t in estmap))
    xerr, perr, rerr = [], [], []
    for t in times:
        p_est = estmap.get(t)
        if p_est is None or t not in gtmap:
            continue
        pg, Rg = gtmap[t][1], gtmap[t][0]
        pe, Re = p_est[1], p_est[0]
        xerr.append(t)
        perr.append(np.linalg.norm(pe - pg))
        rerr.append(np.linalg.norm(so3_log(Re.T @ Rg)))
    ax2.plot(xerr, perr, "-o", ms=3, label="position error [m]")
    ax2.plot(xerr, rerr, "-o", ms=3, label="rotation error [rad]")
    ax2.set_xlabel("time [s]")
    ax2.set_title("Estimation / interpolation error vs ground truth")
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=8)

    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"gtsam_wnoa_se3_{d.tag}.png")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"  plot -> {path}")
    if no_plot:
        print("  (Agg backend: no window opens, PNG is still saved)")


def _draw_ellipse(ax, mean: np.ndarray, C: np.ndarray, color: str) -> None:
    C = (C + C.T) * 0.5
    vals, vecs = np.linalg.eigh(C)
    vals = np.maximum(vals, 0.0)
    ang = np.degrees(np.arctan2(vecs[1, 0], vecs[0, 0]))
    ax.add_patch(Ellipse(mean, 4 * np.sqrt(vals[0]), 4 * np.sqrt(vals[1]),
                         angle=ang, fill=False, ec=color, lw=0.8, alpha=0.6))


# ===========================================================================
# NumPy backend: four sections of the tutorial
# ===========================================================================
def run_numpy(sections: Sequence[int], no_plot: bool = False) -> None:
    print("\n[backend] NumPy reference implementation (GTSAM-equivalent math)")
    gt_states, times_all = build_ground_truth()
    all_states = make_states(times_all)
    est_states = [s for k, s in enumerate(all_states) if k % K_SAMPLE == 0]
    interp_states = [s for k, s in enumerate(all_states) if k % K_SAMPLE != 0]
    est_idx = [k for k in range(K_ALL + 1) if k % K_SAMPLE == 0]
    interp_idx = [k for k in range(K_ALL + 1) if k % K_SAMPLE != 0]
    Q = np.diag(QC_VEC)

    print(f"  setup: K={K}, K_sample={K_SAMPLE}, tmax={TMAX}, "
          f"all points={K_ALL+1}, estimated={len(est_idx)}, interpolated={len(interp_idx)}")

    # ---- sections 1 + 2: graph with priors on estimated states ------------
    np.random.seed(SEED_GT)
    factors: List[Factor] = []
    meas_poses: List[Tuple[float, Pose]] = []
    for j, k in enumerate(est_idx):
        meas, _ = noisy_measurement((gt_states[k][0], gt_states[k][1]))
        meas_poses.append((times_all[k], meas))
        factors.append(PosePriorFactor(j, meas))
        if j > 0:
            factors.append(WnoaMotionFactor(
                j - 1, j, times_all[k] - times_all[est_idx[j - 1]], Q))

    # ---- section 3: initial guess + LM ------------------------------------
    np.random.seed(SEED_GT)  # measurement draws above already consumed seed 42
    init: List[State] = []
    pose0 = (gt_states[0][0], gt_states[0][1])
    for j, k in enumerate(est_idx):
        if j == 0:
            pose = pose0
        else:
            rel = se3_exp(VARPI_0 * (times_all[k] - times_all[est_idx[j - 1]]))
            pose = compose(rel, pose)
        init.append((pose[0], pose[1], VARPI_0.copy()))
    est_result, cov_dense = optimize(factors, init, verbose=False)

    est_pd = [(est_states[j].time, (est_result[j][0], est_result[j][1]))
              for j in range(len(est_idx))]
    gt_pd = [(times_all[k], (gt_states[k][0], gt_states[k][1]))
             for k in est_idx]
    est_cov = [cov_dense[12 * j:12 * j + 6, 12 * j:12 * j + 6]
               for j in range(len(est_idx))]

    if 1 in sections or 3 in sections:
        print(f"  [sec 1-3] optimized {len(est_result)} estimated states, "
              f"{len(factors)} factors, final cost = "
              f"{sum(float(f.residual(est_result) @ f.residual(est_result)) for f in factors):.6e}")
        plot_results(PlotData("sec1_opt", est_pd, gt_pd, meas_poses, est_cov), no_plot)

    # ---- section 4: a posteriori GP interpolation -------------------------
    interp_pd, int_cov, interp_gt_pd = [], [], []
    for k in interp_idx:
        left = max(j for j in range(len(est_idx)) if est_idx[j] < k)
        right = left + 1
        pose, vel = interp_with_dt(est_result[left], est_result[right],
                                   times_all[k], times_all[est_idx[left]],
                                   times_all[est_idx[right]])
        interp_pd.append((times_all[k], pose))
        interp_gt_pd.append((times_all[k], (gt_states[k][0], gt_states[k][1])))
        C = interp_covariance(times_all[est_idx[left]], times_all[est_idx[right]],
                              times_all[k], Q)
        int_cov.append(C[:6, :6])
    if 4 in sections:
        errs = [np.linalg.norm(p[1][1] - g[1][1])
                for p, g in zip(interp_pd, interp_gt_pd)]
        print(f"  [sec 4] interpolated {len(interp_pd)} states; "
              f"mean pos error {np.mean(errs):.4f} m, max {np.max(errs):.4f} m")
        plot_results(PlotData("sec4_interp", est_pd, gt_pd, meas_poses, est_cov,
                              interp_pd, int_cov, interp_gt_pd), no_plot)

    # ---- section 5: measurement at arbitrary times ------------------------
    np.random.seed(SEED_GT)
    meas_at_interp: List[Tuple[float, Pose]] = []
    factors_w = list(factors)
    wrapped_info: List[str] = []
    for k in interp_idx:
        if k % K_SAMPLE != K_SAMPLE // 2:
            continue
        meas, _ = noisy_measurement((gt_states[k][0], gt_states[k][1]))
        meas_at_interp.append((times_all[k], meas))
        left = max(j for j in range(len(est_idx)) if est_idx[j] < k)
        right = left + 1
        factors_w.append(InterpPosePriorFactor(
            left, right, times_all[est_idx[left]], times_all[est_idx[right]],
            times_all[k], meas, Q))
        wrapped_info.append(
            f"x{k} -> x{est_idx[left]},v{est_idx[left]},"
            f"x{est_idx[right]},v{est_idx[right]}")
    if 5 in sections:
        print(f"  [sec 5] {len(wrapped_info)} wrapped arbitrary-time factors; "
              f"first mapping: {wrapped_info[0] if wrapped_info else 'n/a'}")
        print("          keys in graph unchanged: 8 estimated states (16 pose/vel keys)")
        res_w, cov_w = optimize(factors_w, init)
        est_w = [(est_states[j].time, (res_w[j][0], res_w[j][1]))
                 for j in range(len(est_idx))]
        cov_wp = [cov_w[12 * j:12 * j + 6, 12 * j:12 * j + 6]
                  for j in range(len(est_idx))]
        plot_results(PlotData("sec5_arbitrary_time", est_w, gt_pd,
                              meas_poses + meas_at_interp, cov_wp), no_plot)

    # ---- section 6: convert a standard graph ------------------------------
    np.random.seed(SEED_GRAPH)
    graph6: List[Factor] = []
    meas6: List[Tuple[float, Pose]] = []
    meas6_idx: List[int] = []
    est6, interp6 = [], []
    for k in range(K_ALL + 1):
        if np.random.rand() < 0.3:
            meas, _ = noisy_measurement((gt_states[k][0], gt_states[k][1]))
            meas6.append((times_all[k], meas))
            meas6_idx.append(k)
        if np.random.rand() < 0.1 or k == 0 or k == K_ALL:
            est6.append(k)
        else:
            interp6.append(k)
    if 6 in sections:
        print(f"  [sec 6] random graph: estimated={len(est6)}, "
              f"interpolated={len(interp6)}, measurements={len(meas6)}")

    # prior factors on ALL measured states, then wrap the interpolated ones
    for k, pose_meas in zip(meas6_idx, (m for _, m in meas6)):
        if k in est6:
            j = est6.index(k)
            graph6.append(PosePriorFactor(j, pose_meas))
        else:
            left = max(j for j in est6 if j < k)
            right = min(j for j in est6 if j > k)
            a, b = est6.index(left), est6.index(right)
            graph6.append(InterpPosePriorFactor(
                a, b, times_all[left], times_all[right], times_all[k],
                pose_meas, Q))
            # bordering WNOA prior (between estimated neighbors) is added once
            if (a, b) not in [(f.i, f.j) for f in graph6 if isinstance(f, WnoaMotionFactor)]:
                graph6.append(WnoaMotionFactor(
                    a, b, times_all[right] - times_all[left], Q))
    # WNOA priors over consecutive estimated states (not just wrapped ones)
    for a in range(len(est6) - 1):
        if not any(isinstance(f, WnoaMotionFactor) and f.i == a and f.j == a + 1
                   for f in graph6):
            graph6.append(WnoaMotionFactor(
                a, a + 1, times_all[est6[a + 1]] - times_all[est6[a]], Q))

    init6 = [(gt_states[k][0], gt_states[k][1], gt_states[k][2]) for k in est6]
    res6, cov6 = optimize(graph6, init6)
    est6_pd = [(times_all[k], (res6[j][0], res6[j][1]))
               for j, k in enumerate(est6)]
    gt6_pd = [(times_all[k], (gt_states[k][0], gt_states[k][1])) for k in est6]
    cov6_pd = [cov6[12 * j:12 * j + 6, 12 * j:12 * j + 6]
               for j in range(len(est6))]
    int6_pd, int6_cov, int6_gt = [], [], []
    for k in interp6:
        left = max(j for j in est6 if j < k)
        right = min(j for j in est6 if j > k)
        a, b = est6.index(left), est6.index(right)
        pose, _ = interp_with_dt(res6[a], res6[b], times_all[k],
                                 times_all[left], times_all[right])
        int6_pd.append((times_all[k], pose))
        int6_gt.append((times_all[k], (gt_states[k][0], gt_states[k][1])))
        C = interp_covariance(times_all[left], times_all[right], times_all[k], Q)
        int6_cov.append(C[:6, :6])
    if 6 in sections:
        errs = [np.linalg.norm(p[1][1] - g[1][1]) for p, g in zip(int6_pd, int6_gt)]
        print(f"  [sec 6] converted graph optimized; interpolated {len(int6_pd)} "
              f"states (mean pos error {np.mean(errs):.4f} m)")
        plot_results(PlotData("sec6_converted_graph", est6_pd, gt6_pd, meas6,
                              cov6_pd, int6_pd, int6_cov, int6_gt), no_plot)


# ===========================================================================
# GTSAM backend -- original tutorial API (needs gtsam-develop, Linux/Mac)
# ===========================================================================
def gtsam_available() -> bool:
    try:
        import gtsam  # noqa: F401
        from gtsam import StateData  # noqa: F401
        return all(hasattr(gtsam, name) for name in (
            "WnoaMotionFactorPose3", "WnoaInterpFactorPose3",
            "updateInterpValuesWithCovariancePose3",
            "interpolateFactorGraphPose3"))
    except Exception:
        return False


def run_gtsam(sections: Sequence[int], no_plot: bool = False) -> None:
    import gtsam
    from gtsam import Pose3, StateData
    from gtsam.symbol_shorthand import X, V

    print("\n[backend] gtsam-develop (original tutorial API)")
    np.random.seed(SEED_GT)
    times_all = np.linspace(0.0, TMAX, K_ALL + 1)
    values_gt = gtsam.Values()
    for k in range(K_ALL + 1):
        velocity = np.array([0.0, 0.0,
                             -0.3 * np.sin(2 * np.pi * times_all[k] / TMAX),
                             -1.0, 0.0, 0.0]).reshape(6, 1)
        if k == 0:
            pose = Pose3.Expmap(np.zeros(6))
        else:
            dt = times_all[k] - times_all[k - 1]
            pose = Pose3.Expmap(velocity * dt).compose(pose)
        values_gt.insert(X(k), pose)
        values_gt.insert(V(k), velocity)

    all_sd = [StateData(X(k), V(k), times_all[k]) for k in range(K_ALL + 1)]
    est_states = [s for k, s in enumerate(all_sd) if k % K_SAMPLE == 0]
    interp_states = [s for k, s in enumerate(all_sd) if k % K_SAMPLE != 0]
    noise_model = gtsam.noiseModel.Gaussian.Covariance(R_MEAS)

    graph = gtsam.NonlinearFactorGraph()
    meas_poses = []
    for k in range(K + 1):
        cur = est_states[k]
        xi = np.linalg.cholesky(R_MEAS) @ np.random.randn(6, 1)
        xi = np.vstack([xi[3:, :], xi[:3, :]])
        meas = Pose3.Expmap(xi).compose(values_gt.atPose3(cur.pose))
        meas_poses.append(meas)
        graph.addPriorPose3(cur.pose, meas, noise_model)
        if k > 0:
            graph.add(gtsam.WnoaMotionFactorPose3(est_states[k - 1], cur, QC_VEC))

    varpi0 = VARPI_0.reshape(6, 1)
    values_init = gtsam.Values()
    pose_init = values_gt.atPose3(est_states[0].pose)
    values_init.insert(est_states[0].pose, pose_init)
    values_init.insert(est_states[0].velocity, varpi0)
    prev_pose, prev_t = pose_init, est_states[0].time
    for st in est_states[1:]:
        rel = Pose3.Expmap(varpi0 * (st.time - prev_t))
        prev_pose = rel.compose(prev_pose)
        values_init.insert(st.pose, prev_pose)
        values_init.insert(st.velocity, varpi0)
        prev_t = st.time

    result = gtsam.LevenbergMarquardtOptimizer(graph, values_init).optimize()

    def pose_data(states, values, marg=None, covs=None):
        out, cov = [], []
        for i, s in enumerate(states):
            p = values.atPose3(s.pose)
            out.append((s.time, (p.rotation().matrix(), p.translation())))
            if marg is not None:
                cov.append(marg.marginalCovariance(s.pose))
            elif covs is not None:
                c = covs[i] if isinstance(covs, (list, tuple)) else covs[s.pose]
                cov.append(c)
        return out, cov

    marg = gtsam.Marginals(graph, result)
    est_pd, est_cov = pose_data(est_states, result, marg=marg)
    gt_pd, _ = pose_data(est_states, values_gt)
    m_pd = [(float(times_all[k]), (m.rotation().matrix(), m.translation()))
            for k, m in enumerate(meas_poses)]
    if 1 in sections or 3 in sections:
        print(f"  [sec 1-3] GTSAM optimized {len(est_pd)} states")
        plot_results(PlotData("sec1_opt", est_pd, gt_pd, m_pd, est_cov), no_plot)

    values_interp, cov_interp = gtsam.updateInterpValuesWithCovariancePose3(
        graph, result, set(est_states), set(interp_states), QC_VEC)
    int_pd, int_cov = pose_data(interp_states, values_interp, covs=cov_interp)
    int_gt, _ = pose_data(interp_states, values_gt)
    if 4 in sections:
        print(f"  [sec 4] GTSAM interpolated {len(int_pd)} states")
        plot_results(PlotData("sec4_interp", est_pd, gt_pd, m_pd, est_cov,
                              int_pd, int_cov, int_gt), no_plot)

    if 5 in sections:
        graph5 = gtsam.NonlinearFactorGraph(graph)
        np.random.seed(SEED_GT)
        m5 = list(m_pd)
        for k in range(K_ALL + 1):
            if k % K_SAMPLE == K_SAMPLE // 2:
                s = StateData(X(k), V(k), times_all[k])
                xi = np.linalg.cholesky(R_MEAS) @ np.random.randn(6, 1)
                meas = Pose3.Expmap(xi).compose(values_gt.atPose3(s.pose))
                m5.append((times_all[k], (meas.rotation().matrix(), meas.translation())))
                wrapped = gtsam.WnoaInterpFactorPose3(
                    gtsam.PriorFactorPose3(s.pose, meas, noise_model),
                    set(est_states), set([s]), QC_VEC)
                graph5.add(wrapped)
        print(f"  [sec 5] keys before: {len(graph.keys())}, "
              f"after: {len(graph5.keys())} (unchanged by design)")
        result5 = gtsam.LevenbergMarquardtOptimizer(graph5, values_init).optimize()
        marg5 = gtsam.Marginals(graph5, result5)
        p5, c5 = pose_data(est_states, result5, marg=marg5)
        plot_results(PlotData("sec5_arbitrary_time", p5, gt_pd, m5, c5), no_plot)

    if 6 in sections:
        np.random.seed(SEED_GRAPH)
        graph6 = gtsam.NonlinearFactorGraph()
        m6: List[Tuple[float, Pose]] = []
        est6: List[StateData] = []
        interp6: List[StateData] = []
        for k in range(K_ALL + 1):
            cur = StateData(X(k), V(k), times_all[k])
            if np.random.rand() < 0.3:
                xi = np.linalg.cholesky(R_MEAS) @ np.random.randn(6, 1)
                xi = np.vstack([xi[3:, :], xi[:3, :]])
                meas = Pose3.Expmap(xi).compose(values_gt.atPose3(cur.pose))
                m6.append((times_all[k], (meas.rotation().matrix(), meas.translation())))
                graph6.addPriorPose3(cur.pose, meas, noise_model)
            if np.random.rand() < 0.1 or k == 0 or k == K_ALL:
                est6.append(cur)
        # rebuilt interp6 exactly as the tutorial does
        np.random.seed(SEED_GRAPH)
        for k in range(K_ALL + 1):
            np.random.rand()  # consume measurement draw
            if not (np.random.rand() < 0.1 or k == 0 or k == K_ALL):
                interp6.append(StateData(X(k), V(k), times_all[k]))
        print(f"  [sec 6] est={len(est6)}, interp={len(interp6)}, meas={len(m6)}")
        graph_i = gtsam.interpolateFactorGraphPose3(
            graph6, set(est6), set(interp6), QC_VEC)
        # Only estimated states are optimized; build their initial values.
        vi6 = gtsam.Values()
        for s in est6:
            vi6.insert(s.pose, values_gt.atPose3(s.pose))
            vi6.insert(s.velocity, values_gt.atVector(s.velocity))
        result6 = gtsam.LevenbergMarquardtOptimizer(graph_i, vi6).optimize()
        marg6 = gtsam.Marginals(graph_i, result6)
        p6, c6 = pose_data(est6, result6, marg=marg6)
        vi6_, ci6 = gtsam.updateInterpValuesWithCovariancePose3(
            graph_i, result6, set(est6), set(interp6), QC_VEC)
        i6, ic6 = pose_data(interp6, vi6_, covs=ci6)
        ig6, _ = pose_data(interp6, values_gt)
        plot_results(PlotData("sec6_converted_graph", p6, gt_pd, m6, c6,
                              i6, ic6, ig6), no_plot)


# ===========================================================================
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["auto", "numpy", "gtsam"], default="auto")
    ap.add_argument("--section", default="1,3,4,5,6",
                    help="comma separated section numbers (default: 1,3,4,5,6)")
    ap.add_argument("--no-plot", action="store_true",
                    help="keep it non-interactive (PNG is still written)")
    args = ap.parse_args()

    sections = [int(x) for x in args.section.split(",") if x.strip()]
    backend = args.backend
    if backend == "auto":
        backend = "gtsam" if gtsam_available() else "numpy"
    if backend == "gtsam" and not gtsam_available():
        print("[ERROR] gtsam-develop with WNOA API is not available. "
              "PyPI publishes macOS/Linux wheels only; use --backend numpy "
              "on Windows or install gtsam-develop on Linux/macOS.")
        return 2

    try:
        if backend == "gtsam":
            run_gtsam(sections, args.no_plot)
        else:
            run_numpy(sections, args.no_plot)
    except ImportError as e:
        print(f"[ERROR] missing dependency: {e}")
        print("        install with:  conda activate snd_ctrl && "
              "pip install numpy scipy matplotlib")
        return 3
    print("\n[DONE] demo finished successfully.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
