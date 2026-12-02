"""Efficiency map over the torque-speed plane.

Port of evEfficiencyMap.m. At each point the current vector that meets the
torque demand with the lowest copper + iron loss is used.

    copper   1.5*Rs*|i_s|^2                       (dq peak convention)
    iron     Steinmetz on the stator steel mass, scaled by the actual stator
             flux linkage, so flux weakening reduces core loss
    mech     Coulomb + viscous friction + windage (cubic in speed)
    stray    a fixed fraction of shaft power
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .envelope import Envelope, envelope, iq_voltage_limit


@dataclass
class EfficiencyMap:
    n_rpm: np.ndarray           # (N,) speeds
    T_Nm: np.ndarray            # (M,) torques
    N: np.ndarray               # (M,N) speed grid
    TT: np.ndarray              # (M,N) torque grid
    eta: np.ndarray             # (M,N) efficiency, NaN outside the envelope
    Pcu: np.ndarray
    Pfe: np.ndarray
    Pmech: np.ndarray
    Pstray: np.ndarray
    id_A: np.ndarray
    iq_A: np.ndarray
    env: Envelope
    eta_max: float
    n_best: float
    T_best: float
    eta_at_rated: float


def efficiency_map(m, n_speed: int = 120, n_torque: int = 120) -> EfficiencyMap:
    env = envelope(m, n_speed)
    n = env.n_rpm
    Tlim = env.T_max
    T = np.linspace(max(0.02 * Tlim.max(), 0.1), Tlim.max(), n_torque)

    p, lam = m.pole_pairs, m.lambda_m
    Ld, Lq, Rs = m.Ld, m.Lq, m.Rs
    Im, Vm = m.Imax, m.Vmax
    lam_ref = max(math.hypot(lam, Lq * m.iq_peak_A), 1e-12)

    NN, TTg = np.meshgrid(n, T)
    we = p * NN * math.pi / 30.0
    wm = NN * math.pi / 30.0

    shape = TTg.shape
    eta = np.full(shape, np.nan)
    Pcu = np.full(shape, np.nan)
    Pfe = np.full(shape, np.nan)
    Pmech = np.full(shape, np.nan)
    Pstray = np.full(shape, np.nan)
    Id = np.full(shape, np.nan)
    Iq = np.full(shape, np.nan)

    id_grid = np.linspace(-Im, 0.0, 300)
    den = lam + (Ld - Lq) * id_grid

    for j in range(n.size):
        w = float(we[0, j])
        wmech = float(wm[0, j])
        iqV = iq_voltage_limit(id_grid, w, Vm, lam, Ld, Lq, Rs)
        f = w / (2.0 * math.pi)
        p_mech = (m.T_fric * wmech + m.B_visc * wmech ** 2
                  + m.P_windage_ref * (n[j] / m.req.n_max) ** 3)

        for i in range(T.size):
            Tj = float(T[i])
            if Tj > Tlim[j]:
                continue
            with np.errstate(divide="ignore", invalid="ignore"):
                iq_req = Tj / (1.5 * p * den)
            ok = (np.isfinite(iq_req) & (iq_req > 0.0)
                  & (np.hypot(id_grid, iq_req) <= Im) & (iq_req <= iqV))
            if not ok.any():
                continue
            idc, iqc = id_grid[ok], iq_req[ok]
            Is = np.hypot(idc, iqc)
            p_cu = 1.5 * Rs * Is ** 2
            B = np.hypot(lam + Ld * idc, Lq * iqc) / lam_ref
            p_fe = m.steel_mass_active * (m.kh * f * B ** 2
                                          + m.ke * (f * B) ** 2
                                          + m.kexc * (f * B) ** 1.5)
            k = int(np.argmin(p_cu + p_fe))

            p_out = Tj * wmech
            p_st = m.P_stray_frac * p_out
            p_in = p_out + p_cu[k] + p_fe[k] + p_mech + p_st
            eta[i, j] = p_out / max(p_in, 1e-12)
            Pcu[i, j], Pfe[i, j] = p_cu[k], p_fe[k]
            Pmech[i, j], Pstray[i, j] = p_mech, p_st
            Id[i, j], Iq[i, j] = idc[k], iqc[k]

    flat = int(np.nanargmax(eta))
    eta_rated = _interp2(NN, TTg, eta, m.req.n_base, m.req.T_cont)
    return EfficiencyMap(
        n_rpm=n, T_Nm=T, N=NN, TT=TTg, eta=eta, Pcu=Pcu, Pfe=Pfe,
        Pmech=Pmech, Pstray=Pstray, id_A=Id, iq_A=Iq, env=env,
        eta_max=float(np.nanmax(eta)), n_best=float(NN.flat[flat]),
        T_best=float(TTg.flat[flat]), eta_at_rated=eta_rated)


def _interp2(N, TT, Z, n_q: float, t_q: float) -> float:
    """Bilinear sample of a regular (speed, torque) grid; NaN outside."""
    n = N[0, :]
    t = TT[:, 0]
    if not (n[0] <= n_q <= n[-1] and t[0] <= t_q <= t[-1]):
        return float("nan")
    j = min(int(np.searchsorted(n, n_q)) - 1, n.size - 2)
    i = min(int(np.searchsorted(t, t_q)) - 1, t.size - 2)
    j, i = max(j, 0), max(i, 0)
    fn = (n_q - n[j]) / (n[j + 1] - n[j])
    ft = (t_q - t[i]) / (t[i + 1] - t[i])
    z = (Z[i, j] * (1 - fn) * (1 - ft) + Z[i, j + 1] * fn * (1 - ft)
         + Z[i + 1, j] * (1 - fn) * ft + Z[i + 1, j + 1] * fn * ft)
    return float(z)


def sample_eta(mp: EfficiencyMap, n_q, t_q):
    """Sample the efficiency map at arrays of speed and torque."""
    n_q = np.atleast_1d(np.asarray(n_q, dtype=float))
    t_q = np.atleast_1d(np.asarray(t_q, dtype=float))
    out = np.empty(n_q.shape)
    for k in range(n_q.size):
        out.flat[k] = _interp2(mp.N, mp.TT, mp.eta,
                               float(n_q.flat[k]), float(t_q.flat[k]))
    return out
