"""Torque-speed capability under the current and voltage limits.

Port of evOperatingEnvelope.m, evMaxTorqueAtSpeed.m, evIqVoltageLimit.m and
evMTPA.m.

Conventions: currents and voltages are peak (amplitude) values; the d axis is
the low-permeance axis, so Ld <= Lq for every machine type and a synchronous
reluctance machine is the case lambda_m = 0.

    vd = Rs*id - we*Lq*iq
    vq = Rs*iq + we*(Ld*id + lambda_m)
    Te = 1.5*p*(lambda_m*iq + (Ld - Lq)*id*iq)
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


def iq_voltage_limit(idc, we: float, Vmax: float, lam: float,
                     Ld: float, Lq: float, Rs: float):
    """Largest iq that keeps |v_s| <= Vmax at this id and electrical speed.

    Solves (Rs*id - we*Lq*iq)^2 + (Rs*iq + we*(Ld*id + lam))^2 = Vmax^2 for iq,
    returning 0 where no real solution exists (the point is unreachable).
    """
    idc = np.asarray(idc, dtype=float)
    a = we ** 2 * Lq ** 2 + Rs ** 2
    b = 2.0 * Rs * we * (Ld * idc + lam) - 2.0 * Rs * we * Lq * idc
    c = Rs ** 2 * idc ** 2 + we ** 2 * (Ld * idc + lam) ** 2 - Vmax ** 2
    disc = b ** 2 - 4.0 * a * c
    iq = np.zeros_like(idc)
    ok = disc >= 0.0
    iq[ok] = (-b[ok] + np.sqrt(disc[ok])) / (2.0 * a)
    return np.maximum(iq, 0.0)


def mtpa_current(Is: float, lam: float, Ld: float, Lq: float):
    """MTPA point on the current circle of radius Is. Returns (id, iq)."""
    dL = Lq - Ld
    if abs(dL) < 1e-12:
        return 0.0, Is
    idc = (lam - math.sqrt(lam ** 2 + 8.0 * dL ** 2 * Is ** 2)) / (4.0 * dL)
    idc = max(min(idc, 0.0), -Is)
    return idc, math.sqrt(max(Is ** 2 - idc ** 2, 0.0))


def max_torque_at_speed(m, n_rpm: float, n_grid: int = 300):
    """Maximum torque at one mechanical speed. Returns (T, id, iq).

    Maximises torque over the d-axis current subject to the current circle and
    the full voltage limit, so it covers MTPA below base speed and flux
    weakening / MTPV above it without a separate closed form per region.
    """
    p, lam = m.pole_pairs, m.lambda_m
    Ld, Lq, Rs = m.Ld, m.Lq, m.Rs
    Im, Vm = m.Imax, m.Vmax
    we = p * max(n_rpm, 1e-3) * math.pi / 30.0

    def best_on(idc):
        iq = np.minimum(np.sqrt(np.maximum(Im ** 2 - idc ** 2, 0.0)),
                        iq_voltage_limit(idc, we, Vm, lam, Ld, Lq, Rs))
        T = 1.5 * p * (lam * iq + (Ld - Lq) * idc * iq)
        k = int(np.argmax(T))
        return float(T[k]), float(idc[k]), float(iq[k])

    grid = np.linspace(-Im, 0.0, n_grid)
    T, idc, iq = best_on(grid)
    k = int(np.argmin(np.abs(grid - idc)))
    lo, hi = grid[max(k - 1, 0)], grid[min(k + 1, n_grid - 1)]
    T2, id2, iq2 = best_on(np.linspace(lo, hi, 60))
    if T2 >= T:
        T, idc, iq = T2, id2, iq2
    return max(T, 0.0), idc, iq


@dataclass
class Envelope:
    n_rpm: np.ndarray
    w_mech: np.ndarray
    T_max: np.ndarray
    P_max: np.ndarray
    id_A: np.ndarray
    iq_A: np.ndarray
    Is_A: np.ndarray
    Vph: np.ndarray
    pf: np.ndarray
    mode: np.ndarray
    n_base: float
    T_peak: float
    P_peak: float
    n_maxP: float
    CPSR: float


def envelope(m, n_pts: int = 400, n_grid: int = 400) -> Envelope:
    """Torque-speed envelope over the full speed range."""
    n = np.linspace(1.0, 1.05 * m.req.n_max, n_pts)
    T = np.zeros(n_pts)
    idc = np.zeros(n_pts)
    iq = np.zeros(n_pts)
    for k, nk in enumerate(n):
        T[k], idc[k], iq[k] = max_torque_at_speed(m, float(nk), n_grid)

    w_mech = n * math.pi / 30.0
    we = m.pole_pairs * w_mech
    vd = m.Rs * idc - we * m.Lq * iq
    vq = m.Rs * iq + we * (m.Ld * idc + m.lambda_m)
    Vph = np.hypot(vd, vq)
    Is = np.hypot(idc, iq)
    pf = (vd * idc + vq * iq) / np.maximum(Vph * Is, 1e-12)

    mode = np.full(n_pts, "FW", dtype=object)
    mode[(Is >= 0.999 * m.Imax) & (Vph <= 0.999 * m.Vmax)] = "MTPA"
    mode[(Is < 0.999 * m.Imax) & (Vph > 0.99 * m.Vmax)] = "MTPV"

    T_peak = float(T.max())
    above = np.flatnonzero(T >= 0.98 * T_peak)
    n_base = float(n[above[-1]]) if above.size else float(n[0])
    P = T * w_mech
    return Envelope(
        n_rpm=n, w_mech=w_mech, T_max=T, P_max=P, id_A=idc, iq_A=iq, Is_A=Is,
        Vph=Vph, pf=pf, mode=mode, n_base=n_base, T_peak=T_peak,
        P_peak=float(P.max()), n_maxP=float(n[int(np.argmax(P))]),
        CPSR=float(n[-1]) / max(n_base, 1e-12))
