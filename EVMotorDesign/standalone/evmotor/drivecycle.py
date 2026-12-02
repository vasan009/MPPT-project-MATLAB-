"""Drive-cycle consumption and thermal duty.

Port of evDriveCycle.m. The cycles are representative trapezoidal
approximations of WLTC class 1-3 phases, scaled to the vehicle's top speed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .effmap import EfficiencyMap, sample_eta

# numpy renamed trapz -> trapezoid in 2.0; support both
_trapz = getattr(np, "trapezoid", None) or np.trapz

CYCLES: dict[str, list[tuple[float, float]]] = {
    "urban":    [(0, 0), (15, 30), (40, 30), (55, 0), (65, 0), (80, 45),
                 (110, 45), (125, 0), (135, 0)],
    "suburban": [(0, 0), (25, 60), (90, 60), (105, 35), (140, 35), (165, 70),
                 (220, 70), (240, 0)],
    "highway":  [(0, 0), (35, 90), (60, 100), (250, 100), (275, 80),
                 (320, 95), (360, 0)],
}


@dataclass
class CycleResult:
    cycle: str
    t: np.ndarray
    v_kmh: np.ndarray
    n_rpm: np.ndarray
    T_Nm: np.ndarray
    eta: np.ndarray
    P_mech: np.ndarray
    P_elec: np.ndarray
    distance_km: float
    energy_Wh: float
    consumption_Wh_per_km: float
    T_rms: float
    T_rms_vs_S1: float
    eta_cycle: float
    thermally_ok: bool


def _profile(name: str, vmax: float):
    try:
        seg = CYCLES[name.strip().lower()]
    except KeyError:
        raise KeyError(f"unknown cycle {name!r}; "
                       f"choose from {sorted(CYCLES)}") from None
    ts = np.array([s[0] for s in seg], dtype=float)
    vs = np.minimum(np.array([s[1] for s in seg], dtype=float), vmax)
    t = np.arange(0.0, ts[-1] + 1e-9, 0.1)
    return t, np.maximum(np.interp(t, ts, vs), 0.0)


def drive_cycle(m, cycle: str = "urban",
                mp: EfficiencyMap | None = None) -> CycleResult:
    """Run a drive cycle and report consumption and RMS torque duty."""
    if mp is None:
        from .effmap import efficiency_map
        mp = efficiency_map(m)
    veh = m.req.vehicle

    t, v_kmh = _profile(cycle, veh.vmax)
    dt = float(t[1] - t[0])
    v = v_kmh / 3.6
    acc = np.concatenate([np.diff(v) / dt, [0.0]])

    F = (0.5 * veh.rho * veh.Cd * veh.Af * v ** 2
         + veh.Crr * veh.m * veh.g * (v > 0.1)
         + veh.lambda_rot * veh.m * acc)
    # driveline efficiency works against the motor when driving, with it when
    # regenerating
    eff = np.where(F >= 0.0, veh.eta_dl, 1.0 / veh.eta_dl)
    T = F * veh.rw / veh.gr / eff
    n = v / veh.rw * veh.gr * 30.0 / math.pi

    T_lim = np.interp(np.minimum(n, mp.env.n_rpm.max()),
                      mp.env.n_rpm, mp.env.T_max)
    T = np.clip(T, -T_lim, T_lim)

    eta = sample_eta(mp, np.minimum(n, mp.n_rpm.max()), np.abs(T))
    eta = np.where(np.isfinite(eta), eta, 0.85)

    P_mech = T * n * math.pi / 30.0
    # 90 % of braking energy recovered
    P_elec = np.where(P_mech >= 0.0, P_mech / eta, P_mech * eta * 0.9)

    distance = float(_trapz(v, t)) / 1000.0
    energy = float(_trapz(P_elec, t)) / 3600.0
    T_rms = float(np.sqrt(np.mean(T ** 2)))
    out_pos = float(_trapz(np.maximum(P_mech, 0.0), t))
    in_pos = float(_trapz(np.maximum(P_elec, 0.0), t))

    return CycleResult(
        cycle=cycle, t=t, v_kmh=v_kmh, n_rpm=n, T_Nm=T, eta=eta,
        P_mech=P_mech, P_elec=P_elec, distance_km=distance, energy_Wh=energy,
        consumption_Wh_per_km=energy / max(distance, 1e-12),
        T_rms=T_rms, T_rms_vs_S1=T_rms / m.req.T_cont,
        eta_cycle=out_pos / max(in_pos, 1e-12),
        thermally_ok=T_rms / m.req.T_cont <= 1.0)
