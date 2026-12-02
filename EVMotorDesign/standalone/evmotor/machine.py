"""Electromagnetic sizing and circuit parameters.

Port of evMotorSizing.m and evPMSMParameters.m. See
EVMotorDesign/docs/EV_Motor_Requirements.md for the method and its limits.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from .requirements import Requirements
from .envelope import max_torque_at_speed, mtpa_current

MU0 = 4.0e-7 * math.pi
RHO_CU20 = 1.724e-8
T_WINDING = 100.0           # design winding temperature [degC]
RHO_FE, RHO_CU, RHO_PM = 7650.0, 8960.0, 7500.0
V_LADDER = (48, 72, 96, 144, 350, 400, 600, 800)

# cooling class -> (electric loading [A/m rms], slot current density [A/mm^2])
COOLING = {
    "natural":    (18e3, 4.5),
    "forced-air": (30e3, 7.0),
    "water":      (45e3, 12.0),
}

# machine type -> (Bg [T], split ratio, saliency Lq/Ld, g_eff factor of the
# high-permeance axis, shear-stress derating)
TYPES = {
    "IPM":   (0.85, 0.62, 2.5, 1.00, 1.00),
    "SPM":   (0.90, 0.64, 1.0, 5.00, 1.00),
    "IM":    (0.75, 0.60, 1.0, 1.10, 0.80),
    "SynRM": (0.70, 0.58, 5.0, 1.05, 0.90),
}


@dataclass
class Options:
    """Design choices. Any field left None is filled in by the sizer."""
    type: str = "IPM"
    cooling: str = "forced-air"
    aspect: float = 1.0            # stack length / rotor diameter
    kfill: float = 0.42            # slot fill factor
    kw: float = 0.955              # winding factor
    Qmax: int = 60                 # slot-count cap
    p: int | None = None           # pole pairs
    q: float | None = None         # slots per pole per phase
    Vdc: float | None = None       # DC-link voltage [V]
    kSplit: float | None = None
    Bg: float | None = None
    Ac: float | None = None        # electric loading [A/m rms]
    Jrms: float | None = None      # [A/mm^2]
    saliency: float | None = None
    escalate_vdc: bool = True
    # effective-airgap factors, filled in from the machine type
    _kgap_q: float = 1.0
    _kgap_d: float = 1.0

    def canonical_type(self) -> str:
        for key in TYPES:
            if key.lower() == self.type.strip().lower():
                return key
        raise KeyError(f"unknown machine type {self.type!r}; "
                       f"choose from {sorted(TYPES)}")

    def canonical_cooling(self) -> str:
        c = self.cooling.strip().lower()
        if c not in COOLING:
            raise KeyError(f"unknown cooling {self.cooling!r}; "
                           f"choose from {sorted(COOLING)}")
        return c


@dataclass
class Machine:
    """A sized machine: geometry, winding, dq parameters, masses, losses."""
    req: Requirements
    opt: Options

    # geometry
    D_rotor: float = 0.0
    D_bore: float = 0.0
    D_outer: float = 0.0
    L_stack: float = 0.0
    airgap: float = 0.0
    slots: int = 0
    pole_pairs: int = 0
    flux_per_pole: float = 0.0

    # winding
    turns_per_phase: float = 0.0
    turns_per_coil: int = 0
    parallel_paths: int = 1

    # dq parameters
    lambda_m: float = 0.0
    Rs: float = 0.0
    Ld: float = 0.0
    Lq: float = 0.0
    Lsigma: float = 0.0

    # ratings
    Vdc: float = 0.0
    Vmax: float = 0.0
    I_peak: float = 0.0
    I_rms: float = 0.0
    id_peak_A: float = 0.0
    iq_peak_A: float = 0.0
    f_base: float = 0.0
    f_max: float = 0.0

    # slot geometry
    slot_area: float = 0.0
    slot_height: float = 0.0
    slot_width: float = 0.0
    slot_height_avail: float = 0.0
    tooth_width: float = 0.0
    yoke_height: float = 0.0
    conductor_area_mm2: float = 0.0

    # masses and mechanics
    mass_steel: float = 0.0
    mass_copper: float = 0.0
    mass_magnet: float = 0.0
    mass_total: float = 0.0
    J_inertia: float = 0.0
    B_visc: float = 0.0
    T_fric: float = 0.0

    # loss coefficients
    kh: float = 0.02
    ke: float = 5e-5
    kexc: float = 1.2e-4
    steel_mass_active: float = 0.0
    P_windage_ref: float = 0.0
    P_stray_frac: float = 0.01

    checks: dict = field(default_factory=dict)

    # ---- derived quantities ------------------------------------------------
    @property
    def Imax(self) -> float:
        return self.I_peak

    @property
    def saliency_ratio(self) -> float:
        return self.Lq / self.Ld if self.Ld else float("nan")

    @property
    def Kt(self) -> float:
        """Torque constant [Nm per A peak], PM term only."""
        return 1.5 * self.pole_pairs * self.lambda_m

    @property
    def Ke(self) -> float:
        """Back-EMF constant [Vs/rad electrical]."""
        return self.pole_pairs * self.lambda_m

    @property
    def I_ch(self) -> float:
        """Characteristic current lambda_m/Ld [A]."""
        return self.lambda_m / self.Ld if self.Ld else float("inf")

    @property
    def fw_ratio(self) -> float:
        """Imax/Ich: flux-weakening capability (>= ~0.8 is wide)."""
        ich = self.I_ch
        return self.I_peak / ich if ich else float("inf")

    @property
    def I_cont_rms(self) -> float:
        return self.I_rms * self.req.T_cont / self.req.T_peak

    @property
    def bemf_LL_pk_at_nmax(self) -> float:
        return math.sqrt(3.0) * self.Ke * self.req.n_max * math.pi / 30.0

    @property
    def inverter_kVA(self) -> float:
        return 3.0 * self.Vmax / math.sqrt(2.0) * self.I_rms / 1e3

    @property
    def shear_stress(self) -> float:
        vr = math.pi / 4.0 * self.D_rotor ** 2 * self.L_stack
        return self.req.T_peak / (2.0 * vr) if vr else float("nan")

    @property
    def torque_density(self) -> float:
        return self.req.T_peak / self.mass_total

    @property
    def power_density(self) -> float:
        return self.req.P_peak / 1e3 / self.mass_total


def _pick_vdc(P: float) -> int:
    if P < 3e3:
        return 48
    if P < 8e3:
        return 72
    if P < 20e3:
        return 96
    if P < 35e3:
        return 350
    return 400


def _divisors(n: int) -> list[int]:
    return [d for d in range(1, n + 1) if n % d == 0]


def _geometry(m: Machine, V_rotor: float) -> Machine:
    opt = m.opt
    D = (4.0 * V_rotor / (math.pi * opt.aspect)) ** (1.0 / 3.0)
    L = opt.aspect * D
    g = max(0.5e-3, 0.003 * D + 0.3e-3)
    Dsi = D + 2.0 * g
    m.D_rotor, m.L_stack, m.airgap = D, L, g
    m.D_bore, m.D_outer = Dsi, Dsi / opt.kSplit
    m.slots = max(6, round(2 * opt.p * 3 * opt.q))
    m.pole_pairs = opt.p
    m.f_base = opt.p * m.req.n_base / 60.0
    m.f_max = opt.p * m.req.n_max / 60.0
    m.flux_per_pole = opt.Bg * (math.pi * Dsi * L) / (2.0 * opt.p)
    return m


def parameters(m: Machine) -> Machine:
    """Fill in the circuit parameters, slot geometry, masses and losses.

    The stator current comes from the electric loading - the winding window -
    not from the torque demand, so torque is an output of the geometry and is
    to first order independent of the turn count.
    """
    opt = m.opt
    Dsi, L, p = m.D_bore, m.L_stack, m.pole_pairs
    g, Q, N, kw = m.airgap, m.slots, m.turns_per_phase, opt.kw
    kc = 1.15                                   # Carter factor
    lend = 1.2 * math.pi * Dsi / (2.0 * p)      # end winding per side

    m.lambda_m = 0.0 if opt.canonical_type() == "SynRM" else kw * N * m.flux_per_pole

    # current from the electric loading
    I_rms = opt.Ac * math.pi * Dsi / (6.0 * N)
    I_pk = I_rms * math.sqrt(2.0)

    # slot geometry
    A_slot = 6.0 * N * I_rms / (Q * opt.kfill * opt.Jrms * 1e6)
    h_slot = math.sqrt(A_slot / 0.45)
    w_slot = 0.45 * h_slot
    w_tooth = max(math.pi * Dsi / Q * opt.Bg / 1.6, 1e-4)
    h_yoke = m.flux_per_pole / (2.0 * 1.5 * L)
    h_avail = (m.D_outer - Dsi) / 2.0 - h_yoke

    # inductances: L_m = (3/pi)*mu0*(kw*N)^2*D*L/(p^2*g_eff)
    def Lm(g_eff: float) -> float:
        return (3.0 / math.pi) * MU0 * (kw * N) ** 2 * Dsi * L / (p ** 2 * g_eff)

    Lqm = Lm(kc * g * opt._kgap_q)
    Ldm = Lm(kc * g * opt._kgap_d)
    lam_slot = h_slot / (3.0 * max(w_slot, 1e-4))
    L_sig = (2.0 * MU0 * L * N ** 2 / (p * max(Q / (6.0 * p), 1.0)) * lam_slot
             + 0.3 * MU0 * lend * N ** 2 / p)

    m.Ld, m.Lq, m.Lsigma = Ldm + L_sig, Lqm + L_sig, L_sig

    rho_cu = RHO_CU20 * (1.0 + 0.00393 * (T_WINDING - 20.0))
    A_cond = I_rms / (opt.Jrms * 1e6)
    m.Rs = rho_cu * N * 2.0 * (L + lend) / A_cond

    m.I_peak, m.I_rms = I_pk, I_rms
    m.id_peak_A, m.iq_peak_A = mtpa_current(I_pk, m.lambda_m, m.Ld, m.Lq)
    m.slot_area, m.slot_height, m.slot_width = A_slot, h_slot, w_slot
    m.tooth_width, m.yoke_height, m.slot_height_avail = w_tooth, h_yoke, h_avail
    m.conductor_area_mm2 = A_cond * 1e6

    # masses
    V_steel = (math.pi / 4.0 * (m.D_outer ** 2 - Dsi ** 2) * L * 0.55
               + math.pi / 4.0 * m.D_rotor ** 2 * L * 0.75)
    V_cu = 3.0 * N * 2.0 * (L + lend) * A_cond
    V_pm = (0.9 * m.flux_per_pole * 2.0 * p / 1.15 * 3e-3
            if opt.canonical_type() in ("IPM", "SPM") else 0.0)
    m.mass_steel = RHO_FE * V_steel
    m.mass_copper = RHO_CU * V_cu
    m.mass_magnet = RHO_PM * V_pm
    m.mass_total = 1.25 * (m.mass_steel + m.mass_copper + m.mass_magnet)

    m.J_inertia = 0.5 * (RHO_FE * math.pi / 4.0 * m.D_rotor ** 2 * L * 0.8) \
        * (m.D_rotor / 2.0) ** 2
    m.B_visc = 2e-5 * m.req.T_peak
    m.T_fric = 0.005 * m.req.T_peak
    m.steel_mass_active = m.mass_steel
    m.P_windage_ref = 0.5e-3 * m.req.P_peak
    return m


def _coverage(m: Machine) -> float:
    """Worst ratio of available to required torque over the duty points.

    >= 1 means the envelope covers every requirement point.
    """
    worst = float("inf")
    for pt in m.req.points:
        n = max(pt.n_mot, 10.0 if pt.name == "grade start" else 1.0)
        avail = max_torque_at_speed(m, n, 120)[0]
        worst = min(worst, avail / pt.T_mot if pt.T_mot > 0 else float("inf"))
    return worst


def _covers_requirements(m: Machine) -> bool:
    return _coverage(m) >= 0.999


def _search_winding(base: Machine, try_vdc):
    """Search the winding space for this geometry.

    Returns (best, coverage): `best` is the highest-turn winding whose envelope
    covers every requirement point, or None if none does. `coverage` is the
    best worst-case torque ratio achieved over all candidates, which tells the
    caller how much bigger the machine has to get.
    """
    Q, p = base.slots, base.opt.p
    best_coverage = 0.0
    for Vdc in try_vdc:
        best, best_N = None, 0.0
        for a in _divisors(2 * p):
            for n_coil in range(1, 81):
                N = n_coil * Q / (2.0 * a)
                if N != int(N) or N < 1:
                    continue
                if best is not None and N <= best_N:
                    continue
                cand = replace(base)
                cand.Vdc, cand.Vmax = Vdc, Vdc / math.sqrt(3.0)
                cand.parallel_paths, cand.turns_per_coil = a, n_coil
                cand.turns_per_phase = N
                cand = parameters(cand)
                cov = _coverage(cand)
                best_coverage = max(best_coverage, cov)
                if cov >= 0.999:
                    best, best_N = cand, N
        if best is not None:
            return best, best_coverage
    return None, best_coverage


def size_motor(req: Requirements, opt: Options | None = None) -> Machine:
    """Size a traction machine against a set of requirements."""
    opt = replace(opt) if opt is not None else Options()
    mtype = opt.canonical_type()
    cooling = opt.canonical_cooling()

    Ac_d, J_d = COOLING[cooling]
    Bg_d, ksp_d, sal_d, kgq, ksig = TYPES[mtype]

    if opt.p is None:
        opt.p = max(2, min(8, round(9000.0 / max(req.n_base, 600.0))))
    if opt.q is None:
        opt.q = max(1, opt.Qmax // (6 * opt.p))
    if opt.Bg is None:
        opt.Bg = Bg_d
    if opt.Ac is None:
        opt.Ac = Ac_d
    if opt.Jrms is None:
        opt.Jrms = J_d
    if opt.kSplit is None:
        opt.kSplit = ksp_d
    if opt.saliency is None:
        opt.saliency = sal_d
    # The d axis is always the low-permeance axis, so Ld <= Lq for every type.
    opt._kgap_q = kgq
    opt._kgap_d = kgq * opt.saliency

    if opt.Vdc is None:
        opt.Vdc = _pick_vdc(req.P_peak)
    try_vdc = [v for v in V_LADDER if v >= opt.Vdc] if opt.escalate_vdc \
        else [opt.Vdc]
    if not try_vdc:
        try_vdc = [opt.Vdc]

    sigma0 = ksig * opt.kw * opt.Ac * opt.Bg / math.sqrt(2.0)
    V_rotor = req.T_peak / (2.0 * sigma0)

    chosen = last_good = None
    last_vr = V_rotor
    for _ in range(8):
        base = _geometry(Machine(req=req, opt=opt), V_rotor)
        cand, coverage = _search_winding(base, try_vdc)
        if cand is None:
            if last_good is not None:
                # A previous geometry worked; keep it rather than drift away.
                chosen, V_rotor = last_good, last_vr
                break
            if coverage <= 0.0:
                break
            # Nothing covers the duty points yet: grow the machine by the
            # torque it is short of and try again.
            V_rotor *= min(1.0 / coverage, 2.0) ** 0.7
            continue
        chosen, last_good, last_vr = cand, cand, V_rotor
        T_max = max_torque_at_speed(cand, 10.0)[0]
        if abs(T_max - req.T_peak) / req.T_peak < 0.05:
            break
        V_rotor *= (req.T_peak / T_max) ** 0.7   # damped volume correction

    if chosen is None:
        raise RuntimeError(
            f"No feasible design: the requirement points cannot be covered up "
            f"to {max(try_vdc)} V DC. Lower the top speed or the gear ratio, "
            f"raise the pole count, or allow a higher DC-link voltage.")

    chosen.checks = _checks(chosen)
    return chosen


def _checks(m: Machine) -> dict:
    from .envelope import envelope
    env = envelope(m, 150)
    import numpy as np
    T_at_nmax = float(np.interp(m.req.n_max, env.n_rpm, env.T_max,
                                left=0.0, right=0.0))
    T_stall = max_torque_at_speed(m, 10.0)[0]

    c = {
        "torque meets requirement": T_stall >= 0.95 * m.req.T_peak,
        "requirement points covered": _covers_requirements(m),
        "top-speed torque": T_at_nmax >= m.req.top_speed.T_mot,
        "current density": m.opt.Jrms <= 15.0,
        "slot fits window": m.slot_height <= m.slot_height_avail,
        "tooth width": m.tooth_width >= 2.5e-3,
        "airgap flux": m.opt.Bg <= 1.0,
        "electrical frequency": m.f_max <= 1200.0,
        "aspect ratio": 0.4 <= m.L_stack / m.D_rotor <= 2.5,
    }
    fatal = dict(c)
    # Informative, not fatal.
    c["wide field weakening"] = m.fw_ratio >= 0.8
    c["power well matched"] = env.P_max.max() <= 1.5 * m.req.P_peak
    c["_all_pass"] = all(fatal.values())
    c["_T_at_nmax"] = T_at_nmax
    c["_n_base"] = env.n_base
    c["_P_capability"] = float(env.P_max.max())
    return c
