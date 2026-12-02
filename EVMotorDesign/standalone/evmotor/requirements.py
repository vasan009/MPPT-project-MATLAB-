"""Vehicle dynamics -> traction requirements.

Port of evVehicleRequirements.m. The four duty points that size a traction
machine are top speed, gradeability at speed, grade start, and acceleration.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .vehicle import Vehicle

KMH = 1.0 / 3.6
RPM = 30.0 / math.pi


@dataclass(frozen=True)
class DutyPoint:
    """One operating point referred to the motor shaft."""
    name: str
    F_wheel: float      # N
    T_mot: float        # Nm
    w_mot: float        # rad/s
    P_shaft: float      # W
    v_ms: float         # m/s

    @property
    def n_mot(self) -> float:
        """Motor speed [rpm]."""
        return self.w_mot * RPM

    @property
    def v_kmh(self) -> float:
        return self.v_ms * 3.6


@dataclass(frozen=True)
class Requirements:
    vehicle: Vehicle
    top_speed: DutyPoint
    grade: DutyPoint
    grade_start: DutyPoint
    accel: DutyPoint
    T_peak: float           # Nm
    P_peak: float           # W
    n_max: float            # rpm
    n_base: float           # rpm
    T_cont: float           # Nm
    P_cont: float           # W
    governing_torque: str
    governing_power: str
    CPSR: float

    @property
    def points(self) -> tuple[DutyPoint, ...]:
        return (self.top_speed, self.grade, self.grade_start, self.accel)


def requirements(veh: Vehicle) -> Requirements:
    """Reduce a vehicle specification to traction-motor requirements."""

    def F_drag(v: float) -> float:
        return 0.5 * veh.rho * veh.Cd * veh.Af * v * v

    def F_roll(theta: float) -> float:
        return veh.Crr * veh.m * veh.g * math.cos(theta)

    def F_grade(theta: float) -> float:
        return veh.m * veh.g * math.sin(theta)

    def T_mot(F: float) -> float:
        return F * veh.rw / (veh.gr * veh.eta_dl)

    def w_mot(v: float) -> float:
        return v / veh.rw * veh.gr

    def point(name: str, F: float, v: float, P: float | None = None) -> DutyPoint:
        T, w = T_mot(F), w_mot(v)
        return DutyPoint(name, F, T, w, T * w if P is None else P, v)

    # 1. top speed on a level road
    v1 = veh.vmax * KMH
    top = point("top speed", F_drag(v1) + F_roll(0.0), v1)

    # 2. gradeability at speed
    th = math.atan(veh.grade / 100.0)
    v2 = veh.vgrade * KMH
    grade = point("gradeability", F_drag(v2) + F_roll(th) + F_grade(th), v2)

    # 3. grade start (creep, v ~ 0)
    gstart = point("grade start", F_roll(th) + F_grade(th), 0.1)

    # 4. acceleration 0 -> vacc; power is the binding term here
    vacc = veh.vacc * KMH
    P_kin = veh.lambda_rot * veh.m * vacc ** 2 / (2.0 * veh.t0_60)
    P_res = (F_drag(vacc / math.sqrt(3.0)) + F_roll(0.0)) * vacc / 2.0
    P4 = (P_kin + P_res) / veh.eta_dl
    accel = point("acceleration", P4 / max(vacc, 1e-12) * 2.0, vacc, P=P4)

    pts = (top, grade, gstart, accel)
    T_peak_pt = max(pts, key=lambda p: p.T_mot)
    P_peak_pt = max(pts, key=lambda p: p.P_shaft)
    T_peak = T_peak_pt.T_mot
    P_peak = P_peak_pt.P_shaft
    n_max = max(p.n_mot for p in pts)
    n_base = P_peak / T_peak * RPM

    return Requirements(
        vehicle=veh, top_speed=top, grade=grade, grade_start=gstart, accel=accel,
        T_peak=T_peak, P_peak=P_peak, n_max=n_max, n_base=n_base,
        T_cont=0.45 * T_peak, P_cont=0.55 * P_peak,
        governing_torque=T_peak_pt.name, governing_power=P_peak_pt.name,
        CPSR=n_max / max(n_base, 1e-12))
