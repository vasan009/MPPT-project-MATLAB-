"""Vehicle specifications for the 1 kW - 50 kW traction band.

Mirrors evDefaultVehicle.m / evVehiclePreset.m.
"""
from __future__ import annotations

from dataclasses import dataclass, replace, fields


@dataclass(frozen=True)
class Vehicle:
    """A light-EV specification.

    Units: mass kg, areas m^2, radii m, speeds km/h, grade %, time s.
    """

    name: str = "Reference light EV (L7e)"
    m: float = 650.0            # kerb + occupants [kg]
    Cd: float = 0.36            # drag coefficient [-]
    Af: float = 1.9             # frontal area [m^2]
    Crr: float = 0.012          # rolling resistance [-]
    rho: float = 1.225          # air density [kg/m^3]
    g: float = 9.81             # gravity [m/s^2]
    rw: float = 0.28            # loaded wheel radius [m]
    gr: float = 7.5             # total gear ratio [-]
    eta_dl: float = 0.95        # driveline efficiency [-]
    vmax: float = 90.0          # top speed requirement [km/h]
    vgrade: float = 30.0        # speed held on the grade [km/h]
    grade: float = 20.0         # gradeability requirement [%]
    t0_60: float = 9.0          # acceleration time requirement [s]
    vacc: float = 50.0          # acceleration target speed [km/h]
    lambda_rot: float = 1.06    # rotating-mass factor [-]

    def replace(self, **kw) -> "Vehicle":
        """Return a copy with the given fields overridden."""
        known = {f.name for f in fields(self)}
        bad = set(kw) - known
        if bad:
            raise KeyError(f"unknown vehicle field(s): {sorted(bad)}")
        return replace(self, **kw)


PRESETS: dict[str, Vehicle] = {
    "escooter": Vehicle(
        name="E-scooter (L1e)", m=180, Cd=0.9, Af=0.6, Crr=0.014, rw=0.23,
        gr=4.5, vmax=60, vgrade=15, grade=15, t0_60=7, vacc=40, eta_dl=0.93),
    "erickshaw": Vehicle(
        name="E-rickshaw (L5e)", m=750, Cd=1.1, Af=2.2, Crr=0.016, rw=0.30,
        gr=9.0, vmax=50, vgrade=12, grade=18, t0_60=12, vacc=35, eta_dl=0.92),
    "quadricycle": Vehicle(),
    "citycar": Vehicle(
        name="City car (M1, A-segment)", m=1250, Cd=0.30, Af=2.2, Crr=0.010,
        rw=0.30, gr=8.5, vmax=140, vgrade=60, grade=20, t0_60=9, vacc=80,
        eta_dl=0.96),
}


def preset(name: str) -> Vehicle:
    """Look up a vehicle preset by name (case-insensitive)."""
    try:
        return PRESETS[name.strip().lower()]
    except KeyError:
        raise KeyError(
            f"unknown preset {name!r}; choose from {sorted(PRESETS)}") from None
