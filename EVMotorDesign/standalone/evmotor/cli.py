"""Command-line interface for the standalone EV motor design tool.

    EVMotorDesign                       launch the GUI (default)
    EVMotorDesign --no-gui              print the report for the default vehicle
    EVMotorDesign -p citycar --figures out/
    EVMotorDesign -p escooter --type SynRM --cooling water --vdc 96
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import __version__
from .vehicle import PRESETS, preset
from .requirements import requirements
from .machine import COOLING, Options, TYPES, size_motor
from .effmap import efficiency_map
from .report import design_report
from .drivecycle import CYCLES, drive_cycle

_VEHICLE_OVERRIDES = (
    ("mass", "m", float, "vehicle mass [kg]"),
    ("cd", "Cd", float, "drag coefficient"),
    ("af", "Af", float, "frontal area [m^2]"),
    ("crr", "Crr", float, "rolling resistance coefficient"),
    ("rw", "rw", float, "wheel radius [m]"),
    ("gear", "gr", float, "total gear ratio"),
    ("eta-dl", "eta_dl", float, "driveline efficiency"),
    ("vmax", "vmax", float, "top speed [km/h]"),
    ("grade", "grade", float, "gradeability [%]"),
    ("vgrade", "vgrade", float, "speed on the grade [km/h]"),
    ("vacc", "vacc", float, "acceleration target speed [km/h]"),
    ("tacc", "t0_60", float, "acceleration time [s]"),
)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="EVMotorDesign",
        description="EV traction motor design and analysis (1 kW - 50 kW). "
                    "Runs without MATLAB.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--version", action="version",
                    version=f"EVMotorDesign {__version__}")
    ap.add_argument("-p", "--preset", default="quadricycle",
                    choices=sorted(PRESETS), help="vehicle preset")
    ap.add_argument("--type", default="IPM", choices=sorted(TYPES),
                    help="machine type")
    ap.add_argument("--cooling", default="forced-air", choices=sorted(COOLING),
                    help="cooling class")
    ap.add_argument("--vdc", type=float, default=None,
                    help="DC-link voltage [V] (default: from the power band)")
    ap.add_argument("--poles", type=int, default=None,
                    help="pole pairs (default: ~150 Hz at the corner point)")
    ap.add_argument("--no-escalate", action="store_true",
                    help="do not raise the DC-link voltage when infeasible")

    for flag, _field, typ, helptext in _VEHICLE_OVERRIDES:
        ap.add_argument(f"--{flag}", type=typ, default=None, help=helptext)

    ap.add_argument("--gui", dest="gui", action="store_true", default=None,
                    help="launch the graphical interface (default when no "
                         "other action is requested)")
    ap.add_argument("--no-gui", dest="gui", action="store_false",
                    help="stay on the command line")
    ap.add_argument("--figures", metavar="DIR", default=None,
                    help="write the characteristic plots as PNG files here")
    ap.add_argument("--report", metavar="FILE", default=None,
                    help="write the design report to this file")
    ap.add_argument("--cycles", action="store_true",
                    help="also run the drive cycles")
    ap.add_argument("--resolution", type=int, default=120, metavar="N",
                    help="efficiency-map grid points per axis")
    return ap


def _vehicle_from_args(args):
    veh = preset(args.preset)
    overrides = {}
    for flag, fieldname, _typ, _h in _VEHICLE_OVERRIDES:
        val = getattr(args, flag.replace("-", "_"))
        if val is not None:
            overrides[fieldname] = val
    return veh.replace(**overrides) if overrides else veh


def _options_from_args(args) -> Options:
    return Options(type=args.type, cooling=args.cooling, Vdc=args.vdc,
                   p=args.poles, escalate_vdc=not args.no_escalate)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    wants_cli_output = any([args.figures, args.report, args.cycles,
                            args.gui is False])
    if args.gui or (args.gui is None and not wants_cli_output):
        from .gui import launch
        return launch(args)

    veh = _vehicle_from_args(args)
    req = requirements(veh)
    try:
        m = size_motor(req, _options_from_args(args))
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    mp = efficiency_map(m, args.resolution, args.resolution)
    text = design_report(m, mp)
    print(text)

    if args.cycles:
        print("\n=== DRIVE CYCLES ==========================================")
        for name in CYCLES:
            r = drive_cycle(m, name, mp)
            print(f"  {name:9s} {r.consumption_Wh_per_km:6.1f} Wh/km | "
                  f"T_rms {r.T_rms:5.1f} Nm ({100 * r.T_rms_vs_S1:3.0f} % of "
                  f"S1) | cycle efficiency {100 * r.eta_cycle:.1f} %")

    if args.report:
        path = Path(args.report)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text + "\n", encoding="utf-8")
        print(f"\nReport written to {path.resolve()}")

    if args.figures:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from . import plots

        out = Path(args.figures)
        out.mkdir(parents=True, exist_ok=True)
        for key, title in plots.PANELS:
            fig, ax = plt.subplots(figsize=(7.5, 5.0), dpi=120)
            plots.draw(key, ax, m, mp)
            fig.tight_layout()
            fig.savefig(out / f"{key}.png")
            plt.close(fig)
        fig = plots.figure_all(m, mp)
        fig.savefig(out / "all_characteristics.png")
        plt.close(fig)
        print(f"Figures written to {out.resolve()}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
