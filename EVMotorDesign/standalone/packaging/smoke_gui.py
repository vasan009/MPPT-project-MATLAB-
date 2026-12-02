"""Headless smoke test for the GUI.

Builds the full application window and renders every plot tab without
entering the tkinter event loop, so CI catches layout and plotting errors
that the command-line path would never reach. Needs a display (use xvfb-run
on Linux).
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def main() -> int:
    try:
        import tkinter
    except ImportError as exc:
        print(f"SKIP: no tkinter in this build ({exc})")
        return 0

    try:
        tkinter.Tk().destroy()
    except tkinter.TclError as exc:
        print(f"SKIP: no display available ({exc})")
        return 0

    import matplotlib
    matplotlib.use("TkAgg")

    from evmotor.gui import EVMotorApp

    app = EVMotorApp()
    app.root.update()           # realise the widgets

    # Run one design synchronously, then draw every tab.
    from evmotor import efficiency_map, requirements, size_motor

    veh, opt = app._collect()
    m = size_motor(requirements(veh), opt)
    app.machine, app.map = m, efficiency_map(m, 40, 40)
    app._refresh()
    app.root.update()

    n_tabs = len(app.nb.tabs())
    status = app.status.get()
    app.root.destroy()

    print(f"GUI smoke test passed: {n_tabs} tabs rendered")
    print(f"status line: {status}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
