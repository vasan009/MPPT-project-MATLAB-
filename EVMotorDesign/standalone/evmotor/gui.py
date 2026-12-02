"""Graphical interface for the standalone EV motor design tool.

Uses tkinter (Python's standard GUI toolkit) with matplotlib embedded, so the
packaged executable needs nothing installed on the target machine.
"""
from __future__ import annotations

import queue
import threading
import traceback
from dataclasses import fields

from .vehicle import PRESETS, Vehicle, preset
from .requirements import requirements
from .machine import COOLING, Options, TYPES, size_motor
from .effmap import efficiency_map
from .report import design_report

#: editable vehicle fields: attribute -> (label, format)
VEHICLE_FIELDS = (
    ("m",      "Mass [kg]",              "{:.0f}"),
    ("Cd",     "Drag coefficient [-]",   "{:.3f}"),
    ("Af",     "Frontal area [m^2]",     "{:.2f}"),
    ("Crr",    "Rolling resistance [-]", "{:.4f}"),
    ("rw",     "Wheel radius [m]",       "{:.3f}"),
    ("gr",     "Gear ratio [-]",         "{:.2f}"),
    ("eta_dl", "Driveline eff. [-]",     "{:.3f}"),
    ("vmax",   "Top speed [km/h]",       "{:.0f}"),
    ("grade",  "Gradeability [%]",       "{:.0f}"),
    ("vgrade", "Grade speed [km/h]",     "{:.0f}"),
    ("vacc",   "Accel. target [km/h]",   "{:.0f}"),
    ("t0_60",  "Accel. time [s]",        "{:.1f}"),
)


def launch(args=None) -> int:
    """Open the application window. Returns a process exit code."""
    try:
        import tkinter as tk  # noqa: F401
    except ImportError:
        print("error: this build has no tkinter, so the GUI cannot start.\n"
              "       Use the command line instead, for example:\n"
              "         EVMotorDesign --no-gui --figures out/\n"
              "       On Linux, install the python3-tk package for the GUI.")
        return 3
    import matplotlib
    matplotlib.use("TkAgg")
    app = EVMotorApp(args)
    app.run()
    return 0


class EVMotorApp:
    """The application window: specification on the left, plots in tabs."""

    def __init__(self, args=None):
        import tkinter as tk
        from tkinter import ttk

        self.tk, self.ttk = tk, ttk
        self.root = tk.Tk()
        self.root.title("EV Traction Motor Design (1 - 50 kW)")
        self.root.geometry("1420x900")
        self.root.minsize(1000, 640)

        self.machine = None
        self.map = None
        self._queue: queue.Queue = queue.Queue()
        self._busy = False

        self._build_layout()
        self._apply_preset(getattr(args, "preset", None) or "quadricycle")
        self.root.after(80, self._design)

    # ---- layout ----------------------------------------------------------
    def _build_layout(self):
        tk, ttk = self.tk, self.ttk
        outer = ttk.Frame(self.root, padding=6)
        outer.pack(fill="both", expand=True)

        left = ttk.Frame(outer, width=300)
        left.pack(side="left", fill="y", padx=(0, 6))
        left.pack_propagate(False)
        right = ttk.Frame(outer)
        right.pack(side="left", fill="both", expand=True)

        spec = ttk.LabelFrame(left, text="Specification", padding=6)
        spec.pack(fill="both", expand=True)

        row = 0
        ttk.Label(spec, text="Vehicle preset").grid(
            row=row, column=0, sticky="w", pady=2)
        self.var_preset = tk.StringVar()
        cb = ttk.Combobox(spec, textvariable=self.var_preset, width=14,
                          state="readonly", values=sorted(PRESETS))
        cb.grid(row=row, column=1, sticky="ew", pady=2)
        cb.bind("<<ComboboxSelected>>",
                lambda e: (self._apply_preset(self.var_preset.get()),
                           self._design()))

        self.vars: dict[str, tk.StringVar] = {}
        for attr, label, _fmt in VEHICLE_FIELDS:
            row += 1
            ttk.Label(spec, text=label).grid(row=row, column=0, sticky="w",
                                             pady=1)
            v = tk.StringVar()
            ttk.Entry(spec, textvariable=v, width=14).grid(
                row=row, column=1, sticky="ew", pady=1)
            self.vars[attr] = v

        row += 1
        ttk.Separator(spec, orient="horizontal").grid(
            row=row, column=0, columnspan=2, sticky="ew", pady=6)

        row += 1
        ttk.Label(spec, text="Machine type").grid(row=row, column=0,
                                                  sticky="w", pady=1)
        self.var_type = tk.StringVar(value="IPM")
        ttk.Combobox(spec, textvariable=self.var_type, width=14,
                     state="readonly", values=sorted(TYPES)).grid(
            row=row, column=1, sticky="ew", pady=1)

        row += 1
        ttk.Label(spec, text="Cooling").grid(row=row, column=0, sticky="w",
                                             pady=1)
        self.var_cooling = tk.StringVar(value="forced-air")
        ttk.Combobox(spec, textvariable=self.var_cooling, width=14,
                     state="readonly", values=sorted(COOLING)).grid(
            row=row, column=1, sticky="ew", pady=1)

        row += 1
        ttk.Label(spec, text="Pole pairs (0 = auto)").grid(
            row=row, column=0, sticky="w", pady=1)
        self.var_poles = tk.StringVar(value="0")
        ttk.Entry(spec, textvariable=self.var_poles, width=14).grid(
            row=row, column=1, sticky="ew", pady=1)

        row += 1
        ttk.Label(spec, text="DC link [V] (0 = auto)").grid(
            row=row, column=0, sticky="w", pady=1)
        self.var_vdc = tk.StringVar(value="0")
        ttk.Entry(spec, textvariable=self.var_vdc, width=14).grid(
            row=row, column=1, sticky="ew", pady=1)

        row += 1
        btn = ttk.Button(spec, text="Design && analyse", command=self._design)
        btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=(10, 2))

        row += 1
        ttk.Button(spec, text="Save report...", command=self._save_report).grid(
            row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        ttk.Button(spec, text="Save figures...", command=self._save_figures).grid(
            row=row, column=0, columnspan=2, sticky="ew", pady=2)

        spec.columnconfigure(1, weight=1)

        self.status = tk.StringVar(value="Ready.")
        ttk.Label(left, textvariable=self.status, wraplength=286,
                  justify="left", foreground="#333").pack(
            fill="x", pady=(6, 0))

        self.nb = ttk.Notebook(right)
        self.nb.pack(fill="both", expand=True)
        self._tabs = {}
        self._build_tabs()

    def _build_tabs(self):
        from matplotlib.backends.backend_tkagg import (
            FigureCanvasTkAgg, NavigationToolbar2Tk)
        from matplotlib.figure import Figure
        from . import plots

        ttk = self.ttk
        for key, title in plots.PANELS:
            frame = ttk.Frame(self.nb)
            self.nb.add(frame, text=title)
            fig = Figure(figsize=(8.4, 5.6), dpi=100)
            ax = fig.add_subplot(111)
            canvas = FigureCanvasTkAgg(fig, master=frame)
            canvas.get_tk_widget().pack(fill="both", expand=True)
            NavigationToolbar2Tk(canvas, frame).update()
            self._tabs[key] = (fig, ax, canvas)

        frame = ttk.Frame(self.nb)
        self.nb.add(frame, text="Report")
        self.text = self.tk.Text(frame, wrap="none", font=("Courier New", 9))
        sb = ttk.Scrollbar(frame, orient="vertical", command=self.text.yview)
        self.text.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.text.pack(side="left", fill="both", expand=True)

    # ---- data ------------------------------------------------------------
    def _apply_preset(self, name: str):
        veh = preset(name)
        self.var_preset.set(name)
        for attr, _label, fmt in VEHICLE_FIELDS:
            self.vars[attr].set(fmt.format(getattr(veh, attr)))

    def _collect(self):
        veh = preset(self.var_preset.get())
        overrides = {}
        for attr, label, _fmt in VEHICLE_FIELDS:
            raw = self.vars[attr].get().strip()
            try:
                overrides[attr] = float(raw)
            except ValueError:
                raise ValueError(f"{label}: {raw!r} is not a number")
        veh = veh.replace(**overrides)

        def opt_int(var, name):
            raw = var.get().strip()
            if not raw:
                return None
            try:
                val = float(raw)
            except ValueError:
                raise ValueError(f"{name}: {raw!r} is not a number")
            return None if val <= 0 else val

        poles = opt_int(self.var_poles, "Pole pairs")
        opt = Options(type=self.var_type.get(),
                      cooling=self.var_cooling.get(),
                      p=int(poles) if poles else None,
                      Vdc=opt_int(self.var_vdc, "DC link"))
        return veh, opt

    # ---- actions ---------------------------------------------------------
    def _design(self):
        if self._busy:
            return
        try:
            veh, opt = self._collect()
        except ValueError as exc:
            self._set_status(f"Input error - {exc}")
            return
        self._busy = True
        self._set_status("Sizing...")
        threading.Thread(target=self._work, args=(veh, opt),
                         daemon=True).start()
        self.root.after(60, self._poll)

    def _work(self, veh, opt):
        try:
            req = requirements(veh)
            m = size_motor(req, opt)
            mp = efficiency_map(m, 90, 90)
            self._queue.put(("ok", (m, mp)))
        except Exception as exc:                      # surfaced in the status
            self._queue.put(("error", f"{exc}", traceback.format_exc()))

    def _poll(self):
        try:
            item = self._queue.get_nowait()
        except queue.Empty:
            self.root.after(60, self._poll)
            return
        self._busy = False
        if item[0] == "error":
            self._set_status(f"Design failed - {item[1]}")
            return
        self.machine, self.map = item[1]
        self._refresh()

    def _refresh(self):
        from . import plots
        m, mp = self.machine, self.map
        for key, _title in plots.PANELS:
            fig, ax, canvas = self._tabs[key]
            fig.clear()
            ax = fig.add_subplot(111)
            self._tabs[key] = (fig, ax, canvas)
            try:
                plots.draw(key, ax, m, mp)
            except Exception as exc:
                ax.text(0.5, 0.5, f"plot failed: {exc}", ha="center")
            fig.tight_layout()
            canvas.draw_idle()

        text = design_report(m, mp)
        self.text.delete("1.0", "end")
        self.text.insert("1.0", text)
        verdict = "checks pass" if m.checks["_all_pass"] else "review checks"
        self._set_status(
            f"{m.req.P_peak / 1e3:.1f} kW / {m.req.T_peak:.1f} Nm, "
            f"{m.mass_total:.1f} kg, {m.Vdc:g} V, "
            f"peak eff {100 * mp.eta_max:.1f} % - {verdict}")

    def _save_report(self):
        from tkinter import filedialog, messagebox
        if self.machine is None:
            messagebox.showinfo("Save report", "Run a design first.")
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".txt", initialfile="EVMotorDesignReport.txt",
            filetypes=[("Text file", "*.txt"), ("All files", "*.*")])
        if not path:
            return
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(design_report(self.machine, self.map) + "\n")
        self._set_status(f"Report saved to {path}")

    def _save_figures(self):
        from tkinter import filedialog, messagebox
        from pathlib import Path
        from . import plots
        if self.machine is None:
            messagebox.showinfo("Save figures", "Run a design first.")
            return
        folder = filedialog.askdirectory(title="Choose a folder for the PNGs")
        if not folder:
            return
        out = Path(folder)
        for key, _title in plots.PANELS:
            fig, _ax, _canvas = self._tabs[key]
            fig.savefig(out / f"{key}.png", dpi=150)
        fig = plots.figure_all(self.machine, self.map)
        fig.savefig(out / "all_characteristics.png")
        self._set_status(f"Figures saved to {out}")

    def _set_status(self, text: str):
        self.status.set(text)
        self.root.update_idletasks()

    def run(self):
        self.root.mainloop()
