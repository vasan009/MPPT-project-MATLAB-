"""The EV characteristic plots.

Port of evPlotCharacteristics.m. Each function draws onto a supplied Axes, so
the same code serves the headless CLI (Agg) and the GUI (TkAgg).
"""
from __future__ import annotations

import math

import numpy as np

from .effmap import EfficiencyMap

ETA_LEVELS = [70, 80, 85, 88, 90, 92, 93, 94, 95, 96, 97]

#: tab key -> (title, drawing function name)
PANELS = (
    ("envelope",  "Envelope"),
    ("effmap",    "Efficiency map"),
    ("losses",    "Losses"),
    ("dqplane",   "dq plane"),
    ("torque",    "Torque vs current"),
    ("voltage",   "Voltage"),
    ("roadload",  "Road load"),
    ("cycle",     "Drive cycle"),
)


def draw(key: str, ax, m, mp: EfficiencyMap) -> None:
    """Draw one named panel onto ax."""
    fn = globals().get(f"_draw_{key}")
    if fn is None:
        raise KeyError(f"unknown panel {key!r}")
    fn(ax, m, mp)


def _draw_envelope(ax, m, mp):
    env = mp.env
    ax.plot(env.n_rpm, env.T_max, lw=1.8, color="C0", label="Torque")
    ax.axhline(m.req.T_cont, ls="--", lw=1.0, color="C0", alpha=0.7,
               label="Continuous")
    ax.set_xlabel("Speed [rpm]")
    ax.set_ylabel("Torque [Nm]", color="C0")
    ax.tick_params(axis="y", labelcolor="C0")
    ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(env.n_rpm, env.P_max / 1e3, lw=1.8, color="C3", label="Power")
    ax2.set_ylabel("Power [kW]", color="C3")
    ax2.tick_params(axis="y", labelcolor="C3")
    ax.axvline(env.n_base, ls=":", lw=1.0, color="0.4")
    ax.set_title(f"Envelope (base {env.n_base:.0f} rpm, "
                 f"CPSR {env.CPSR:.2f})")
    ax.legend(loc="upper right", fontsize=8)


def _draw_effmap(ax, m, mp):
    eta = 100.0 * np.ma.masked_invalid(mp.eta)
    cf = ax.contourf(mp.N, mp.TT, eta, levels=ETA_LEVELS, cmap="viridis",
                     extend="min")
    cs = ax.contour(mp.N, mp.TT, eta, levels=ETA_LEVELS, colors="white",
                    linewidths=0.5, alpha=0.6)
    ax.clabel(cs, inline=True, fontsize=6, fmt="%d")
    ax.plot(mp.env.n_rpm, mp.env.T_max, "k", lw=2.0)
    ax.plot(mp.n_best, mp.T_best, "*", color="red", ms=14,
            markeredgecolor="white", markeredgewidth=0.5)
    ax.set_xlabel("Speed [rpm]")
    ax.set_ylabel("Torque [Nm]")
    ax.set_title(f"Efficiency map (peak {100 * mp.eta_max:.1f} %)")
    ax.grid(True, alpha=0.2)
    cb = ax.figure.colorbar(cf, ax=ax)
    cb.set_label("Efficiency [%]")


def _draw_losses(ax, m, mp):
    i = int(np.argmin(np.abs(mp.T_Nm - m.req.T_cont)))
    layers = np.vstack([mp.Pcu[i, :], mp.Pfe[i, :],
                        mp.Pmech[i, :], mp.Pstray[i, :]])
    layers = np.nan_to_num(layers)
    ax.stackplot(mp.n_rpm, layers,
                 labels=["Copper", "Iron", "Friction + windage", "Stray"],
                 alpha=0.85)
    ax.set_xlabel("Speed [rpm]")
    ax.set_ylabel("Loss [W]")
    ax.set_title(f"Loss split at T = {mp.T_Nm[i]:.1f} Nm (S1)")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(True, alpha=0.3)


def _draw_dqplane(ax, m, mp):
    env = mp.env
    th = np.linspace(0.0, 2.0 * math.pi, 361)
    ax.plot(m.Imax * np.cos(th), m.Imax * np.sin(th), "k--", lw=1.0,
            label="Current limit")
    speeds = sorted({0.5 * env.n_base, env.n_base,
                     0.5 * (env.n_base + m.req.n_max), m.req.n_max})
    for nn in speeds:
        w = m.pole_pairs * nn * math.pi / 30.0
        ax.plot((-m.lambda_m + (m.Vmax / w) * np.cos(th)) / m.Ld,
                (m.Vmax / w) * np.sin(th) / m.Lq, ":", lw=0.9,
                label=f"{nn:.0f} rpm")
    ax.plot(env.id_A, env.iq_A, "r", lw=2.0, label="Operating locus")
    if np.isfinite(m.I_ch):
        ax.plot(-m.I_ch, 0.0, "bs", ms=6, label="$-I_{ch}$")
    ax.set_xlim(-1.3 * m.Imax, 0.2 * m.Imax)
    ax.set_ylim(-0.1 * m.Imax, 1.3 * m.Imax)
    ax.set_xlabel("$i_d$ [A]")
    ax.set_ylabel("$i_q$ [A]")
    ax.set_title("Current limit, voltage ellipses, operating locus")
    ax.legend(loc="upper left", fontsize=7)
    ax.grid(True, alpha=0.3)


def _draw_torque(ax, m, mp):
    Is = np.linspace(0.0, m.Imax, 240)
    dL = m.Lq - m.Ld
    if abs(dL) < 1e-12:
        idl = np.zeros_like(Is)
    else:
        idl = (m.lambda_m - np.sqrt(m.lambda_m ** 2 + 8.0 * dL ** 2 * Is ** 2)) \
            / (4.0 * dL)
        idl = np.clip(idl, -Is, 0.0)
    iql = np.sqrt(np.maximum(Is ** 2 - idl ** 2, 0.0))
    T_pm = 1.5 * m.pole_pairs * m.lambda_m * iql
    T_rel = 1.5 * m.pole_pairs * (m.Ld - m.Lq) * idl * iql
    ax.plot(Is, T_pm, "--", lw=1.4, label="PM torque")
    ax.plot(Is, T_rel, "-.", lw=1.4, label="Reluctance torque")
    ax.plot(Is, T_pm + T_rel, lw=1.8, label="Total (MTPA)")
    ax.set_xlabel("Stator current $|i_s|$ [A peak]")
    ax.set_ylabel("Torque [Nm]")
    ax.set_title(f"Torque vs current ($K_t$ = {m.Kt:.3f} Nm/A$_{{pk}}$)")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(True, alpha=0.3)


def _draw_voltage(ax, m, mp):
    env = mp.env
    bemf = math.sqrt(3.0) * m.Ke * env.n_rpm * math.pi / 30.0
    ax.plot(env.n_rpm, bemf, "--", lw=1.5, label="Open-circuit back-EMF")
    ax.plot(env.n_rpm, math.sqrt(3.0) * env.Vph, lw=1.5,
            label="Terminal voltage")
    ax.axhline(math.sqrt(3.0) * m.Vmax, ls=":", color="k", lw=1.2,
               label="Inverter limit")
    ax.set_xlabel("Speed [rpm]")
    ax.set_ylabel("Line-line peak voltage [V]")
    ax.set_title("Voltage headroom")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(True, alpha=0.3)


def _draw_roadload(ax, m, mp):
    veh = m.req.vehicle
    env = mp.env
    v = np.linspace(0.0, veh.vmax * 1.05, 240) / 3.6
    for gp in (0, 5, 10, 20):
        th = math.atan(gp / 100.0)
        F = (0.5 * veh.rho * veh.Cd * veh.Af * v ** 2
             + veh.Crr * veh.m * veh.g * math.cos(th)
             + veh.m * veh.g * math.sin(th))
        ax.plot(v * 3.6, F, "--", lw=1.0, label=f"{gp} % grade")
    v_mot = env.n_rpm * math.pi / 30.0 * veh.rw / veh.gr * 3.6
    F_tr = env.T_max * veh.gr * veh.eta_dl / veh.rw
    ax.plot(v_mot, F_tr, "k", lw=2.0, label="Motor peak")
    ax.plot(v_mot, F_tr * m.req.T_cont / m.req.T_peak, "k:", lw=1.5,
            label="Motor continuous")
    ax.set_xlim(0.0, veh.vmax * 1.1)
    ax.set_xlabel("Vehicle speed [km/h]")
    ax.set_ylabel("Tractive force [N]")
    ax.set_title("Road load vs traction capability")
    ax.legend(loc="upper right", fontsize=7)
    ax.grid(True, alpha=0.3)


def _draw_cycle(ax, m, mp):
    from .drivecycle import drive_cycle
    r = drive_cycle(m, "urban", mp)
    ax.plot(r.t, r.v_kmh, lw=1.3, color="C0", label="Speed")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Speed [km/h]", color="C0")
    ax.tick_params(axis="y", labelcolor="C0")
    ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(r.t, r.T_Nm, lw=1.0, color="C3", alpha=0.85, label="Torque")
    ax2.set_ylabel("Torque [Nm]", color="C3")
    ax2.tick_params(axis="y", labelcolor="C3")
    ax.set_title(f"Urban cycle: {r.consumption_Wh_per_km:.0f} Wh/km, "
                 f"$T_{{rms}}$ {r.T_rms:.1f} Nm "
                 f"({100 * r.T_rms_vs_S1:.0f} % of S1)")


def figure_all(m, mp, figsize=(16, 10), dpi=110):
    """One figure with every panel, plus the design summary."""
    import matplotlib.pyplot as plt
    from .report import design_report

    fig, axes = plt.subplots(3, 3, figsize=figsize, dpi=dpi)
    fig.suptitle(
        f"{m.opt.canonical_type()}, {m.pole_pairs} pole pairs, "
        f"{m.Vdc:g} V DC link, {m.opt.canonical_cooling()} cooled - "
        f"{m.req.P_peak / 1e3:.1f} kW peak / {m.req.T_peak:.1f} Nm",
        fontsize=12)
    flat = axes.ravel()
    for ax, (key, _title) in zip(flat, PANELS):
        draw(key, ax, m, mp)
    summary = flat[8]
    summary.axis("off")
    summary.text(0.0, 1.0, design_report(m, mp), va="top", ha="left",
                 family="monospace", fontsize=4.6)
    summary.set_title("Design summary")
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    return fig
