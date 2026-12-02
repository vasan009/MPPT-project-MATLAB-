"""Human-readable requirements and design report.

Port of evDesignReport.m.
"""
from __future__ import annotations

from .effmap import EfficiencyMap


def design_report(m, mp: EfficiencyMap | None = None) -> str:
    """Return the requirements + design report as text."""
    req, veh, opt = m.req, m.req.vehicle, m.opt
    L: list[str] = []
    add = L.append

    add("=== VEHICLE ===============================================")
    add(f"  {veh.name}")
    add(f"  mass {veh.m:.0f} kg | Cd*Af {veh.Cd * veh.Af:.2f} m^2 | "
        f"Crr {veh.Crr:.3f} | r_w {veh.rw:.3f} m | ratio {veh.gr:.2f}")

    add("=== REQUIREMENTS ==========================================")
    add(f"  top speed   {req.top_speed.v_kmh:5.0f} km/h -> "
        f"{req.top_speed.T_mot:6.1f} Nm @ {req.top_speed.n_mot:6.0f} rpm "
        f"({req.top_speed.P_shaft / 1e3:5.2f} kW)")
    add(f"  grade {veh.grade:2.0f} % @ {req.grade.v_kmh:3.0f} km/h -> "
        f"{req.grade.T_mot:6.1f} Nm @ {req.grade.n_mot:6.0f} rpm "
        f"({req.grade.P_shaft / 1e3:5.2f} kW)")
    add(f"  grade start      -> {req.grade_start.T_mot:6.1f} Nm (standstill)")
    add(f"  0-{veh.vacc:2.0f} km/h in {veh.t0_60:.1f} s -> "
        f"{req.accel.T_mot:6.1f} Nm @ {req.accel.n_mot:6.0f} rpm "
        f"({req.accel.P_shaft / 1e3:5.2f} kW)")
    add(f"  GOVERNING: {req.T_peak:.1f} Nm peak ({req.governing_torque}), "
        f"{req.P_peak / 1e3:.2f} kW peak ({req.governing_power})")
    add(f"  base {req.n_base:.0f} rpm | max {req.n_max:.0f} rpm | "
        f"CPSR {req.CPSR:.2f} | S1 {req.T_cont:.1f} Nm / "
        f"{req.P_cont / 1e3:.2f} kW")

    add("=== MACHINE ===============================================")
    add(f"  type {opt.canonical_type()} | {m.pole_pairs} pole pairs | "
        f"{m.slots} slots | {opt.canonical_cooling()} cooling | "
        f"Vdc {m.Vdc:g} V")
    add(f"  D_rotor {1e3 * m.D_rotor:.1f} mm | bore {1e3 * m.D_bore:.1f} mm | "
        f"OD {1e3 * m.D_outer:.1f} mm | stack {1e3 * m.L_stack:.1f} mm | "
        f"gap {1e3 * m.airgap:.2f} mm")
    add(f"  turns/phase {m.turns_per_phase:.0f} "
        f"({m.turns_per_coil} per coil, {m.parallel_paths} parallel paths) | "
        f"lambda_m {m.lambda_m:.4f} Wb")
    add(f"  Kt {m.Kt:.3f} Nm/Apk | Ke {m.Ke:.4f} Vs/rad | "
        f"Rs {m.Rs:.4f} ohm | Ld {1e3 * m.Ld:.3f} mH | "
        f"Lq {1e3 * m.Lq:.3f} mH | saliency {m.saliency_ratio:.2f}")
    add(f"  I_peak {m.I_peak:.0f} A pk | I_cont {m.I_cont_rms:.0f} A rms | "
        f"J_s {opt.Jrms:.1f} A/mm^2 | A {opt.Ac / 1e3:.0f} kA/m | "
        f"f_max {m.f_max:.0f} Hz")
    add(f"  slot {1e6 * m.slot_area:.0f} mm^2 "
        f"({1e3 * m.slot_height:.1f} mm deep, "
        f"{1e3 * m.slot_height_avail:.1f} mm available) | "
        f"tooth {1e3 * m.tooth_width:.1f} mm | "
        f"yoke {1e3 * m.yoke_height:.1f} mm")
    add(f"  shear stress {m.shear_stress / 1e3:.1f} kPa | "
        f"J {m.J_inertia:.4f} kg m^2")
    add(f"  mass {m.mass_total:.1f} kg (Fe {m.mass_steel:.1f}, "
        f"Cu {m.mass_copper:.1f}, PM {m.mass_magnet:.2f}) | "
        f"{m.torque_density:.2f} Nm/kg | {m.power_density:.2f} kW/kg")
    add(f"  inverter {m.inverter_kVA:.1f} kVA | "
        f"corner {m.checks['_n_base']:.0f} rpm | "
        f"capability {m.checks['_P_capability'] / 1e3:.1f} kW")
    if m.lambda_m <= 0.0:
        add("  I_ch n/a - a reluctance machine has no PM flux to oppose, so "
            "its speed range")
        add("        is set by the voltage limit alone")
    else:
        add(f"  I_ch {m.I_ch:.0f} A (I_max/I_ch = {m.fw_ratio:.2f} -> "
            f"{'wide' if m.fw_ratio >= 0.8 else 'limited'} flux weakening)")

    if mp is not None:
        add("=== PERFORMANCE ===========================================")
        add(f"  peak efficiency {100 * mp.eta_max:.1f} % at "
            f"{mp.n_best:.0f} rpm / {mp.T_best:.1f} Nm")
        add(f"  efficiency at the rated point "
            f"{100 * mp.eta_at_rated:.1f} %")
        add(f"  envelope: {mp.env.T_peak:.1f} Nm to "
            f"{mp.env.n_rpm[-1]:.0f} rpm, {mp.env.P_peak / 1e3:.2f} kW peak, "
            f"CPSR {mp.env.CPSR:.2f}")

    add("=== DESIGN CHECKS =========================================")
    for key, val in m.checks.items():
        if key.startswith("_"):
            continue
        add(f"  [{'PASS' if val else '----'}] {key}")
    add(f"  OVERALL: "
        f"{'PASS' if m.checks['_all_pass'] else 'REVIEW REQUIRED'}")
    if not m.checks.get("wide field weakening", True):
        add("  NOTE: I_max/I_ch < 0.8, so flux weakening is shallow: the")
        add("        corner point sits near maximum speed and the drive")
        add("        over-delivers power. Raise the DC-link voltage, the")
        add("        rotor saliency, or lower the gear ratio.")

    return "\n".join(L)
