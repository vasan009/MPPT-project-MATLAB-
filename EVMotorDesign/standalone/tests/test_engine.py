"""Tests for the standalone EV motor design engine.

Run with:  python -m unittest discover -s tests -v
"""
from __future__ import annotations

import math
import unittest

import numpy as np

from evmotor import (CYCLES, Options, drive_cycle, efficiency_map, envelope,
                     max_torque_at_speed, mtpa_current, preset, requirements,
                     size_motor)
from evmotor.envelope import iq_voltage_limit


def torque_of(m, idc, iq):
    return 1.5 * m.pole_pairs * (m.lambda_m * iq + (m.Ld - m.Lq) * idc * iq)


def voltage_of(m, idc, iq, n_rpm):
    we = m.pole_pairs * n_rpm * math.pi / 30.0
    vd = m.Rs * idc - we * m.Lq * iq
    vq = m.Rs * iq + we * (m.Ld * idc + m.lambda_m)
    return math.hypot(vd, vq)


class TestRequirements(unittest.TestCase):
    """Duty points against independently hand-computed values."""

    def setUp(self):
        self.veh = preset("quadricycle")
        self.req = requirements(self.veh)

    def test_top_speed_point(self):
        v = self.veh
        vms = v.vmax / 3.6
        F = 0.5 * v.rho * v.Cd * v.Af * vms ** 2 + v.Crr * v.m * v.g
        T = F * v.rw / (v.gr * v.eta_dl)
        self.assertAlmostEqual(self.req.top_speed.T_mot, T, places=9)
        self.assertAlmostEqual(self.req.top_speed.n_mot,
                               vms / v.rw * v.gr * 30.0 / math.pi, places=6)

    def test_grade_start_point(self):
        v = self.veh
        th = math.atan(v.grade / 100.0)
        F = v.Crr * v.m * v.g * math.cos(th) + v.m * v.g * math.sin(th)
        self.assertAlmostEqual(self.req.grade_start.T_mot,
                               F * v.rw / (v.gr * v.eta_dl), places=9)

    def test_derived_ratings(self):
        r = self.req
        self.assertAlmostEqual(r.n_base, r.P_peak / r.T_peak * 30.0 / math.pi)
        self.assertAlmostEqual(r.CPSR, r.n_max / r.n_base)
        self.assertEqual(r.T_peak, max(p.T_mot for p in r.points))
        self.assertEqual(r.P_peak, max(p.P_shaft for p in r.points))

    def test_steeper_grade_needs_more_torque(self):
        soft = requirements(self.veh.replace(grade=5)).grade_start.T_mot
        hard = requirements(self.veh.replace(grade=30)).grade_start.T_mot
        self.assertGreater(hard, soft)


class TestSolvers(unittest.TestCase):
    """The dq solvers against brute force and their defining equations."""

    @classmethod
    def setUpClass(cls):
        cls.m = size_motor(requirements(preset("quadricycle")))

    def test_voltage_limit_is_exact(self):
        m = self.m
        we = m.pole_pairs * 4000.0 * math.pi / 30.0
        idc = np.linspace(-m.Imax, 0.0, 25)
        iq = iq_voltage_limit(idc, we, m.Vmax, m.lambda_m, m.Ld, m.Lq, m.Rs)
        for i, q in zip(idc, iq):
            if q <= 0.0:
                continue
            vd = m.Rs * i - we * m.Lq * q
            vq = m.Rs * q + we * (m.Ld * i + m.lambda_m)
            self.assertAlmostEqual(math.hypot(vd, vq), m.Vmax, places=6)

    def test_mtpa_is_optimal_on_the_circle(self):
        m = self.m
        Is = 0.7 * m.Imax
        idc, iq = mtpa_current(Is, m.lambda_m, m.Ld, m.Lq)
        self.assertAlmostEqual(math.hypot(idc, iq), Is, places=6)
        best = torque_of(m, idc, iq)
        th = np.linspace(math.pi / 2, math.pi, 4001)
        brute = max(torque_of(m, Is * math.cos(t), Is * math.sin(t))
                    for t in th)
        self.assertLessEqual(brute, best * (1.0 + 1e-6))

    def test_envelope_point_respects_both_limits(self):
        m = self.m
        for n in (10.0, 1000.0, 3000.0, 6000.0):
            T, idc, iq = max_torque_at_speed(m, n)
            self.assertLessEqual(math.hypot(idc, iq), m.Imax * (1 + 1e-9))
            self.assertLessEqual(voltage_of(m, idc, iq, n),
                                 m.Vmax * (1 + 1e-6))
            self.assertAlmostEqual(T, torque_of(m, idc, iq), places=6)

    def test_envelope_torque_is_maximal(self):
        """No feasible (id, iq) beats the reported envelope torque."""
        m = self.m
        n = 5000.0
        T, _, _ = max_torque_at_speed(m, n)
        we = m.pole_pairs * n * math.pi / 30.0
        grid = np.linspace(-m.Imax, 0.0, 2000)
        iq = np.minimum(np.sqrt(np.maximum(m.Imax ** 2 - grid ** 2, 0.0)),
                        iq_voltage_limit(grid, we, m.Vmax, m.lambda_m,
                                         m.Ld, m.Lq, m.Rs))
        brute = float(np.max(torque_of(m, grid, iq)))
        self.assertLessEqual(brute, T * (1.0 + 1e-6))

    def test_torque_falls_off_above_base_speed(self):
        env = envelope(self.m, 120)
        i = int(np.argmin(np.abs(env.n_rpm - env.n_base)))
        self.assertGreaterEqual(env.T_max[i], env.T_max[-1])


class TestSizing(unittest.TestCase):

    def test_every_preset_designs_and_passes(self):
        for name in ("escooter", "erickshaw", "quadricycle", "citycar"):
            with self.subTest(preset=name):
                req = requirements(preset(name))
                m = size_motor(req)
                self.assertTrue(m.checks["_all_pass"],
                                f"{name}: {m.checks}")
                T_stall, _, _ = max_torque_at_speed(m, 10.0)
                self.assertGreaterEqual(T_stall, 0.95 * req.T_peak)
                self.assertLess(abs(T_stall - req.T_peak) / req.T_peak, 0.20)

    def test_every_machine_type_designs(self):
        req = requirements(preset("citycar"))
        for mtype in ("IPM", "SPM", "IM", "SynRM"):
            with self.subTest(type=mtype):
                m = size_motor(req, Options(type=mtype, cooling="water"))
                self.assertTrue(m.checks["_all_pass"])
                if mtype == "SynRM":
                    self.assertEqual(m.lambda_m, 0.0)
                    self.assertGreater(m.saliency_ratio, 3.0)
                else:
                    self.assertGreater(m.lambda_m, 0.0)

    def test_d_axis_is_the_low_permeance_axis(self):
        for mtype in ("IPM", "SPM", "IM", "SynRM"):
            m = size_motor(requirements(preset("citycar")),
                           Options(type=mtype))
            self.assertLessEqual(m.Ld, m.Lq * (1 + 1e-12))

    def test_requirement_points_are_covered(self):
        m = size_motor(requirements(preset("quadricycle")))
        for pt in m.req.points:
            n = max(pt.n_mot, 10.0 if pt.name == "grade start" else 1.0)
            T, _, _ = max_torque_at_speed(m, n)
            self.assertGreaterEqual(T, 0.999 * pt.T_mot, pt.name)

    def test_better_cooling_gives_a_lighter_machine(self):
        req = requirements(preset("citycar"))
        air = size_motor(req, Options(cooling="forced-air"))
        water = size_motor(req, Options(cooling="water"))
        self.assertLess(water.mass_total, air.mass_total)

    def test_slot_fits_the_stator_window(self):
        for name in PRESET_NAMES:
            m = size_motor(requirements(preset(name)))
            self.assertLessEqual(m.slot_height, m.slot_height_avail)

    def test_fw_ratio_is_independent_of_turns(self):
        """Imax/Ich is fixed by geometry, not by the turn count."""
        from evmotor.machine import parameters
        from dataclasses import replace
        m = size_motor(requirements(preset("citycar")))
        ratios = []
        for factor in (1, 2, 3):
            cand = replace(m)
            cand.turns_per_phase = m.turns_per_phase * factor
            cand = parameters(cand)
            ratios.append(cand.I_peak / (cand.lambda_m / cand.Ld))
        for r in ratios[1:]:
            self.assertAlmostEqual(r, ratios[0], delta=0.02 * ratios[0])

    def test_infeasible_design_raises(self):
        """A 12 V link cannot drive a city car; escalation is disabled."""
        req = requirements(preset("citycar"))
        with self.assertRaises(RuntimeError):
            size_motor(req, Options(Vdc=12, escalate_vdc=False))


PRESET_NAMES = ("escooter", "erickshaw", "quadricycle", "citycar")


class TestEfficiencyMap(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.m = size_motor(requirements(preset("quadricycle")))
        cls.mp = efficiency_map(cls.m, 40, 40)

    def test_efficiency_is_physical(self):
        eta = self.mp.eta[np.isfinite(self.mp.eta)]
        self.assertTrue(np.all(eta > 0.0))
        self.assertTrue(np.all(eta < 1.0))
        self.assertGreater(self.mp.eta_max, 0.80)

    def test_outside_the_envelope_is_nan(self):
        mp = self.mp
        for j in range(mp.n_rpm.size):
            over = mp.T_Nm > mp.env.T_max[j]
            self.assertTrue(np.all(np.isnan(mp.eta[over, j])))

    def test_losses_add_up(self):
        mp = self.mp
        ok = np.isfinite(mp.eta)
        p_out = mp.TT[ok] * mp.N[ok] * math.pi / 30.0
        p_in = (p_out + mp.Pcu[ok] + mp.Pfe[ok] + mp.Pmech[ok]
                + mp.Pstray[ok])
        np.testing.assert_allclose(mp.eta[ok], p_out / p_in, rtol=1e-9)

    def test_chosen_current_meets_the_torque_demand(self):
        mp = self.mp
        ok = np.isfinite(mp.eta)
        T = torque_of(self.m, mp.id_A[ok], mp.iq_A[ok])
        np.testing.assert_allclose(T, mp.TT[ok], rtol=1e-6)


class TestDriveCycle(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.m = size_motor(requirements(preset("quadricycle")))
        cls.mp = efficiency_map(cls.m, 40, 40)

    def test_each_cycle_runs(self):
        for name in CYCLES:
            with self.subTest(cycle=name):
                r = drive_cycle(self.m, name, self.mp)
                self.assertGreater(r.distance_km, 0.0)
                self.assertGreater(r.energy_Wh, 0.0)
                self.assertGreater(r.consumption_Wh_per_km, 0.0)
                self.assertTrue(0.0 < r.eta_cycle < 1.0)

    def test_torque_stays_inside_the_envelope(self):
        r = drive_cycle(self.m, "highway", self.mp)
        lim = np.interp(np.minimum(r.n_rpm, self.mp.env.n_rpm.max()),
                        self.mp.env.n_rpm, self.mp.env.T_max)
        self.assertTrue(np.all(np.abs(r.T_Nm) <= lim * (1 + 1e-9)))

    def test_highway_uses_more_energy_per_km_than_urban(self):
        urban = drive_cycle(self.m, "urban", self.mp)
        highway = drive_cycle(self.m, "highway", self.mp)
        self.assertGreater(highway.consumption_Wh_per_km,
                           urban.consumption_Wh_per_km)


class TestRegression(unittest.TestCase):
    """Locks the numerical behaviour of the reference designs."""

    GOLDEN = {
        # preset: (Vdc, pole pairs, slots, turns, lambda_m, I_peak, mass)
        "escooter":    (48,  8, 48, 12, 0.0118, 146.0, 7.4),
        "erickshaw":   (72,  8, 48,  6, 0.0111, 401.0, 18.0),
        "quadricycle": (96,  4, 48,  6, 0.0217, 397.0, 17.9),
        "citycar":     (400, 3, 54,  9, 0.0746, 347.0, 39.2),
    }

    def test_reference_designs_are_stable(self):
        for name, g in self.GOLDEN.items():
            with self.subTest(preset=name):
                m = size_motor(requirements(preset(name)))
                Vdc, p, Q, N, lam, Ipk, mass = g
                self.assertEqual(m.Vdc, Vdc)
                self.assertEqual(m.pole_pairs, p)
                self.assertEqual(m.slots, Q)
                self.assertEqual(m.turns_per_phase, N)
                self.assertAlmostEqual(m.lambda_m, lam, places=4)
                self.assertAlmostEqual(m.I_peak, Ipk, delta=1.0)
                self.assertAlmostEqual(m.mass_total, mass, delta=0.1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
