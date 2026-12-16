"""Tests for the charger plug policy (pi_app/control/charge_policy.py)."""

import unittest

from config import ChargerPlugConfig
from pi_app.control.charge_policy import ChargeInputs, ChargePolicy, soc_from_cell_v

REST = 300.0   # rest_after_charge_s: the first rested reading after a start


def cfg(**kw):
    return ChargerPlugConfig(**kw)


def inp(cell=3.75, spread=30.0, a=-0.3, fresh=True, plug_on=False, soc=50.0, temp=24.0,
        flags=(), fet=True, cells=13, vesc=None, armed=False, v=None, vtemp=20.0, held=False):
    return ChargeInputs(
        soc_pct=soc, pack_v=(v if v is not None else round(cell * 13, 1)), pack_a=a,
        bms_fresh=fresh, plug_on=plug_on,
        cell_min_mv=cell * 1000 - spread / 2, cell_max_mv=cell * 1000 + spread / 2,
        temp_min_c=temp, temp_max_c=temp, charge_fet_on=fet, error_flags=tuple(flags),
        num_cells=cells, vesc_v=vesc, vesc_temp_c=vtemp, armed=armed, plug_inhibit=held)


def settled(mode="hold", **kw):
    """A policy that has seen the plug off for the rest time."""
    p = ChargePolicy(cfg(**kw), mode)
    p.decide(inp(), 0.0)
    return p


def codes(dec):
    return [a["code"] for a in dec.alerts]


def three(p, t, **kw):
    """The same reading on three polls in a row (a fault needs that to latch)."""
    for i in range(3):
        d = p.decide(inp(**kw), t + 10 * i)
    return d


class Curve(unittest.TestCase):
    def test_interpolation_and_clamps(self):
        t = cfg().ocv_table
        self.assertEqual(soc_from_cell_v(3.0, t), 7.0)
        self.assertEqual(soc_from_cell_v(4.5, t), 100.0)
        self.assertAlmostEqual(soc_from_cell_v(3.721, t), 47.0)
        self.assertAlmostEqual(soc_from_cell_v(3.7355, t), 49.5, places=1)


class ManualModes(unittest.TestCase):
    def test_off_and_on_ignore_the_bms(self):
        p = ChargePolicy(cfg(), "off")
        self.assertIs(p.decide(inp(fresh=False), 0.0).want_on, False)
        p.set_mode("on")
        self.assertIs(p.decide(inp(fresh=False), 1.0).want_on, True)

    def test_set_mode_rejects_unknown(self):
        with self.assertRaises(ValueError):
            ChargePolicy(cfg()).set_mode("maybe")

    def test_unknown_initial_mode_falls_back_to_hold(self):
        self.assertEqual(ChargePolicy(cfg(), "bogus").mode, "hold")


class Hold(unittest.TestCase):
    def test_settles_before_the_first_decision(self):
        p = ChargePolicy(cfg(), "hold")
        d = p.decide(inp(cell=3.60), 0.0)
        self.assertIs(d.want_on, False)
        self.assertIn("settling", d.reason)
        self.assertIs(p.decide(inp(cell=3.60), REST - 1).want_on, False)
        self.assertIs(p.decide(inp(cell=3.60), REST).want_on, True)

    def test_band_is_on_cell_voltage_not_bms_percent(self):
        p = settled()
        d = p.decide(inp(cell=3.76, soc=20.0), REST)        # BMS says 20 %, voltage says fine
        self.assertIs(d.want_on, False)
        self.assertIn("in the band", d.reason)
        d = p.decide(inp(cell=3.69, soc=90.0), REST + 10)   # BMS says 90 %, voltage says low
        self.assertIs(d.want_on, True)
        self.assertEqual(d.info["soc_by_voltage"], 41)

    def test_top_up_is_sized_from_the_rest_curve(self):
        p = settled()
        d = p.decide(inp(cell=3.70), REST)
        self.assertIs(d.want_on, True)
        self.assertIn("0.99 Ah", d.reason)                  # (57 - 42.8) % of 7 Ah

    def test_weak_cell_starts_a_top_up(self):
        p = settled()
        d = p.decide(inp(cell=3.72, spread=250.0), REST)    # mid above 3.70, weakest at 3.595
        self.assertIs(d.want_on, True)

    def test_top_up_ends_on_amp_hours(self):
        p = settled()
        self.assertIs(p.decide(inp(cell=3.70), REST).want_on, True)
        t = REST + 10
        ticks = 0
        while True:
            d = p.decide(inp(cell=3.73 + 0.0007 * ticks, a=3.6, plug_on=True), t)
            if d.want_on is False:
                break
            t += 10
            ticks += 1
            self.assertLess(ticks, 200)
        self.assertIn("top-up complete", d.reason)
        self.assertIsNone(p.fault)
        self.assertAlmostEqual(ticks * 10 * 3.6 / 3600.0, 0.99, delta=0.03)
        # Plug off: the session is over, then it settles again before a reading.
        d = p.decide(inp(cell=3.80), t + 10)
        self.assertIsNone(d.info["session"])
        self.assertIn("settling", d.reason)

    def test_voltage_ceiling_and_time_limit(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        d = p.decide(inp(cell=3.84, a=3.6, plug_on=True), REST + 10)
        d = p.decide(inp(cell=3.84, a=3.6, plug_on=True), REST + 20)
        self.assertIs(d.want_on, False)
        self.assertIn("top of the band", d.reason)
        q = settled()
        q.decide(inp(cell=3.70), REST)
        q.decide(inp(cell=3.75, a=1.0, plug_on=True), REST + 10)
        d = q.decide(inp(cell=3.75, a=1.0, plug_on=True), REST + 10 + 1790)
        self.assertIs(d.want_on, True)                       # limit is 600 + 0.994 / 3 A = 1793 s
        d = q.decide(inp(cell=3.75, a=1.0, plug_on=True), REST + 10 + 1800)
        self.assertIs(d.want_on, False)
        self.assertIn("time limit", d.reason)
        self.assertIsNone(q.fault)

    def test_no_current_backs_off_and_retries(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        p.decide(inp(cell=3.70, a=-0.3, plug_on=True), REST + 10)
        d = p.decide(inp(cell=3.70, a=-0.3, plug_on=True), REST + 10 + 299)
        self.assertIs(d.want_on, True)
        d = p.decide(inp(cell=3.70, a=-0.3, plug_on=True), REST + 10 + 300)
        self.assertIs(d.want_on, False)
        self.assertIn("no_current", codes(d))
        t_off = REST + 320
        d = p.decide(inp(cell=3.70), t_off)                  # plug off now
        self.assertIs(d.want_on, False)
        self.assertIn("no_current", codes(d))
        d = p.decide(inp(cell=3.70), t_off + 880)            # still inside the 900 s retry wait
        self.assertIs(d.want_on, False)
        d = p.decide(inp(cell=3.70), t_off + 900)            # retry wait over, 30 min spacing not
        self.assertIs(d.want_on, False)
        self.assertIn("next charge in", d.reason)
        d = p.decide(inp(cell=3.70), REST + 10 + 1800)       # 30 min after that charge started
        self.assertIs(d.want_on, True)

    def test_hold_charges_start_at_least_30_min_apart(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        p.decide(inp(cell=3.72, a=3.6, plug_on=True), REST + 10)       # the charge starts here
        p.decide(inp(cell=3.84, a=3.6, plug_on=True), REST + 60)       # ...and ends at the ceiling
        p.decide(inp(cell=3.78), REST + 70)                             # plug off
        d = p.decide(inp(cell=3.69), REST + 70 + REST)                  # rested and low again, too soon
        self.assertIs(d.want_on, False)
        self.assertIn("next charge in", d.reason)
        d = p.decide(inp(cell=3.69), REST + 10 + 1800)
        self.assertIs(d.want_on, True)

    def test_never_starts_above_the_pack_guard_and_adopts_a_running_plug(self):
        p = settled()
        d = p.decide(inp(cell=4.19, spread=7.0), REST)
        self.assertIs(d.want_on, False)
        q = ChargePolicy(cfg(), "hold")
        d = q.decide(inp(cell=4.19, spread=7.0, a=0.0, plug_on=True), 0.0)   # deployed onto a live charger
        self.assertIs(d.want_on, False)
        self.assertIn("top of the band", d.reason)

    def test_armed_blocks_a_charge(self):
        p = settled()
        d = p.decide(inp(cell=3.60, armed=True), REST)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        p.set_mode("on")
        # 2026-11-25 (audit N3, Grok re-review of 8751e9f): no charge starts
        # while armed, PLUG ON included. It was "manual is manual" here.
        self.assertIs(p.decide(inp(cell=3.60, armed=True), REST + 1).want_on, False)
        self.assertIs(p.decide(inp(cell=3.60), REST + 2).want_on, True)     # disarmed: manual is manual


class Inhibits(unittest.TestCase):
    def check(self, word, mode="hold", **kw):
        p = settled(mode)
        d = p.decide(inp(cell=3.60, **kw), REST)
        self.assertIs(d.want_on, False, kw)
        self.assertEqual(d.phase, "inhibited", kw)
        self.assertIn(word, d.reason)
        self.assertIn("inhibit", codes(d))
        self.assertIsNone(p.fault)
        # It clears by itself.
        self.assertIs(p.decide(inp(cell=3.60), REST + 10).want_on, True)

    def test_temperature_window(self):
        self.check("too cold", temp=4.0)
        self.check("too warm", temp=46.0)

    def test_full_charge_needs_a_warmer_pack(self):
        self.check("too cold", mode="full", temp=8.0)
        p = settled("hold")
        self.assertIs(p.decide(inp(cell=3.60, temp=8.0), REST).want_on, True)

    def test_bms_temperature_trip_and_open_fet(self):
        self.check("Charge UTP Trip", flags=("Charge UTP Trip",))
        self.check("Charge OTP Trip", flags=("Charge OTP Trip",))
        self.check("charge FET", fet=False)

    def test_high_cell_stops_a_charge(self):
        p = settled("full")
        d = p.decide(inp(cell=4.22, spread=30.0), REST)       # highest cell 4.235 V
        self.assertIs(d.want_on, False)
        self.assertIn("highest cell", d.reason)

    def test_disagreeing_voltages_inhibit_then_latch(self):
        p = settled()
        d = p.decide(inp(cell=3.60, v=40.0), REST)             # one bad sample: pause only
        self.assertEqual(d.phase, "inhibited")
        self.assertIsNone(p.fault)
        self.assertIs(p.decide(inp(cell=3.60), REST + 10).want_on, True)
        for i in range(3):                                      # three in a row: a person looks
            p.decide(inp(cell=3.60, v=40.0), REST + 20 + 10 * i)
        self.assertEqual(p.fault["code"], "bms_data")

    def test_no_temperature_reading(self):
        p = settled()
        d = p.decide(ChargeInputs(soc_pct=40, pack_v=46.8, pack_a=-0.3, bms_fresh=True, plug_on=False,
                                  cell_min_mv=3585, cell_max_mv=3615, charge_fet_on=True, num_cells=13), REST)
        self.assertIs(d.want_on, False)
        self.assertIn("temperature", d.reason)

    def test_warnings_do_not_inhibit(self):
        p = settled("full")
        d = p.decide(inp(cell=4.15, spread=8.0, a=2.0, plug_on=True,
                         flags=("Cell OVP Warning", "Pack OVP Warning")), REST)
        self.assertIs(d.want_on, True)


class Faults(unittest.TestCase):
    def test_bms_hardware_flag_latches_and_blocks_manual_on(self):
        p = settled()
        d = three(p, REST, cell=3.60, flags=("Charge FET Failure",))
        self.assertIs(d.want_on, False)
        self.assertEqual(p.fault["code"], "bms_flag")
        self.assertEqual(d.alerts[0]["level"], "fault")
        d = p.decide(inp(cell=3.60), REST + 30)               # the flag is gone: still latched
        self.assertIs(d.want_on, False)
        p.set_mode("on")
        self.assertIs(p.decide(inp(cell=3.60), REST + 40).want_on, False)
        self.assertTrue(p.clear_fault())
        self.assertIs(p.decide(inp(cell=3.60), REST + 50).want_on, True)
        self.assertFalse(p.clear_fault())

    def test_one_garbled_poll_pauses_but_does_not_latch(self):
        p = settled()
        d = p.decide(inp(cell=3.60, flags=("Charge FET Failure",)), REST)
        self.assertIs(d.want_on, False)                       # off at once
        self.assertEqual(d.phase, "inhibited")
        self.assertIn("poll 1 of 3", d.reason)
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=3.60), REST + 10)               # the next poll is clean
        self.assertIs(d.want_on, True)
        # Two bad, one good, two bad: never three in a row.
        for i, bad in enumerate((True, True, False, True, True)):
            p.decide(inp(cell=3.60, cells=12 if bad else 13), REST + 20 + 10 * i)
        self.assertIsNone(p.fault)

    def test_a_garbled_current_is_not_counted(self):
        p = settled("full")
        p.decide(inp(cell=3.80), REST)
        p.decide(inp(cell=3.85, a=3.6, plug_on=True), REST + 10)
        p.decide(inp(cell=3.85, a=3.6, plug_on=True), REST + 20)
        d = p.decide(inp(cell=3.85, a=281.5, plug_on=True), REST + 30)   # seen on the robot 2026-11-16
        self.assertAlmostEqual(d.info["session"]["ah"], 0.01, places=2)
        self.assertIs(d.want_on, True)
        self.assertIsNone(p.fault)

    def test_bms_overvoltage_or_overcurrent_trip_latches(self):
        for flag in ("Cell OVP Trip", "Pack OVP Trip", "Charge OCP Trip"):
            p = settled("full")
            d = three(p, REST, cell=4.20, spread=40.0, a=0.0, plug_on=True, flags=(flag,))
            self.assertIs(d.want_on, False, flag)
            self.assertEqual(p.fault["code"], "bms_flag", flag)
            d = p.decide(inp(cell=4.18, spread=20.0), REST + 40)     # released: still latched
            self.assertIs(d.want_on, False, flag)

    def test_deeply_discharged_cell(self):
        p = settled()
        three(p, REST, cell=3.1, spread=400.0, a=-20.0)        # 2.90 V under load: sag, not a fault
        self.assertIsNone(p.fault)
        d = three(p, REST + 30, cell=3.1, spread=400.0, a=-0.3)   # 2.90 V at rest
        self.assertEqual(p.fault["code"], "cell_low")
        self.assertIn("by hand", p.fault["text"])
        self.assertIs(d.want_on, False)
        q = settled()
        three(q, REST, cell=2.9, spread=900.0, a=-25.0)        # 2.45 V even under load
        self.assertEqual(q.fault["code"], "cell_low")

    def test_amp_hours_without_a_voltage_rise(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        t = REST + 10
        while p.fault is None and t < REST + 2000:
            p.decide(inp(cell=3.73, a=3.6, plug_on=True), t)     # 3.6 A in, the cells do not move
            t += 10
        self.assertEqual(p.fault["code"], "charge_no_rise")
        self.assertAlmostEqual((t - REST - 20) * 3.6 / 3600.0, 0.6, delta=0.03)

    def test_cell_count_and_over_temperature(self):
        p = settled()
        three(p, REST, cells=12)
        self.assertEqual(p.fault["code"], "cell_count")
        q = settled()
        three(q, REST, temp=50.0)
        self.assertEqual(q.fault["code"], "over_temp")

    def test_temperature_rise_during_a_charge(self):
        p = settled("full")
        p.decide(inp(cell=3.80, temp=24.0), REST)
        p.decide(inp(cell=3.85, a=3.6, plug_on=True, temp=24.0), REST + 10)
        d = p.decide(inp(cell=3.90, a=3.6, plug_on=True, temp=33.0), REST + 600)
        self.assertIsNone(p.fault)
        d = three(p, REST + 700, cell=3.95, a=3.6, plug_on=True, temp=34.0)
        self.assertEqual(p.fault["code"], "temp_rise")
        self.assertIs(d.want_on, False)

    def test_overfill_latches(self):
        p = settled("full")
        p.decide(inp(cell=3.80), REST)
        t = REST + 10
        while p.fault is None and t < REST + 12000:
            p.decide(inp(cell=4.0, spread=8.0, a=3.6, plug_on=True), t)
            t += 10
        self.assertEqual(p.fault["code"], "charge_overfill")
        self.assertAlmostEqual((t - REST - 20) * 3.6 / 3600.0, 8.5, delta=0.1)

    def test_full_charge_that_never_finishes(self):
        p = settled("full")
        p.decide(inp(cell=3.80), REST)
        p.decide(inp(cell=4.0, spread=8.0, a=1.0, plug_on=True), REST + 10)
        t = REST + 20
        while t < REST + 10 + 14400:
            d = p.decide(inp(cell=4.0, spread=8.0, a=1.0, plug_on=True), t)
            self.assertIsNone(p.fault)
            t += 600
        d = p.decide(inp(cell=4.0, spread=8.0, a=1.0, plug_on=True), REST + 10 + 14400)
        self.assertEqual(p.fault["code"], "charge_overrun")
        self.assertIs(d.want_on, False)

    def test_plug_that_does_not_switch_off(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        t0 = REST + 10
        p.decide(inp(cell=3.75, a=0.6, plug_on=True), t0)
        limit = 600 + 0.994 / 3.0 * 3600
        d = p.decide(inp(cell=3.75, a=0.6, plug_on=True), t0 + limit + 1)
        self.assertIs(d.want_on, False)                        # the policy says off...
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=3.75, a=0.6, plug_on=True), t0 + limit + 299)   # ...the plug stays on
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=3.75, a=0.6, plug_on=True), t0 + limit + 301)
        self.assertEqual(p.fault["code"], "charge_overrun")

    def test_restore_fault(self):
        p = ChargePolicy(cfg(), "hold")
        p.restore_fault({"code": "cell_low", "text": "lowest cell 2.70 V"})
        self.assertIs(p.decide(inp(cell=3.60), 0.0).want_on, False)
        p.restore_fault({"junk": 1})                           # ignored
        self.assertEqual(p.fault["code"], "cell_low")


class Spread(unittest.TestCase):
    def level(self, cell, spread, hold_s=300.0):
        p = settled()
        p.decide(inp(cell=cell, spread=spread), REST)
        d = p.decide(inp(cell=cell, spread=spread), REST + hold_s)
        return p, d

    def test_this_packs_normal_is_quiet(self):
        _, d = self.level(3.75, 30.0)
        self.assertNotIn("cell_spread", codes(d))
        _, d = self.level(4.10, 8.0)
        self.assertNotIn("cell_spread", codes(d))

    def test_notice_and_warning_in_the_middle(self):
        _, d = self.level(3.75, 48.0)
        a = [x for x in d.alerts if x["code"] == "cell_spread"][0]
        self.assertEqual(a["level"], "notice")
        self.assertIn("full charge", a["text"])
        _, d = self.level(3.75, 65.0)
        self.assertEqual([x for x in d.alerts if x["code"] == "cell_spread"][0]["level"], "warning")

    def test_debounced(self):
        _, d = self.level(3.75, 48.0, hold_s=290.0)
        self.assertNotIn("cell_spread", codes(d))

    def test_top_zone_is_stricter(self):
        _, d = self.level(4.10, 25.0)
        self.assertEqual([x for x in d.alerts if x["code"] == "cell_spread"][0]["level"], "notice")

    def test_a_failing_group_latches_a_fault(self):
        p, d = self.level(3.75, 110.0)
        self.assertEqual(p.fault["code"], "cell_spread")
        self.assertIs(d.want_on, False)

    def test_not_evaluated_under_the_knee_or_while_charging(self):
        p, d = self.level(3.50, 150.0)
        self.assertIsNone(p.fault)
        self.assertNotIn("cell_spread", codes(d))
        q = settled("full")
        q.decide(inp(cell=3.80), REST)
        for i in range(60):                                    # under charge only the fault level counts
            d = q.decide(inp(cell=3.9, spread=80.0, a=3.6, plug_on=True), REST + 10 + i * 10)
        self.assertIsNone(q.fault)
        self.assertNotIn("cell_spread", codes(d))

    def test_a_cell_that_pulls_away_under_charge_latches(self):
        p = settled("full")
        p.decide(inp(cell=3.80), REST)
        p.decide(inp(cell=3.9, spread=120.0, a=3.6, plug_on=True), REST + 10)
        p.decide(inp(cell=3.9, spread=120.0, a=3.6, plug_on=True), REST + 60)
        self.assertIsNone(p.fault)                              # 60 s debounce
        d = p.decide(inp(cell=3.9, spread=120.0, a=3.6, plug_on=True), REST + 70)
        self.assertEqual(p.fault["code"], "cell_spread")
        self.assertIs(d.want_on, False)


class OffPlugCharge(unittest.TestCase):
    def test_notice_when_the_pack_charges_with_the_plug_off(self):
        p = settled()
        d = p.decide(inp(cell=3.9, a=3.6, plug_on=False), REST)
        self.assertNotIn("charge_plug_off", codes(d))
        d = p.decide(inp(cell=3.9, a=3.6, plug_on=False), REST + 120)
        self.assertIn("charge_plug_off", codes(d))
        self.assertEqual([a for a in d.alerts if a["code"] == "charge_plug_off"][0]["level"], "warning")
        self.assertIs(d.want_on, False)
        d = p.decide(inp(cell=3.9, a=-0.3, plug_on=False), REST + 130)
        self.assertNotIn("charge_plug_off", codes(d))


class Full(unittest.TestCase):
    def test_charge_finish_rest_top_up(self):
        p = settled("full")
        d = p.decide(inp(cell=3.75), REST)
        self.assertIs(d.want_on, True)
        t = REST + 10
        d = p.decide(inp(cell=4.10, spread=8.0, a=3.6, plug_on=True, soc=90.0), t)
        self.assertIs(d.want_on, True)
        # Full and tapered: held for 120 s first.
        d = p.decide(inp(cell=4.19, spread=8.0, a=0.2, plug_on=True, soc=100.0), t + 100)
        self.assertIs(d.want_on, True)
        self.assertIn("finishing", d.reason)
        d = p.decide(inp(cell=4.19, spread=8.0, a=0.1, plug_on=True, soc=100.0), t + 219)
        self.assertIs(d.want_on, True)
        d = p.decide(inp(cell=4.195, spread=8.0, a=0.1, plug_on=True, soc=100.0), t + 220)
        self.assertIs(d.want_on, False)
        self.assertTrue(d.full_completed)
        self.assertTrue(p.topped)
        # Resting above the top-up level: stays off.
        d = p.decide(inp(cell=4.15, spread=6.0), t + 230)
        self.assertIs(d.want_on, False)
        self.assertFalse(d.full_completed)
        d = p.decide(inp(cell=4.10, spread=6.0), t + 230 + REST)
        self.assertIs(d.want_on, False)
        d = p.decide(inp(cell=4.07, spread=6.0), t + 240 + REST)
        self.assertIs(d.want_on, True)
        self.assertIn("top-up", d.reason)

    def test_done_needs_taper_and_the_plug_on(self):
        p = settled("full")
        p.decide(inp(cell=4.0), REST)
        d = p.decide(inp(cell=4.19, spread=8.0, a=1.5, plug_on=True, soc=100.0), REST + 10)
        self.assertIs(d.want_on, True)
        self.assertNotIn("finishing", d.reason)
        q = ChargePolicy(cfg(full_done_hold_s=0.0), "full")
        d = q.decide(inp(cell=4.19, spread=8.0, a=0.0, plug_on=False, soc=100.0), 0.0)
        self.assertIs(d.want_on, True)                          # no taper evidence with the plug off

    def test_cell_voltage_alone_can_say_full(self):
        p = ChargePolicy(cfg(full_done_hold_s=0.0), "full")
        d = p.decide(inp(cell=4.18, spread=8.0, a=0.2, plug_on=True, soc=93.0, v=54.2), 0.0)
        self.assertIs(d.want_on, False)
        self.assertTrue(d.full_completed)

    def test_a_high_cell_is_the_top_with_no_retry_loop(self):
        p = settled("full")
        p.decide(inp(cell=4.0), REST)
        d = p.decide(inp(cell=4.215, spread=40.0, a=2.0, plug_on=True), REST + 10)   # highest 4.235 V
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "inhibited")
        self.assertTrue(p.topped)
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=4.19, spread=30.0, a=-0.3), REST + 20)    # it relaxed: do not go again
        self.assertIs(d.want_on, False)
        self.assertIn("complete", d.reason)

    def test_bms_percent_100_with_the_charger_lead_off_is_not_full(self):
        p = settled("full")
        p.decide(inp(cell=3.75, soc=100.0), REST)
        d = p.decide(inp(cell=3.75, soc=100.0, a=-0.3, plug_on=True), REST + 10)
        d = p.decide(inp(cell=3.75, soc=100.0, a=-0.3, plug_on=True), REST + 200)
        self.assertIs(d.want_on, True)
        self.assertNotIn("finishing", d.reason)
        self.assertFalse(d.full_completed)
        d = p.decide(inp(cell=3.75, soc=100.0, a=-0.3, plug_on=True), REST + 311)
        self.assertIs(d.want_on, False)
        self.assertIn("no_current", codes(d))
        self.assertFalse(p.topped)

    def test_a_charger_that_will_not_start_on_a_nearly_full_pack(self):
        p = settled("full")
        p.decide(inp(cell=4.15, spread=6.0), REST)
        d = p.decide(inp(cell=4.15, spread=6.0, a=-0.3, plug_on=True), REST + 10)   # seen on the robot
        self.assertIs(d.want_on, True)
        self.assertIn("waiting for the charger to start", d.reason)
        d = p.decide(inp(cell=4.15, spread=6.0, a=-0.3, plug_on=True), REST + 311)
        self.assertIs(d.want_on, False)
        self.assertIn("does not start", d.reason)
        self.assertTrue(p.topped)
        self.assertFalse(d.full_completed)                      # not a completed full charge
        self.assertNotIn("no_current", codes(d))
        d = p.decide(inp(cell=4.14, spread=6.0), REST + 330)    # no on/off cycling near the top
        self.assertIs(d.want_on, False)

    def test_the_taper_seen_on_the_robot_ends_as_a_completed_full_charge(self):
        # 2026-11-28: 3.6 A, then a taper to 0.5 A and 0.4 A at 54.4 to 54.5 V.
        # 0.4 A is under no_current_a before it is under full_done_current_a.
        p = settled("full")
        self.assertIs(p.decide(inp(cell=3.75), REST).want_on, True)
        t = REST + 10
        self.assertIs(p.decide(inp(cell=4.10, spread=8.0, a=3.6, plug_on=True), t).want_on, True)
        self.assertIs(p.decide(inp(cell=4.185, spread=8.0, a=1.0, plug_on=True), t + 3600).want_on, True)
        d = p.decide(inp(cell=4.19, spread=8.0, a=0.5, plug_on=True), t + 4200)
        self.assertIs(d.want_on, True)
        self.assertFalse(d.full_completed)
        d = p.decide(inp(cell=4.19, spread=8.0, a=0.4, plug_on=True), t + 4260)
        self.assertIs(d.want_on, False)
        self.assertTrue(d.full_completed)
        self.assertIn("charge complete", d.reason)
        self.assertTrue(p.topped)
        self.assertNotIn("no_current", codes(d))
        d = p.decide(inp(cell=4.18, spread=6.0), t + 4270)      # resting: no retry
        self.assertIs(d.want_on, False)
        self.assertFalse(d.full_completed)

    def test_a_small_current_below_full_voltage_is_not_a_completed_charge(self):
        p = settled("full")
        p.decide(inp(cell=4.10, spread=6.0), REST)
        p.decide(inp(cell=4.10, spread=6.0, a=0.4, plug_on=True), REST + 10)
        d = p.decide(inp(cell=4.10, spread=6.0, a=0.4, plug_on=True), REST + 311)   # 53.3 V
        self.assertIs(d.want_on, False)
        self.assertIn("does not start", d.reason)
        self.assertFalse(d.full_completed)

    def test_the_lead_off_at_full_voltage_is_not_a_completed_charge(self):
        p = settled("full")
        p.decide(inp(cell=4.19, spread=8.0), REST)
        p.decide(inp(cell=4.19, spread=8.0, a=-0.3, plug_on=True), REST + 10)
        d = p.decide(inp(cell=4.19, spread=8.0, a=-0.3, plug_on=True), REST + 311)
        self.assertIs(d.want_on, False)
        self.assertIn("does not start", d.reason)
        self.assertFalse(d.full_completed)

    def test_idle_drain_on_a_full_pack_is_not_a_taper(self):
        p = ChargePolicy(cfg(full_done_hold_s=0.0), "full")
        d = p.decide(inp(cell=4.19, spread=8.0, a=-0.3, plug_on=True), 0.0)   # lead off, pack full
        self.assertFalse(d.full_completed)

    def test_full_expires_to_hold_after_48_h(self):
        p = ChargePolicy(cfg(), "full")
        p.set_mode("full", 0.0)
        p.decide(inp(cell=4.19, spread=8.0, a=0.1, plug_on=True), 0.0)
        d = p.decide(inp(cell=4.15, spread=8.0), 172799.0)
        self.assertEqual(d.mode, "full")
        d = p.decide(inp(cell=4.15, spread=8.0), 172800.0)
        self.assertEqual(d.mode, "hold")
        self.assertIs(d.want_on, False)
        # The age survives a restart.
        q = ChargePolicy(cfg(), "full")
        q.restore_mode_age(172000.0)
        q.decide(inp(cell=4.15, spread=8.0), 5000.0)
        self.assertEqual(q.mode, "full")
        self.assertEqual(q.decide(inp(cell=4.15, spread=8.0), 5800.0).mode, "hold")

    def test_returns_to_hold_after_a_drive(self):
        p = settled("full")
        p.decide(inp(cell=3.60), REST)                           # low at the start: not "used" yet
        self.assertEqual(p.mode, "full")
        p.decide(inp(cell=4.05, spread=8.0, a=3.6, plug_on=True), REST + 10)
        p.decide(inp(cell=3.85, a=-0.3, plug_on=False), REST + 20)      # plug off, not rested yet
        self.assertEqual(p.mode, "full")
        d = p.decide(inp(cell=3.79, a=-0.3, plug_on=False), REST + 20 + REST)
        self.assertEqual(d.mode, "hold")
        self.assertIs(d.want_on, False)                          # 3.79 V is inside the hold band
        self.assertFalse(p.topped)

    # -- back to hold after a solid drive (Kevin, 2026-12-03) ---------------

    def _full_pack(self, **kw):
        """A policy in ``full`` whose charge has just completed at 4.19 V."""
        p = settled("full", full_done_hold_s=0.0, **kw)
        p.decide(inp(cell=3.75), REST)
        d = p.decide(inp(cell=4.19, spread=8.0, a=0.2, plug_on=True), REST + 10)
        self.assertTrue(d.full_completed)
        p.decide(inp(cell=4.18, spread=8.0), REST + 20)          # plug off
        return p, REST + 20

    def _drive(self, p, t, amps, seconds, cell=4.05, armed=True):
        d = None
        for _ in range(int(seconds / 10)):
            t += 10
            d = p.decide(inp(cell=cell, a=-amps, armed=armed), t)
        return d, t

    def test_returns_to_hold_after_a_solid_drive(self):
        p, t = self._full_pack()
        d, t = self._drive(p, t, 12.0, 290)                      # 0.97 Ah
        self.assertEqual(d.mode, "full")
        d = p.decide(inp(cell=4.00, a=-0.3), t + 10)             # a stop: still under 1.0 Ah
        self.assertEqual(d.mode, "full")
        self.assertAlmostEqual(d.info["full_used_ah"], 0.967, places=2)
        d, t = self._drive(p, t + 10, 12.0, 30)                  # 1.07 Ah
        self.assertEqual(d.mode, "full")                         # armed: the mode waits for the disarm
        self.assertIn("robot armed", d.reason)
        d = p.decide(inp(cell=3.95, a=-0.3), t + 10)             # disarmed, long before a rested reading
        self.assertEqual(d.mode, "hold")
        self.assertIs(d.want_on, False)                          # no charge back to full
        self.assertIn("motors used 1.07 Ah", d.info["mode_note"])
        self.assertIsNone(d.info["full_used_ah"])
        self.assertFalse(p.topped)
        d = p.decide(inp(cell=3.95, a=-0.3), t + 10 + REST)      # rested at about 77 %: hold waits
        self.assertEqual(d.mode, "hold")
        self.assertIs(d.want_on, False)

    def test_a_drive_ends_full_with_the_plug_on_and_the_lead_off(self):
        # Disarmed between two runs with the lead off: the plug comes on and
        # gives no current. The mode change takes that plug off again.
        p, t = self._full_pack()
        d, t = self._drive(p, t, 12.0, 330)                      # 1.1 Ah
        self.assertEqual(d.mode, "full")
        d = p.decide(inp(cell=3.95, a=-0.3, plug_on=True), t + 10)
        self.assertEqual(d.mode, "hold")
        self.assertIs(d.want_on, False)

    def test_the_idle_load_and_a_short_drive_do_not_end_full(self):
        p, t = self._full_pack()
        d, t = self._drive(p, t, 0.3, 7200, cell=4.15, armed=False)   # 2 h parked
        self.assertEqual(d.mode, "full")
        self.assertEqual(d.info["full_used_ah"], 0.0)
        d, t = self._drive(p, t, 12.0, 150)                      # 0.5 Ah
        d = p.decide(inp(cell=4.07, spread=6.0, a=-0.3), t + 10)
        self.assertEqual(d.mode, "full")
        d = p.decide(inp(cell=4.07, spread=6.0, a=-0.3), t + 10 + REST)
        self.assertEqual(d.mode, "full")
        self.assertIs(d.want_on, True)                           # the usual top-up
        self.assertIn("top-up", d.reason)

    def test_a_completed_recharge_starts_the_drive_count_again(self):
        p, t = self._full_pack()
        d, t = self._drive(p, t, 12.0, 180)                      # 0.6 Ah
        p.decide(inp(cell=4.05, a=-0.3), t + 10)
        t += 10 + REST
        self.assertIs(p.decide(inp(cell=4.05, a=-0.3), t).want_on, True)
        d = p.decide(inp(cell=4.19, spread=8.0, a=0.2, plug_on=True), t + 10)
        self.assertTrue(d.full_completed)
        p.decide(inp(cell=4.18, spread=8.0), t + 20)
        d, t = self._drive(p, t + 20, 12.0, 180)                 # 0.6 Ah more: 1.2 Ah since the command
        d = p.decide(inp(cell=4.05, a=-0.3), t + 10)
        self.assertEqual(d.mode, "full")
        self.assertAlmostEqual(d.info["full_used_ah"], 0.6, places=2)

    def test_a_drive_before_the_pack_was_high_does_not_count(self):
        p = settled("full")
        p.decide(inp(cell=3.75), REST)                           # the command at about 50 %
        d, t = self._drive(p, REST, 12.0, 450, cell=3.72)        # 1.5 Ah before any charge
        d = p.decide(inp(cell=3.70, a=-0.3), t + 10)
        self.assertEqual(d.mode, "full")
        self.assertEqual(d.info["full_used_ah"], 0.0)

    def test_a_gap_between_polls_counts_as_three_polls_at_most(self):
        p, t = self._full_pack()
        p.decide(inp(cell=4.05, a=-10.0, armed=True), t + 10)
        d = p.decide(inp(cell=4.05, a=-10.0, armed=True), t + 3610)   # an hour with no poll
        self.assertLess(p._full_used_ah, 0.12)                   # 10 A for 10 s + 30 s, not for an hour
        self.assertEqual(d.mode, "full")

    def test_a_poll_without_a_bms_reading_adds_nothing_to_the_drive_count(self):
        p, t = self._full_pack()
        for i in range(60):
            p.decide(inp(cell=4.05, a=-12.0, armed=True, fresh=False), t + 10 * (i + 1))
        self.assertEqual(p._full_used_ah, 0.0)

    def test_a_new_command_starts_the_drive_count_again(self):
        p, t = self._full_pack()
        d, t = self._drive(p, t, 12.0, 240)                      # 0.8 Ah
        p.set_mode("full", t)
        self.assertEqual(p._full_used_ah, 0.0)
        d, t = self._drive(p, t, 12.0, 240)
        self.assertEqual(p.decide(inp(cell=4.0, a=-0.3), t + 10).mode, "full")

    def test_no_current_in_full(self):
        p = settled("full")
        p.decide(inp(cell=3.75), REST)
        p.decide(inp(cell=3.75, a=-0.3, plug_on=True), REST + 10)
        d = p.decide(inp(cell=3.75, a=-0.3, plug_on=True), REST + 311)
        self.assertIs(d.want_on, False)
        self.assertIn("no_current", codes(d))


class Dark(unittest.TestCase):
    def test_waits_then_off_and_nothing_without_a_vesc_voltage(self):
        p = ChargePolicy(cfg(), "hold")
        self.assertIsNone(p.decide(inp(fresh=False, plug_on=True), 0.0).want_on)
        self.assertIsNone(p.decide(inp(fresh=False, plug_on=True), 119.0).want_on)
        d = p.decide(inp(fresh=False, plug_on=True), 120.0)
        self.assertIs(d.want_on, False)
        self.assertIn("bms_dark", codes(d))
        for t in (700.0, 5000.0, 50000.0):
            self.assertIs(p.decide(inp(fresh=False), t).want_on, False)

    def test_wake_pulse_schedule(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=48.0), 599.0).want_on, False)
        d = p.decide(inp(fresh=False, vesc=48.0), 600.0)
        self.assertIs(d.want_on, True)
        self.assertEqual(d.phase, "wake")
        self.assertIn("wake pulse 1 of 3", d.reason)
        self.assertIs(p.decide(inp(fresh=False, vesc=48.3, plug_on=True), 700.0).want_on, True)
        self.assertIs(p.decide(inp(fresh=False, vesc=48.3, plug_on=True), 780.0).want_on, False)
        self.assertIsNone(p.fault)
        # Next pulse 180 s + 30 min after the first.
        self.assertIs(p.decide(inp(fresh=False, vesc=48.0), 600.0 + 180 + 1799).want_on, False)
        d = p.decide(inp(fresh=False, vesc=48.0), 600.0 + 180 + 1800)
        self.assertIs(d.want_on, True)
        self.assertIn("wake pulse 2 of 3", d.reason)

    def test_no_wake_pulse_on_a_high_pack_and_a_daily_cap(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=52.5), 700.0).want_on, False)
        q = ChargePolicy(cfg(wake_backoff_s=(60.0,)), "hold")
        q.decide(inp(fresh=False), 0.0)
        t, on = 600.0, False
        while t < 20000.0:
            d = q.decide(inp(fresh=False, vesc=48.4 if on else 48.0, plug_on=on), t)
            on = bool(d.want_on)
            t += 10
        self.assertEqual(len(q._wake_times), 3)                 # three a day, however short the backoff
        self.assertIsNone(q.fault)

    def test_rescue_top_up(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        d = p.decide(inp(fresh=False, vesc=46.5), 120.0)
        self.assertIs(d.want_on, True)
        self.assertEqual(d.phase, "rescue")
        self.assertIs(p.decide(inp(fresh=False, vesc=46.9, plug_on=True), 800.0).want_on, True)
        self.assertIs(p.decide(inp(fresh=False, vesc=46.9, plug_on=True), 840.0).want_on, False)
        # No wake pulse chained onto it, and no second rescue inside the hour
        # (start to start), even though the pack is still low.
        self.assertIs(p.decide(inp(fresh=False, vesc=47.2), 850.0).want_on, False)
        self.assertIs(p.decide(inp(fresh=False, vesc=47.1), 2000.0).want_on, False)
        d = p.decide(inp(fresh=False, vesc=46.6), 840.0 + 3 * 3600)   # drained back three hours later
        self.assertIs(d.want_on, True)
        self.assertEqual(d.phase, "rescue")

    def test_blind_charging_needs_a_healthy_last_reading_and_a_vesc_temperature(self):
        p = settled()
        p.decide(inp(cell=3.60, temp=3.0), REST)                # last reading: too cold
        p.decide(inp(fresh=False, vesc=46.0), REST + 10)
        d = p.decide(inp(fresh=False, vesc=46.0), REST + 10 + 700)
        self.assertIs(d.want_on, False)
        self.assertIn("too cold", d.reason)
        for vt, word in ((None, "no VESC temperature"), (5.0, "too cold"), (50.0, "too warm")):
            q = ChargePolicy(cfg(), "hold")
            q.decide(inp(fresh=False), 0.0)
            d = q.decide(inp(fresh=False, vesc=46.0, vtemp=vt), 700.0)
            self.assertIs(d.want_on, False, vt)
            self.assertIn(word, d.reason)

    def test_no_voltage_answer_ends_blind_charging(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=48.0), 600.0).want_on, True)
        self.assertIs(p.decide(inp(fresh=False, vesc=48.0, plug_on=True), 700.0).want_on, True)
        d = p.decide(inp(fresh=False, vesc=48.1, plug_on=True), 720.0)   # 120 s in: +0.1 V only
        self.assertIs(d.want_on, False)
        self.assertIn("did not rise", d.reason)
        for t in (3000.0, 9000.0, 30000.0):                     # no more pulses, no rescue
            self.assertIs(p.decide(inp(fresh=False, vesc=46.0), t).want_on, False)
        # A fresh reading ends the block.
        p.decide(inp(cell=3.75), 30010.0)
        p.decide(inp(fresh=False, vesc=46.0), 30020.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=46.0), 30020.0 + 120).want_on, True)

    def test_rescue_stops_when_the_pack_does_not_keep_the_charge(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=46.5), 120.0).want_on, True)
        p.decide(inp(fresh=False, vesc=46.9, plug_on=True), 500.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=47.0, plug_on=True), 840.0).want_on, False)
        # Back at the start voltage one hour later: a healthy pack keeps a rescue about 3 h.
        d = p.decide(inp(fresh=False, vesc=46.6), 120.0 + 3600)
        self.assertIs(d.want_on, False)
        self.assertIn("does not hold", d.reason)
        self.assertIs(p.decide(inp(fresh=False, vesc=46.0), 20000.0).want_on, False)

    def test_rescue_repeats_for_a_healthy_pack_and_has_a_daily_cap(self):
        p = ChargePolicy(cfg(rescue_max_per_day=2, wake_enabled=False), "hold")
        p.decide(inp(fresh=False), 0.0)
        t0 = 120.0
        for n in range(2):
            self.assertIs(p.decide(inp(fresh=False, vesc=46.7), t0).want_on, True, n)
            p.decide(inp(fresh=False, vesc=47.1, plug_on=True), t0 + 400)
            self.assertIs(p.decide(inp(fresh=False, vesc=47.2, plug_on=True), t0 + 720).want_on, False)
            t0 += 720 + 3 * 3600                                 # drained back three hours later
        d = p.decide(inp(fresh=False, vesc=46.7), t0)
        self.assertIs(d.want_on, False)
        self.assertIn("no more", d.reason)

    def test_a_pack_that_started_lower_gets_a_second_rescue(self):
        p = ChargePolicy(cfg(wake_enabled=False), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=45.3), 120.0).want_on, True)
        p.decide(inp(fresh=False, vesc=45.8, plug_on=True), 500.0)
        p.decide(inp(fresh=False, vesc=45.9, plug_on=True), 840.0)
        d = p.decide(inp(fresh=False, vesc=45.7), 120.0 + 3600)   # still low, but 0.4 V up
        self.assertIs(d.want_on, True)
        self.assertEqual(d.phase, "rescue")

    def test_rescue_and_wake_can_be_switched_off(self):
        p = ChargePolicy(cfg(rescue_enabled=False, wake_enabled=False), "hold")
        p.decide(inp(fresh=False), 0.0)
        for t in (120.0, 700.0, 4000.0):
            self.assertIs(p.decide(inp(fresh=False, vesc=45.0), t).want_on, False)

    def test_reading_returns_during_a_wake_pulse(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        p.decide(inp(fresh=False, vesc=47.5), 600.0)
        p.decide(inp(fresh=False, vesc=47.8, plug_on=True), 610.0)
        d = p.decide(inp(cell=3.66, a=3.6, plug_on=True), 650.0)      # the BMS woke up
        self.assertIs(d.want_on, True)
        self.assertEqual(d.info["session"]["kind"], "hold")
        t = 660.0
        while d.want_on and t < 3000.0:
            d = p.decide(inp(cell=3.72, a=3.6, plug_on=True), t)
            t += 10
        self.assertIn("top-up complete", d.reason)                      # 0.7 Ah default, no fault
        self.assertIsNone(p.fault)

    def test_action_stops_when_the_vesc_voltage_climbs_or_vanishes(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        p.decide(inp(fresh=False, vesc=48.0), 600.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=53.6, plug_on=True), 620.0).want_on, False)
        q = ChargePolicy(cfg(), "hold")
        q.decide(inp(fresh=False), 0.0)
        q.decide(inp(fresh=False, vesc=48.0), 600.0)
        self.assertIs(q.decide(inp(fresh=False, vesc=None, plug_on=True), 620.0).want_on, False)

    def test_armed_blocks_dark_actions(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=46.0, armed=True), 700.0).want_on, False)

    def test_unreachable_plug_keeps_its_last_known_state(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        p.decide(inp(cell=3.75, a=3.6, plug_on=True), REST + 10)
        d = p.decide(inp(cell=3.76, a=3.6, plug_on=None), REST + 20)   # plug silent, still charging
        self.assertIsNotNone(d.info["session"])
        p.note_plug(False)                                              # the manager switched it off
        d = p.decide(inp(cell=3.76, a=-0.3, plug_on=None), REST + 30)
        self.assertIsNone(d.info["session"])




class ArmedDuringACharge(unittest.TestCase):
    """Kevin, 2026-11-25 (audit N1): a charge already running keeps going when
    the robot arms, so the charger inhibit stays on while it runs. No charge
    starts while armed. "Running": a hold or full charge with charge current
    on 2 polls while the robot was disarmed. Armed calls pass held=True: the
    manager's plug term holds the inhibit (it is set the poll the charge
    becomes running; see test_charge_manager.ArmedChargeInhibit)."""

    def running_hold(self):
        p = settled()
        self.assertIs(p.decide(inp(cell=3.70), REST).want_on, True)
        d = p.decide(inp(cell=3.72, a=3.6, plug_on=True), REST + 10)
        self.assertFalse(d.charge_running)                      # one poll of current is not enough
        d = p.decide(inp(cell=3.72, a=3.6, plug_on=True), REST + 20)
        self.assertTrue(d.charge_running)
        return p, REST + 20

    def test_arm_during_a_running_hold_charge_keeps_it_on_to_its_normal_end(self):
        p, t = self.running_hold()
        ticks = 0
        while True:
            t += 10
            d = p.decide(inp(cell=3.73 + 0.0007 * ticks, a=3.6, plug_on=True, armed=True, held=True), t)
            if d.want_on is False:
                break
            self.assertTrue(d.charge_running)
            self.assertIn("robot armed, charge already running", d.reason)
            ticks += 1
            self.assertLess(ticks, 200)
        self.assertIn("top-up complete", d.reason)              # the Ah target, as when disarmed
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=3.78, armed=True, held=True), t + 10)        # plug off: the session is over
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        self.assertFalse(d.charge_running)
        self.assertIsNone(d.info["session"])

    def test_arm_during_a_running_full_charge_keeps_it_on_through_the_taper(self):
        p = settled("full")
        self.assertIs(p.decide(inp(cell=3.90), REST).want_on, True)
        t = REST
        for _ in range(2):
            t += 10
            d = p.decide(inp(cell=4.05, spread=8.0, a=3.6, plug_on=True), t)
        self.assertTrue(d.charge_running)
        for a in (1.9, 1.2, 0.7):                               # under the BMS inhibit's 2.0 A
            t += 10
            d = p.decide(inp(cell=4.15, spread=8.0, a=a, plug_on=True, armed=True, held=True), t)
            self.assertIs(d.want_on, True, a)
            self.assertTrue(d.charge_running, a)
        t_done = t + 10
        while t < t_done + 300:
            t += 10
            d = p.decide(inp(cell=4.19, spread=8.0, a=0.2, plug_on=True, armed=True, held=True, soc=100.0), t)
            if d.want_on is False:
                break
        self.assertTrue(d.full_completed)                       # the normal end: full and tapered 120 s
        self.assertEqual(t - t_done, 120)
        d = p.decide(inp(cell=4.19, spread=8.0, a=-0.3, armed=True, held=True), t + 10)
        self.assertIs(d.want_on, False)
        self.assertFalse(d.charge_running)

    def test_the_normal_stop_rules_still_end_it_while_armed(self):
        p, t = self.running_hold()
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True, temp=46.0), t + 10)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "inhibited")
        q, t = self.running_hold()
        d = three(q, t + 10, cell=3.73, a=3.6, plug_on=True, armed=True, held=True, flags=("Charge FET Failure",))
        self.assertEqual(q.fault["code"], "bms_flag")
        self.assertIs(d.want_on, False)
        r, t = self.running_hold()
        d = r.decide(inp(cell=3.84, a=3.6, plug_on=True, armed=True, held=True), t + 10)
        self.assertIs(d.want_on, False)
        self.assertIn("top of the band", d.reason)
        s, t = self.running_hold()
        d = s.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True, fet=False), t + 10)
        self.assertIs(d.want_on, False)
        self.assertIn("charge FET", d.reason)

    def test_arm_with_no_session_starts_nothing(self):
        p = settled()
        d = p.decide(inp(cell=3.60, armed=True, held=True), REST)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        self.assertFalse(d.charge_running)
        q = settled("full")
        d = q.decide(inp(cell=3.75, armed=True, held=True), REST)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        # Disarmed: both start as before.
        self.assertIs(p.decide(inp(cell=3.60), REST + 10).want_on, True)
        self.assertIs(q.decide(inp(cell=3.75), REST + 10).want_on, True)

    def test_a_plug_switched_on_while_armed_goes_off(self):
        p = settled()
        self.assertIs(p.decide(inp(cell=3.70), REST).want_on, True)   # the start is asked for...
        d = p.decide(inp(cell=3.70, armed=True, held=True), REST + 5)            # ...the robot arms before the switch
        self.assertIs(d.want_on, False)
        for i in range(3):                                            # the Kasa app switches it on, current flows
            d = p.decide(inp(cell=3.72, a=3.6, plug_on=True, armed=True, held=True), REST + 10 + 10 * i)
            self.assertIs(d.want_on, False)
            self.assertEqual(d.phase, "armed")
            self.assertFalse(d.charge_running)

    def test_a_plug_on_without_charge_current_goes_off_at_the_arm(self):
        p = settled()
        p.decide(inp(cell=3.70), REST)
        for i in range(3):                                            # the lead is not on the robot
            d = p.decide(inp(cell=3.70, a=-0.3, plug_on=True), REST + 10 + 10 * i)
            self.assertIs(d.want_on, True)
            self.assertFalse(d.charge_running)
        d = p.decide(inp(cell=3.70, a=-0.3, plug_on=True, armed=True, held=True), REST + 40)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        q = settled()                                                  # the charger was just starting
        q.decide(inp(cell=3.70), REST)
        q.decide(inp(cell=3.72, a=3.6, plug_on=True), REST + 10)
        d = q.decide(inp(cell=3.72, a=3.6, plug_on=True, armed=True, held=True), REST + 20)
        self.assertIs(d.want_on, False)

    def test_dark_pulses_end_at_the_arm(self):
        p = ChargePolicy(cfg(), "hold")
        p.decide(inp(fresh=False), 0.0)
        self.assertIs(p.decide(inp(fresh=False, vesc=48.0), 600.0).want_on, True)      # wake pulse
        d = p.decide(inp(fresh=False, vesc=48.3, plug_on=True), 610.0)
        self.assertIs(d.want_on, True)
        self.assertFalse(d.charge_running)
        d = p.decide(inp(fresh=False, vesc=48.3, plug_on=True, armed=True, held=True), 620.0)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        q = ChargePolicy(cfg(), "hold")
        q.decide(inp(fresh=False), 0.0)
        self.assertIs(q.decide(inp(fresh=False, vesc=46.5), 120.0).want_on, True)      # rescue
        q.decide(inp(fresh=False, vesc=46.8, plug_on=True), 130.0)
        self.assertIs(q.decide(inp(fresh=False, vesc=46.9, plug_on=True, armed=True, held=True), 140.0).want_on, False)

    def test_bms_dark_during_an_armed_charge_ends_it_after_2_min_and_starts_nothing(self):
        p, t = self.running_hold()
        t0 = t + 10
        d = p.decide(inp(fresh=False, plug_on=True, armed=True, held=True, vesc=46.0), t0)
        self.assertIsNone(d.want_on)                            # as when disarmed: 2 min as it is
        self.assertTrue(d.charge_running)
        self.assertIsNone(p.decide(inp(fresh=False, plug_on=True, armed=True, held=True, vesc=46.0), t0 + 119).want_on)
        d = p.decide(inp(fresh=False, plug_on=True, armed=True, held=True, vesc=46.0), t0 + 120)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        for k in range(1, 4):                                   # no rescue, no wake pulse while armed
            self.assertIs(p.decide(inp(fresh=False, armed=True, held=True, vesc=46.0), t0 + 120 + 600 * k).want_on, False)
        d = p.decide(inp(fresh=False, vesc=46.0), t0 + 3000)    # disarmed: the dark rules as before
        self.assertIs(d.want_on, True)
        self.assertEqual(d.phase, "rescue")

    def test_disarm_during_the_charge_changes_nothing(self):
        p, t = self.running_hold()
        self.assertIs(p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True), t + 10).want_on, True)
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True), t + 20)
        self.assertIs(d.want_on, True)
        self.assertTrue(d.charge_running)
        self.assertNotIn("robot armed", d.reason)

    def test_a_running_charge_is_not_kept_without_the_plug_term(self):
        """Grok review of e920479: never a charger left on for an armed robot
        that the inhibit does not hold (term not set yet, or run out)."""
        p, t = self.running_hold()
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=False), t + 10)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")
        self.assertNotIn("robot armed, charge already running", d.reason)

    def test_an_off_decided_while_armed_finishes_the_charge_until_the_plug_is_seen_off(self):
        """Grok re-review of 57bbfc1: after an OFF decided while armed, a plug
        that still reads on (failed OFF) and a plug term that holds again
        never re-qualify the charge, also after a disarm."""
        p, t = self.running_hold()
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=False), t + 10)
        self.assertIs(d.want_on, False)                         # the term is not there: stop
        for k in range(2, 5):                                   # the plug still reads on, the term holds
            d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True), t + 10 * k)
            self.assertIs(d.want_on, False, k)
            self.assertEqual(d.phase, "armed")
            self.assertTrue(d.charge_running)                   # so the manager keeps the robot held
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True), t + 50)      # disarmed, still on
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "stopping")
        d = p.decide(inp(cell=3.73, a=3.6), t + 60)             # seen off: the session is over
        self.assertIsNone(d.info["session"])
        self.assertIs(p.decide(inp(cell=3.69), REST + 10 + 1800).want_on, True)   # the next start, as before

    def test_a_normal_stop_while_armed_is_not_undone_by_a_failed_off(self):
        p, t = self.running_hold()
        d = p.decide(inp(cell=3.84, a=3.6, plug_on=True, armed=True, held=True), t + 10)
        self.assertIn("top of the band", d.reason)
        d = p.decide(inp(cell=3.80, a=3.6, plug_on=True, armed=True, held=True), t + 20)
        self.assertIs(d.want_on, False)                         # back under the ceiling: still over
        self.assertIn("waiting for the plug to go off", d.reason)

    def test_plug_on_follows_the_same_armed_rule(self):
        """Audit N3 / Grok re-review of 8751e9f: PLUG ON starts nothing while
        armed, keeps a charge that runs at the arm only while the plug term
        holds the robot, and turns a plug with no charge off."""
        p = ChargePolicy(cfg(), "on")
        self.assertIs(p.decide(inp(cell=3.90, armed=True), 0.0).want_on, False)     # nothing starts
        self.assertIs(p.decide(inp(cell=3.90), 10.0).want_on, True)                 # disarmed: on
        for t in (20.0, 30.0):
            d = p.decide(inp(cell=3.90, a=3.6, plug_on=True), t)
        self.assertTrue(d.charge_running)
        d = p.decide(inp(cell=3.90, a=3.6, plug_on=True, armed=True, held=True), 40.0)
        self.assertIs(d.want_on, True)                                              # running and held
        d = p.decide(inp(cell=3.90, a=3.6, plug_on=True, armed=True, held=False), 50.0)
        self.assertIs(d.want_on, False)                                             # not held: off, over
        d = p.decide(inp(cell=3.90, a=3.6, plug_on=True, armed=True, held=True), 60.0)
        self.assertIs(d.want_on, False)
        q = ChargePolicy(cfg(), "on")
        q.decide(inp(cell=3.90), 0.0)
        q.decide(inp(cell=3.90, a=-0.3, plug_on=True), 10.0)                        # on, no current
        d = q.decide(inp(cell=3.90, a=-0.3, plug_on=True, armed=True, held=True), 20.0)
        self.assertIs(d.want_on, False)
        self.assertEqual(d.phase, "armed")

    def running_full(self, cell=4.05):
        p = settled("full")
        self.assertIs(p.decide(inp(cell=3.90), REST).want_on, True)
        t = REST
        for _ in range(2):
            t += 10
            d = p.decide(inp(cell=cell, spread=8.0, a=3.6, plug_on=True), t)
        self.assertTrue(d.charge_running)
        return p, t

    def test_a_cell_at_the_stop_ends_an_armed_full_charge_with_no_retry(self):
        p, t = self.running_full()
        d = p.decide(inp(cell=4.215, spread=40.0, a=2.0, plug_on=True, armed=True, held=True), t + 10)
        self.assertIs(d.want_on, False)                 # highest cell 4.235 V, cell_max_stop_mv 4230
        self.assertEqual(d.phase, "inhibited")
        self.assertIn("highest cell", d.reason)
        self.assertTrue(p.topped)
        d = p.decide(inp(cell=4.19, spread=30.0, a=-0.3, armed=True, held=True), t + 20)
        self.assertIs(d.want_on, False)
        d = p.decide(inp(cell=4.19, spread=30.0, a=-0.3), t + 30)       # disarmed: no second try
        self.assertIs(d.want_on, False)
        self.assertIn("complete", d.reason)

    def test_the_4_h_cap_ends_an_armed_full_charge(self):
        p, t = self.running_full(cell=4.0)
        t0 = t - 10                                     # the session started on the first plug-on poll
        d = p.decide(inp(cell=4.0, spread=8.0, a=1.0, plug_on=True, armed=True, held=True), t0 + 14399)
        self.assertIs(d.want_on, True)
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=4.0, spread=8.0, a=1.0, plug_on=True, armed=True, held=True), t0 + 14400)
        self.assertIs(d.want_on, False)
        self.assertEqual(p.fault["code"], "charge_overrun")

    def test_an_operator_mode_change_keeps_the_running_charge(self):
        p, t = self.running_hold()
        p.set_mode("full", t + 5)
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True), t + 10)
        self.assertIs(d.want_on, True)
        self.assertTrue(d.charge_running)
        self.assertEqual(d.info["session"]["kind"], "full")
        p.set_mode("on", t + 15)                                # PLUG ON: the charge goes on, held
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True), t + 20)
        self.assertIs(d.want_on, True)
        self.assertTrue(d.charge_running)
        p.set_mode("off", t + 25)                               # PLUG OFF: off, but held while it reads on
        d = p.decide(inp(cell=3.73, a=3.6, plug_on=True, armed=True, held=True), t + 30)
        self.assertIs(d.want_on, False)
        self.assertTrue(d.charge_running)


class Agreement(unittest.TestCase):
    def test_bms_and_vesc_pack_voltage(self):
        p = settled()
        for i in range(2):
            d = p.decide(inp(cell=3.75, vesc=50.9), REST + 10 * i)      # BMS 48.8 V, VESC 50.9 V
            self.assertNotIn("voltage_mismatch", codes(d))
        d = p.decide(inp(cell=3.75, vesc=50.9), REST + 20)
        self.assertIn("voltage_mismatch", codes(d))
        self.assertIsNone(p.fault)
        d = p.decide(inp(cell=3.75, vesc=48.9), REST + 30)
        self.assertNotIn("voltage_mismatch", codes(d))


if __name__ == "__main__":
    unittest.main()
