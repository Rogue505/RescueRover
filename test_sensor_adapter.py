"""Tests for the sensing-team adapter, the range rules, the simulator scene and the Pi bridge."""
import json
import unittest

import protocol as P
import rover_bridge
import sensor_adapter as A
import sensor_ranges as R
import display_test as D
from sim_scene import Scene


def decode_all(msgs):
    return [(t, P.decode(P.Frame(t, 0, p))) for t, p in msgs]


class AdapterTests(unittest.TestCase):
    def test_status_becomes_target_sound_smoke_and_hint(self):
        pkt = A.make_status(7, survivor="LIKELY", state="CONFIRMED", confidence=90, bearing=-0.4,
                            hint="person ahead", level=62, mic_ind="HIGH", mg_m3=0.171, fire=True)
        got = dict((t, d) for t, d in decode_all(A.status_to_messages(pkt)))
        self.assertEqual(got[P.TARGET]["survivor"], "LIKELY")
        self.assertTrue(got[P.TARGET]["fire"])
        self.assertAlmostEqual(got[P.TARGET]["bearing"], -0.4, places=1)
        self.assertEqual(got[P.SOUND]["level"], 62)
        self.assertAlmostEqual(got[P.SMOKE]["mg_m3"], 0.171, places=3)
        self.assertEqual(got[P.HINT]["text"], "person ahead")
        self.assertEqual(len({d["n"] for d in got.values()}), 1)   # one sample number for the whole status

    def test_no_bearing_is_none(self):
        d = dict(decode_all(A.status_to_messages(A.make_status(1))))[P.TARGET]
        self.assertIsNone(d["bearing"])

    def test_frame_is_reduced_to_hottest_mean_min_and_position(self):
        (t, d), = decode_all([A.frame_to_message(A.make_frame(3, max_c=31.5, row=5, col=9, base_c=20.0))])
        self.assertEqual(t, P.THERMAL)
        self.assertEqual((d["n"], d["row"], d["col"]), (3, 5, 9))
        self.assertAlmostEqual(d["max_c"], 31.5, places=1)
        self.assertAlmostEqual(d["min_c"], 20.0, places=1)

    def test_bad_packets(self):
        bad = A.make_status(1)
        del bad["mic"]
        with self.assertRaises(A.BadSensorPacket):
            A.status_to_messages(bad)
        frame = A.make_frame(1)
        frame["data"] = frame["data"][:10]
        with self.assertRaises(A.BadSensorPacket):
            A.frame_to_message(frame)

    def test_lines(self):
        self.assertEqual(A.line_to_messages("garbage {"), [])
        self.assertEqual(A.line_to_messages('{"type":"debug","x":1}'), [])
        self.assertEqual(A.line_to_messages("[1]"), [])
        self.assertTrue(A.line_to_messages(json.dumps(A.make_status(1))))

    def test_every_message_fits_one_frame(self):
        pkt = A.make_status(1, hint="x" * 300)
        msgs = A.status_to_messages(pkt)
        self.assertTrue(all(len(p) <= P.MAX_PAYLOAD for _, p in msgs))


class RangeTests(unittest.TestCase):
    def test_rules(self):
        self.assertTrue(R.thermal_in_range(28.0))
        self.assertFalse(R.thermal_in_range(28.01))
        self.assertTrue(R.sound_in_range(59, 60))
        self.assertFalse(R.sound_in_range(60, 60))
        self.assertTrue(R.smoke_in_range(0.05))
        self.assertFalse(R.smoke_in_range(0.0501))
        self.assertTrue(R.gps_in_range(True, 4))
        self.assertFalse(R.gps_in_range(True, 3))
        self.assertFalse(R.gps_in_range(False, 12))
        self.assertTrue(R.radar_in_range("THERMAL_ONLY"))
        self.assertFalse(R.radar_in_range("CONFIRMED"))

    def test_survivor_words(self):
        self.assertEqual(R.survivor_level("LIKELY"), "likely")
        self.assertEqual(R.survivor_level("POSSIBLE"), "possible")
        self.assertEqual(R.survivor_level("NONE"), "none")
        self.assertEqual(R.survivor_level("SOMETHING NEW"), "unknown")

    def test_describe_is_text_for_the_settings_dialog(self):
        self.assertTrue(R.describe())


class SceneAndBridgeTests(unittest.TestCase):
    def test_manual_scene_values_reach_the_packets(self):
        s = Scene(auto=False)
        s.set(survivor="POSSIBLE", state="THERMAL_ONLY", mg_m3=0.2)
        pkt = s.next_status()
        self.assertEqual(pkt["survivor"], "POSSIBLE")
        self.assertEqual(pkt["smoke"]["mg_m3"], 0.2)
        self.assertGreater(s.next_status()["seq"], pkt["seq"])
        self.assertEqual(s.next_frame()["type"], "frame")
        self.assertEqual(len(s.next_gps()), 5)

    def test_auto_scene_eventually_stages_an_alert(self):
        s = Scene(auto=True, event_every=3)
        seen = {s.next_status()["survivor"] for _ in range(60)}
        self.assertTrue(seen & {"POSSIBLE", "LIKELY"})

    def test_bridge_forwards_only_sensor_results(self):
        sent = []
        n = rover_bridge.forward_line(json.dumps(A.make_status(1)), lambda t, p: sent.append(t))
        self.assertEqual(n, len(sent))
        self.assertIn(P.TARGET, sent)
        self.assertEqual(rover_bridge.forward_line("not json", lambda t, p: sent.append(t)), 0)
        with self.assertRaises(A.BadSensorPacket):
            rover_bridge.forward_line('{"type":"status","seq":1}', lambda t, p: None)


class RecordingTests(unittest.TestCase):
    def test_a_run_saves_every_message_and_the_results(self):
        import csv, os, tempfile
        with tempfile.TemporaryDirectory() as d:
            rig = D.Rig()
            rig.rx.clear()
            rig.start()
            try:
                rig.phase = "timing"
                import time as _t
                _t.sleep(1.5)
            finally:
                rig.stop()
            self.assertTrue(rig.log)
            self.assertEqual({"timing"} & {m["phase"] for m in rig.log}, {"timing"})
            self.assertTrue(all(m["wire_hex"].startswith("a5") for m in rig.log))
            D.write_csv(os.path.join(d, "m.csv"), rig.log, ["phase", "time", "type", "wire_hex", "decoded"])
            rows = list(csv.DictReader(open(os.path.join(d, "m.csv"))))
            self.assertEqual(len(rows), len(rig.log))


class DisplayTestAnalysisTests(unittest.TestCase):
    def test_expected_answers(self):
        self.assertEqual(D.expected_range(P.THERMAL, {"max_c": 30}), "out")
        self.assertEqual(D.expected_range(P.SMOKE, {"mg_m3": 0.3, "warmup": True}), "none")
        self.assertEqual(D.expected_range(P.TARGET, {"state": "RADAR_ONLY"}), "out")
        self.assertEqual(D.expected_level({"survivor": "likely"}), "likely")
        self.assertEqual(D.expected_level({"survivor": ""}), "none")

    def test_delay_uses_the_first_display_of_that_update_or_a_newer_one(self):
        rx = [(P.THERMAL, 1, 100.0, {}), (P.THERMAL, 2, 200.0, {}), (P.THERMAL, 3, 300.0, {})]
        display = {"thermal": ([1, 3], [130.0, 340.0], {})}
        rows = {r["n"]: r for r in D.timing_rows(rx, display) if r["element"] == "thermal"}
        self.assertEqual(rows[1]["delay_ms"], 30.0)
        self.assertEqual(rows[2]["delay_ms"], 140.0)        # shown as n=3 at 340 ms
        self.assertTrue(rows[2]["superseded"])
        self.assertEqual(rows[3]["delay_ms"], 40.0)

    def test_never_shown_has_no_delay(self):
        rows = D.timing_rows([(P.THERMAL, 1, 100.0, {})], {})
        self.assertTrue(all(r["delay_ms"] is None for r in rows))

    def test_judge_flags_a_wrong_badge(self):
        d = {"max_c": 35.0}
        rec = {"range": "in", "badge": "IN RANGE", "level": "", "fire": False, "shown_ms": 120.0}
        rx = [(P.THERMAL, 1, 100.0, d)]
        rows = D.judge_indicators(rx, {"thermal": ([1], [120.0], {1: rec})})
        self.assertEqual([r["ok"] for r in rows if r["element"] == "thermal"], [False])
        rec["range"], rec["badge"] = "out", "OUT OF RANGE"
        rows = D.judge_indicators(rx, {"thermal": ([1], [120.0], {1: rec})})
        self.assertEqual([r["ok"] for r in rows if r["element"] == "thermal"], [True])

    def test_summary_stats(self):
        self.assertIsNone(D.summarize_delays([]))
        s = D.summarize_delays([10, 20, 30])
        self.assertEqual((s["min"], s["median"], s["max"]), (10, 20, 30))
        self.assertEqual(D.pct(1, 4), 25.0)
        self.assertEqual(D.pct(1, 0), 0.0)


if __name__ == "__main__":
    unittest.main()
