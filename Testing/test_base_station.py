import http.client
import json
import struct
import threading
import time
import unittest

import protocol as P
from base_station import BaseStation
from fake_rover import FakeRover
from link import Link, LoopbackTransport, LossWindow, UdpTransport
from video_policy import VideoPolicy, target_level
from viewmodel import Monitor
from web_ui import Controller, make_server


def wait_for(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def recv_one(transport, tries=10):
    for _ in range(tries):
        data = transport.read()
        if data:
            return data
    return b""


# --- builders for the sensor messages -------------------------------------------------
def thermal(max_c=24.0, n=1):
    return P.pack_thermal(n, max_c, 20.0, 18.0, 12, 16)


def sound(level=20, mark=60, n=1, spl=46.0):
    return P.pack_sound(n, spl, level, mark, "NONE")


def smoke(mg=0.010, warmup=False, n=1):
    return P.pack_smoke(n, mg, 5, 75, warmup, "NONE")


def gps(sats=8, fix=True, n=1):
    return P.pack_gps(n, 35.0, -90.0, sats, fix)


def target(survivor="NONE", state="NONE", conf=0, bearing=None, fire=False, n=1):
    return P.pack_target(n, survivor, state, conf, bearing, fire)


class ProtocolTests(unittest.TestCase):
    def test_roundtrip_all_messages(self):
        cases = [
            (P.DRIVE, P.pack_drive(-40, 100), {"throttle": -40, "steer": 100}),
            (P.ARM, P.pack_arm(1, -1, 0), {"vertical": 1, "horizontal": -1, "rotate": 0}),
            (P.THERMAL, P.pack_thermal(7, 29.2, 24.0, 18.9, 15, 17),
             {"n": 7, "max_c": 29.2, "mean_c": 24.0, "min_c": 18.9, "row": 15, "col": 17}),
            (P.SMOKE, P.pack_smoke(8, 0.171, 85, 75, False, "HIGH"),
             {"n": 8, "mg_m3": 0.171, "level": 85, "alarm_mark": 75, "warmup": False, "ind": "HIGH"}),
            (P.SOUND, P.pack_sound(9, 61.6, 62, 60, "MEDIUM"),
             {"n": 9, "spl_db": 61.6, "level": 62, "alert_mark": 60, "ind": "MEDIUM"}),
            (P.TARGET, P.pack_target(10, "LIKELY", "CONFIRMED", 90, -0.4, True),
             {"n": 10, "survivor": "LIKELY", "state": "CONFIRMED", "confidence": 90, "bearing": -0.4, "fire": True}),
            (P.TARGET, P.pack_target(11, "POSSIBLE", "THERMAL_ONLY", 40),
             {"n": 11, "survivor": "POSSIBLE", "state": "THERMAL_ONLY", "confidence": 40, "bearing": None,
              "fire": False}),
        ]
        for mtype, payload, expected in cases:
            frames = P.FrameParser().feed(P.encode(mtype, 7, payload))
            self.assertEqual(len(frames), 1)
            self.assertEqual(P.decode(frames[0]), expected)

    def test_gps_roundtrip(self):
        f = P.FrameParser().feed(P.encode(P.GPS, 0, P.pack_gps(5, 35.123456, -90.654321, 9, True)))[0]
        d = P.decode(f)
        self.assertEqual(d["n"], 5)
        self.assertAlmostEqual(d["lat"], 35.123456, places=6)
        self.assertAlmostEqual(d["lon"], -90.654321, places=6)
        self.assertEqual((d["sats"], d["fix"]), (9, True))

    def test_every_sensor_message_fits_in_one_frame_and_carries_its_sample_number(self):
        cases = [(P.THERMAL, thermal(n=41)), (P.SMOKE, smoke(n=41)), (P.SOUND, sound(n=41)),
                 (P.GPS, gps(n=41)), (P.TARGET, target(n=41)), (P.HINT, P.pack_hint(41, "x")[0])]
        for mtype, payload in cases:
            self.assertLessEqual(len(payload), P.MAX_PAYLOAD)
            f = P.FrameParser().feed(P.encode(mtype, 0, payload))[0]
            self.assertEqual(P.sample_id(f), 41, P.NAMES[mtype])
        self.assertIsNone(P.sample_id(P.Frame(P.STATUS, 0, b"\0" * 8)))

    def test_long_hint_is_split_into_frames_and_reassembled(self):
        text = "person sensed but not visible - turn rover or check behind debris"   # longer than one frame
        chunks = P.pack_hint(12, text)
        self.assertEqual(len(chunks), 2)
        self.assertTrue(all(len(c) <= P.MAX_PAYLOAD for c in chunks))
        got = [P.decode(P.Frame(P.HINT, 0, c)) for c in chunks]
        self.assertEqual("".join(d["text"] for d in got), text)
        self.assertEqual([(d["index"], d["count"]) for d in got], [(0, 2), (1, 2)])

    def test_overlong_or_odd_text_is_cut_not_corrupted(self):
        self.assertEqual(len(P.pack_hint(1, "y" * 1000)), P.HINT_CHUNKS_MAX)
        d = P.decode(P.Frame(P.TARGET, 0, P.pack_target(1, "POSSIBLE_AND_MORE", "THERMAL_ONLY_PLUS", 50)))
        self.assertEqual((d["survivor"], d["state"]), ("POSSIBLE", "THERMAL_ONLY"))
        self.assertEqual(P.pack_hint(1, "")[0][6:], b"")

    def test_byte_by_byte_feed(self):
        data = P.encode(P.DRIVE, 1, P.pack_drive(10, 20)) + P.encode(P.ESTOP, 2)
        parser, out = P.FrameParser(), []
        for b in data:
            out += parser.feed(bytes([b]))
        self.assertEqual([f.type for f in out], [P.DRIVE, P.ESTOP])

    def test_resync_after_garbage_and_truncated_frame(self):
        good = P.encode(P.SMOKE, 5, smoke(0.009))
        stream = b"\x00\xa5\x10\xff" + P.encode(P.DRIVE, 1, P.pack_drive(1, 1))[:5] + good
        frames = P.FrameParser().feed(stream)
        self.assertEqual([f.type for f in frames][-1], P.SMOKE)

    def test_corrupt_frame_rejected_next_one_survives(self):
        bad = bytearray(P.encode(P.THERMAL, 1, thermal(30)))
        bad[5] ^= 0x01
        parser = P.FrameParser()
        frames = parser.feed(bytes(bad) + P.encode(P.SMOKE, 2, smoke(0.004)))
        self.assertEqual([f.type for f in frames], [P.SMOKE])
        self.assertGreaterEqual(parser.bad_crc, 1)

    def test_wrong_payload_size_decodes_to_none(self):
        self.assertIsNone(P.decode(P.Frame(P.THERMAL, 0, b"\x01")))

    def test_video_fields_roundtrip(self):
        parse = lambda mtype, payload: P.decode(P.FrameParser().feed(P.encode(mtype, 1, payload))[0])
        d = parse(P.STATUS, P.pack_status(5000, 74, P.STATE_OK, P.VIDEO_REDUCED, False))
        self.assertEqual((d["video_level"], d["video_auto"], d["battery_pct"]), (1, False, 74))
        self.assertEqual(parse(P.HEARTBEAT, P.pack_heartbeat(10, 12.4))["loss_pct"], 12)
        self.assertEqual(parse(P.VIDEO_MODE, P.pack_video_mode(P.VIDEO_AUTO)), {"mode": P.VIDEO_AUTO})
        self.assertEqual(parse(P.VIDEO_MODE, P.pack_video_mode(P.VIDEO_OFF)), {"mode": P.VIDEO_OFF})

    def test_invalid_video_values_are_rejected(self):
        self.assertIsNone(P.decode(P.Frame(P.VIDEO_MODE, 0, bytes([7]))))
        self.assertIsNone(P.decode(P.Frame(P.STATUS, 0, struct.pack("<IBBBB", 0, 50, 0, 9, 1))))


class LinkTests(unittest.TestCase):
    def test_sequence_gap_counts_as_loss(self):
        a, b = LoopbackTransport.pair()
        link = Link(b)
        link.start()
        for seq in (0, 1, 4):   # frames 2 and 3 never arrive
            a.write(P.encode(P.HEARTBEAT, seq, P.pack_heartbeat(0)))
        time.sleep(0.3)
        link.stop()
        self.assertEqual(link.stats()["lost"], 2)
        self.assertEqual(link.stats()["rx_frames"], 3)


class LossWindowTests(unittest.TestCase):
    def test_window_forgets_old_loss(self):
        w = LossWindow(window_s=10)
        w.update(0, {"rx_frames": 0, "lost": 0})
        self.assertEqual(w.update(1, {"rx_frames": 70, "lost": 30}), 30.0)
        # 19 s later nothing new was lost: the old loss has aged out of the window
        self.assertEqual(w.update(20, {"rx_frames": 170, "lost": 30}), 0.0)


class VideoPolicyTests(unittest.TestCase):
    def test_target_level_by_silence_and_loss(self):
        self.assertEqual(target_level(0.2, 0), P.VIDEO_FULL)
        self.assertEqual(target_level(0.2, 12), P.VIDEO_REDUCED)
        self.assertEqual(target_level(1.6, 0), P.VIDEO_SNAPSHOT)
        self.assertEqual(target_level(0.2, 45), P.VIDEO_OFF)
        self.assertEqual(target_level(3.5, 0), P.VIDEO_OFF)

    def test_steps_down_immediately(self):
        p = VideoPolicy(recover_s=10)
        self.assertEqual(p.update(0, 0.2, 12), P.VIDEO_REDUCED)
        self.assertEqual(p.update(1, 1.6, 0), P.VIDEO_SNAPSHOT)
        self.assertEqual(p.update(2, 0.2, 45), P.VIDEO_OFF)

    def test_recovers_one_level_at_a_time_after_a_good_stretch(self):
        p = VideoPolicy(recover_s=10)
        p.update(0, 5.0, 0)                                     # link dies: Off
        p.update(1, 0.2, 0)                                     # link is perfect again from t=1
        self.assertEqual(p.update(10, 0.2, 0), P.VIDEO_OFF)     # only 9 s of good so far
        self.assertEqual(p.update(11, 0.2, 0), P.VIDEO_SNAPSHOT)
        self.assertEqual(p.update(20, 0.2, 0), P.VIDEO_SNAPSHOT)
        self.assertEqual(p.update(21, 0.2, 0), P.VIDEO_REDUCED)
        self.assertEqual(p.update(31, 0.2, 0), P.VIDEO_FULL)

    def test_a_bad_blip_restarts_the_recovery_timer(self):
        p = VideoPolicy(recover_s=10)
        p.update(0, 0.2, 12)                                    # Reduced
        p.update(1, 0.2, 0)                                     # better since t=1
        p.update(8, 0.2, 12)                                    # bad again: timer resets
        self.assertEqual(p.update(12, 0.2, 0), P.VIDEO_REDUCED)
        self.assertEqual(p.update(21, 0.2, 0), P.VIDEO_REDUCED)
        self.assertEqual(p.update(22, 0.2, 0), P.VIDEO_FULL)

    def test_operator_override_and_auto(self):
        p = VideoPolicy()
        p.update(0, 0.2, 0)
        p.set_mode(P.VIDEO_OFF)
        self.assertEqual((p.level, p.auto), (P.VIDEO_OFF, False))
        p.set_mode(9)                                           # nonsense is ignored
        self.assertEqual(p.level, P.VIDEO_OFF)
        p.set_mode(P.VIDEO_AUTO)
        self.assertEqual((p.level, p.auto), (P.VIDEO_FULL, True))

    def test_auto_keeps_tracking_the_link_while_forced(self):
        p = VideoPolicy()
        p.set_mode(P.VIDEO_FULL)
        p.update(0, 5.0, 0)                                     # link dies while the operator forces Full
        self.assertEqual(p.level, P.VIDEO_FULL)
        p.set_mode(P.VIDEO_AUTO)
        self.assertEqual(p.level, P.VIDEO_OFF)                  # handing back control shows the real state


class UdpTransportTests(unittest.TestCase):
    def test_two_way_and_rover_learns_the_base_address(self):
        rover = UdpTransport(0, bind_host="127.0.0.1")
        base = UdpTransport(0, peer=("127.0.0.1", rover.port), bind_host="127.0.0.1")
        try:
            rover.write(b"too early")                           # peer unknown yet: silently dropped
            base.write(b"hello")
            self.assertEqual(recv_one(rover), b"hello")
            rover.write(b"back")
            self.assertEqual(recv_one(base), b"back")
        finally:
            base.close()
            rover.close()

    def test_ignores_datagrams_from_other_addresses(self):
        a = UdpTransport(0, peer=("127.0.0.2", 9), bind_host="127.0.0.1")
        b = UdpTransport(0, peer=("127.0.0.1", a.port), bind_host="127.0.0.1")
        try:
            b.write(b"x")
            self.assertEqual(a.read(), b"")
        finally:
            a.close()
            b.close()

    def test_sending_to_nowhere_does_not_raise(self):
        t = UdpTransport(0, peer=("127.0.0.1", 9), bind_host="127.0.0.1")
        try:
            t.write(b"x")
        finally:
            t.close()


class EndToEndTests(unittest.TestCase):
    def setUp(self):
        a, b = LoopbackTransport.pair()
        self.rover = FakeRover(b, failsafe_s=0.4)
        self.bs = BaseStation(a)
        self.rover.start()
        self.bs.start()

    def tearDown(self):
        self.bs.stop()
        self.rover.stop()

    def test_telemetry_reaches_dashboard(self):
        time.sleep(0.6)
        text = self.bs.render()
        deadline = time.monotonic() + 3      # thermal and GPS arrive once a second
        while "NO DATA" in self.bs.render() and time.monotonic() < deadline:
            time.sleep(0.1)
        text = self.bs.render()
        for label in ("STATUS", "VIDEO", "TARGET", "THERMAL", "SOUND", "SMOKE", "GPS"):
            self.assertIn(label, text)
        self.assertNotIn("NO DATA", text)

    def test_commands_reach_rover(self):
        self.bs.send_drive(60, -20)
        self.bs.send_arm(1, 0, -1)
        time.sleep(0.3)
        self.assertEqual(self.rover.state["drive"], (60, -20))
        self.assertEqual(self.rover.state["arm"], (1, 0, -1))

    def test_failsafe_when_link_goes_quiet(self):
        self.bs.send_drive(60, 0)
        time.sleep(0.2)
        self.bs.stop_heartbeat()
        time.sleep(1.0)
        self.assertTrue(self.rover.state["failsafe"])
        self.assertEqual(self.rover.state["drive"], (0, 0))

    def test_estop_latches(self):
        self.bs.send_estop()
        time.sleep(0.3)
        self.bs.send_drive(80, 0)
        time.sleep(0.3)
        self.assertTrue(self.rover.state["estop"])
        self.assertEqual(self.rover.state["drive"], (0, 0))

    def test_survivor_report_and_hint_reach_the_base_station(self):
        self.rover.scene.auto = False
        hint = "person sensed but not visible - turn rover or check behind debris"
        self.rover.scene.set(survivor="POSSIBLE", state="RADAR_ONLY", confidence=40, hint=hint)
        self.assertTrue(wait_for(lambda: "survivor POSSIBLE" in self.bs.render()))
        self.assertTrue(wait_for(lambda: self.bs.hint is not None and self.bs.hint[1] == hint))

    def test_operator_can_force_video_off_and_hand_back_to_auto(self):
        self.bs.set_video_mode(P.VIDEO_OFF)
        self.assertTrue(wait_for(lambda: self.rover.video.level == P.VIDEO_OFF and not self.rover.video.auto))
        self.assertTrue(wait_for(lambda: "Off (forced)" in self.bs.render()))
        self.bs.set_video_mode(P.VIDEO_AUTO)
        self.assertTrue(wait_for(lambda: self.rover.video.auto and self.rover.video.level == P.VIDEO_FULL))
        self.assertTrue(wait_for(lambda: "Full (auto)" in self.bs.render()))

    def test_video_request_survives_a_lost_packet_because_it_is_resent(self):
        self.bs.video_request = P.VIDEO_SNAPSHOT        # set without the immediate send: only the heartbeat carries it
        self.assertTrue(wait_for(lambda: self.rover.video.level == P.VIDEO_SNAPSHOT))


class LossyLinkTests(unittest.TestCase):
    def test_rover_backs_off_video_on_a_bad_link_and_learns_the_base_side_loss(self):
        a, b = LoopbackTransport.pair(drop=0.4)
        rover, bs = FakeRover(b, failsafe_s=0.4), BaseStation(a)
        rover.start()
        bs.start()
        try:
            self.assertTrue(wait_for(lambda: rover.video.level >= P.VIDEO_REDUCED, timeout=8))
            self.assertTrue(wait_for(lambda: rover.base_loss > 10, timeout=8))
        finally:
            bs.stop()
            rover.stop()


class UdpEndToEndTests(unittest.TestCase):
    """The same rover and base station, but over real UDP sockets on this computer."""

    def setUp(self):
        rover_t = UdpTransport(0, bind_host="127.0.0.1")
        base_t = UdpTransport(0, peer=("127.0.0.1", rover_t.port), bind_host="127.0.0.1")
        self.rover = FakeRover(rover_t, failsafe_s=0.4)
        self.bs = BaseStation(base_t)
        self.rover.start()
        self.bs.start()

    def tearDown(self):
        self.bs.stop()
        self.rover.stop()

    def test_telemetry_and_commands_over_udp(self):
        self.assertTrue(wait_for(lambda: "NO DATA" not in self.bs.render(), timeout=4))
        self.bs.send_drive(30, 5)
        self.bs.send_arm(0, 1, 0)
        self.assertTrue(wait_for(lambda: self.rover.state["drive"] == (30, 5)))
        self.assertEqual(self.rover.state["arm"], (0, 1, 0))

    def test_video_mode_and_failsafe_over_udp(self):
        self.bs.set_video_mode(P.VIDEO_REDUCED)
        self.assertTrue(wait_for(lambda: self.rover.video.level == P.VIDEO_REDUCED))
        self.bs.send_drive(30, 0)
        self.assertTrue(wait_for(lambda: self.rover.state["drive"] == (30, 0)))
        self.bs.stop_heartbeat()
        self.assertTrue(wait_for(lambda: self.rover.state["failsafe"]))
        self.assertEqual(self.rover.state["drive"], (0, 0))


class ViewModelTests(unittest.TestCase):
    def setUp(self):
        self.bs = BaseStation(LoopbackTransport())   # never started: frames are injected by hand
        self.mon = Monitor(self.bs)
        self.now = 1000.0

    def put(self, mtype, payload, age=0.1):
        self.bs.link.latest[mtype] = (P.Frame(mtype, 0, payload), self.now - age)

    def test_everything_says_no_data_at_start(self):
        s = self.mon.snapshot(self.now)
        self.assertEqual(s["link"]["level"], "idle")
        self.assertTrue(all(t["state"] == "nodata" for t in s["tiles"].values()))

    def test_fresh_reading_ok_old_reading_stale(self):
        self.put(P.THERMAL, thermal(24.5, n=3), age=0.2)
        self.put(P.SMOKE, smoke(0.01, n=4), age=4.1)
        t = self.mon.snapshot(self.now)["tiles"]
        self.assertEqual(t["thermal"]["state"], "ok")
        self.assertIn("24.5", t["thermal"]["value"])
        self.assertEqual((t["thermal"]["n"], t["smoke"]["n"]), (3, 4))
        self.assertEqual(t["smoke"]["state"], "stale")
        self.assertIn("STALE", t["smoke"]["sub"])

    def test_thermal_range_boundary(self):
        for c, want in ((24.0, "in"), (28.0, "in"), (28.1, "out"), (36.0, "out")):
            self.put(P.THERMAL, thermal(c))
            self.assertEqual(self.mon.snapshot(self.now)["tiles"]["thermal"]["range"], want, c)

    def test_sound_range_boundary_is_strict(self):
        for level, want in ((20, "in"), (59, "in"), (60, "out"), (90, "out")):
            self.put(P.SOUND, sound(level, mark=60))
            self.assertEqual(self.mon.snapshot(self.now)["tiles"]["sound"]["range"], want, level)

    def test_smoke_range_boundary_and_warmup_has_no_verdict(self):
        for mg, want in ((0.0, "in"), (0.050, "in"), (0.051, "out"), (0.20, "out")):
            self.put(P.SMOKE, smoke(mg))
            self.assertEqual(self.mon.snapshot(self.now)["tiles"]["smoke"]["range"], want, mg)
        self.put(P.SMOKE, smoke(0.3, warmup=True))
        tile = self.mon.snapshot(self.now)["tiles"]["smoke"]
        self.assertEqual(tile["range"], "none")
        self.assertIn("WARM", tile["badge"])

    def test_radar_follows_target_state(self):
        for state, want in (("NONE", "in"), ("THERMAL_ONLY", "in"), ("WARM_OBJECT", "in"),
                            ("CONFIRMED", "out"), ("RADAR_ONLY", "out")):
            self.put(P.TARGET, target(state=state))
            self.assertEqual(self.mon.snapshot(self.now)["tiles"]["radar"]["range"], want, state)

    def test_gps_range_needs_fix_and_four_satellites(self):
        for sats, fix, want in ((8, True, "in"), (4, True, "in"), (3, True, "out"), (9, False, "out")):
            self.put(P.GPS, gps(sats, fix))
            self.assertEqual(self.mon.snapshot(self.now)["tiles"]["gps"]["range"], want, (sats, fix))

    def test_survivor_banner_levels(self):
        self.assertEqual(self.mon.snapshot(self.now)["survivor"]["level"], "nodata")
        for word, want in (("NONE", "none"), ("POSSIBLE", "possible"), ("LIKELY", "likely")):
            self.put(P.TARGET, target(survivor=word))
            s = self.mon.snapshot(self.now)["survivor"]
            self.assertEqual((s["level"], s["fire"], s["stale"]), (want, False, False), word)
        self.put(P.TARGET, target(survivor="LIKELY", fire=True))
        self.assertTrue(self.mon.snapshot(self.now)["survivor"]["fire"])

    def test_old_survivor_alert_is_kept_but_marked_stale(self):
        self.put(P.TARGET, target(survivor="LIKELY", n=9), age=5.0)
        s = self.mon.snapshot(self.now)["survivor"]
        self.assertEqual(s["level"], "likely")
        self.assertTrue(s["stale"])

    def test_hint_is_shown_only_while_fresh_and_matching(self):
        self.put(P.TARGET, target(survivor="POSSIBLE", n=20))
        self.bs.hint = (20, "check behind debris", self.now - 0.1)
        self.assertIn("debris", self.mon.snapshot(self.now)["survivor"]["hint"])
        self.bs.hint = (20, "check behind debris", self.now - 30)
        self.assertNotIn("debris", self.mon.snapshot(self.now)["survivor"]["hint"])
        self.bs.hint = (90, "check behind debris", self.now - 0.1)
        self.assertNotIn("debris", self.mon.snapshot(self.now)["survivor"]["hint"])

    def test_survivor_transitions_are_logged(self):
        self.put(P.TARGET, target(survivor="NONE"))
        self.mon.snapshot(self.now)
        self.put(P.TARGET, target(survivor="LIKELY", n=2))
        s = self.mon.snapshot(self.now)
        self.assertTrue(any("LIKELY" in e.upper() for e in s["events"]))

    def test_link_level_follows_age_of_newest_frame(self):
        for age, level in ((0.2, "ok"), (2.0, "warn"), (5.0, "bad")):
            self.put(P.STATUS, P.pack_status(0, 74, 0), age=age)
            self.assertEqual(self.mon.snapshot(self.now)["link"]["level"], level)

    def test_high_loss_makes_link_weak_even_if_frames_are_fresh(self):
        self.mon.snapshot(self.now)
        self.now += 1.0
        self.bs.link.rx_frames, self.bs.link.rx_lost = 70, 30
        self.put(P.STATUS, P.pack_status(0, 74, 0))
        self.assertEqual(self.mon.snapshot(self.now)["link"]["level"], "warn")

    def test_silence_is_not_the_same_as_a_dead_link(self):
        self.put(P.SOUND, sound(20), age=6.0)
        self.assertEqual(self.mon.snapshot(self.now)["tiles"]["sound"]["state"], "stale")

    def test_rover_pill_and_event_log(self):
        self.put(P.STATUS, P.pack_status(0, 74, P.STATE_OK))
        self.assertEqual(self.mon.snapshot(self.now)["rover"]["level"], "ok")
        self.put(P.STATUS, P.pack_status(0, 74, P.STATE_FAILSAFE))
        s = self.mon.snapshot(self.now)
        self.assertEqual(s["rover"]["level"], "warn")
        self.assertTrue(any("FAILSAFE" in e for e in s["events"]))
        self.put(P.STATUS, P.pack_status(0, 74, P.STATE_ESTOP))
        self.assertEqual(self.mon.snapshot(self.now)["rover"]["level"], "bad")
        self.put(P.STATUS, P.pack_status(0, 10, P.STATE_OK))
        self.assertEqual(self.mon.snapshot(self.now)["rover"]["level"], "warn")   # low battery

    def test_no_gps_fix_is_a_warning(self):
        self.put(P.GPS, gps(2, False))
        self.assertEqual(self.mon.snapshot(self.now)["tiles"]["gps"]["range"], "out")

    def test_video_pill_follows_what_the_rover_reports(self):
        self.put(P.STATUS, P.pack_status(0, 74, 0, P.VIDEO_FULL, True))
        v = self.mon.snapshot(self.now)["video"]
        self.assertEqual((v["pill"], v["level"], v["auto"]), ("ok", 0, True))
        self.put(P.STATUS, P.pack_status(0, 74, 0, P.VIDEO_REDUCED, True))
        s = self.mon.snapshot(self.now)
        self.assertEqual(s["video"]["pill"], "warn")
        self.assertIn("320x240", s["video"]["text"])
        self.assertTrue(any("Video Reduced" in e for e in s["events"]))
        self.put(P.STATUS, P.pack_status(0, 74, 0, P.VIDEO_OFF, False))
        v = self.mon.snapshot(self.now)["video"]
        self.assertIn("paused", v["text"])
        self.assertIn("forced", v["text"])
        self.assertEqual(v["fps"], 0)

    def test_no_picture_when_status_is_missing_or_old(self):
        self.assertIsNone(self.mon.snapshot(self.now)["video"]["level"])
        self.put(P.STATUS, P.pack_status(0, 74, 0), age=5.0)
        v = self.mon.snapshot(self.now)["video"]
        self.assertIsNone(v["level"])
        self.assertIn("stale", v["text"])


class WebTests(unittest.TestCase):
    def setUp(self):
        a, b = LoopbackTransport.pair()
        self.rover = FakeRover(b, failsafe_s=0.4)
        self.ctl = Controller(BaseStation(a), {"mode": "test", "port": "-", "baud": "-"})
        self.rover.start()
        self.ctl.start()
        self.server = make_server(self.ctl, 0)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.ctl.stop()
        self.rover.stop()

    def request(self, method, path, body=None, headers=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=3)
        hdrs = {"Content-Type": "application/json"}
        hdrs.update(headers or {})
        data = body if isinstance(body, str) or body is None else json.dumps(body)
        conn.request(method, path, data, hdrs)
        resp = conn.getresponse()
        out = resp.read()
        conn.close()
        return resp.status, out

    def test_test_report_endpoint_stores_what_the_page_drew(self):
        rec = {"id": "thermal", "n": 5, "rx_ms": 1.0, "shown_ms": 30.0, "range": "in"}
        status, _ = self.request("POST", "/api/report", {"records": [rec, "junk"], "layout": {"w": 1280}})
        self.assertEqual(status, 200)
        self.assertEqual(self.ctl.display_records, [rec])
        self.assertEqual(self.ctl.layout, {"w": 1280})
        self.request("POST", "/api/report", {"hidden": True})
        self.assertTrue(self.ctl.page_hidden_seen)

    def test_test_report_endpoint_rejects_bad_input(self):
        self.assertEqual(self.request("POST", "/api/report", "not json")[0], 400)
        self.assertEqual(self.request("POST", "/api/report", "[1,2]")[0], 400)
        self.assertEqual(self.request("POST", "/api/report", {}, {"Origin": "http://evil.example"})[0], 403)
        self.assertEqual(self.request("POST", "/api/report", "x" * 300000)[0], 413)

    def test_page_with_test_query_is_served(self):
        status, body = self.request("GET", "/?test=1")
        self.assertEqual(status, 200)
        self.assertIn(b"survivor", body)

    def test_page_is_served(self):
        status, body = self.request("GET", "/")
        self.assertEqual(status, 200)
        self.assertIn(b"Rover Base Station", body)

    def test_held_command_reaches_rover_then_times_out_to_zero(self):
        status, body = self.request("POST", "/api/cmd", {"drive": [40, 10], "arm": [1, 0, 0]})
        self.assertEqual(status, 200)
        self.assertIn("tiles", json.loads(body))
        time.sleep(0.3)
        self.assertEqual(self.rover.state["drive"], (40, 10))
        time.sleep(1.0)   # the page stopped sending: the stream must fall back to zero
        self.assertEqual(self.rover.state["drive"], (0, 0))
        self.assertEqual(self.rover.state["arm"], (0, 0, 0))

    def test_rejects_other_origins_and_hosts(self):
        cmd = {"drive": [50, 0], "arm": [0, 0, 0]}
        self.assertEqual(self.request("POST", "/api/cmd", cmd, {"Origin": "http://evil.example"})[0], 403)
        self.assertEqual(self.request("POST", "/api/cmd", cmd, {"Host": "evil.example"})[0], 403)
        self.assertEqual(self.request("GET", "/api/state", None, {"Host": "evil.example"})[0], 403)

    def test_rejects_bad_commands(self):
        self.assertEqual(self.request("POST", "/api/cmd", {"drive": [1, 2, 3], "arm": [0, 0, 0]})[0], 400)
        self.assertEqual(self.request("POST", "/api/cmd", '{"drive":[NaN,0],"arm":[0,0,0]}')[0], 400)
        self.assertEqual(self.request("POST", "/api/cmd", "not json")[0], 400)

    def test_estop_latches_and_stops_command_stream(self):
        self.assertEqual(self.request("POST", "/api/estop")[0], 200)
        time.sleep(0.3)
        self.assertTrue(self.rover.state["estop"])
        self.request("POST", "/api/cmd", {"drive": [80, 0], "arm": [0, 0, 0]})
        time.sleep(0.3)
        self.assertEqual(self.rover.state["drive"], (0, 0))
        self.assertTrue(json.loads(self.request("GET", "/api/state")[1])["estop"])

    def test_video_mode_endpoint(self):
        self.assertEqual(self.request("POST", "/api/video", {"mode": "off"})[0], 200)
        self.assertTrue(wait_for(lambda: self.rover.video.level == P.VIDEO_OFF and not self.rover.video.auto))
        self.assertEqual(self.request("POST", "/api/video", {"mode": "auto"})[0], 200)
        self.assertTrue(wait_for(lambda: self.rover.video.auto))
        self.assertEqual(self.request("POST", "/api/video", {"mode": "banana"})[0], 400)
        self.assertEqual(self.request("POST", "/api/video", "not json")[0], 400)
        self.assertEqual(self.request("POST", "/api/video", {"mode": "off"}, {"Origin": "http://evil.example"})[0], 403)

    def test_state_includes_video_info_for_the_page(self):
        self.assertTrue(wait_for(lambda: json.loads(self.request("GET", "/api/state")[1])["video"]["level"] == 0))
        video = json.loads(self.request("GET", "/api/state")[1])["video"]
        self.assertEqual((video["demo"], video["url"]), (False, None))


if __name__ == "__main__":
    unittest.main()
