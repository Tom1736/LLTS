"""Hardware-free regression tests for the dual tracker. Run with python3 tools/track/test_dual.py."""
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

import dual_core as dc
import galvo
from console import Console
from follow3d_dual import AimLoop, DualStream, FastAim, MirrorAim, TrackReport, acam_exposure
from replay_dual import AimScore, Coverage, TimingScore, replay
from sim_dual import line
from snap_view import HDR


CAL = Path(__file__).resolve().parents[2] / "calib" / "galvo-2026-12-15d-fast"


class DualTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.S = dc.stereo.Stereo.from_json(CAL / "stereo.json")

    def test_batch_uses_local_edges_and_exposure_midpoints(self):
        clock = dc.ClockMap()
        # A's long exposure at 10 ms counts at 5.625 ms. B has a
        # different clock, and names the same pulse 2 ms later.
        a = dc.parse_dual(line(1, 110000, [], 1, 100000, 10000, 9750))
        early = dc.parse_dual(line(2, 505000, [], 1, 102000, 5000, 1000))
        late = dc.parse_dual(line(3, 507000, [], 1, 102000, 7000, 1000))
        ordered = dc.order_batch([("A", a), ("B", late), ("B", early)], clock)
        self.assertEqual([fr["seq"] for _, fr in ordered], [2, 1, 3])

    def test_scalar_projection_matches_calibration_in_both_layouts(self):
        for role in "AB":
            f = dc.Fusion(self.S, acam_cal=role)
            for p in [np.array([-80, 55, 580]), np.array([400, -300, 1650])]:
                u, v, x, y = self.S.project(p)
                a, b = np.array([u[0], v[0]]), np.array([x[0], y[0]])
                if role == "B":
                    a, b = b, a
                np.testing.assert_allclose(f.project(p), (a, (b - .5) / 2), atol=1e-10)

    def test_late_update_matches_chronological_fusion(self):
        f = dc.Fusion(self.S)
        def fuse(order):
            k = dc.EKF(dc.DEFAULT_Q)
            k.reset(0, [0, 0, 600])
            for i in order:
                h, R = (f._hA, f.RA) if i % 2 else (f._hB, f.RB)
                z = h(np.array([i, -i, 600.]))[0]
                t = i * 2500
                k.nis(t, h, z + .01, R)
                k.nis(t, h, z, R)
                self.assertTrue(k.add(t, h, z, R))
            return k
        expected = fuse([1, 2, 3, 4])
        late = fuse([2, 1, 4, 3])
        np.testing.assert_allclose(late.x, expected.x, atol=1e-9)
        np.testing.assert_allclose(late.P, expected.P, atol=1e-9)

    def test_reanchor_relearns_motion_after_gross_depth_error(self):
        k = dc.EKF(dc.DEFAULT_Q)
        k.reset(0, [0, 0, 250])
        k.x[3:] = 500
        k.reanchor(0, [0, 0, 2400], sp=10, sz=50)
        np.testing.assert_array_equal(k.x[3:], 0)

    def test_aim_requires_recent_stereo_at_command_time(self):
        f = dc.Fusion(self.S)
        f.ekf.reset(30000, [0, 0, 580], sp=1)
        f.mode, f.ekf.n, f.n_A = dc.TRACK, 5, 2
        f.t_a_used = f.t_b_used = f.t_meas = 30000
        self.assertIsNone(f.aim_point(35000))  # no size confirmation yet
        f.ball_size_ok = True
        self.assertIsNotNone(f.aim_point(35000))
        self.assertIsNone(f.aim_point(35000, coast_us=4000))
        for a, b in [(9000, 30000), (30000, 9000)]:
            f.t_a_used, f.t_b_used = a, b
            self.assertIsNone(f.aim_point(35000))

    def observe_ball(self, f, cam, dt, x, area=None, offset=0):
        t = 100000 + dt
        a, b = f.project(np.array([x, 0., 2000.]))
        u, v = a if cam == "A" else b
        if area is None:
            area = 220 if cam == "A" else 55
        blobs = [] if area == 0 else [(u, v + offset)]
        fr = dc.parse_dual(line(dt, t, blobs, 1, 100000, dt, 1000, area=area))
        return (f.on_a if cam == "A" else f.on_b)(fr, t + 1000)

    def test_fast_aim_stages_lead_on_accepted_exposures(self):
        f = dc.Fusion(self.S, fast_aim=True)
        # A already estimates 3 m/s while B moves its band. Use the updated A area.
        self.observe_ball(f, "A", 0, 0, area=1)
        self.observe_ball(f, "A", 10000, 30)
        self.assertIsNone(f.aim_point(112000))
        self.assertIn(("B", "track"), self.observe_ball(f, "B", 13000, 39))
        self.assertTrue(f.row["fast_start"])
        self.assertEqual(f.t_a_used, 110000)
        self.assertGreater(f.ekf.x[3], 2500)
        np.testing.assert_allclose(f.aim_point(119000), [39, 0, 2000], atol=1)
        np.testing.assert_array_equal(f.aim_point(120000), f.ekf.x[:3])
        self.assertIsNone(f.aim_point(135001))  # A expires before B

        self.observe_ball(f, "B", 14000, 42, area=0)
        self.observe_ball(f, "A", 15000, 500)
        self.assertFalse(f.row["used"])
        np.testing.assert_array_equal(f.aim_point(121000), f.ekf.x[:3])

        # Simultaneous observations refine one position. They do not give
        # two independent time steps from which to extrapolate acceleration.
        for cam in "BA":
            self.observe_ball(f, cam, 16000, 48.15)
            self.assertTrue(f.row["used"])
            x = f.ekf.x
            self.assertGreater(x[3], 2500)
            np.testing.assert_array_equal(f.aim_point(122000), x[:3] + .006 * x[3:6])
        self.observe_ball(f, "B", 19000, 58)
        x = f.ekf.x
        self.assertGreater(x[6], 0)
        np.testing.assert_allclose(f.aim_point(125000), x[:3] + .006 * x[3:6] + .5 * .006**2 * x[6:])
        np.testing.assert_array_equal(f.aim_point(125000, predict=False), x[:3])

    def test_fast_aim_requires_good_stereo(self):
        for fast, dt, area, offset in [(False, 3000, 55, 0), (True, 3000, 1, 0),
                                        (True, 3000, 55, 6), (True, 26000, 55, 0)]:
            with self.subTest(fast=fast, dt=dt, area=area, offset=offset):
                f = dc.Fusion(self.S, fast_aim=fast)
                self.observe_ball(f, "A", 0, 0)
                self.observe_ball(f, "B", dt, 0, area=area, offset=offset)
                self.assertEqual(f.mode, dc.CONFIRM)
                self.assertIsNone(f.aim_point(100000 + dt + 3000))

    def test_fast_aim_first_command_and_reacquisition(self):
        f = dc.Fusion(self.S, fast_aim=True, lost_runs=1)
        cal = galvo.Calibration.from_dict(json.loads((CAL / "galvo.json").read_text()))
        args = SimpleNamespace(range="0,10.0", max_step=0, no_aim=False,
                               no_predict=False, aim_us=dc.AIM_US, hold=.5, fixed_hold=False)
        device = Mock(x=5., y=5.)
        timer = AimLoop(args, cal, device, Mock(), None, 950, io.StringIO(), clock=lambda: 104000)
        self.observe_ball(f, "A", 0, 0)
        self.assertIsNone(timer.tick(f, True, False))
        self.observe_ball(f, "B", 3000, 0)
        p, _ = timer.tick(f, True, True)
        np.testing.assert_array_equal(p, f.ekf.x[:3])
        device.move.assert_called_once()
        self.observe_ball(f, "B", 6000, 8)
        self.assertGreater(f.aim_point(110000)[0], f.ekf.x[0])
        self.observe_ball(f, "B", 9000, 0, area=0)
        self.assertIsNone(f.aim_point(112000))
        self.observe_ball(f, "A", 12000, 90)
        self.observe_ball(f, "A", 22000, 120)
        self.observe_ball(f, "B", 25000, 129)
        self.assertGreater(f.ekf.x[3], 2500)
        np.testing.assert_array_equal(f.aim_point(130000), f.ekf.x[:3])

    def test_fast_aim_ticks_inside_batch_without_a_second_write(self):
        f = dc.Fusion(self.S)
        a, b = f.project(np.array([0., 0., 2000.]))
        batch = []
        for i, (cam, uv, area) in enumerate([("A", a, 220), ("B", b, 55), ("B", b, 55)]):
            dt = i * 3000
            fr = dc.parse_dual(line(i, 100000 + dt, [uv], 1, 100000, dt, 1000, area=area))
            fr["log"] = {}
            batch.append((cam, fr))
        timing = TimingScore(period=1500, delay_us=850, work_us=600)
        with patch("replay_dual.batches", return_value=[(107000, batch)]):
            replay("", self.S, score=AimScore(450, timing=timing), fast_aim=True)
        self.assertEqual([c[0] for c in timing.commands[1]], [107000 + 2 * 450 + 600 + 850])

    def test_ball_area_at_corrected_depth(self):
        f = dc.Fusion(self.S)
        f.ekf.reset(0, [0, 0, 2300])
        self.assertTrue(f._ball_size(180, 45))
        self.assertFalse(f._ball_size(72, 334))
        f.ekf.reset(0, [0, 0, 1270])
        self.assertFalse(f._ball_size(66, 22))
        f.ekf.reset(0, [0, 0, 580])
        self.assertTrue(f._ball_size(3200, 800))

    def test_tiny_b_diameter_does_not_commit_a_foreground_depth(self):
        # Both A blobs lie on nearly the same epipolar line. The nearer
        # one is a perfect ray match but would make B's ball only 7 mm.
        f = dc.Fusion(self.S)
        ball = np.array([120., 30., 2000.])
        near = ball * .2
        a, _ = f.project(ball)
        wrong, _ = f.project(near)
        f.ekf.reset(100000, near)
        f.mode, f.t_a_start, f.t_b_used, f.b_area = dc.TRACK, 100000, 100000, 55

        def observe(dt, blobs):
            fr = dc.parse_dual(line(dt, 100000 + dt, blobs, 1, 100000, dt, 1000, area=220))
            f.on_a(fr, 102000 + dt)

        observe(2000, [wrong])
        self.assertEqual(f.n_A, 0)
        self.assertIsNone(f.aim_point(106000))
        observe(4500, [wrong, (a[0], a[1] + 1)])
        self.assertEqual(f.n_A, 1)
        self.assertAlmostEqual(f.ekf.x[2], ball[2], delta=40)
        self.assertFalse(f.ball_size_ok)  # gross correction needs another A hit
        observe(7000, [wrong])
        self.assertFalse(f.ready())
        observe(9500, [a])
        self.assertTrue(f.ready())

    def test_loose_initial_rays_require_another_a_hit(self):
        f = dc.Fusion(self.S)
        p = np.array([0., 0., 2000.])
        a, _ = f.project(p)
        f.ekf.reset(100000, p)
        f.mode, f.t_a_start, f.t_b_used, f.b_area = dc.TRACK, 100000, 100000, 55
        for dt, offset in [(2500, 9), (5000, 0)]:
            fr = dc.parse_dual(line(dt, 100000 + dt, [(a[0], a[1] + offset)], 1,
                                    100000, dt, 1000, area=220))
            f.on_a(fr, 102000 + dt)
            self.assertTrue(f.row["used"])
            self.assertEqual(f.ball_size_ok, offset == 0)

    def test_direct_mirror_inverse_matches_ray_tracing(self):
        for roll in (-.04, 0., .01):
            g = galvo.Galvo(roll=roll)
            direct, old = MirrorAim(g), FastAim(g)
            self.assertIsNone(direct.fallback)
            for a in np.linspace(-.21, .21, 7):
                for b in np.linspace(-.18, .18, 5):
                    origin, direction = g.beam(a, b)
                    for distance in (300, 2300, 5900):
                        p = origin + distance * direction
                        angles = direct.angles_for(p)
                        np.testing.assert_allclose(angles, (a, b), atol=1e-12, rtol=0)
                        np.testing.assert_allclose(angles, old.angles_for(p), atol=1e-9, rtol=0)
            self.assertTrue(np.isnan(direct.angles_for(g.m2 - 500 * g.a1)).all())
        g = galvo.Galvo(laser_shift=(.8, 0))
        p = np.array([300., -120., 1500.])
        np.testing.assert_allclose(MirrorAim(g).angles_for(p), g.angles_for(p), atol=1e-10)

    def test_cadence_learns_only_recent_write_intervals(self):
        c = dc.AimCadence(1000.)
        for t in range(0, 90000, 2700):
            c.written(t)
        self.assertAlmostEqual(c.interval, 2700, delta=1)
        c.written(c.last + 5500)
        self.assertLessEqual(c.interval, 2900)  # clip the sample at 3.5 ms
        for _ in range(30):
            c.written(c.last + 1000)
        self.assertAlmostEqual(c.interval, 1000, delta=1)
        c.written(c.last + 3000)
        c.written(c.last + 20000)
        self.assertEqual(c.interval, 1000.)

    def test_adaptive_hold_uses_completions_and_expires_at_predicted_time(self):
        f = dc.Fusion(self.S)
        f.ekf.reset(100000, [0, 0, 2100], sp=1, velocity=[4800, 0, 0])
        f.mode, f.ekf.n, f.n_A, f.ball_size_ok = dc.TRACK, 5, 2, True
        f.t_a_used = f.t_b_used = f.t_meas = 100000
        cal = galvo.Calibration.from_dict(json.loads((CAL / "galvo.json").read_text()))
        for fixed in (True, False):
            args = SimpleNamespace(range="0,10", max_step=0, no_aim=False,
                                   no_predict=False, aim_us=1000., hold=.5, fixed_hold=fixed)
            device = Mock(x=5., y=5.)
            now = 104000
            def move(x, y):
                nonlocal now
                now += 200 if device.move.call_count == 1 else 600
            device.move.side_effect = move
            timer = AimLoop(args, cal, device, Mock(), None, 900, io.StringIO(), clock=lambda: now)
            timer.tick(f, True, True)
            now = 106000
            timer.tick(f, True, True)
            # 2400 us between completions, although the starts were 2000 us apart.
            self.assertEqual(timer.cadence.interval, 1000 if fixed else 1350)
            self.assertEqual(timer.due, 107000)
            now = 107000
            hold = 500 if fixed else 675
            expected = f.ekf.at(now + timer.work_us + 900 + hold)[0]
            p, _ = timer.tick(f, False, False)
            np.testing.assert_allclose(p, expected)
            # Only the fixed hold still fits inside the freshness window.
            now = 125000 - timer.work_us - 900 - 550
            self.assertEqual(timer.tick(f, True, True) is not None, fixed)
            timer.stop()
            self.assertEqual(timer.cadence.interval, 1000.)
            self.assertIsNone(timer.cadence.last)

    def test_timer_predicts_between_frames_and_expires(self):
        f = dc.Fusion(self.S)
        f.ekf.reset(100000, [0, 0, 2100], sp=1, velocity=[4800, 0, 0])
        f.mode, f.ekf.n, f.n_A, f.ball_size_ok = dc.TRACK, 5, 2, True
        f.t_a_used = f.t_b_used = f.t_meas = 100000
        cal = galvo.Calibration.from_dict(json.loads((CAL / "galvo.json").read_text()))
        args = SimpleNamespace(range="0,10.0", max_step=0, no_aim=False,
                               no_predict=False, aim_us=dc.AIM_US, hold=.5, fixed_hold=False)
        device, laser, moves = Mock(x=5., y=5.), Mock(), io.StringIO()
        now = 104000
        timer = AimLoop(args, cal, device, laser, None, 950, moves, clock=lambda: now)
        first, _ = timer.tick(f, True, True)
        self.assertAlmostEqual(timer.timeout(), dc.AIM_US / 1e6)
        self.assertIsNone(timer.tick(f, True, True))  # no extra write
        stream = SimpleNamespace(fd=4, sfd=-1, sock=Mock(), clock=f.clock)
        stream.batches = lambda timer: DualStream.batches(stream, timer)
        with patch("follow3d_dual.select.select", return_value=([], [], [])) as wait:
            cam, fr, _, end = next(DualStream.tracking_events(stream, timer))
            self.assertEqual((cam, fr, end), (None, None, True))
            self.assertAlmostEqual(wait.call_args[0][-1], dc.AIM_US / 1e6)
        now += dc.AIM_US
        second, _ = timer.tick(f, False, False)
        self.assertGreater(second[0], first[0])
        self.assertEqual(f.ekf.t, 100000)
        self.assertEqual(timer.between, 1)
        self.assertEqual(moves.getvalue().splitlines()[1].split("\t")[4], "1")
        now += 7000
        timer.tick(f, False, False)
        self.assertIsNone(timer.tick(f, False, False))  # no catch-up burst
        now = 124000
        self.assertIsNone(timer.tick(f, False, False))
        self.assertFalse(timer.armed)
        laser.set.assert_called_with(False)
        self.assertEqual(device.move.call_count, 3)
        f.t_a_used = f.t_b_used = f.t_meas = now
        args.no_aim = True
        self.assertIsNone(timer.tick(f, True, True))
        self.assertEqual(device.move.call_count, 3)

    def test_coverage_keeps_missed_starts_and_excludes_long_brackets(self):
        cal = galvo.Calibration.from_dict(json.loads((CAL / "galvo.json").read_text()))
        score = Coverage(self.S, cal)
        p = np.array([0., 0., 2000.])
        a, b = score.model.project(p)
        for t in (0, 3000, 6000, 18000, 21000):
            score.observe("B", t, dict(cands=[(*b, 55)], tu=-1, tv=-1))
        for t in (1500, 4500, 11000, 19500):
            score.observe("A", t, dict(cands=[(*a, 220)], tu=-1, tv=-1))
        np.testing.assert_array_equal(score.errors(), [np.inf] * 3)
        score.command(4500, p)
        np.testing.assert_allclose(score.errors(), [np.inf, 0., np.inf], atol=.01)

    def test_bounce_requires_reversal_and_stereo(self):
        for distractor in (True, False):
            f = dc.Fusion(self.S)
            origin = np.array([-350., 0., 2200.])
            f.ekf.reset(100000, origin, sp=.5, sv=5, velocity=[-7000., 0., 0.])
            f.mode, f.n_A, f.n_B, f.ball_size_ok = dc.TRACK, 8, 9, True
            f.t_a_used = f.t_b_used = f.t_meas = 100000
            f.clock.add_local(dict(ts=100000, edge=100000, since=0))
            for i in (1, 2):
                t = 100000 + i * 3333
                a, b = f.project(origin + np.array([i * 16., 0., 0.]))
                f.a_ref = (t, a[0], a[1] + (60 if distractor else 0))
                fr = dc.parse_dual(line(i, t, [b], 1, 100000, t - 100000, 1000,
                                        tu=b[0], tv=b[1], area=50))
                f.on_b(fr, t + 4000)
                if i == 1 or distractor:
                    self.assertLess(f.ekf.x[3], 0)
            if not distractor:
                self.assertEqual(f.stats["bounces"], 1)
                self.assertAlmostEqual(f.ekf.x[3], 4800, delta=200)
                self.assertTrue(f.ready())

    @unittest.skipUnless(shutil.which("cc"), "C compiler needed for detector replay")
    def test_long_exposure_streaks(self):
        # Below the 80% streak threshold but above the normal dark threshold.
        # The short exposure, a thin edge and an existing core stay unchanged.
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "det3_snap"
            source = Path(__file__).with_name("det3_snap.c")
            subprocess.run(["cc", "-O2", str(source), "-lm", "-o", str(exe)], check=True)
            snap = Path(tmp) / "test.snap"
            bg = np.full((800, 1280), 100, np.uint8)
            with snap.open("wb") as f:
                f.write(HDR.pack(b"ASN1", 1, 1280, 0, 800, 0, 0, 0, 0))
                f.write(bg.tobytes())
                for i, (expo, value) in enumerate([(9754, 62), (1000, 62), (9754, 25), (3100, 62)], 1):
                    frame = bg.copy()
                    frame[300:314, 600:626] = value
                    frame[100:104, 800:850] = 62
                    frame[400:412, 100:112] = 25
                    raw = line(i, 10000 * i, [], 1, 1, 1, expo, cmode=1, h=800).encode()
                    f.write(HDR.pack(b"ASN1", 0, 1280, 0, 800, i, 10000 * i, len(raw), 0))
                    f.write(raw)
                    f.write(frame.tobytes())
            result = subprocess.run([str(exe), "-s", str(snap)], capture_output=True, text=True, check=True)
            self.assertEqual([row.split()[1:3] for row in result.stdout.splitlines()],
                             [["1", "2"], ["1", "1"], ["2", "2"], ["1", "2"]])

    def test_throw_moves_during_stereo_confirmation(self):
        # The slow A frames are already 19 ms old on receipt. By the
        # second B hit the ball has moved about a whole stereo baseline.
        for direction in (-1, 1):
            f = dc.Fusion(self.S, b_period_us=3333)
            def point(dt):
                return np.array([direction * (dt * .0055 - 150), dt * .001, 2100.])
            for n, dt in enumerate((0, 10000)):
                a, _ = f.project(point(dt))
                ts = 100000 + dt + 4377
                fr = dc.parse_dual(line(n, ts, [a], 1, 100000, ts - 100000, 9754, cmode=1, h=800))
                out = f.on_a(fr, 119000 + dt)
                self.assertTrue(any(cam == "B" and msg.startswith("line ") for cam, msg in out))
                self.assertEqual(f.mode, dc.CONFIRM)
                self.assertIsNone(f.aim_point(ts + 20000))
            self.assertTrue(any(cam == "A" and msg.startswith("pred ") for cam, msg in out))
            for n, dt in enumerate((27000, 30333)):
                _, b = f.project(point(dt))
                fr = dc.parse_dual(line(n, 100000 + dt, [b], 1, 100000, dt, 1000))
                f.on_b(fr, 104000 + dt)
                if n == 0:
                    self.assertEqual(f.mode, dc.CONFIRM)
            self.assertEqual(f.mode, dc.TRACK)
            self.assertAlmostEqual(f.ekf.x[2], 2100, delta=40)
            self.assertAlmostEqual(f.ekf.x[3], direction * 5500, delta=300)
            self.assertFalse(f.ready())  # still needs a fresh A depth anchor

    def test_dual_full_frame_exposure(self):
        self.assertEqual(acam_exposure([]), ["-E", "3100", "-j", "200"])
        for opts in (["-j", "64"], ["-E9750"], ["-P", "file"]):
            self.assertEqual(acam_exposure(opts), [])

    def test_in_flight_frame_anchors_fast_throw(self):
        # At confirmation the next A exposure is already 10 ms old.
        # Require that independent observation even with two good B hits.
        for expo, speed in [(9754, 10500), (3100, 13300)]:
            f = dc.Fusion(self.S, b_period_us=3333)
            def observation(cam, dt, index, offset=0):
                p = np.array([400 - speed * dt / 1e6, 40., 2100.])
                a, b = f.project(p)
                ts = 100000 + dt + (dc.expo_shift(expo) if cam == "A" else 0)
                uv = (a[0] + offset, a[1]) if cam == "A" else b
                return dc.parse_dual(line(index, ts, [uv], 1, 100000, ts - 100000,
                                          expo if cam == "A" else 1000, cmode=int(cam == "A"),
                                          h=800 if cam == "A" else 400, area=230 if cam == "A" else 52))
            for n, dt in enumerate((0, 10000)):
                f.on_a(observation("A", dt, n), 119000 + dt)
            for n, dt in enumerate((27000, 30333)):
                f.on_b(observation("B", dt, n), 104000 + dt)
            self.assertEqual(f.mode, dc.TRACK)
            self.assertFalse(f.ready())
            f.on_a(observation("A", 10000, 1), 135000)
            self.assertFalse(f.ready())
            f.on_a(observation("A", 19000, 2, 30), 138000)
            self.assertFalse(f.ready())
            f.on_a(observation("A", 20000, 3), 139000)
            self.assertTrue(f.ready())
            self.assertEqual(f.ekf.t, 130333)
            self.assertEqual(f.t_a_used, 120000)
            # Measure transverse error at the ball. Depth error along
            # the viewing ray does not translate directly into aim error.
            true = np.array([400 - speed * .041, 40., 2100.])
            ray = true / np.linalg.norm(true)
            miss = np.linalg.norm(np.cross(ray, f.aim_point(141000) - true))
            self.assertLess(miss, 10.)  # half the ball radius, in mm
            self.assertIsNone(f.aim_point(146000))

    def test_rebound_with_late_a_needs_continuous_b_path(self):
        for bad_path in (True, False):
            f = dc.Fusion(self.S, b_period_us=3333, lost_runs=20)
            start = np.array([-400., 0., 2300.])
            f.ekf.reset(100000, start, sp=.5, sv=5, velocity=[-8000., 0., 0.])
            f.mode, f.n_A, f.n_B, f.ball_size_ok = dc.TRACK, 8, 9, True
            f.t_a_used = f.t_b_used = f.t_meas = 100000
            f.clock.add_local(dict(ts=100000, edge=100000, since=0))
            for i in range(1, 9):
                t = 100000 + i * 3333
                a, b = f.project(start + np.array([17 * i, 0., 0.]))
                if i == 2:
                    delayed = (t, *a)
                if i == 5 and bad_path:
                    b = b[0], b[1] + 5
                if i == 8:
                    f.a_ref = delayed
                fr = dc.parse_dual(line(i, t, [b], 1, 100000, t - 100000, 1000,
                                        tu=b[0], tv=b[1], area=50))
                f.on_b(fr, t + 3000)
            self.assertEqual(f.stats.get("bounces", 0), int(not bad_path))
            if not bad_path:
                self.assertAlmostEqual(f.ekf.x[3], 5100, delta=200)

    def test_distant_distractor_does_not_move_or_extend_candidate(self):
        f = dc.Fusion(self.S)
        for n, u in enumerate((500, 700)):
            dt = n * 10000
            fr = dc.parse_dual(line(n, 100000 + dt, [(u, 300)], 1, 100000, dt, 1000, cmode=1, h=800))
            f.on_a(fr, 119000 + dt)
        self.assertEqual(f.cand, (500, 300, 100000, 169000))
        self.assertEqual(f.cand_vel, (0., 0.))
        fr = dc.parse_dual(line(10, 170000, [], 1, 100000, 70000, 1000))
        f.on_b(fr, 174000)
        self.assertEqual(f.mode, dc.ACQUIRE)

    def test_one_wrong_blob_cannot_replace_a_settled_track(self):
        f = dc.Fusion(self.S)
        p = np.array([-50., 0., 580.])
        f.ekf.reset(100000, p, sp=.1, sv=10, sa=100)
        f.mode = dc.TRACK
        f.clock.add_local(dict(ts=100000, edge=100000, since=0))
        # A spurious B candidate along the right epipolar line, 15% nearer.
        a, _ = f.project(p)
        other = f.tvec + .85 * (p - f.tvec)
        _, b = f.project(other)
        for n in (1, 2):
            t = 100000 + n * 3000
            f.a_ref = (t, *a)
            fr = dc.parse_dual(line(n, t, [b], 1, 100000, t - 100000, 1000))
            f.on_b(fr, t)
            self.assertEqual(f.row["used"], n - 1)
            if n == 1:
                np.testing.assert_allclose(f.ekf.x[:3], p)
        self.assertEqual(f.stats["b_reanchor"], 1)

    def test_small_reversal_and_stationary_command(self):
        cal = galvo.Calibration.from_dict(json.loads((CAL / "galvo.json").read_text()))
        angle = cal.angles(5, 5)
        side = [1., 1.]
        current = cal.codes(*angle, side)
        target = cal.angles(5, 4.999)
        cmd, side = dc.tracking_codes(cal, target, current, side)
        self.assertLess(abs(cmd[1] - current[1]), .002)
        repeat, _ = dc.tracking_codes(cal, target, cmd, side)
        np.testing.assert_allclose(repeat, cmd)
        large, side = dc.tracking_codes(cal, cal.angles(5, 4), cmd, side)
        self.assertEqual(side[1], -1)
        np.testing.assert_allclose(large, cal.codes(*cal.angles(5, 4), [1, -1]))


class _Tty(io.StringIO):
    def isatty(self):
        return True


class ConsoleTests(unittest.TestCase):
    def test_status_line_rewrites_itself_and_say_keeps_it(self):
        term = _Tty()
        with tempfile.TemporaryDirectory() as d:
            con = Console(f"{d}/c.log", term=term, take_stderr=False)
            con.status("acquire  dac 5.00 5.00", now=0)
            con.status("acquire  dac 5.10 5.00", now=0.2)
            con.say("TRACKING")
            con.log("only in the file")
            con.close()
            log = Path(d, "c.log").read_text()
        out = term.getvalue()
        self.assertEqual(out.count("\n"), 1)                       # one permanent line: the say()
        self.assertIn("\r\x1b[Kacquire  dac 5.10 5.00", out)
        self.assertTrue(out.endswith("acquire  dac 5.10 5.00\r\x1b[K"))   # redrawn after the say, cleared at close
        self.assertNotIn("only in the file", out)
        self.assertIn("only in the file", log)
        self.assertIn("acquire  dac 5.00", log)                    # status into the file every 0.5 s
        self.assertNotIn("5.10", log)

    def test_notice_is_rate_limited_and_counts_repeats(self):
        term = io.StringIO()
        con = Console(None, term=term, take_stderr=False)
        for t in (0, 0.5, 1.0, 2.5):
            con.notice("clamp", "aim held", now=t)
        lines = term.getvalue().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertIn("[2 more since the last notice]", lines[1])

    def test_stderr_goes_to_the_file_only(self):
        term = io.StringIO()
        with tempfile.TemporaryDirectory() as d:
            before = sys.stderr
            con = Console(f"{d}/c.log", term=term)
            print("recal: details", file=sys.stderr)
            con.close()
            self.assertIs(sys.stderr, before)
            self.assertIn("recal: details", Path(d, "c.log").read_text())
        self.assertEqual(term.getvalue(), "")


class TrackReportTests(unittest.TestCase):
    def fusion(self, mode, used=1, ready=True, v=(3000.0, 0, 4000.0), p=(0, 0, 2000.0), event=""):
        F = SimpleNamespace(mode=mode, row=dict(used=used, event=event), ekf=SimpleNamespace(n=5, x=np.r_[p, v, 0, 0, 0]))
        F.ready = lambda: ready
        return F

    def test_reports_speed_of_a_long_track_only(self):
        r = TrackReport(min_ms=150)
        for i in range(30):                                       # 0.29 s at 10 ms
            self.assertIsNone(r.update(self.fusion(dc.TRACK), i * 10_000))
        msg = r.update(self.fusion(dc.ACQUIRE), 300_000)
        self.assertIn("ball tracked 0.29 s: speed 5.0 m/s", msg)
        for i in range(5):                                        # 40 ms: not reported
            r.update(self.fusion(dc.TRACK), 400_000 + i * 10_000)
        self.assertIsNone(r.update(self.fusion(dc.ACQUIRE), 500_000))
        self.assertEqual((r.n_tracks, r.n_reported), (2, 1))

    def test_unsettled_samples_do_not_count(self):
        r = TrackReport(min_ms=150)
        for i in range(30):
            r.update(self.fusion(dc.TRACK, ready=False), i * 10_000)
        self.assertIsNone(r.update(self.fusion(dc.ACQUIRE), 300_000))


if __name__ == "__main__":
    unittest.main()
