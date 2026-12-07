import json
from math import pi
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from control import Controller, Follow, Pose, distance
from walker import SimpleWalk
from wave_sim import advance

SETTINGS = json.loads((Path(__file__).resolve().parents[1] / "settings.json").read_text())


class ControlTests(unittest.TestCase):
    def make_controller(self, mode="floor"):
        return Controller(SETTINGS, 4.0, 3.0, mode)

    def test_wave_starts_one_trip(self):
        c = self.make_controller()

        self.assertTrue(c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0))
        self.assertFalse(c.start(Pose(0.6, 1.5, 0), (2.5, 1.0), 0.01))
        self.assertEqual(c.target, (2.8, 1.5))

    def test_stop_when_marker_is_lost(self):
        c = self.make_controller()
        c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0)

        self.assertEqual(c.update(None, (2.8, 1.5), 0.1), (0, 0))
        self.assertFalse(c.active)

    def test_stop_when_person_is_lost(self):
        c = self.make_controller()
        c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0)

        self.assertEqual(c.update(Pose(0.6, 1.5, 0), None, 0.1), (0, 0))
        self.assertFalse(c.active)

    def test_stop_when_person_moves(self):
        c = self.make_controller()
        c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0)

        self.assertEqual(c.update(Pose(0.6, 1.5, 0), (3.1, 1.5), 0.1), (0, 0))
        self.assertFalse(c.active)

    def test_stop_at_edge(self):
        c = self.make_controller()
        c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0)

        self.assertEqual(c.update(Pose(0.1, 1.5, 0), (2.8, 1.5), 0.1), (0, 0))
        self.assertIn("boundary", c.reason)

    def test_stale_updates_stop(self):
        c = self.make_controller()
        c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0)

        self.assertEqual(c.update(Pose(0.6, 1.5, 0), (2.8, 1.5), 0.4), (0, 0))
        self.assertFalse(c.active)

    def test_slow_motion_counts_toward_travel_limit(self):
        s = dict(SETTINGS, max_travel_m=0.20)
        c = Controller(s, 4, 3)
        self.assertTrue(c.start(Pose(1.2, 1.2, 0), (2.2, 1.2), 0))

        for i in range(1, 70):
            c.update(Pose(1.2, 1.2 + i * 0.005, 0), (2.2, 1.2), i * 0.05)
            if not c.active:
                break

        self.assertIn("travel limit", c.reason)

    def test_trip_time_limit_stops(self):
        s = dict(SETTINGS, max_trip_seconds=1.0)
        c = Controller(s, 4, 3)
        self.assertTrue(c.start(Pose(0.7, 1.5, 0), (2.8, 1.5), 0))

        for i in range(1, 15):
            c.update(Pose(0.7 + i * 0.003, 1.5, 0), (2.8, 1.5), i * 0.1)
            if not c.active:
                break

        self.assertIn("time limit", c.reason)

    def test_stop_on_position_jump(self):
        c = self.make_controller()
        c.start(Pose(0.6, 1.5, 0), (2.8, 1.5), 0)

        c.update(Pose(1.6, 1.5, 0), (2.8, 1.5), 0.1)
        self.assertIn("jump", c.reason)

    def test_nan_is_rejected(self):
        c = self.make_controller()
        self.assertFalse(c.start(Pose(float("nan"), 1.5, 0), (2.8, 1.5), 0))

    def test_nearby_person_does_not_start(self):
        c = self.make_controller()
        self.assertFalse(c.start(Pose(1.5, 1.5, 0), (2.0, 1.5), 0))

    def test_motionless_robot_stops(self):
        c = self.make_controller()
        p = Pose(0.6, 1.5, 0)
        person = (2.8, 1.5)
        c.start(p, person, 0)

        for i in range(1, 40):
            c.update(p, person, i * 0.1)
            if not c.active:
                break

        self.assertIn("no measured motion", c.reason)

    def test_approach_from_different_angles(self):
        for heading in [0, 0.7, -0.7, pi]:
            with self.subTest(heading=heading):
                c = self.make_controller()
                p = Pose(0.7, 1.5, heading)
                target = (2.8, 1.5)
                self.assertTrue(c.start(p, target, 0))

                for i in range(1, 4501):
                    left, right = c.update(p, target, i * 0.01)
                    limit = max(SETTINGS["maximum_pwm"], SETTINGS["turn_pwm"])
                    self.assertTrue(0 <= left <= limit and 0 <= right <= limit)
                    if not c.active:
                        break
                    p = advance(p, left, right, 0.01)

                self.assertTrue(c.reason.startswith("ARRIVED"), c.reason)
                self.assertLessEqual(distance(p.xy, target), SETTINGS["stop_distance_m"] + 0.04)
                self.assertGreater(distance(p.xy, target), SETTINGS["stop_distance_m"] - 0.03)

    def test_turns_around_for_a_second_person(self):
        c = self.make_controller()
        p, now = Pose(0.7, 1.5, 0), 0.0

        def walk(pose, target, now):
            self.assertTrue(c.start(pose, target, now), c.reason)
            first = None
            for _ in range(5000):
                now += 0.01
                command = c.update(pose, target, now)
                first = first or command
                if not c.active:
                    break
                pose = advance(pose, *command, 0.01)
            self.assertTrue(c.reason.startswith("ARRIVED"), c.reason)
            self.assertLessEqual(distance(pose.xy, target), SETTINGS["stop_distance_m"] + 0.04)
            return pose, now, first

        p, now, _ = walk(p, (2.8, 1.5), now)
        # second person is behind the robot so it has to turn first
        p, now, first = walk(p, (0.6, 1.0), now + 1.0)
        self.assertIn(0, first)
        self.assertGreater(abs(p.heading), pi / 2)

    def test_simple_mode_walks_then_turns_around(self):
        moves = SimpleWalk(100, 90, 4.0, 3.0)
        self.assertTrue(moves.wave(0.0))
        self.assertFalse(moves.wave(1.0))
        self.assertEqual(moves.update(1.0), ("Walking ahead", 100, 100))
        self.assertIsNone(moves.update(4.0))

        # second wave turns around first and then walks back
        self.assertTrue(moves.wave(10.0))
        self.assertEqual(moves.update(12.9), ("Turning around", 90, -90))
        self.assertEqual(moves.update(13.0), ("Walking ahead", 100, 100))
        self.assertIsNone(moves.update(17.0))

        self.assertTrue(moves.turn(20.0))
        moves.stop()
        self.assertIsNone(moves.update(20.1))

    def test_simple_mode_turns_in_pieces(self):
        # 3 s of turning split in 3 with 1 s walks in between, then the long walk
        moves = SimpleWalk(200, 180, 8.0, 3.0, 3, 1.0)
        moves.wave(0.0)
        self.assertIsNone(moves.update(8.0))

        moves.wave(10.0)
        steps = [moves.update(10.0 + t) for t in (0.5, 1.5, 2.5, 3.5, 4.5, 12.9)]
        self.assertEqual(
            [s[0] for s in steps],
            ["Turning around", "Walking a bit", "Turning around", "Walking a bit", "Turning around", "Walking ahead"],
        )
        self.assertEqual(steps[0][1:], (180, -180))
        self.assertEqual(steps[1][1:], (200, 200))
        self.assertIsNone(moves.update(23.0))

        # T only does the turn pieces
        self.assertTrue(moves.turn(30.0))
        self.assertEqual(moves.update(33.5)[0], "Walking a bit")
        self.assertIsNone(moves.update(35.0))

    def test_follow_turns_the_right_way_and_stops(self):
        f = Follow(200, 180, 0.8, 30)
        self.assertFalse(f.start(None, 0))
        self.assertFalse(f.start((0.0, 0.6), 0))
        self.assertTrue(f.start((-1.0, 0.5), 0))

        # person on the left means left side backwards and right side forwards
        self.assertEqual(f.update((-1.0, 0.5), 0.1), (-180, 180))
        self.assertEqual(f.update((1.0, 0.5), 0.2), (180, -180))
        self.assertEqual(f.update((0.0, 2.0), 0.3), (200, 200))
        self.assertEqual(f.update((0.0, 0.75), 0.4), (0, 0))
        self.assertIn("ARRIVED", f.reason)

    def test_follow_safety_stops(self):
        f = Follow(200, 180, 0.8, 30)
        f.start((0.0, 2.0), 0)
        # a short gap waits, a long one stops
        self.assertEqual(f.update(None, 0.3), (0, 0))
        self.assertTrue(f.active)
        f.update(None, 0.9)
        self.assertIn("lost", f.reason)

        f.start((0.0, 2.0), 1.0)
        for i in range(1, 40):
            f.update((0.0, 2.0), 1.0 + i * 0.1)
        self.assertIn("no measured motion", f.reason)

        f = Follow(200, 180, 0.8, 5)
        f.start((0.0, 3.0), 0)
        for i in range(1, 70):
            f.update((0.0, 3.0 - i * 0.03), i * 0.1)
        self.assertIn("time limit", f.reason)

    def test_table_trip_stays_inside(self):
        c = Controller(SETTINGS, 2.0, 1.2, "table")
        p = Pose(0.5, 0.6, 0)
        goal = (1.5, 0.6)
        self.assertTrue(c.start(p, goal, 0))

        for i in range(1, 4501):
            left, right = c.update(p, goal, i * 0.01)
            self.assertTrue(c.inside(p.xy, SETTINGS["robot_radius_m"]))
            if not c.active:
                break
            p = advance(p, left, right, 0.01)

        self.assertIn("ARRIVED", c.reason)
        self.assertLess(distance(p.xy, goal), 0.09)

    def test_table_edge_destination_is_rejected(self):
        c = Controller(SETTINGS, 2.0, 1.2, "table")
        self.assertFalse(c.start(Pose(0.5, 0.6, 0), (1.99, 0.6), 0))


if __name__ == "__main__":
    unittest.main()
