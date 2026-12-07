from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibrate import check_clearance
from tracking import (
    MarkerTracker,
    StationaryPeople,
    camera_matrix,
    feet_position,
    fit_plane,
    floor_target,
    map_points,
    matches_wrist,
    nearest,
    waving_person,
)
from walker import ROOT, load_settings
from control import Controller, Follow, Pose
from wave_sim import advance


def laptop_camera(height=1.0, tilt_deg=22.0):
    # laptop on a table looking down at the floor, camera axes are x right, y down, z forward
    t = np.radians(tilt_deg)
    rotation = np.array([[1, 0, 0], [0, -np.sin(t), -np.cos(t)], [0, np.cos(t), -np.sin(t)]])
    return rotation, np.array([0.0, 0.0, height])


def project(k, rotation, eye, point):
    p = rotation @ (np.asarray(point, float) - eye)
    return (k @ (p / p[2]))[:2]


def marker_corners(pose, height, side=0.12):
    forward = np.array([np.cos(pose.heading), np.sin(pose.heading)])
    right = np.array([np.sin(pose.heading), -np.cos(pose.heading)])
    half = side / 2
    local = [(-half, half), (half, half), (half, -half), (-half, -half)]
    return [np.r_[np.array(pose.xy) + x * right + y * forward, height] for x, y in local]


class TrackingTests(unittest.TestCase):
    def test_table_clearance_at_edges(self):
        settings = load_settings(ROOT / "settings.json")
        settings["robot_radius_m"] = check_clearance(0.42, 2, 1.2)
        controller = Controller(settings, 2, 1.2, "table")
        pose = Pose(0.55, 0.60, 0)

        self.assertFalse(controller.start(pose, (1.75, 0.60), 0.0))
        self.assertTrue(controller.start(pose, (1.50, 0.60), 0.0))
        self.assertEqual(controller.update(Pose(0.39, 0.60, 0), (1.50, 0.60), 0.02), (0, 0))
        self.assertEqual(controller.reason, "STOP: area boundary")

        with self.assertRaisesRegex(ValueError, "all four table edges"):
            check_clearance(0.60, 2, 1.2)

    def test_map_matches_measured_points(self):
        world = np.array([[0, 0], [2, 0], [2, 1], [0, 1], [0.5, 0.5], [1.5, 0.5]], float)
       
        h = np.array([[200, 20, 100], [10, -180, 400], [0.02, 0.01, 1]], float)
      
        pixels = map_points(world, h)
        fit = fit_plane(pixels, world, 0.02)

        np.testing.assert_allclose(map_points(pixels, fit["matrix"]), world, atol=1e-5)

    def test_bad_check_points_are_rejected(self):
        world = np.array([[0, 0], [2, 0], [2, 1], [0, 1], [0.5, 0.5], [1.5, 0.5]], float)
        pixels = world * 200 + 100
        pixels[-1] += 100

        with self.assertRaisesRegex(ValueError, "check error"):
            fit_plane(pixels, world, 0.02)

    def test_crossed_corners_are_rejected(self):
        world = np.array([[0, 0], [2, 0], [2, 1], [0, 1], [0.5, 0.5], [1.5, 0.5]], float)
        pixels = world * 200 + 100
        pixels[[1, 2]] = pixels[[2, 1]]

        with self.assertRaises(ValueError):
            fit_plane(pixels, world, 0.02)

    def test_marker_detection_and_heading(self):
        settings = load_settings(ROOT / "settings.json")
      
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, 7, 240)
       
        frame = np.full((500, 600), 255, np.uint8)
       
        frame[150:390, 180:420] = marker
        config = {"robot": {"matrix": [[0.0005, 0, 0], [0, -0.0005, 1], [0, 0, 1]]}}
      
        p, _ = MarkerTracker(settings, config).detect(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR))

        self.assertIsNotNone(p)
        self.assertAlmostEqual(p.x, 0.15, delta=0.002)
        self.assertAlmostEqual(p.y, 0.865, delta=0.002)
        self.assertAlmostEqual(p.heading, np.pi / 2, delta=0.03)

    def test_no_pose_without_marker(self):
        settings = load_settings(ROOT / "settings.json")
        tracker = MarkerTracker(settings, {"robot": {"matrix": np.eye(3).tolist()}})
        self.assertIsNone(tracker.detect(np.full((400, 400, 3), 255, np.uint8))[0])

    def test_low_confidence_feet_are_rejected(self):
        landmarks = [SimpleNamespace(x=0.5, y=0.5, visibility=0.1) for _ in range(33)]
        self.assertIsNone(feet_position(landmarks, 100, 100, np.eye(3)))

    def test_hand_must_match_person_wrist(self):
        pose = [SimpleNamespace(x=0.5, y=0.5, visibility=1.0) for _ in range(33)]
        hand = np.array([0.9 * 640, 0.1 * 480])
        self.assertFalse(matches_wrist(hand, pose, 640, 480))

        hand = np.array([0.5 * 640, 0.5 * 480])
        self.assertTrue(matches_wrist(hand, pose, 640, 480))

    def test_wave_picks_the_person_whose_wrist_it_is(self):
        def body(x):
            return [SimpleNamespace(x=x, y=0.5, visibility=1.0) for _ in range(33)]

        bodies = [body(0.2), body(0.7)]
        hand = SimpleNamespace(wrist=np.array([0.7 * 640, 0.5 * 480]))
        self.assertEqual(waving_person(hand, bodies, 640, 480), 1)
        self.assertIsNone(waving_person(None, bodies, 640, 480))
        # hand isn't on anyone's wrist
        hand.wrist = np.array([0.45 * 640, 0.1 * 480])
        self.assertIsNone(waving_person(hand, bodies, 640, 480))

    def test_follows_the_person_nearest_the_trip_target(self):
        self.assertEqual(nearest([(1.0, 1.0), None, (3.0, 1.0)], (2.8, 1.2)), 2)
        self.assertIsNone(nearest([None], (2.8, 1.2)))
        self.assertIsNone(nearest([(1.0, 1.0)], None))

    def test_each_person_has_their_own_stand_still_check(self):
        people = StationaryPeople()
        for i in range(12):
            # person 1 stands still and person 2 walks past
            ready = people.update([(1.0, 1.0), (2.0 + 0.04 * i, 1.0)], i * 0.06)
        self.assertEqual(ready, [True, False])

        # people can come back in a different order
        self.assertEqual(people.update([(2.5, 1.0), (1.0, 1.0)], 0.75), [False, True])
        self.assertEqual(people.update([None, (1.0, 1.0)], 0.81), [False, True])

    def test_floor_target_without_calibration(self):
        k = camera_matrix(1280, 720, 70)
        rotation, eye = laptop_camera()
        feet = np.array([1.0, 3.2])
        for heading in (0.6, 2.5, -1.2):
            pose = Pose(0.3, 1.8, heading)
            pixels = np.array([project(k, rotation, eye, c) for c in marker_corners(pose, 0.3)])
            right, forward = floor_target(pixels, project(k, rotation, eye, np.r_[feet, 0]), 0.12, 0.3, k)

            d = feet - pose.xy
            self.assertAlmostEqual(right, d @ [np.sin(heading), -np.cos(heading)], delta=0.03)
            self.assertAlmostEqual(forward, d @ [np.cos(heading), np.sin(heading)], delta=0.03)

    def test_follow_goes_to_one_person_then_turns_around_for_the_other(self):
        settings = load_settings(ROOT / "settings.json")
        k = camera_matrix(1280, 720, 70)
        rotation, eye = laptop_camera()
        tracker = MarkerTracker(settings, None)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, 7, 256)
        source = np.array([[0, 0], [255, 0], [255, 255], [0, 255]], np.float32)
        follower = Follow(120, 110, 0.8, 30)
        pose, now = Pose(0.0, 1.5, 0.0), 0.0

        # person A is to the right, then person B is behind the robot on the left
        for feet in (np.array([1.2, 1.7]), np.array([-1.1, 1.9])):
            started = False
            for _ in range(1200):
                corners = np.array([project(k, rotation, eye, c) for c in marker_corners(pose, 0.3)], np.float32)
                frame = cv2.warpPerspective(
                    marker, cv2.getPerspectiveTransform(source, corners), (1280, 720), borderValue=255
                )
                pixels = tracker.find(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR), min_side=14)
                self.assertIsNotNone(pixels)
                target = floor_target(pixels, project(k, rotation, eye, np.r_[feet, 0]), 0.12, 0.3, k)

                if not started:
                    self.assertTrue(follower.start(target, now), follower.reason)
                    started = True
                    continue
                now += 0.05
                left, right = follower.update(target, now)
                if not follower.active:
                    break
                pose = advance(pose, left, right, 0.05)

            self.assertTrue(follower.reason.startswith("ARRIVED"), follower.reason)
            self.assertAlmostEqual(np.hypot(*(feet - pose.xy)), 0.8, delta=0.15)
            now += 1.0

    def test_walker_reaches_goal_using_marker(self):
        settings = load_settings(ROOT / "settings.json")
        image_from_world = np.array([[300, 0, 60], [0, -300, 1000], [0, 0, 1]], float)
      
        config = {"robot": {"matrix": np.linalg.inv(image_from_world).tolist()}}
        tracker = MarkerTracker(settings, config)
        # dict
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, 7, 256)
        source = np.array([[0, 0], [255, 0], [255, 255], [0, 255]], np.float32)

        # I'm pointing the markers top edge toward the front of the robot!!
        local = np.array([[0.06, 0.06], [0.06, -0.06], [-0.06, -0.06], [-0.06, 0.06]])
        pose = Pose(0.7, 1.5, 0.4)
        target = (2.8, 1.5)
        c = Controller(settings, 4, 3)

        for i in range(900):
            angle = pose.heading
            rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
           
            corners = map_points(local @ rotation.T + pose.xy, image_from_world).astype(np.float32)
            
            homography = cv2.getPerspectiveTransform(source, corners)
           
            frame = cv2.warpPerspective(marker, homography, (1350, 1060), borderValue=255)
            measured, _ = tracker.detect(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR))
            self.assertIsNotNone(measured)

            if i == 0:
                self.assertTrue(c.start(measured, target, 0))
                continue

            left, right = c.update(measured, target, i * 0.05)
            if not c.active:
                break
            pose = advance(pose, left, right, 0.05)

        self.assertIn("ARRIVED", c.reason)


if __name__ == "__main__":
    unittest.main()
