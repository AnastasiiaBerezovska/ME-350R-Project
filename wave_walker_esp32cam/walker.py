#!/usr/bin/env python3
"""Software contribution - Anastasiia Brund, ME-350R-Project
   Contributed by calibrating the camera, detecting an open-hand wave, 
   tracking the robot's marker, and sending motor commands over USB to the Arduino Uno/Raspberry Pi Pico. 

   In addition, built the simulator and tested how the controller stops the 
   walker when tracking is lost or it crosses the allowed boundary.
"""

"""I am using a wave to call the walker to a table spot or a person on the floor."""

import argparse
from contextlib import ExitStack
import json
from math import isfinite
from pathlib import Path
import sys
from time import monotonic, sleep

from control import Controller
from usb_link import PICO_MAX_PWM, USBLink

ROOT = Path(__file__).resolve().parent


def load_settings(path):
    settings = json.loads(Path(path).read_text())
    numeric = (
        "marker_side_m",
        "robot_radius_m",
        "stop_distance_m",
        "table_goal_tolerance_m",
        "max_travel_m",
        "max_trip_seconds",
        "no_progress_seconds",
        "max_frame_age_seconds",
        "person_motion_limit_m",
    )
    if any(
        not isinstance(settings[k], (int, float)) or not isfinite(settings[k]) or settings[k] <= 0
        for k in numeric
    ):
        raise ValueError("Settings must contain positive finite distances and time limits")
    if not 0 < settings["max_frame_age_seconds"] <= 0.25:
        raise ValueError("Frame age limit must not exceed 0.25 seconds")
    if not 0 < settings["minimum_pwm"] <= settings["maximum_pwm"] <= PICO_MAX_PWM:
        raise ValueError(f"Require 0 < minimum_pwm <= maximum_pwm <= {PICO_MAX_PWM}")
    if not 0 < settings["turn_pwm"] <= PICO_MAX_PWM:
        raise ValueError(f"turn_pwm must be in 1..{PICO_MAX_PWM}")

    for key in ("minimum_pwm", "maximum_pwm", "turn_pwm", "camera_index", "marker_id"):
        if type(settings[key]) is not int:
            raise ValueError(f"{key} must be an integer")

    if not 0 <= settings["marker_id"] < 50:
        raise ValueError("marker_id must be in 0..49")
    if any(settings[k] not in (-1, 1) for k in ("left_motor_sign", "right_motor_sign")):
        raise ValueError("Motor signs must be +1 or -1")
    if settings["robot_radius_m"] < 0.28:
        raise ValueError(
            "The CAD needs at least 0.28 m swept clearance; measure before changing this bound"
        )
    if not isfinite(settings["marker_heading_offset_deg"]):
        raise ValueError("Invalid marker heading offset")

    return settings


def check_motors(args, settings):
    link = USBLink(args.port)
    try:
        enable_state = "closed" if link.enabled else "OPEN"
        print(
            f"{link.board_name} connected. {link.enable_pin} enable {enable_state}. "
            f"Limit {link.max_pwm} PWM."
        )
        if args.command == "check":
            print("USB protocol is ready. Motors were not commanded.")
            return
        if not args.drive:
            raise ValueError(
                "A motor pulse requires --drive; raise the robot so its feet cannot touch the surface"
            )
        if not 1 <= args.ms <= 200 or not 0 < args.pwm <= link.max_pwm:
            raise ValueError(f"Pulse must be 1..200 milliseconds and PWM 1..{link.max_pwm}")

        left = args.pwm * settings["left_motor_sign"] if args.side == "left" else 0
        right = args.pwm * settings["right_motor_sign"] if args.side == "right" else 0
        link.arm()
        started = monotonic()

        while monotonic() - started < args.ms / 1000:
            link.drive(left, right)
            sleep(min(0.04, max(0.0, args.ms / 1000 - (monotonic() - started))))

        link.halt()
        print(f"Completed {args.side} pulse; motor commands stopped.")
    finally:
        link.close()


def report_webcam(frame):
    height, width = frame.shape[:2]
    print(f"Webcam ready ({width} x {height})", flush=True)


def check_webcam(settings):
    from tracking import Camera

    camera = Camera(settings)
    try:
        _, _, frame = camera.next(0, timeout=3)
        report_webcam(frame)
    finally:
        camera.close()


def check_camera(ip):
    from tracking import ESP32Camera

    camera = ESP32Camera(ip)
    try:
        _, captured_at, frame = camera.next(0, timeout=3)
        height, width = frame.shape[:2]
        elapsed_ms = round((monotonic() - captured_at) * 1000)
        print(f"ESP32-CAM {camera.ip} sent a {width} x {height} image in {elapsed_ms} ms.")
    finally:
        camera.close()


def window_closed(window):
    import cv2

    # on this OpenCV build checking a closed window throws instead of returning 0
    try:
        return cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True


class WaveGate:
    def __init__(self):
        from wave_detector import NaturalWave

        self.detector = NaturalWave()
        self.waiting = False
        self.quiet_since = None
        self.quiet_hand = None

    def update(self, hand, now):
        from wave_detector import hand_moved

        if self.waiting:
            if self.quiet_since is None or hand_moved(hand, self.quiet_hand):
                self.quiet_since, self.quiet_hand = now, hand
            elif now - self.quiet_since >= 0.65:
                self.waiting = False
                self.detector.reset()
            return False

        if self.detector.update(hand, now) == "confirmed":
            self.waiting, self.quiet_since = True, None
            return True

        return False


class SimpleWalk:
    """Timed moves for simple mode, I'm not using any floor positions here."""

    def __init__(self, walk_pwm, turn_pwm, walk_seconds, turn_seconds, turn_steps=1, step_seconds=0.0):
        self.ahead = ("Walking ahead", walk_pwm, walk_pwm, walk_seconds)
        # spinning the whole way in one place took forever, so I split the turn
        # into pieces with short walks in between (turn, walk, turn, walk, turn)
        self.around = []
        for i in range(turn_steps):
            if i and step_seconds > 0:
                self.around.append(("Walking a bit", walk_pwm, walk_pwm, step_seconds))
            self.around.append(("Turning around", turn_pwm, -turn_pwm, turn_seconds / turn_steps))
        self.trips = 0
        self.plan, self.ends = [], 0.0

    @property
    def active(self):
        return bool(self.plan)

    def wave(self, now):
        # first wave just walks, after that it turns around first
        if self.plan:
            return False
        self.plan = [self.ahead] if self.trips == 0 else [*self.around, self.ahead]
        self.trips += 1
        self.ends = now + self.plan[0][3]
        return True

    def turn(self, now):
        if self.plan:
            return False
        self.plan = list(self.around)
        self.ends = now + self.plan[0][3]
        return True

    def stop(self):
        self.plan = []

    def update(self, now):
        while self.plan and now >= self.ends:
            self.plan.pop(0)
            if self.plan:
                self.ends += self.plan[0][3]
        return self.plan[0][:3] if self.plan else None


def simple(args, settings):
    import cv2

    from calibrate import label
    from tracking import Camera
    from wave_detector import load_hand_detector, read_hand, show_hand

    walk_pwm = settings["maximum_pwm"] if args.pwm is None else args.pwm
    turn_pwm = settings["turn_pwm"] if args.turn_pwm is None else args.turn_pwm
    if not 0 < walk_pwm <= PICO_MAX_PWM or not 0 < turn_pwm <= PICO_MAX_PWM:
        raise ValueError(f"PWM must be 1..{PICO_MAX_PWM}")
    if not 0.5 <= args.walk_seconds <= 30 or not 0.5 <= args.turn_seconds <= 10:
        raise ValueError("Walk time must be 0.5..30 seconds and turn time 0.5..10 seconds")
    if not 1 <= args.turn_steps <= 6 or not 0 <= args.step_seconds <= 4:
        raise ValueError("Turn steps must be 1..6 and step time 0..4 seconds")
    if args.drive and not args.port:
        raise ValueError("Motor mode requires --port /dev/ttyACM0")
    model = ROOT / "models" / "gesture_recognizer.task"
    if not model.exists():
        raise ValueError("Models missing; run python setup_assets.py")

    moves = SimpleWalk(
        walk_pwm, turn_pwm, args.walk_seconds, args.turn_seconds, args.turn_steps, args.step_seconds
    )
    gate = WaveGate()
    window = f"Wave walker - simple - {'MOTORS ENABLED' if args.drive else 'PREVIEW ONLY'}"
    status, previous_message = "Wave to call the walker", None
    number, timestamp_ms, previous_print, moving = 0, -1, 0.0, False

    with ExitStack() as stack:
        link = None
        if args.drive:
            link = USBLink(args.port)
            stack.callback(link.close)
            if max(walk_pwm, turn_pwm) > link.max_pwm:
                raise ValueError(f"Use PWM {link.max_pwm} or less for {link.board_name}")

        camera = Camera(settings)
        stack.callback(camera.close)
        stack.callback(cv2.destroyAllWindows)
        hands = stack.enter_context(load_hand_detector(model))
        cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        print(
            "Simple mode, no calibration. Click the camera window, then "
            "SPACE stops, T turns around, Q quits.",
            flush=True,
        )

        while True:
            key = cv2.waitKey(1) & 255
            if key in (ord("q"), 27) or window_closed(window):
                break
            if key == ord(" ") and moves.active:
                moves.stop()
                if link:
                    link.halt()
                status, moving = "Stopped from keyboard", False
                gate.waiting, gate.quiet_since = True, None

            first_frame = number == 0
            number, stamp, frame = camera.next(number)
            if first_frame:
                report_webcam(frame)
            timestamp_ms = max(timestamp_ms + 1, int(stamp * 1000))
            hand, hand_count, zone = read_hand(hands, frame, timestamp_ms, 1.0)
            if hand is None and hand_count > 1:
                gate.detector.reset()
            waved = gate.update(hand, stamp)

            now = monotonic()
            if not moves.active:
                started = moves.wave(now) if waved else key == ord("t") and moves.turn(now)
                if started:
                    if waved:
                        print(f"Wave {moves.trips}", flush=True)
                    if link:
                        link.arm()

            step = moves.update(now)
            if step:
                status, left, right = step
                left *= settings["left_motor_sign"]
                right *= settings["right_motor_sign"]
                if link:
                    link.drive(left, right)
                elif now - previous_print > 0.25:
                    print(f"PREVIEW motor commands left={left} right={right} | {status}", flush=True)
                    previous_print = now
            elif moving:
                if link:
                    link.halt()
                status = "Stopped. Wave again to turn around and walk back"
                gate.waiting, gate.quiet_since = True, None
            moving = step is not None

            if status != previous_message:
                print(status, flush=True)
                previous_message = status

            shown = frame.copy()
            label(shown, status)
            label(shown, "SPACE: stop | T: turn around | Q: quit | " + ("MOTORS ENABLED" if link else "PREVIEW ONLY"), 1)
            show_hand(shown, hand, hand_count, zone, 2)
            cv2.imshow(window, shown)


def follow(args, settings):
    import cv2
    import mediapipe as mp
    import numpy as np
    from mediapipe.tasks.python import BaseOptions, vision

    from calibrate import label
    from control import Follow
    from tracking import (
        Camera,
        MarkerTracker,
        camera_matrix,
        feet_pixel,
        floor_target,
        nearest,
        waving_person,
    )
    from wave_detector import load_hand_detector, read_hand, show_hand

    walk_pwm = settings["maximum_pwm"] if args.pwm is None else args.pwm
    turn_pwm = settings["turn_pwm"] if args.turn_pwm is None else args.turn_pwm
    if not 0 < walk_pwm <= PICO_MAX_PWM or not 0 < turn_pwm <= PICO_MAX_PWM:
        raise ValueError(f"PWM must be 1..{PICO_MAX_PWM}")
    if not 0.3 <= args.stop_m <= 2.0 or not 0.05 <= args.marker_height_m <= 1.5:
        raise ValueError("Stop distance must be 0.3..2 m and marker height 0.05..1.5 m")
    if not 40 <= args.camera_fov_deg <= 120 or not 5 <= args.max_seconds <= 60:
        raise ValueError("Camera field of view must be 40..120 degrees and trip time 5..60 seconds")
    if args.drive and not args.port:
        raise ValueError("Motor mode requires --port /dev/ttyACM0")
    model = ROOT / "models" / "gesture_recognizer.task"
    pose_model = ROOT / "models" / "pose_landmarker_lite.task"
    if not model.exists() or not pose_model.exists():
        raise ValueError("Models missing; run python setup_assets.py")

    follower = Follow(walk_pwm, turn_pwm, args.stop_m, args.max_seconds)
    tracker, gate = MarkerTracker(settings, None), WaveGate()
    window = f"Wave walker - follow - {'MOTORS ENABLED' if args.drive else 'PREVIEW ONLY'}"
    status, previous_message = "Wave to call the walker", None
    number, timestamp_ms, previous_print = 0, -1, 0.0
    camera_k, target_px = None, None

    with ExitStack() as stack:
        link = None
        if args.drive:
            link = USBLink(args.port)
            stack.callback(link.close)
            if max(walk_pwm, turn_pwm) > link.max_pwm:
                raise ValueError(f"Use PWM {link.max_pwm} or less for {link.board_name}")

        camera = Camera(settings)
        stack.callback(camera.close)
        stack.callback(cv2.destroyAllWindows)
        hands = stack.enter_context(load_hand_detector(model))
        options = vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(pose_model)),
            running_mode=vision.RunningMode.VIDEO,
            num_poses=2,
            min_pose_detection_confidence=0.65,
            min_pose_presence_confidence=0.65,
            min_tracking_confidence=0.60,
        )
        poses = stack.enter_context(vision.PoseLandmarker.create_from_options(options))
        cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        print(
            "Follow mode, no calibration. Click the camera window, then SPACE stops, Q quits.",
            flush=True,
        )

        while True:
            key = cv2.waitKey(1) & 255
            if key in (ord("q"), 27) or window_closed(window):
                break
            if key == ord(" ") and follower.active:
                follower.stop("Stopped from keyboard")
                if link:
                    link.halt()
                gate.waiting, gate.quiet_since = True, None

            first_frame = number == 0
            number, stamp, frame = camera.next(number)
            height, width = frame.shape[:2]
            if first_frame:
                report_webcam(frame)
                camera_k = camera_matrix(width, height, args.camera_fov_deg)
            timestamp_ms = max(timestamp_ms + 1, int(stamp * 1000))

            hand, hand_count, zone = read_hand(hands, frame, timestamp_ms, 1.0)
            if hand is None and hand_count > 1:
                gate.detector.reset()
            image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            bodies = poses.detect_for_video(image, timestamp_ms).pose_landmarks
            feet = [feet_pixel(body, width, height) for body in bodies]
            # the marker looks squashed from the side, so I'm allowing smaller sides than run mode
            marker = tracker.find(frame, min_side=14)

            # only a wave from a hand on someone's wrist counts
            waver = waving_person(hand, bodies, width, height)
            waved = gate.update(hand if waver is not None else None, stamp)
            now = monotonic()
            fresh = now - stamp <= 0.35

            # while walking I keep following the same feet, if they jump far it's someone else
            chosen = None
            if follower.active:
                chosen = nearest(feet, target_px)
                if chosen is not None and np.linalg.norm(feet[chosen] - target_px) > 0.1 * width:
                    chosen = None
            elif waved:
                chosen = waver

            target = None
            if chosen is not None and feet[chosen] is not None and marker is not None and fresh:
                target_px = feet[chosen]
                target = floor_target(
                    marker,
                    target_px,
                    settings["marker_side_m"],
                    args.marker_height_m,
                    camera_k,
                    settings["marker_heading_offset_deg"],
                )

            was_active, started = follower.active, False
            if waved and not was_active:
                if marker is None:
                    status = "Wave seen; robot marker is not visible"
                elif waver is None or feet[waver] is None:
                    status = "Wave seen; need the waving person's feet in view"
                elif follower.start(target, now):
                    started = True
                    if link:
                        link.arm()
                    status = follower.reason
                    print(f"Wave: {status}", flush=True)
                else:
                    status = follower.reason

            if follower.active:
                command = (0, 0) if started else follower.update(target, now)
                status = follower.reason
                left = command[0] * settings["left_motor_sign"]
                right = command[1] * settings["right_motor_sign"]
                if link:
                    if follower.active:
                        link.drive(left, right)
                    else:
                        link.halt()
                elif now - previous_print > 0.25:
                    print(f"PREVIEW motor commands left={left} right={right} | {status}", flush=True)
                    previous_print = now
            if was_active and not follower.active:
                gate.waiting, gate.quiet_since = True, None
            if status != previous_message:
                print(status, flush=True)
                previous_message = status

            shown = frame.copy()
            if marker is not None:
                pts = marker.astype(np.int32)
                centre = tuple(pts.mean(axis=0).astype(int))
                cv2.polylines(shown, [pts], True, (0, 220, 0), 2)
                cv2.line(shown, centre, tuple(pts[:2].mean(axis=0).astype(int)), (0, 0, 255), 3)
                if follower.active and target_px is not None:
                    cv2.line(shown, centre, tuple(target_px.astype(int)), (0, 230, 255), 2)
            for point in feet:
                if point is not None:
                    cv2.circle(shown, tuple(point.astype(int)), 8, (255, 160, 0), 2)
            label(shown, status)
            label(shown, "SPACE: stop | Q: quit | " + ("MOTORS ENABLED" if link else "PREVIEW ONLY"), 1)
            label(shown, "Robot marker: " + ("visible" if marker is not None else "not visible"), 2)
            label(shown, f"People with feet visible: {sum(p is not None for p in feet)}", 3)
            show_hand(shown, hand, hand_count, zone, 4)
            cv2.imshow(window, shown)


def run(args, settings):
    import cv2
    import mediapipe as mp
    import numpy as np
    from mediapipe.tasks.python import BaseOptions, vision

    from calibrate import label, load, check_clearance
    from tracking import (
        Camera,
        ESP32Camera,
        MarkerTracker,
        StationaryPeople,
        feet_position,
        nearest,
        waving_person,
    )
    from wave_detector import load_hand_detector, read_hand, show_hand

    if args.wave_camera_ip and args.mode != "table":
        raise ValueError(
            "Use the ESP32-CAM wave input with table mode. Floor mode tracks feet and hand in one view."
    )

    config = load(args.calibration)
    if config.get("version") != 1 or config.get("mode") != args.mode:
        raise ValueError("Calibration does not match the selected floor/table mode")
    for name in ("surface", "robot"):
        if name not in config:
            raise ValueError(f"Missing {name} calibration; run the two calibration steps first")


    if args.mode == "table":
        if "serving_point_m" not in config:
            raise ValueError("Choose the table serving point with calibrate --plane serve")
        if args.drive and "edge_clearance_m" not in config:
            raise ValueError(
                "Measure the tabletop clearance and save it with "
                "calibrate --plane serve --table-clearance-m"
            )
        margin = check_clearance(
            config.get("edge_clearance_m", settings["robot_radius_m"]),
            config["width_m"],
            config["depth_m"],
        )
        settings = {**settings, "robot_radius_m": margin}

    if settings["camera_index"] != config["camera_index"]:
        raise ValueError("I'm stopping because the camera changed; calibrating again is required")

    model = ROOT / "models" / "gesture_recognizer.task"
    pose_model = ROOT / "models" / "pose_landmarker_lite.task"
    if not model.exists() or (args.mode == "floor" and not pose_model.exists()):
        raise ValueError("Models missing; run python setup_assets.py")

    controller = Controller(settings, config["width_m"], config["depth_m"], args.mode)
    tracker = MarkerTracker(settings, config)
    gate, people = WaveGate(), StationaryPeople()
    feet, still = [], []

    window = f"Wave walker - {args.mode} - {'MOTORS ENABLED' if args.drive else 'PREVIEW ONLY'}"
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    count, number, wave_number, timestamp_ms = 0, 0, 0, -1

    status = "Wave at the ESP32-CAM" if args.wave_camera_ip else "Show one hand and wave"
    previous_message, previous_command_time = None, 0.0

    # Stop motors and close cameras on exit.
    with ExitStack() as stack:
        link = None
        if args.drive:
            if not args.port:
                raise ValueError("Motor mode requires --port /dev/ttyACM0")
            link = USBLink(args.port)
            stack.callback(link.close)
            if max(settings["maximum_pwm"], settings["turn_pwm"]) > link.max_pwm:
                raise ValueError(f"Set maximum_pwm and turn_pwm to {link.max_pwm} or less for {link.board_name}")

        camera = Camera(settings)
        stack.callback(camera.close)

        stack.callback(cv2.destroyAllWindows)
        wave_camera = None
        if args.wave_camera_ip:
            wave_camera = ESP32Camera(args.wave_camera_ip)
            stack.callback(wave_camera.close)

        hands = stack.enter_context(load_hand_detector(model))
        poses = None
        if args.mode == "floor":
            options = vision.PoseLandmarkerOptions(
                base_options=BaseOptions(model_asset_path=str(pose_model)),
                running_mode=vision.RunningMode.VIDEO,
                num_poses=2,
                min_pose_detection_confidence=0.65,
                min_pose_presence_confidence=0.65,
                min_tracking_confidence=0.60,
            )
            poses = stack.enter_context(vision.PoseLandmarker.create_from_options(options))

        print(
            "Preview has no motor connection."
            if link is None
            else "Motor mode selected. SPACE stops; Q quits. Keeping the physical power switch reachable.",
            flush=True,
        )

        while True:
            key = cv2.waitKey(1) & 255
            if key in (ord("q"), 27) or window_closed(window):
                break
            if key == ord(" "):
                controller.stop("Stopped from keyboard")
                if link:
                    link.halt()
                gate.waiting, gate.quiet_since = True, None

            first_frame = number == 0
            number, stamp, frame = camera.next(number)
            if list(frame.shape[1::-1]) != config["image_size"]:
                raise RuntimeError("I'm stopping because the camera size changed; calibrating again is required")
            if first_frame:
                report_webcam(frame)

            wave_sample = (
                wave_camera.latest_after(wave_number) if wave_camera else (number, stamp, frame)
            )
            hand = None
            if wave_sample is not None:
                wave_number, wave_stamp, wave_frame = wave_sample
                timestamp_ms = max(timestamp_ms + 1, int(wave_stamp * 1000))
                hand, hand_count, zone = read_hand(hands, wave_frame, timestamp_ms, args.wave_zoom)
                if hand is None and hand_count > 1:
                    gate.detector.reset()

            height, width = frame.shape[:2]
            robot, marker_pixels = tracker.detect(frame)
            person = None
            valid_wave = hand
            if args.mode == "floor":
                image = mp.Image(
                    image_format=mp.ImageFormat.SRGB,
                    data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
                )
                bodies = poses.detect_for_video(image, timestamp_ms).pose_landmarks
                feet = [
                    feet_position(body, width, height, config["surface"]["matrix"])
                    for body in bodies
                ]
                still = people.update(feet, stamp)

                # I'm sending the walker to the person whose wrist matches the waving hand.
                # While walking I keep following that person so someone else in view doesn't stop it.
                waver = waving_person(hand, bodies, width, height)
                if waver is None:
                    valid_wave = None
                chosen = nearest(feet, controller.target) if controller.active else waver
                person = feet[chosen] if chosen is not None else None
                person_ready = chosen is not None and still[chosen]
            else:
                person = tuple(config["serving_point_m"])
                person_ready = True
            now = monotonic()
            if now - stamp > settings["max_frame_age_seconds"]:
                raise RuntimeError("Inference is too slow for motor control; trip stopped")

            was_active = controller.active

            # Check for waves while moving.
            waved = False
            if wave_sample is not None:
                if wave_camera and now - wave_stamp > 0.5:
                    gate.detector.reset()
                else:
                    waved = gate.update(valid_wave, wave_stamp)

            started = False
            if waved and not was_active:
                count += 1
                if robot is None:
                    status = "Wave seen; robot marker is not visible"
                elif person is None or not person_ready:
                    status = "Wave seen; stand still with your feet visible"
                elif controller.start(robot, person, now):
                    if link:
                        link.arm()
                    started = True
                    status = controller.reason
                    print(f"Wave {count}: {status}", flush=True)
                else:
                    status = controller.reason

            if controller.active:
                command = (0, 0) if started else controller.update(robot, person, now)
                status = controller.reason
                if link:
                    if not controller.active:
                        link.halt()
                    else:
                        left = int(command[0]) * settings["left_motor_sign"]
                        right = int(command[1]) * settings["right_motor_sign"]
                        link.drive(left, right)
                        previous_command_time = now
                else:
                    if now - previous_command_time > 0.25:
                        print(
                            f"PREVIEW motor commands left={command[0]} right={command[1]} | {status}",
                            flush=True,
                        )
                        previous_command_time = now

            if was_active and not controller.active:
                gate.waiting, gate.quiet_since = True, None
                print(status, flush=True)
            if status != previous_message:
                print(status, flush=True)
                previous_message = status

            shown = frame.copy()
            # drawing the tape marks from calibration, if they're off the tape the camera moved
            marks = np.array(config["surface"]["pixels"]).round().astype(np.int32)
            cv2.polylines(shown, [marks[:4]], True, (0, 230, 255), 1)
            for mark in marks:
                cv2.circle(shown, tuple(int(v) for v in mark), 7, (0, 230, 255), 2)
            if marker_pixels is not None:
                pts = marker_pixels.astype(np.int32)
                cv2.polylines(shown, [pts], True, (0, 220, 0), 2)
                cv2.line(
                    shown,
                    tuple(pts.mean(axis=0).astype(int)),
                    tuple(pts[:2].mean(axis=0).astype(int)),
                    (0, 0, 255),
                    3,
                )

            label(shown, status)
            label(shown, "SPACE: stop | Q: quit | " + ("MOTORS ENABLED" if link else "PREVIEW ONLY"), 1)
            label(shown, "Robot marker: " + ("visible" if robot else "not visible"), 2)
            if args.mode == "floor":
                seen = sum(p is not None for p in feet)
                label(shown, f"People: {seen} feet visible, {sum(still)} standing still", 3)
            if wave_camera is None:
                show_hand(shown, hand, hand_count, zone, 4 if args.mode == "floor" else 3)
            label(shown, "Yellow circles not on the tape? Camera moved, calibrate again", 5 if args.mode == "floor" else 4)
            cv2.imshow(window, shown)

            if wave_camera and wave_sample is not None:
                wave_view = wave_frame.copy()
                label(wave_view, "Wave at this camera")
                show_hand(wave_view, hand, hand_count, zone, 1)
                cv2.imshow("ESP32-CAM wave", wave_view)


def build_parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--settings", default=str(ROOT / "settings.json"))
    commands = p.add_subparsers(dest="command", required=True)

    q = commands.add_parser("camera-check", help="Check that the ESP32-CAM sends an image")
    q.add_argument("--ip", required=True, help="IPv4 address printed by CameraWebServer")

    commands.add_parser("webcam-check", help="Read one frame from the laptop webcam")

    for name in ("check", "bench"):
        q = commands.add_parser(name)
        q.add_argument("--port", required=True)
        if name == "bench":
            q.add_argument("--side", choices=("left", "right"), required=True)
            q.add_argument("--pwm", type=int, default=65)
            q.add_argument("--ms", type=int, default=150)
            q.add_argument("--drive", action="store_true")

    q = commands.add_parser("calibrate")
    q.add_argument("--mode", choices=("floor", "table"), required=True)
    q.add_argument("--plane", choices=("surface", "robot", "serve"), required=True)
    q.add_argument("--calibration", required=True)
    q.add_argument("--width-m", type=float)
    q.add_argument("--depth-m", type=float)
    q.add_argument("--marker-height-m", type=float)
    q.add_argument(
        "--table-clearance-m",
        type=float,
        help="Measured total edge clearance in metres, used with --mode table --plane serve",
    )

    q = commands.add_parser(
        "simple", help="Wave to walk ahead, wave again to turn around and walk back (no calibration)"
    )
    q.add_argument("--port")
    q.add_argument("--drive", action="store_true")
    q.add_argument("--walk-seconds", type=float, default=8.0, help="How long one wave walks")
    q.add_argument("--turn-seconds", type=float, default=3.0, help="Total spinning time to turn around")
    q.add_argument("--turn-steps", type=int, default=3, help="Turn around in this many pieces, 1 = all in one spot")
    q.add_argument("--step-seconds", type=float, default=1.0, help="Short walk between the turn pieces")
    q.add_argument("--pwm", type=int, help="Walking PWM, default is maximum_pwm in settings.json")
    q.add_argument("--turn-pwm", type=int, help="Turning PWM, default is turn_pwm in settings.json")

    q = commands.add_parser(
        "follow", help="Wave and the walker turns to you and walks over, using the robot marker (no calibration)"
    )
    q.add_argument("--port")
    q.add_argument("--drive", action="store_true")
    q.add_argument("--pwm", type=int, help="Walking PWM, default is maximum_pwm in settings.json")
    q.add_argument("--turn-pwm", type=int, help="Turning PWM, default is turn_pwm in settings.json")
    q.add_argument("--stop-m", type=float, default=0.8, help="Stop this far from the person's feet")
    q.add_argument("--marker-height-m", type=float, default=0.30, help="Floor to the top of the marker")
    q.add_argument("--camera-fov-deg", type=float, default=70.0, help="Webcam horizontal field of view")
    q.add_argument("--max-seconds", type=float, default=30.0, help="Longest one trip can take")

    q = commands.add_parser("run")
    q.add_argument("--mode", choices=("floor", "table"), required=True)
    q.add_argument("--calibration", required=True)
    q.add_argument("--port")
    q.add_argument("--drive", action="store_true")
    q.add_argument("--wave-camera-ip", help="ESP32-CAM IPv4 address for table-mode wave detection")
    q.add_argument(
        "--wave-zoom",
        type=float,
        choices=(1.0, 1.5, 2.0, 2.5, 3.0),
        default=1.0,
        help="Magnify the centre of the wave camera image",
    )

    return p


def main():
    args = build_parser().parse_args()

    try:
        if args.command == "camera-check":
            check_camera(args.ip)
            return 0
        settings = load_settings(args.settings)
        if args.command == "webcam-check":
            check_webcam(settings)
        elif args.command in ("check", "bench"):
            check_motors(args, settings)
        elif args.command == "calibrate":
            if args.plane == "serve" and args.mode != "table":
                raise ValueError("Serving points are for table mode")
            if args.table_clearance_m is not None and args.plane != "serve":
                raise ValueError("Set table clearance while calibrating the serving point")
            from calibrate import run as calibrate_run

            calibrate_run(args, settings)
        elif args.command == "simple":
            simple(args, settings)
        elif args.command == "follow":
            follow(args, settings)
        else:
            run(args, settings)
    except KeyboardInterrupt:
        print("Stopped")
    except Exception as exc:
        print(f"Stopped: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
