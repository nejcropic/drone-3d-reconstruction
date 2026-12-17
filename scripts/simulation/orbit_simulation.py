"""Synthetic SDK, NatNet and pinhole camera on a common 20 Hz clock."""

import math
import random

import cv2
import numpy as np

from drone_capture.capture.video_sync import VideoFrame
from drone_capture.models import RC, OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from scripts.simulation.evaluate_tracking import FlightDynamics

SCENARIOS = ("healthy", "recover", "outage", "no_sdk", "no_tracking", "unsafe", "battery", "camera")
# Camera axes right, down, forward correspond to body +Z, -Y, +X.
CALIBRATION = {"synthetic": True, "relative_delay_seconds": 0.0, "translation_body_m": [0, 0, 0],
               "quaternion_body_from_camera_xyzw": [math.sqrt(0.5), 0, math.sqrt(0.5), 0]}


class Camera:
    """Render the visible textured faces of a stationary box from the true pose."""

    def __init__(self, geometry):
        cx, cz = geometry["center_xz_m"]
        heights = geometry["heights_y_m"]
        radius = geometry["radius_m"]
        low, high = heights[0] - radius * 0.25, heights[-1] + radius * 0.25
        width = radius * 0.28
        corners = [(cx + x * width, cz + z * width) for x, z in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        rng = np.random.default_rng(42)
        self.faces = []
        for (x, z), (u, v) in zip(corners, corners[1:] + corners[:1]):
            face = np.array([(x, high, z), (u, high, v), (u, low, v), (x, low, z)])
            texture = rng.integers(10, 245, (72, 48, 3), dtype=np.uint8)
            self.faces.append((face, cv2.resize(texture, (192, 288))))
        self.source = np.float32([[0, 0], [191, 0], [191, 287], [0, 287]])

    def frame(self, tick, position, yaw):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        pixels = np.full((240, 320, 3), 34, dtype=np.uint8)
        for face, texture in self.faces:
            x, y, z = (face - position).T
            if x[0] * z[1] - z[0] * x[1] >= 0:
                continue
            depth = c * x - s * z
            if min(depth) <= 0:
                continue
            target = np.float32([160 + 235 * (s * x + c * z) / depth, 120 - 235 * y / depth]).T.copy()
            transform = cv2.getPerspectiveTransform(self.source, target)
            cv2.warpPerspective(texture, transform, (320, 240), dst=pixels, borderMode=cv2.BORDER_TRANSPARENT)
        return VideoFrame(tick + 1, tick / 20, pixels)


class Simulation:
    """Start in hover. Only dispatched RC packets drive the delayed plant."""

    def __init__(self, first, body, seed, scenario):
        self.body = body
        self.scenario = scenario
        self.plant = FlightDynamics(first)
        self.random = random.Random(seed)
        self.session = self.tick = self.attempts = 0
        self.command = RC()
        self.land_requested = self.landed = False

    def clock(self):
        return self.tick / 20

    @property
    def wifi(self):
        return not ((self.scenario == "outage" and self.tick >= 25)
                    or (self.scenario == "recover" and 25 <= self.tick < 32))

    @property
    def battery(self):
        return 0 if self.scenario == "battery" and self.tick >= 25 else 95

    def send(self, data, receive):
        if data == b"land":
            self.land_requested = True
            self.landed = self.wifi and self.scenario != "no_sdk"
        elif data.startswith(b"rc "):
            self.command = RC(*map(int, data.split()[1:]))
        else:
            self.attempts += data == b"command"
            if self.scenario != "no_sdk":
                receive({b"command": b"ok", b"battery?": str(self.battery).encode()}[data])

    def reconnect(self):
        self.session += 1

    def snapshot(self):
        now = self.clock()
        x, y, z = (p + self.random.gauss(0, 0.0015) for p in self.plant.position)
        angle = math.radians(self.plant.yaw + self.random.gauss(0, 0.18)) / 2
        if self.scenario == "no_tracking" or (self.scenario == "recover" and 27 <= self.tick < 33):
            return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, self.tick)
        if self.scenario == "unsafe" and self.tick >= 25:
            y += 0.12
        valid = not (self.scenario == "recover" and 65 <= self.tick < 69)
        sample = OptiTrackMeasurement(self.body, self.tick, x, y, z, 0., math.sin(angle), 0., math.cos(angle),
                                      valid, valid, now, now, self.session)
        state = OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID
        return OptiTrackSnapshot(state, sample, 0., self.tick)

    def advance(self):
        self.plant.advance(self.command if self.wifi else RC(), self.clock())
        self.command = RC()
        self.tick += 1
