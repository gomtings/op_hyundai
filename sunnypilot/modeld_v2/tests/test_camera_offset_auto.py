"""
Closed-loop checks for CameraOffsetAuto with a simple car model: the car follows FOLLOW_GAIN of the offset, the
camera sits MOUNT m right of the car centerline, and the driver pushes toward the lane center when lateral control
is on (or holds the car there when steering alone).
"""
import numpy as np

from openpilot.sunnypilot.modeld_v2.camera_offset_auto import CameraOffsetAuto, FOLLOW_GAIN

DT = 0.05
HALF_LANE = 1.6
MOUNT = 0.25  # m, camera right of the car centerline


def lines(camera_pos, applied):
  """Lane lines as the model reports them: seen from the camera, shifted by -applied."""
  seen = camera_pos + applied
  return -seen - HALF_LANE, -seen + HALF_LANE


def drive(auto, seconds, natural=-0.10, lat_active=True, driver=True, calibrated=True, prob=0.9, spikes=False):
  """natural: camera position the model drives at with zero offset. Returns the final camera position."""
  rng = np.random.default_rng(0)
  applied = auto.offset
  camera = natural
  for i in range(int(seconds / DT)):
    applied = 0.98 * applied + 0.02 * auto.offset
    if lat_active:
      camera = natural - FOLLOW_GAIN * applied
    else:
      camera = MOUNT  # the driver holds the car body centered
    car = camera - MOUNT  # car body position, right = +
    torque = 60.0 * car if driver and lat_active else 0.0  # car right -> push left (+ torque)
    ly, ry = lines(camera + rng.normal(0, 0.03), applied)
    if spikes and i % 40 == 0:
      ly, ry = ly + 1.2, ry + 1.2  # one frame on the wrong lane
    auto.update(DT, applied, ly, ry, prob, prob, 15.0, lat_active, 1.0, False, False, torque, False, calibrated)
  return camera


def test_engaged_converges_to_mount():
  auto = CameraOffsetAuto(0.0, 0.10)
  camera = drive(auto, 3600)
  assert abs(auto.target - MOUNT) < 0.05
  assert abs(camera - MOUNT) < 0.06


def test_hands_off_keeps_target():
  auto = CameraOffsetAuto(0.0, 0.10)
  drive(auto, 600, driver=False)
  assert auto.target == 0.10


def test_manual_learns_target_without_moving_offset():
  auto = CameraOffsetAuto(-0.30, 0.10)
  drive(auto, 600, lat_active=False)
  assert abs(auto.target - MOUNT) < 0.02
  assert auto.offset == -0.30


def test_uncalibrated_learns_nothing():
  auto = CameraOffsetAuto(-0.30, 0.10)
  drive(auto, 600, calibrated=False)
  drive(auto, 600, lat_active=False, calibrated=False)
  assert auto.offset == -0.30 and auto.target == 0.10


def test_weak_lane_lines_learn_nothing():
  auto = CameraOffsetAuto(-0.30, 0.10)
  drive(auto, 600, prob=0.3)
  assert auto.offset == -0.30 and auto.target == 0.10


def test_single_frame_spikes_are_skipped():
  clean, spiky = CameraOffsetAuto(-0.30, 0.20), CameraOffsetAuto(-0.30, 0.20)
  drive(clean, 300)
  drive(spiky, 300, spikes=True)  # the very first sample is a spike too
  assert spiky.outliers > 0
  assert abs(spiky.offset - clean.offset) < 0.02


def test_lasting_jump_is_accepted():
  auto = CameraOffsetAuto(0.0, 0.20)
  drive(auto, 60, natural=0.20, driver=False)
  before = auto.offset
  drive(auto, 60, natural=-0.40, driver=False)  # a different road: the car really sits 0.6 m further left
  assert auto.offset < before - 0.2  # the jump was taken as real and the loop moved the car right


def test_limits():
  auto = CameraOffsetAuto(5.0, 5.0)
  assert auto.offset == 1.0 and auto.target == 0.6
