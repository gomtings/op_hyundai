"""
Closed-loop checks for CameraOffsetAuto with a simple car model: the car follows FOLLOW_GAIN of the offset, the
camera sits MOUNT m right of the car centerline, and the driver pushes the wheel toward the lane center when lateral
control is on (or holds the car there when steering alone).
"""
import numpy as np

from openpilot.sunnypilot.modeld_v2.camera_offset_auto import CameraOffsetAuto, FOLLOW_GAIN, TARGET_DRIVE_CAP

DT = 0.05
HALF_LANE = 1.6
MOUNT = 0.25  # m, camera right of the car centerline
CITY, HIGHWAY = 40 / 3.6, 100 / 3.6


def lines(camera_pos, applied):
  """Lane lines as the model reports them: seen from the camera, shifted by -applied."""
  seen = camera_pos + applied
  return -seen - HALF_LANE, -seen + HALF_LANE


def drive(auto, seconds, natural=-0.10, v=CITY, lat_active=True, push=0.0, steady_torque=0.0, calibrated=True, prob=0.9,
          spikes=False):
  """natural: camera position the model drives at with zero offset.
  push: driver torque per meter the car body is off center (car right -> push left, + torque).
  steady_torque: torque that is always there (a hand resting on the wheel). Returns the final camera position."""
  rng = np.random.default_rng(0)
  applied = auto.offset
  camera = natural
  for i in range(int(seconds / DT)):
    applied = 0.98 * applied + 0.02 * auto.offset
    camera = natural - FOLLOW_GAIN * applied if lat_active else MOUNT  # by hand the driver holds the body centered
    car = camera - MOUNT  # car body position, right = +
    torque = (push * car + steady_torque) if lat_active else 0.0
    ly, ry = lines(camera + rng.normal(0, 0.03), applied)
    if spikes and i % 40 == 0:
      ly, ry = ly + 1.2, ry + 1.2  # one frame on the wrong lane
    auto.update(DT, applied, ly, ry, prob, prob, v, lat_active, 1.0, False, False, torque, False, calibrated)
  return camera


def test_position_loop_reaches_target():
  auto = CameraOffsetAuto(0.0, 0.20)
  camera = drive(auto, 900)
  assert abs(camera - 0.20) < 0.03


def test_small_steady_torque_is_ignored():
  # 2026-12-25: +3..+8 all day (hand weight, road crown) walked the target 0.25 m left in 3 h
  auto = CameraOffsetAuto(-0.35, 0.17)
  drive(auto, 3 * 3600, steady_torque=8.0)
  assert auto.target == 0.17


def test_clear_push_moves_target_at_most_the_cap():
  auto = CameraOffsetAuto(0.0, 0.10)
  drive(auto, 1800, push=200.0)  # target 0.10 vs mount 0.25: the body sits 0.15 m left, the driver pushes ~-30
  assert 0.10 < auto.target <= 0.10 + TARGET_DRIVE_CAP + 1e-9


def test_hands_off_keeps_target():
  auto = CameraOffsetAuto(0.0, 0.10)
  drive(auto, 600)
  assert auto.target == 0.10


def test_target_range():
  assert CameraOffsetAuto(0.0, -0.10).target == 0.0
  assert CameraOffsetAuto(0.0, 0.90).target == 0.4
  auto = CameraOffsetAuto(5.0, 0.2)
  assert auto.offsets == [1.0, 1.0]


def test_highway_does_not_drag_the_city_offset():
  # the model sits further right at highway speed: the highway offset follows, the city one stays
  auto = CameraOffsetAuto(-0.35, 0.17, -0.35)
  drive(auto, 900, natural=-0.10, v=CITY)
  city = auto.offsets[0]
  drive(auto, 900, natural=0.15, v=HIGHWAY)
  assert abs(auto.offsets[0] - city) < 1e-9
  assert auto.offsets[1] > city + 0.2
  camera = drive(auto, 120, natural=-0.10, v=CITY)  # back in town: still where it should be
  assert abs(camera - 0.17) < 0.05


def test_offset_blends_between_city_and_highway():
  auto = CameraOffsetAuto(-0.4, 0.2, 0.0)
  auto.v_ego = 70 / 3.6  # halfway between 50 and 90 km/h
  assert abs(auto.offset - -0.2) < 1e-6


def test_manual_learns_target_without_moving_offset():
  auto = CameraOffsetAuto(-0.30, 0.10)
  drive(auto, 600, lat_active=False)
  assert abs(auto.target - MOUNT) < 0.02
  assert auto.offsets == [-0.30, -0.30]


def test_uncalibrated_learns_nothing():
  auto = CameraOffsetAuto(-0.30, 0.10)
  drive(auto, 600, calibrated=False)
  drive(auto, 600, lat_active=False, calibrated=False)
  assert auto.offsets == [-0.30, -0.30] and auto.target == 0.10


def test_weak_lane_lines_learn_nothing():
  auto = CameraOffsetAuto(-0.30, 0.10)
  drive(auto, 600, prob=0.3)
  assert auto.offsets == [-0.30, -0.30] and auto.target == 0.10


def test_single_frame_spikes_are_skipped():
  clean, spiky = CameraOffsetAuto(-0.30, 0.20), CameraOffsetAuto(-0.30, 0.20)
  drive(clean, 300)
  drive(spiky, 300, spikes=True)  # the very first sample is a spike too
  assert spiky.outliers > 0
  assert abs(spiky.offset - clean.offset) < 0.02


def test_lasting_jump_is_accepted():
  auto = CameraOffsetAuto(0.0, 0.20)
  drive(auto, 60, natural=0.20)
  before = auto.offset
  drive(auto, 60, natural=-0.40)  # a different road: the car really sits 0.6 m further left
  assert auto.offset < before - 0.2  # the jump was taken as real and the loop moved the car right
