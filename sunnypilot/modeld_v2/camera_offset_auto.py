"""
Automatic CameraOffset: keeps the car where the driver wants it in the lane.

Three slow loops, all only on near-straight driving with two clear lane lines and a finished calibration:
  1. position: the camera's position in the lane (y right = +) is measured from the model's own lane lines
     (model output is shifted by -offset, so camera position = model lane center seen from the car, minus offset).
     The offset is moved so that this position reaches `target`. No driver input is needed.
     The model holds the car at a different place at different speeds, so there are two offsets: one for city
     speeds (V_LOW and below) and one for highway speeds (V_HIGH and above), blended in between. Each learns only
     at its own speeds, so a highway stretch no longer drags the city offset along.
  2. target: `target` is where the camera must sit for the car body to be centered (the device mount offset).
     It is learned from a clear, steady push on the wheel: the 10 s average driver torque must pass TORQUE_DEADBAND,
     because a small steady torque is a hand resting on the wheel or the road's crown, not a wish to move.
     One drive moves the target at most TARGET_DRIVE_CAP. Without hands on the wheel the target stays put.
  3. manual target: while the driver steers alone (lateral control off), where they hold the car IS the position
     they want, so the target follows the measured camera position directly (a few minutes of averaging).
     The offset does not move then: it has no effect on a car the driver steers.
Loops 1 and 2 run only while lateral control is on, loop 3 only while it is off.

Outliers: a sample whose camera position or lane width jumps far from the recent values (lane line switching, a
turn pocket opening at an intersection, a crosswalk) is skipped. If the jump lasts, the road really changed: the
filters restart from the new values and the warmup runs again.

Sign conventions (verified with the repo's warp, see CameraOffsetHelper): offset > 0 moves the car left,
offset < 0 moves it right; the car follows about 0.6-0.7 of the offset.
"""
import numpy as np

MAX_OFFSET = 1.0        # m, same bound as the manual setting
MIN_TARGET = 0.0        # m, camera mount position relative to the car centerline: the device sits right of center
MAX_TARGET = 0.4
V_LOW = 50 / 3.6        # m/s, at and below this the city offset applies
V_HIGH = 90 / 3.6       # m/s, at and above this the highway offset applies
MIN_SPEED = 25 / 3.6    # m/s
MAX_STEER_ANGLE = 8.0   # deg of steering wheel, ~280 m radius on the Ioniq 5: straights and gentle curves
MIN_LANE_PROB = 0.5
LANE_WIDTH = (2.6, 4.0)  # m, outside this the two lines are probably not our lane

POS_TAU = 5.0           # s, low-pass on the measured camera position
WARMUP = 5.0            # s of valid samples before the offset may move
RESET_AFTER = 1.0       # s of invalid samples that restart the warmup (short gaps are bridged)
FOLLOW_GAIN = 0.65      # car movement per meter of offset (measured on the road)
POS_TIME_CONSTANT = 60.0  # s, closed-loop time constant of the position loop
MAX_OFFSET_RATE = 0.01  # m/s

TORQUE_CLIP = 100.0     # driver torque units, larger pushes count as this much
TORQUE_DEADBAND = 15.0  # 10 s average torque below this is ignored (hand weight, road crown: +3..+8 on 2026-12-25)
TARGET_GAIN = 1e-5      # m/s per torque unit beyond the deadband: an average push of -30 moves the target 0.03 m in 200 s
TARGET_DRIVE_CAP = 0.03  # m, most the torque may move the target in one drive
MANUAL_TAU = 120.0      # s of valid manual driving for the target to move 63% of the way to the driver's position
MANUAL_WARMUP = 10.0    # s of valid manual samples before the target may move (skips the moments after a disengage)

OUTLIER_POSITION = 0.35  # m away from the filtered camera position
OUTLIER_WIDTH = 0.35     # m away from the filtered lane width
OUTLIER_ACCEPT = 2.0     # s of net outliers (outlier time minus normal time) after which they are the new normal


def high_weight(v_ego: float) -> float:
  """Share of the highway offset at this speed: 0 at V_LOW and below, 1 at V_HIGH and above."""
  return float(np.clip((v_ego - V_LOW) / (V_HIGH - V_LOW), 0.0, 1.0))


class CameraOffsetAuto:
  def __init__(self, offset: float, target: float, offset_high: float | None = None):
    low = float(np.clip(offset, -MAX_OFFSET, MAX_OFFSET))
    high = low if offset_high is None else float(np.clip(offset_high, -MAX_OFFSET, MAX_OFFSET))
    self.offsets = [low, high]  # city, highway
    self.v_ego = 0.0
    self.target = float(np.clip(target, MIN_TARGET, MAX_TARGET))
    self.torque_shift = 0.0   # how far the torque moved the target in this drive
    self.position = None    # filtered camera position in lane, m (right = +)
    self.valid_time = 0.0   # s of valid samples since the last long gap
    self.invalid_time = 0.0
    self.torque = 0.0       # filtered driver torque, for logging
    self.valid = False
    self.manual = False     # mode of the last valid samples: True = driver steering alone
    self.width = None       # filtered lane width, m
    self.outlier_time = 0.0
    self.outliers = 0       # skipped samples, for logging

  @property
  def offset(self) -> float:
    """The offset to apply at the current speed."""
    w = high_weight(self.v_ego)
    return (1.0 - w) * self.offsets[0] + w * self.offsets[1]

  def update(self, dt: float, applied_offset: float, left_y: float, right_y: float, left_prob: float, right_prob: float,
             v_ego: float, lat_active: bool, steering_angle: float, blinker: bool, lane_change: bool,
             driver_torque: float, steering_pressed: bool, calibrated: bool = True) -> bool:
    self.v_ego = v_ego  # the applied offset follows the speed even while nothing is learned
    width = right_y - left_y
    self.valid = (calibrated and v_ego > MIN_SPEED and abs(steering_angle) < MAX_STEER_ANGLE and not blinker and
                  not lane_change and min(left_prob, right_prob) > MIN_LANE_PROB and LANE_WIDTH[0] < width < LANE_WIDTH[1] and
                  np.isfinite(left_y) and np.isfinite(right_y) and 0.0 < dt < 0.5)
    if not self.valid:
      self.invalid_time += min(max(dt, 0.0), 0.5)
      if self.invalid_time > RESET_AFTER:
        self.valid_time = 0.0
      return False
    self.invalid_time = 0.0
    manual = not lat_active
    if manual != self.manual:  # a new mode starts its own warmup
      self.manual = manual
      self.valid_time = 0.0

    camera_position = -(left_y + right_y) / 2.0 - applied_offset
    if self.position is None or self.valid_time == 0.0:
      self.position, self.width, self.outlier_time = camera_position, width, 0.0
    elif abs(camera_position - self.position) > OUTLIER_POSITION or abs(width - self.width) > OUTLIER_WIDTH:
      self.outlier_time += dt
      if self.outlier_time < OUTLIER_ACCEPT:
        self.outliers += 1
        self.valid = False
        return False
      # the jump lasted: start over from here
      self.position, self.width, self.outlier_time, self.valid_time = camera_position, width, 0.0, 0.0
    else:
      # wind down instead of clearing: a stray sample that happens to match does not hide a lasting jump
      self.outlier_time = max(self.outlier_time - dt, 0.0)
      self.position += (camera_position - self.position) * min(dt / POS_TAU, 1.0)
      self.width += (width - self.width) * min(dt / POS_TAU, 1.0)
    self.valid_time += dt

    # 3. manual driving: the driver's own position is the target; the offset stays put
    if manual:
      if self.valid_time >= MANUAL_WARMUP:
        self.target = float(np.clip(self.target + (self.position - self.target) * min(dt / MANUAL_TAU, 1.0), MIN_TARGET, MAX_TARGET))
      return True

    # 2. target from a clear, steady push on the wheel (+ torque = left); hard overrides are skipped
    if not steering_pressed:
      torque = float(np.clip(driver_torque, -TORQUE_CLIP, TORQUE_CLIP))
      self.torque += (torque - self.torque) * min(dt / 10.0, 1.0)
      if abs(self.torque) > TORQUE_DEADBAND:
        excess = self.torque - np.copysign(TORQUE_DEADBAND, self.torque)
        shift = float(np.clip(self.torque_shift - TARGET_GAIN * excess * dt, -TARGET_DRIVE_CAP, TARGET_DRIVE_CAP))
        new_target = float(np.clip(self.target + shift - self.torque_shift, MIN_TARGET, MAX_TARGET))
        self.torque_shift += new_target - self.target
        self.target = new_target

    # 1. position loop: camera too far right (error > 0) -> raise the offset (moves the car left).
    # The correction goes to the city and highway offsets by their share at this speed.
    if self.valid_time >= WARMUP:
      error = self.position - self.target
      rate = float(np.clip(error / (FOLLOW_GAIN * POS_TIME_CONSTANT), -MAX_OFFSET_RATE, MAX_OFFSET_RATE))
      w = high_weight(v_ego)
      norm = (1.0 - w) ** 2 + w ** 2  # so the applied offset moves at `rate` at any speed
      for i, share in ((0, 1.0 - w), (1, w)):
        self.offsets[i] = float(np.clip(self.offsets[i] + rate * share / norm * dt, -MAX_OFFSET, MAX_OFFSET))
    return True
