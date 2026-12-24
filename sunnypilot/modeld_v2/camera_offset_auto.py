"""
Automatic CameraOffset: keeps the car where the driver wants it in the lane.

Three slow loops, all only on near-straight driving with two clear lane lines and a finished calibration:
  1. position: the camera's position in the lane (y right = +) is measured from the model's own lane lines
     (model output is shifted by -offset, so camera position = model lane center seen from the car, minus offset).
     The offset is moved so that this position reaches `target`. No driver input is needed.
  2. target: `target` is where the camera must sit for the car body to be centered (the device mount offset).
     It is learned very slowly from the driver's steering torque: a steady push to the right means the driver
     wants the car further right. Without hands on the wheel the target stays where it is.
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
MAX_TARGET = 0.6        # m, camera mount position relative to the car centerline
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
TARGET_GAIN = 1e-5      # m/s per torque unit: ~-20 average push moves the target 0.12 m in 10 min of valid driving
MANUAL_TAU = 120.0      # s of valid manual driving for the target to move 63% of the way to the driver's position
MANUAL_WARMUP = 10.0    # s of valid manual samples before the target may move (skips the moments after a disengage)

OUTLIER_POSITION = 0.35  # m away from the filtered camera position
OUTLIER_WIDTH = 0.35     # m away from the filtered lane width
OUTLIER_ACCEPT = 2.0     # s of net outliers (outlier time minus normal time) after which they are the new normal


class CameraOffsetAuto:
  def __init__(self, offset: float, target: float):
    self.offset = float(np.clip(offset, -MAX_OFFSET, MAX_OFFSET))
    self.target = float(np.clip(target, -MAX_TARGET, MAX_TARGET))
    self.position = None    # filtered camera position in lane, m (right = +)
    self.valid_time = 0.0   # s of valid samples since the last long gap
    self.invalid_time = 0.0
    self.torque = 0.0       # filtered driver torque, for logging
    self.valid = False
    self.manual = False     # mode of the last valid samples: True = driver steering alone
    self.width = None       # filtered lane width, m
    self.outlier_time = 0.0
    self.outliers = 0       # skipped samples, for logging

  def update(self, dt: float, applied_offset: float, left_y: float, right_y: float, left_prob: float, right_prob: float,
             v_ego: float, lat_active: bool, steering_angle: float, blinker: bool, lane_change: bool,
             driver_torque: float, steering_pressed: bool, calibrated: bool = True) -> bool:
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
        self.target = float(np.clip(self.target + (self.position - self.target) * min(dt / MANUAL_TAU, 1.0), -MAX_TARGET, MAX_TARGET))
      return True

    # 2. target from the driver's steady steering torque (+ = left); hard overrides are skipped
    if not steering_pressed:
      torque = float(np.clip(driver_torque, -TORQUE_CLIP, TORQUE_CLIP))
      self.torque += (torque - self.torque) * min(dt / 10.0, 1.0)
      self.target = float(np.clip(self.target - TARGET_GAIN * torque * dt, -MAX_TARGET, MAX_TARGET))

    # 1. position loop: camera too far right (error > 0) -> raise the offset (moves the car left)
    if self.valid_time >= WARMUP:
      error = self.position - self.target
      rate = np.clip(error / (FOLLOW_GAIN * POS_TIME_CONSTANT), -MAX_OFFSET_RATE, MAX_OFFSET_RATE)
      self.offset = float(np.clip(self.offset + rate * dt, -MAX_OFFSET, MAX_OFFSET))
    return True
