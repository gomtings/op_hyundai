"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import numpy as np

import cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.sunnypilot.modeld_v2.camera_offset_auto import CameraOffsetAuto

MAX_CAMERA_OFFSET = 1.0  # m, the settings' range (upstream: 0.35; widened here to test large mount offsets)


# All writes use put_nonblocking: this runs inside modeld's frame loop, and a blocking put (write + fsync) that stalls
# 100 ms or more drops a camera frame, which marks cameraOdometry invalid and shows "locationd Temporary Error".
class CameraOffsetHelper:
  def __init__(self):
    self.camera_offset = 0.0
    self.actual_camera_offset = 0.0
    self._initialized = False
    self._last_log = 0.0
    self.auto: CameraOffsetAuto | None = None
    self._sm_model = None
    self._last_model_t = 0.0
    self._last_save = 0.0
    self._saved = (None, None)
    self._learned_written = False  # True once this process stored CameraOffsetLearned (its removal then means a reset)
    self._last_status = 0.0
    self._status = None

  @staticmethod
  def get_v_horizon(intrinsics, rpy_calib):
    cy = intrinsics[1, 2]
    if len(rpy_calib) == 3 and np.isfinite(rpy_calib).all():
      fy = intrinsics[1, 1]
      pitch = rpy_calib[1]
      return float(cy - fy * np.tan(pitch))
    return float(cy)

  @staticmethod
  def apply_camera_offset(model_transform, height, offset_param, v_horizon):
    shear = np.eye(3, dtype=np.float32)
    shear[0, 1] = offset_param / height
    shear[0, 2] = -offset_param / height * v_horizon
    model_transform = (shear @ model_transform).astype(np.float32)
    return model_transform

  def set_offset(self, offset):
    self.camera_offset = offset

  @staticmethod
  def _finite(value, fallback):
    try:
      value = float(value)
    except (TypeError, ValueError):
      return fallback
    return value if np.isfinite(value) else fallback

  def load_offset(self, params):
    offset = params.get("CameraOffset", return_default=True)
    if offset is None or not np.isfinite(offset) or abs(offset) > MAX_CAMERA_OFFSET + 1e-6:  # older sunnypilot stored whole centimeters
      offset = 0.0
      params.put_nonblocking("CameraOffset", offset)

    if params.get_bool("CameraOffsetAuto"):
      if self.auto is not None and self._learned_written and params.get("CameraOffsetLearned") is None:
        # "Reset learned offset" in the settings removed the stored values: start over from the manual offset
        cloudlog.info("camera_offset auto reset by the user")
        self.auto, self._learned_written = None, False
      if self.auto is None:
        # continue from the last learned offset, else from the manual one
        learned = self._finite(params.get("CameraOffsetLearned"), offset)
        learned_high = self._finite(params.get("CameraOffsetLearnedHigh"), learned)
        target = self._finite(params.get("CameraOffsetTarget", return_default=True), 0.2)
        self.auto = CameraOffsetAuto(learned, target, learned_high)
        self._saved = (*self.auto.offsets, self.auto.target)
        self._learned_written = params.get("CameraOffsetLearned") is not None
        cloudlog.info(f"camera_offset auto on: start offset={self.auto.offsets[0]:.3f} high={self.auto.offsets[1]:.3f} "
                      f"target={self.auto.target:.3f}")
      offset = self.auto.offset
    elif self.auto is not None:
      self._save_auto(params, force=True)
      self.auto = None
      params.remove("CameraOffsetStatus")
      self._status = None
      cloudlog.info("camera_offset auto off")

    self.set_offset(offset)
    if not self._initialized:
      self.actual_camera_offset = self.camera_offset
      self._initialized = True

  def _save_auto(self, params, force=False):
    now = time.monotonic()
    if self.auto is None or (not force and now - self._last_save < 10.0):
      return
    self._last_save = now
    state = (round(self.auto.offsets[0], 3), round(self.auto.offsets[1], 3), round(self.auto.target, 3))
    if self._learned_written and params.get("CameraOffsetLearned") is None:
      return  # the user reset the learned values; load_offset starts over, do not write the old ones back
    if force or state != self._saved:
      params.put_nonblocking("CameraOffsetLearned", state[0])  # city
      params.put_nonblocking("CameraOffsetLearnedHigh", state[1])
      params.put_nonblocking("CameraOffsetTarget", state[2])
      self._saved = state
      self._learned_written = True

  def _put_status(self, params):
    """Applied offset and what the automatic mode is doing, for the onroad screen: "<offset>|<learn|manual|hold>".
    Written only when it changes, at most every 2 s."""
    now = time.monotonic()
    if self.auto is None or now - self._last_status < 2.0:
      return
    state = "manual" if self.auto.valid and self.auto.manual else "learn" if self.auto.valid else "hold"
    status = f"{self.auto.offset:.2f}|{state}"
    if status != self._status:
      params.put_nonblocking("CameraOffsetStatus", status)
      self._status = status
      self._last_status = now

  def step(self, sm, params):
    """Call every modeld frame (after sm.update). Runs the automatic offset when CameraOffsetAuto is on.
    sm must hold carState, carControl and liveCalibration; the model's own modelV2 is read here."""
    if self.auto is None:
      return
    if self._sm_model is None:
      self._sm_model = messaging.SubMaster(['modelV2'])
    self._sm_model.update(0)
    if not self._sm_model.updated['modelV2']:
      return

    now = time.monotonic()
    dt = now - self._last_model_t if self._last_model_t else 0.0
    self._last_model_t = now
    model, cs = self._sm_model['modelV2'], sm['carState']
    lines, probs = model.laneLines, model.laneLineProbs
    if len(lines) != 4 or len(probs) != 4 or len(lines[1].y) == 0 or len(lines[2].y) == 0:
      return
    self.auto.update(dt, self.actual_camera_offset, lines[1].y[0], lines[2].y[0], probs[1], probs[2],
                     cs.vEgo, sm['carControl'].latActive, cs.steeringAngleDeg, cs.leftBlinker or cs.rightBlinker,
                     str(model.meta.laneChangeState) != 'off', cs.steeringTorque, cs.steeringPressed,
                     str(sm['liveCalibration'].calStatus) == 'calibrated')
    self.set_offset(self.auto.offset)
    self._save_auto(params)
    self._put_status(params)

  def update(self, model_transform_main, model_transform_extra, sm, main_wide_camera, intrinsics_extra=None):
    self.actual_camera_offset = (0.9 * self.actual_camera_offset) + (0.1 * self.camera_offset)
    dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
    height = sm["liveCalibration"].height[0] if sm['liveCalibration'].height else 1.22
    rpy_calib = sm['liveCalibration'].rpyCalib

    intrinsics_main = dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics
    v_horizon_main = self.get_v_horizon(intrinsics_main, rpy_calib)
    model_transform_main = self.apply_camera_offset(model_transform_main, height, self.actual_camera_offset, v_horizon_main)

    if intrinsics_extra is None:
      intrinsics_extra = dc.ecam.intrinsics
    v_horizon_extra = self.get_v_horizon(intrinsics_extra, rpy_calib)
    model_transform_extra = self.apply_camera_offset(model_transform_extra, height, self.actual_camera_offset, v_horizon_extra)

    now = time.monotonic()
    if now - self._last_log > 10.0:  # a line every 10 s to check that the offset reaches the warp (grep camera_offset in swaglog)
      self._last_log = now
      auto = ""
      if self.auto is not None:
        pos = f"{self.auto.position:.3f}" if self.auto.position is not None else "none"
        auto = (f" auto position={pos} target={self.auto.target:.3f} torque={self.auto.torque:.1f} "
                f"valid={int(self.auto.valid)} manual={int(self.auto.manual)} valid_time={self.auto.valid_time:.0f} "
                f"outliers={self.auto.outliers} city={self.auto.offsets[0]:.3f} highway={self.auto.offsets[1]:.3f} "
                f"v={self.auto.v_ego * 3.6:.0f} torque_shift={self.auto.torque_shift:.3f}")
      cloudlog.info(f"camera_offset param={self.camera_offset:.3f} actual={self.actual_camera_offset:.3f} height={height:.2f} "
                    f"v_horizon={v_horizon_main:.1f} wide={main_wide_camera} tfm_row0={np.round(model_transform_main[0], 4).tolist()}{auto}")
    return model_transform_main, model_transform_extra
