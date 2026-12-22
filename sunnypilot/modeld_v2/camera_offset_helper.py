"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import DEVICE_CAMERAS

MAX_CAMERA_OFFSET = 1.0  # m, the settings' range (upstream: 0.35; widened here to test large mount offsets)


class CameraOffsetHelper:
  def __init__(self):
    self.camera_offset = 0.0
    self.actual_camera_offset = 0.0
    self._initialized = False
    self._last_log = 0.0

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

  def load_offset(self, params):
    offset = params.get("CameraOffset", return_default=True)
    if offset is None or not np.isfinite(offset) or abs(offset) > MAX_CAMERA_OFFSET + 1e-6:  # older sunnypilot stored whole centimeters
      offset = 0.0
      params.put("CameraOffset", offset)
    self.set_offset(offset)
    if not self._initialized:
      self.actual_camera_offset = self.camera_offset
      self._initialized = True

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
      cloudlog.info(f"camera_offset param={self.camera_offset:.3f} actual={self.actual_camera_offset:.3f} height={height:.2f} "
                    f"v_horizon={v_horizon_main:.1f} wide={main_wide_camera} tfm_row0={np.round(model_transform_main[0], 4).tolist()}")
    return model_transform_main, model_transform_extra
