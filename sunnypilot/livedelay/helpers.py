"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.common.params import Params

MIN_DELAY_RATIO = 0.7
MAX_DELAY_RATIO = 1.1
MIN_SCALED_DELAY = 0.15  # s, a ratio below 1 never brings the delay under this (or under the unscaled delay, if that is already lower)


def get_lat_delay(params: Params, stock_lat_delay: float, apply_ratio: bool = True) -> float:
  # LagdValueCache is written by lagd: the learned lateralDelay with Live Learning on, steerActuatorDelay + software delay with it off
  delay = float(params.get("LagdValueCache", return_default=True))

  if apply_ratio and params.get_bool("LagdToggle"):
    ratio = min(max(float(params.get("LagdDelayRatio", return_default=True)), MIN_DELAY_RATIO), MAX_DELAY_RATIO)
    delay = max(delay * ratio, min(delay, MIN_SCALED_DELAY))

  return delay
