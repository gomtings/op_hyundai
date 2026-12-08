from openpilot.sunnypilot.livedelay.helpers import get_lat_delay


class FakeParams:
  def __init__(self, toggle: bool, cache: float, ratio: float = 1.0):
    self.toggle, self.values = toggle, {"LagdValueCache": cache, "LagdDelayRatio": ratio}

  def get_bool(self, key):
    assert key == "LagdToggle"
    return self.toggle

  def get(self, key, return_default=False):
    return self.values[key]


class TestGetLatDelay:
  def test_ratio_one_is_unchanged(self):
    assert get_lat_delay(FakeParams(True, 0.294), 0.0) == 0.294

  def test_ratio_scales_learned_delay(self):
    assert abs(get_lat_delay(FakeParams(True, 0.3, 0.9), 0.0) - 0.27) < 1e-9

  def test_ratio_is_clamped(self):
    assert abs(get_lat_delay(FakeParams(True, 0.3, 0.1), 0.0) - 0.21) < 1e-9
    assert abs(get_lat_delay(FakeParams(True, 0.3, 5.0), 0.0) - 0.33) < 1e-9

  def test_floor(self):
    assert get_lat_delay(FakeParams(True, 0.18, 0.7), 0.0) == 0.15
    assert get_lat_delay(FakeParams(True, 0.12, 0.7), 0.0) == 0.12  # already below the floor: never raised

  def test_toggle_off_uses_cached_software_delay_without_ratio(self):
    assert get_lat_delay(FakeParams(False, 0.3, 0.8), 0.27) == 0.3

  def test_apply_ratio_false(self):
    assert get_lat_delay(FakeParams(True, 0.3, 0.8), 0.0, apply_ratio=False) == 0.3
