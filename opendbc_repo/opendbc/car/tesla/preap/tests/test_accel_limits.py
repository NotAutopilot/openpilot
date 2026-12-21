"""Tests for Pre-AP longitudinal acceleration limits."""

from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.tesla.preap import interface
from opendbc.car.tesla.preap import virtual_das
from opendbc.car.tesla.preap.constants import ACCEL_PREAP_FOLLOW
from opendbc.car.tesla.preap.nap_conf import PEDAL_BP, PEDAL_MAX_VALUES


CAPTURE_SPEED = 31.394  # m/s, mean over 4.7 seconds before the speed step
CAPTURE_STEADY_OUTER_ACCEL = 0.37296  # m/s², mean over the same window


@pytest.mark.parametrize(
  ("personality", "maximum_accel"),
  (
    (1, 0.60),
    (2, 0.50),
  ),
)
def test_highway_set_speed_step_uses_comfort_ceiling(monkeypatch, personality, maximum_accel):
  """Keep a speed increase from reproducing the measured highway pedal surge."""
  params = SimpleNamespace(get=lambda _key, return_default: str(personality).encode())
  monkeypatch.setattr(interface, "_params", params)

  _, accel_max = interface.get_preap_accel_limits(31.35)

  assert accel_max <= maximum_accel


def test_highway_speed_step_bounds_pedal_command_rise(monkeypatch):
  """Bound the 0x551 rise that produced 1.22 m/s² in the highway capture."""
  params = SimpleNamespace(get=lambda _key, return_default: b"1")
  monkeypatch.setattr(interface, "_params", params)
  monkeypatch.setattr(
    virtual_das,
    "nap_conf",
    SimpleNamespace(get_pedal_profile_values=lambda: PEDAL_MAX_VALUES),
  )

  _, accel_max = interface.get_preap_accel_limits(CAPTURE_SPEED)
  controller = virtual_das.VirtualDAS(dt=0.02)
  coast = virtual_das.coast_di(CAPTURE_SPEED)
  pedal_di = coast

  for _ in range(200):
    pedal_di = controller.update(
      CAPTURE_STEADY_OUTER_ACCEL,
      v_ego=CAPTURE_SPEED,
      prev_pedal_di=pedal_di,
      a_ego=0.0,
      freeze_integrator=True,
    )
  steady_pedal_di = pedal_di
  max_pedal_di = float(np.interp(CAPTURE_SPEED, PEDAL_BP, PEDAL_MAX_VALUES))
  assert coast < steady_pedal_di < max_pedal_di

  pedal_commands = []
  for _ in range(50):
    pedal_di = controller.update(
      accel_max,
      v_ego=CAPTURE_SPEED,
      prev_pedal_di=pedal_di,
      a_ego=0.0,
      freeze_integrator=True,
    )
    pedal_commands.append(pedal_di)

  pedal_rise_di = max(pedal_commands) - steady_pedal_di
  assert 1.0 <= pedal_rise_di <= 7.0


@pytest.mark.parametrize("speed", [0.0, 0.65, 1.3, 7.5, 15.0, 25.0, 30.0, 31.35, 40.0, 45.0])
def test_aggressive_matches_tinkla_pedal_madmax(monkeypatch, speed):
  monkeypatch.setattr(interface, "_params", SimpleNamespace(get=lambda _key, return_default: b"0"))
  expected = np.interp(speed, [0.0, 1.3, 7.5, 15.0, 25.0, 40.0], [0.3, 1.6, 1.9, 1.5, 1.2, 1.0])
  assert interface.get_preap_accel_limits(speed) == pytest.approx((-1.5, expected))


@pytest.mark.parametrize(
  ("personality", "expected_accel"),
  (
    (1, 0.9),
    (2, 0.8),
  ),
)
def test_standstill_launch_accel_limits(monkeypatch, personality, expected_accel):
  params = SimpleNamespace(get=lambda _key, return_default: str(personality).encode())
  monkeypatch.setattr(interface, "_params", params)

  _, accel_max = interface.get_preap_accel_limits(0.0)

  assert accel_max == pytest.approx(expected_accel)
  assert ACCEL_PREAP_FOLLOW[0] == pytest.approx(0.8)


@pytest.mark.parametrize(
  ("personality", "expected_accel"),
  (
    (1, 0.9),
    (2, 0.8),
  ),
)
def test_city_accel_limits_are_unchanged(monkeypatch, personality, expected_accel):
  params = SimpleNamespace(get=lambda _key, return_default: str(personality).encode())
  monkeypatch.setattr(interface, "_params", params)

  _, accel_max = interface.get_preap_accel_limits(15.0)

  assert accel_max == pytest.approx(expected_accel)
