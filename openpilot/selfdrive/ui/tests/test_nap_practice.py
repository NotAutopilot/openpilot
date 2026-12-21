import pytest

from opendbc.car.tesla.values import CruiseButtons as Lever
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.nap_onboarding import practice
from openpilot.selfdrive.ui.nap_onboarding.practice import Exercise, Practice


@pytest.fixture
def feed(monkeypatch):
  # Deliver ordered bursts just as a slower UI loop receives them.
  pending = []
  now = 1_000_000_000
  counter = 14
  monkeypatch.setattr(practice, 'monotonic_ns', lambda: now)
  monkeypatch.setattr(messaging, 'sub_sock', lambda *args, **kwargs: object())
  monkeypatch.setattr(messaging, 'drain_sock', lambda _: pending)

  def send(p, *buttons, gap=50, bus=0, corrupt=False, valid=True, age=0):
    nonlocal now, counter
    if p._socket is None:
      p.update(False)
    for button in buttons:
      now += gap * 1_000_000
      packet = messaging.new_message('can', 1, valid=valid, logMonoTime=now - age * 1_000_000)
      data = bytes([button, 0, 0, 0, 0, 0, counter << 4])
      counter = (counter + 1) % 16
      packet.can[0].address = 0x45
      packet.can[0].src = bus
      packet.can[0].dat = data + bytes([practice.STALK_CRC(data) ^ int(corrupt)])
      pending.append(packet)
    p.update(False)
    pending.clear()

  return send


def test_single_needs_idle_pull_and_release_without_a_second_pull(feed):
  hits = []
  p = Practice(Exercise.PULL, lambda: hits.append(True))
  feed(p, Lever.MAIN, 0, Lever.MAIN, 0)
  feed(p, Lever.MAIN, 0)
  for _ in range(5):
    feed(p, 0, gap=100)
  assert not hits
  feed(p, Lever.MAIN, 0)
  for _ in range(4):
    feed(p, 0, gap=100)
  assert hits == [True]


@pytest.mark.parametrize('exercise,hold_ms,success', [
  (Exercise.RESUME, 249, True), (Exercise.RESUME, 250, False),
  (Exercise.HOLD, 249, False), (Exercise.HOLD, 250, True),
])
def test_double_pull_uses_packet_timestamps_not_ui_frames(feed, exercise, hold_ms, success):
  hits = []
  p = Practice(exercise, lambda: hits.append(True))
  feed(p, 0, Lever.MAIN, 0, Lever.MAIN)
  feed(p, Lever.MAIN, gap=150)
  assert not hits
  feed(p, 0, gap=hold_ms - 150)
  assert bool(hits) is success


def test_suspension_and_missing_packets_discard_partial_pulls(feed):
  hits = []
  p = Practice(Exercise.RESUME, lambda: hits.append(True))
  feed(p, 0, Lever.MAIN, 0)
  p.suspend()
  feed(p, 0, Lever.MAIN, 0)
  feed(p, Lever.MAIN, gap=201)
  feed(p, 0)
  assert not hits
  feed(p, Lever.MAIN, 0, Lever.MAIN, 0)
  assert hits == [True]


@pytest.mark.parametrize('bad', [{'bus': 128}, {'bus': 2}, {'valid': False}, {'corrupt': True}, {'age': 300}])
def test_invalid_or_echoed_cancel_does_not_advance(feed, bad):
  hits = []
  p = Practice(Exercise.CANCEL, lambda: hits.append(True))
  feed(p, 0)
  feed(p, Lever.CANCEL, **bad)
  assert not hits
  feed(p, 0, Lever.CANCEL)
  assert hits == [True]


def test_deep_detent_counts_once_across_soft_return(feed):
  changes = []
  p = Practice(Exercise.SPEED, adjust=changes.append)
  feed(p, 0, Lever.DECEL_SET, Lever.DECEL_2ND)
  assert sum(changes) == -5 and not p.released
  feed(p, Lever.DECEL_2ND, Lever.DECEL_SET, 0)
  assert sum(changes) == -5 and p.released
  feed(p, Lever.RES_ACCEL, 0, Lever.DECEL_SET, 0)
  assert changes[-2:] == [1, -1]


def test_already_held_brake_does_not_count_as_a_new_press():
  hits = []
  p = Practice(Exercise.BRAKE, lambda: hits.append(True))
  p.update(True)
  p.update(False)
  p.suspend()
  p.update(True)
  assert not hits
  p.update(False)
  p.update(True)
  assert hits == [True]
