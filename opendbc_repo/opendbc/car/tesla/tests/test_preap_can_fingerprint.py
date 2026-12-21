"""CAN fingerprint for the Pre-AP Model S.

Bus 0 windows are the startup fingerprints from the logged cars: Jack, Ian,
two other testers, and a Tinkla Model S. Pedal traffic stays off the chassis
bus (GAS_SENSOR 0x552 is 6 bytes on bus 2). Radar, when present, is bus 1 and
is not part of this table. A window must select only TESLA_MODEL_S_PREAP with
the pedal frame on bus 2, on bus 0, or absent, and a non-matching bus 1 frame
must not replace that selection.
"""
import json
import unittest
from pathlib import Path

from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import can_fingerprint
from opendbc.car.tesla.values import CAR

_WINDOWS = json.loads((Path(__file__).parent / "preap_bus0_windows.json").read_text())
# 0x7FC is not a chassis address. A foreign bus 1 frame must not override bus 0.
_FOREIGN_BUS1 = CanData(0x7FC, b"\x00" * 8, 1)
_PEDAL_BUS2 = CanData(0x552, b"\x00" * 6, 2)
_PEDAL_BUS0 = CanData(0x552, b"\x00" * 6, 0)


def _fingerprint(address_lengths: dict[str, int], extra: tuple[CanData, ...] = ()):
  packet = [CanData(int(address), b"\x00" * length, 0) for address, length in address_lengths.items()]
  packet.extend(extra)

  def can_recv(wait_for_one: bool = False):
    del wait_for_one
    return [packet]

  car_fingerprint, _finger = can_fingerprint(can_recv)
  return car_fingerprint


class TestPreAPCanFingerprint(unittest.TestCase):
  def test_logged_bus0_windows_match_only_preap(self):
    self.assertGreaterEqual(len(_WINDOWS), 50)
    for window in _WINDOWS:
      for extra in ((), (_PEDAL_BUS2,), (_PEDAL_BUS0,), (_FOREIGN_BUS1,)):
        with self.subTest(rel=window["rel"], extra=[(frame.address, frame.src) for frame in extra]):
          self.assertEqual(_fingerprint(window["w0"], extra), CAR.TESLA_MODEL_S_PREAP)

  def test_wrong_length_chassis_frame_matches_nobody(self):
    self.assertIsNone(_fingerprint({"551": 4}))
