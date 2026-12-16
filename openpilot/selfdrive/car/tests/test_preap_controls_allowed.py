from openpilot.selfdrive.car.preap_enable import controls_passive, preap_controls_allowed


def test_other_cars_are_not_gated():
  assert preap_controls_allowed("TOYOTA_COROLLA_TSS2", False)
  assert not controls_passive("TOYOTA_COROLLA_TSS2", False, True, True, False)


def test_preap_stays_off_until_nap_is_enabled():
  assert not preap_controls_allowed("TESLA_MODEL_S_PREAP", False)
  assert preap_controls_allowed("TESLA_MODEL_S_PREAP", True)
  assert controls_passive("TESLA_MODEL_S_PREAP", False, True, True, False)
  assert not controls_passive("TESLA_MODEL_S_PREAP", True, True, True, False)


def test_openpilot_off_or_dashcam_stays_passive():
  assert controls_passive("TESLA_MODEL_S_PREAP", True, False, True, False)
  assert controls_passive("TESLA_MODEL_S_PREAP", True, True, True, True)
  assert controls_passive("TESLA_MODEL_S_PREAP", True, True, False, False)
