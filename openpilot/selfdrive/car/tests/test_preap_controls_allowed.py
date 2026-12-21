import pytest

from openpilot.common.params import ParamKeyFlag, Params
from openpilot.selfdrive.car.preap_enable import NAP_TRAINING_VERSION, accept_training, controls_passive, preap_controls_allowed, training_enabled


@pytest.mark.parametrize("revision", [None, "old", "future"])
def test_legacy_enable_requires_current_training(tmp_path, revision):
  params = Params(str(tmp_path))
  params.put_bool("NAPEnabled", True, block=True)
  if revision is not None:
    params.put("NAPTrainingVersion", revision, block=True)
  assert not training_enabled(params)
  accept_training(params)
  assert training_enabled(params)


def test_training_persists_but_never_reenables_after_disable(tmp_path):
  params = Params(str(tmp_path))
  assert not training_enabled(params)
  accept_training(params)
  params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  restarted = Params(str(tmp_path))
  assert training_enabled(restarted)
  restarted.put_bool("NAPEnabled", False, block=True)
  restarted.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  assert params.get("NAPTrainingVersion") == NAP_TRAINING_VERSION
  assert not training_enabled(params)
  assert not {b"NAPTrainingVersion", b"NAPEnabled"}.intersection(params.all_keys(ParamKeyFlag.BACKUP))


@pytest.mark.parametrize("failed_write", ["clear", "revision", "enable"])
def test_interrupted_acceptance_stays_passive(tmp_path, monkeypatch, failed_write):
  params = Params(str(tmp_path))
  params.put_bool("NAPEnabled", True, block=True)
  put_bool = params.put_bool

  def write_flag(key, value, *, block):
    if failed_write != ("enable" if value else "clear"):
      put_bool(key, value, block=block)

  monkeypatch.setattr(params, "put_bool", write_flag)
  if failed_write == "revision":
    monkeypatch.setattr(params, "put", lambda key, value, *, block: None)

  with pytest.raises(OSError):
    accept_training(params)
  assert not training_enabled(Params(str(tmp_path)))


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
