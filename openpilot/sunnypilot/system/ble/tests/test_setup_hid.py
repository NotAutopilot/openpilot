import os
import subprocess
from pathlib import Path

import pytest


@pytest.fixture
def setup(tmp_path):
  # Substitute only in the test copy. The privileged script accepts no path overrides.
  script = Path(__file__).parents[1] / "setup_hid.sh"
  body = script.read_text().replace("== 0 && -z", f"== {os.getuid()} && -z").replace("[[ $EUID == 0 ]]", ":")
  body = body.replace("export PATH=", f"export PATH={tmp_path}:").replace("sleep 4", "true")
  for prefix in ("/data/params/d", "/etc/bluetooth", "/run/nap-controller-bt", "/run/systemd/system"):
    body = body.replace(prefix, str(tmp_path / prefix[1:]))
  body = body.replace("/dev/uhid", "/dev/null")
  (tmp_path / "setup.sh").write_text(body)
  for cmd in ("systemctl", "btmgmt"):
    exe = tmp_path / cmd
    exe.write_text("""#!/bin/bash
echo "$*" >> calls
if [[ -f fail && $(<fail) == "$*" ]]; then exit 1; fi
case "$*" in
  *info) echo "current settings: $(<mode)" ;;
  *"ssp on") echo "le ssp br/edr" > mode ;;
esac
""")
    exe.chmod(0o755)
  (tmp_path / "mode").write_text("le")
  params = tmp_path / "data/params/d"
  params.mkdir(parents=True)
  for key in ("ControllersEnabled", "IsOffroad", "IsEngaged", "ControllerSetupAllowed"):
    (params / key).write_text("0" if key == "IsEngaged" else "1")
  etc = tmp_path / "etc/bluetooth"
  etc.mkdir(parents=True)
  (etc / "main.conf").write_text("[General]\nControllerMode = le\nPrivacy = device\n")
  (etc / "input.conf").write_text("[General]\n#UserspaceHID=true\n#ClassicBondedOnly=true\n")

  def run(*args, success=True):
    result = subprocess.run(["bash", "setup.sh", *args], cwd=tmp_path, check=False)
    assert (result.returncode == 0) == success
    return (tmp_path / "calls").read_text().splitlines() if (tmp_path / "calls").exists() else []

  return run


def test_boot_then_parked_activation(tmp_path, setup):
  assert setup() == ["daemon-reload"]
  runtime = tmp_path / "run/nap-controller-bt"
  assert (runtime / "main.conf").read_text() == "[General]\nControllerMode = dual\nPrivacy = device\n"
  assert (runtime / "input.conf").read_text() == "[General]\nUserspaceHID=true\n#ClassicBondedOnly=true\n"
  assert "ControllerMode = le" in (tmp_path / "etc/bluetooth/main.conf").read_text()
  assert (tmp_path / "run/systemd/system/bluetooth.service.d/nap-controller.conf").read_text().count("BindReadOnlyPaths=") == 2
  (tmp_path / "data/params/d/ControllerSetupAllowed").write_text("0")
  assert setup("--activate", success=False) == ["daemon-reload"]
  (tmp_path / "data/params/d/ControllerSetupAllowed").write_text("1")
  calls = setup("--activate")
  assert calls == ["daemon-reload", "try-restart bluetooth.service", "--index 0 info", "--index 0 power off",
                   "--index 0 bredr on", "--index 0 ssp on", "--index 0 power on", "--index 0 info"]
  assert setup("--activate") == calls + ["--index 0 info"]


def test_retry_pending_service_change(tmp_path, setup):
  (tmp_path / "fail").write_text("try-restart bluetooth.service")
  setup("--activate", success=False)
  (tmp_path / "fail").unlink()
  assert setup("--activate").count("try-restart bluetooth.service") == 2


def test_do_not_touch_disabled_or_untrusted_runtime(tmp_path, setup):
  enabled = tmp_path / "data/params/d/ControllersEnabled"
  enabled.write_text("0")
  assert setup("--activate") == []
  enabled.write_text("1")
  (tmp_path / "run").mkdir()
  (tmp_path / "run/nap-controller-bt").symlink_to(tmp_path)
  assert setup("--activate", success=False) == []


def test_radio_is_powered_back_on_after_ssp_failure(tmp_path, setup):
  (tmp_path / "fail").write_text("--index 0 ssp on")
  calls = setup("--activate", success=False)
  assert calls[-4:] == ["--index 0 power off", "--index 0 bredr on", "--index 0 ssp on", "--index 0 power on"]
