#!/usr/bin/env bash
# AGNOS ships BlueZ configured for LE only and a kernel with UHID but no HIDP.
# Give bluetoothd its own config mounts for this boot, leaving /etc untouched.
set -euo pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
export LC_ALL=C
umask 022

runtime=/run/nap-controller-bt
dropins=/run/systemd/system/bluetooth.service.d
config=/etc/bluetooth
params=/data/params/d

parked() {
  [[ $(< "$params/ControllersEnabled") == 1 && $(< "$params/ControllerSetupAllowed") == 1 &&
     $(< "$params/IsOffroad") == 1 && $(< "$params/IsEngaged") == 0 ]]
}

restore_power=0
cleanup() {
  if ((restore_power)); then
    mgmt power on || true
  fi
  rm -rf -- "$scratch"
}

prepare() {
  [[ -c /dev/uhid && -r "$config/input.conf" && -r "$config/main.conf" ]]
  for dir in "$runtime" "$dropins"; do
    [[ ! -L $dir ]]
    mkdir -p "$dir"
    [[ $(stat -c %u "$dir") == 0 && -z $(find "$dir" -maxdepth 0 -perm /022 -print) ]]
  done
  scratch=$(mktemp -d "$runtime/setup.XXXXXXXX")
  trap cleanup EXIT

  sed -E 's/^[[:space:]]*ControllerMode[[:space:]]*=.*/ControllerMode = dual/' "$config/main.conf" > "$scratch/main.conf"
  sed -E 's/^[[:space:]#]*UserspaceHID[[:space:]]*=.*/UserspaceHID=true/' "$config/input.conf" > "$scratch/input.conf"
  grep -qx 'UserspaceHID=true' "$scratch/input.conf"
  cat > "$scratch/nap-controller.conf" <<CONF
[Service]
BindReadOnlyPaths=$runtime/input.conf:$config/input.conf
BindReadOnlyPaths=$runtime/main.conf:$config/main.conf
CONF

  for dest in "$runtime/input.conf" "$runtime/main.conf" "$dropins/nap-controller.conf"; do
    if ! cmp -s "$scratch/${dest##*/}" "$dest"; then
      touch "$runtime/reload" "$runtime/restart"
      mv -fT "$scratch/${dest##*/}" "$dest"
    fi
  done
  if [[ -e $runtime/reload ]]; then
    systemctl daemon-reload
    rm -f "$runtime/reload"
  fi
}

# btmgmt on AGNOS exits early if stdin is at EOF.
mgmt() {
  timeout 4 btmgmt --index 0 "$@" < <(sleep 4)
}

dual_mode() {
  local settings
  settings=" $(mgmt info | sed -n 's/.*current settings: //p') "
  [[ $settings == *" br/edr "* && $settings == *" ssp "* && $settings == *" le "* ]]
}

activate() {
  if [[ -e $runtime/restart ]]; then
    parked
    systemctl try-restart bluetooth.service
    rm -f "$runtime/restart"
  fi
  if ! dual_mode; then
    # A running adapter can retain LE-only settings across a bluetoothd restart.
    parked
    restore_power=1
    mgmt power off
    mgmt bredr on
    mgmt ssp on
    mgmt power on
    restore_power=0
    dual_mode
  fi
}

[[ $EUID == 0 ]]
[[ $(< "$params/ControllersEnabled") == 1 ]] || exit 0
prepare
if [[ ${1:-} == --activate ]]; then
  activate
fi
