"""NAP settings panel for the comma 4 / mici UI tree."""
from opendbc.car.tesla.preap.nap_params import NAPParamKeys
from openpilot.common.params import Params
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.big_multi_value_param import BigMultiValueParamToggle
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigToggle
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, BigInputDialog
from openpilot.selfdrive.ui.mici.layouts.settings.nap_script import launch_script, open_pedal_wizard
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  BACKUP_EPAS_INSTRUCTIONS,
  COOPERATIVE_STEERING,
  FLASH_EPAS_INSTRUCTIONS,
  HANDS_ON_LEVELS,
  HANDS_ON_PAUSE,
  PEDAL_CAN_BUS_VALUES,
  RADAR_OFFSET_MAX,
  RADAR_OFFSET_MIN,
  RESTORE_EPAS_INSTRUCTIONS,
  clear_conflicting_steering_modes,
  development_settings_available,
  development_settings_enabled,
  pedal_calibration_entry_enabled,
  set_steering_mode,
)

from openpilot.selfdrive.ui.radar.radar_view import RadarMonitorDialog
from openpilot.selfdrive.ui.ui_state import ui_state


class DevelopmentSettingsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    hands_on_pause = BigToggle(
      "hands-on pause", "next drive", ui_state.params.get_bool(HANDS_ON_PAUSE),
      toggle_callback=lambda checked: hands_on_pause.set_checked(set_steering_mode(HANDS_ON_PAUSE, checked)),
    )
    cooperative_steering = BigToggle(
      "cooperative steering", "next drive", ui_state.params.get_bool(COOPERATIVE_STEERING),
      toggle_callback=lambda checked: cooperative_steering.set_checked(set_steering_mode(COOPERATIVE_STEERING, checked)),
      description="steering assistance yields to light steering input. turn off hands-on pause first.",
    )
    hands_on_pause.set_enabled(lambda: development_settings_enabled() and not ui_state.params.get_bool(COOPERATIVE_STEERING))
    cooperative_steering.set_enabled(lambda: development_settings_enabled() and not ui_state.params.get_bool(HANDS_ON_PAUSE))
    hands_on_level = BigMultiValueParamToggle(
      "hands-on level",
      "TeslaPreapHandsOnLevel",
      values=HANDS_ON_LEVELS,
      labels=[str(level) for level in HANDS_ON_LEVELS],
      default_value=2,
    )
    hands_on_level.set_enabled(lambda: hands_on_pause.enabled and ui_state.params.get_bool(HANDS_ON_PAUSE))
    self._scroller.add_widgets([hands_on_pause, cooperative_steering, hands_on_level])

  def _update_state(self):
    if self.enabled and not development_settings_enabled():
      self.dismiss()
    super()._update_state()


def _open_development_settings() -> None:
  if not development_settings_enabled():
    return

  def confirm() -> None:
    # The level control can repair a stale value on construction. Only create it after confirmation.
    if development_settings_enabled():
      clear_conflicting_steering_modes()
      gui_app.push_widget(DevelopmentSettingsLayoutMici())

  arrow = gui_app.texture("icons_mici/setup/small_slider/slider_arrow.png", 64, 55)
  warning = BigConfirmationDialog("development only\nnot for road use\nslide to open", arrow, confirm, red=True)
  # Keep each line inside the 306 px beside the slider handle.
  warning._slider._label.set_font_size(32)
  warning._slider._label.set_line_height(1.1)
  gui_app.push_widget(warning)


def _reboot_dialog() -> None:
  def confirm():
    Params().put_bool("DoReboot", True)

  icon = gui_app.texture("icons_mici/settings/device/reboot.png", 64, 70)
  gui_app.push_widget(BigConfirmationDialog("slide to\nreboot now", icon, confirm))


def _reboot_on_toggle(_):
  _reboot_dialog()


def _confirm_then_flash(slider_title: str, runner_title: str, instructions: str, module: str):
  """Slide-to-confirm dialog before launching a destructive EPAS script.

  Adds a deliberate gesture before an irreversible firmware operation.
  Read-only operations (extract, calibration, test) skip this.
  """
  def confirm():
    launch_script(runner_title, instructions, module)
  icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
  gui_app.push_widget(BigConfirmationDialog(slider_title, icon, confirm, red=True))


class RadarSettingsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    radar_enabled = BigParamControl("radar enabled", NAPParamKeys.RADAR_ENABLED)
    radar_enabled.set_enabled(ui_state.is_offroad)

    ignore_hw_fail = BigParamControl("ignore radar hardware fail", NAPParamKeys.RADAR_IGNORE_HW_FAIL)

    def on_radar_hud(checked):
      ui_state.radar_hud = checked

    radar_hud = BigParamControl("radar HUD", NAPParamKeys.RADAR_HUD, toggle_callback=on_radar_hud)

    radar_offset_btn = BigButton("radar lateral offset", self._radar_offset_label())
    radar_offset_btn.set_click_callback(lambda: self._open_radar_offset_input(radar_offset_btn))

    donor_vin_btn = BigButton("donor radar vin", self._radar_vin_label())
    donor_vin_btn.set_click_callback(lambda: self._open_radar_vin_input(donor_vin_btn))

    read_vin_btn = BigButton("read vin", self._read_vin_label())
    read_vin_btn.set_click_callback(lambda: self._on_read_vin(read_vin_btn))

    radar_position = BigMultiValueParamToggle(
      "donor radar position",
      NAPParamKeys.RADAR_POSITION,
      values=[0, 1, 2],
      labels=["0", "1", "2"],
      default_value=0,
    )

    radar_epas = BigMultiValueParamToggle(
      "donor epas type",
      NAPParamKeys.RADAR_EPAS_TYPE,
      values=[0, 1, 2, 3, 4],
      labels=["0", "1", "2", "3", "4"],
      default_value=0,
    )

    live_radar_btn = BigButton("live radar", "open")
    live_radar_btn.set_click_callback(lambda: gui_app.push_widget(RadarMonitorDialog()))
    diagnose_radar_btn = BigButton("diagnose radar", "diagnose")
    diagnose_radar_btn.set_click_callback(
      lambda: launch_script("Diagnose Radar", "", "diagnose_radar"))
    diagnose_radar_btn.set_enabled(ui_state.is_offroad)
    test_radar_btn = BigButton("test radar", "test")
    test_radar_btn.set_click_callback(
      lambda: launch_script("Test Radar", "", "test_radar"))
    test_radar_btn.set_enabled(ui_state.is_offroad)

    self._scroller.add_widgets([
      radar_enabled,
      ignore_hw_fail,
      radar_hud,
      radar_offset_btn,
      donor_vin_btn,
      read_vin_btn,
      radar_position,
      radar_epas,
      live_radar_btn,
      diagnose_radar_btn,
      test_radar_btn,
    ])

  def _radar_offset_label(self) -> str:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      return f"{float(raw or 0):+.2f}m"
    except (TypeError, ValueError):
      return "+0.00m"

  def _radar_vin_label(self) -> str:
    raw = self._params.get(NAPParamKeys.RADAR_DONOR_VIN, return_default=True) or ""
    if isinstance(raw, bytes):
      raw = raw.decode("ascii", errors="ignore")
    vin = "".join(ch for ch in str(raw).upper() if ch.isalnum())
    return vin if len(vin) == 17 else "not set"

  def _read_vin_label(self) -> str:
    return "reading..." if self._params.get_bool(NAPParamKeys.RADAR_READ_VIN) else "read"

  def _open_radar_offset_input(self, btn: BigButton) -> None:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      default_text = f"{float(raw or 0):.2f}"
    except (TypeError, ValueError):
      default_text = "0.00"

    def on_confirm(text: str) -> None:
      try:
        v = float(text)
      except (TypeError, ValueError):
        return
      v = max(RADAR_OFFSET_MIN, min(RADAR_OFFSET_MAX, v))
      try:
        self._params.put(NAPParamKeys.RADAR_OFFSET, v)
      except Exception:
        return
      btn.set_value(self._radar_offset_label())

    gui_app.push_widget(BigInputDialog(
      f"radar offset (m, {RADAR_OFFSET_MIN} to {RADAR_OFFSET_MAX})",
      default_text=default_text,
      confirm_callback=on_confirm,
    ))

  def _open_radar_vin_input(self, btn: BigButton) -> None:
    current = self._radar_vin_label()

    def on_confirm(text: str) -> None:
      vin = "".join(ch for ch in (text or "").upper() if ch.isalnum())
      try:
        self._params.put(NAPParamKeys.RADAR_DONOR_VIN, vin if len(vin) == 17 else "")
      except Exception:
        return
      btn.set_value(self._radar_vin_label())

    gui_app.push_widget(BigInputDialog(
      "donor radar vin",
      default_text="" if current == "not set" else current,
      minimum_length=0,
      confirm_callback=on_confirm,
    ))

  def _on_read_vin(self, btn: BigButton) -> None:
    if ui_state.engaged:
      gui_app.push_widget(BigDialog("disengage first", "VIN read is blocked while engaged."))
      return

    def confirm():
      self._params.put_bool(NAPParamKeys.RADAR_READ_VIN, True)
      btn.set_value(self._read_vin_label())

    icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
    gui_app.push_widget(BigConfirmationDialog("slide to\nread vin", icon, confirm))


class NAPLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    # set_enabled accepts bool | Callable[[], bool]. Pass methods directly
    # (e.g. ui_state.is_offroad), NOT lambdas-wrapping-methods. The form
    # `lambda: ui_state.is_offroad` returns the bound method object —
    # always truthy — and silently leaves destructive actions clickable
    # while onroad.

    self._enable_nap = BigToggle(
      "enable nap",
      "training required",
      initial_state=self._params.get_bool(NAPParamKeys.ENABLED),
      toggle_callback=self._on_enable_nap,
    )
    self._enable_nap.set_enabled(ui_state.is_offroad)

    # ── Longitudinal control ─────────────────────────
    pedal_enabled = BigParamControl("pedal interceptor", NAPParamKeys.PEDAL_ENABLED)
    pedal_enabled.set_enabled(ui_state.is_offroad)

    # ── Pedal hardware ───────────────────────────────
    # default_value=2 matches NAPPedalCanBus declared default in params_keys.h
    # and the runtime fallback ("any nonzero is bus 2"). If the param is set
    # to an out-of-range value (1, etc.), the widget rewrites it to 2 rather
    # than render bus 0 while the runtime acts as bus 2.
    pedal_can_bus = BigMultiValueParamToggle(
      "pedal can bus",
      NAPParamKeys.PEDAL_CAN_BUS,
      values=PEDAL_CAN_BUS_VALUES,
      labels=["bus 0", "bus 2"],
      default_value=2,
    )
    pedal_can_bus.set_enabled(ui_state.is_offroad)


    pedal_calib_status = BigButton(
      "pedal calibration",
      "calibrated" if self._params.get_bool(NAPParamKeys.PEDAL_CALIB_DONE) else "not calibrated",
    )

    # Pedal calibration is hosted in this UI. Ignition-on stationary/waiting
    # may open the wizard. Other destructive tools stay offroad-gated.
    calibrate_pedal_btn = BigButton("calibrate pedal", "start")
    calibrate_pedal_btn.set_click_callback(open_pedal_wizard)
    calibrate_pedal_btn.set_enabled(pedal_calibration_entry_enabled)


    radar_settings_btn = BigButton("radar settings", "open")
    radar_settings_btn.set_click_callback(lambda: gui_app.push_widget(RadarSettingsLayoutMici()))

    # ── iBooster (locked off) ────────────────────────
    ibooster_enabled = BigParamControl("ibooster enabled", NAPParamKeys.IBOOSTER_ENABLED)
    ibooster_enabled.set_enabled(False)

    # Manual override when CAN fingerprinting does not recognize the car.
    force_pre_ap = BigParamControl("force pre-ap mode", NAPParamKeys.FORCE_PRE_AP,
                                   toggle_callback=_reboot_on_toggle,
                                   description="use when the car is not recognized")

    # ── Actions ──────────────────────────────────────
    backup_epas_btn = BigButton("backup epas", "extract")
    backup_epas_btn.set_click_callback(
      lambda: launch_script("Backup EPAS Firmware", BACKUP_EPAS_INSTRUCTIONS,
                            "scripts.nap.extract_epas",
                            ))
    backup_epas_btn.set_enabled(ui_state.is_offroad)

    flash_epas_btn = BigButton("flash epas", "flash")
    flash_epas_btn.set_click_callback(
      lambda: _confirm_then_flash(
        "slide to\nflash epas",
        "Flash EPAS Firmware", FLASH_EPAS_INSTRUCTIONS, "scripts.nap.flash_epas",
      ))
    flash_epas_btn.set_enabled(ui_state.is_offroad)

    restore_epas_btn = BigButton("restore epas", "restore")
    restore_epas_btn.set_click_callback(
      lambda: _confirm_then_flash(
        "slide to\nrestore epas",
        "Restore EPAS Firmware", RESTORE_EPAS_INSTRUCTIONS, "scripts.nap.restore_epas",
      ))
    restore_epas_btn.set_enabled(ui_state.is_offroad)

    development_btn = BigButton("development settings", "open")
    development_btn.set_visible(development_settings_available)
    development_btn.set_enabled(development_settings_enabled)
    development_btn.set_click_callback(_open_development_settings)

    self._scroller.add_widgets([
      self._enable_nap,
      pedal_enabled,
      pedal_can_bus,
      pedal_calib_status,
      calibrate_pedal_btn,
      radar_settings_btn,
      ibooster_enabled,
      force_pre_ap,
      backup_epas_btn,
      flash_epas_btn,
      restore_epas_btn,
      development_btn,
    ])

  def _on_enable_nap(self, checked: bool) -> None:
    if not checked:
      self._params.put_bool(NAPParamKeys.ENABLED, False)
      return
    self._enable_nap.set_checked(False)
    if not ui_state.is_offroad():
      return
    from openpilot.selfdrive.ui.mici.layouts.settings.nap_training import NapTrainingMici
    gui_app.push_widget(NapTrainingMici(self._on_nap_training_accepted, self._on_nap_training_declined))

  def _on_nap_training_accepted(self) -> None:
    self._params.put_bool(NAPParamKeys.ENABLED, True)
    self._enable_nap.set_checked(True)
    gui_app.pop_widgets_to(self, instant=True)

  def _on_nap_training_declined(self) -> None:
    self._params.put_bool(NAPParamKeys.ENABLED, False, block=True)
    self._enable_nap.set_checked(False)
    gui_app.pop_widgets_to(self, instant=True)
    self._params.put_bool("DoReboot", True, block=True)

