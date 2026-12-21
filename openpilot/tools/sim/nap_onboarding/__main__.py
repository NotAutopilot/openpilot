"""Desktop-only NAP training. No live vehicle inputs, driving processes or persistent consent."""
import argparse
import os

from openpilot.common.hardware import PC
from openpilot.common.prefix import OpenpilotPrefix


def main():
  if not PC:
    raise SystemExit('This walkthrough only runs on a desktop.')
  parser = argparse.ArgumentParser(description=__doc__, epilog='P/R/N/D: simulate gear changes. Ctrl+R: restart in Park.')
  parser.add_argument('device', choices=('c3x', 'c4'), nargs='?', default='c3x')
  big = parser.parse_args().device == 'c3x'
  # Raylib selects the display layout and scale at import time.
  os.environ['BIG'] = '1' if big else '0'
  os.environ.setdefault('SCALE', '0.5' if big else '2')
  with OpenpilotPrefix():
    from openpilot.system.ui.lib.application import gui_app
    device = '3X' if big else '4'
    gui_app.init_window(f'NotAutopilot - comma {device} simulator', fps=30)
    if big:
      from openpilot.selfdrive.ui.nap_onboarding.wizard import Wizard
      gui_app.push_widget(Wizard())
    else:
      from openpilot.selfdrive.ui.nap_onboarding.four import FourWizard
      gui_app.push_widget(FourWizard())
    for _ in gui_app.render():
      pass
    gui_app.close()


if __name__ == '__main__':
  main()
