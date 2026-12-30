"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

import numpy as np
import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.mici.onroad import augmented_road_view as mici
from openpilot.selfdrive.ui.onroad import augmented_road_view as tizi
from openpilot.selfdrive.ui.onroad import cameraview


class TestDarkMode(OpenpilotTestCase):
  def test_camera_is_replaced_by_black_and_comes_back(self, mocker):
    nv12 = mocker.patch.object(rl.cpu, "nv12")
    mocker.patch.object(rl.cpu, "target_raylib")
    rect_draw = mocker.patch.object(rl, "draw_rectangle_rec")
    frame = SimpleNamespace(width=1928, height=1208, stride=2048, uv_offset=0, data=b"")
    rect = rl.Rectangle(0, 0, 536, 240)
    for module in (tizi, mici):
      with self.subTest(module=module.__name__):
        view = module.AugmentedRoadView.__new__(module.AugmentedRoadView)
        view._switching, view._new_frame, view._stream_type = False, False, tizi.NARROW_ROAD_CAM
        view._enhance_driver = False
        view.frame = None
        view.client = SimpleNamespace(recv=lambda timeout_ms: frame, is_connected=lambda: True)
        # The path is drawn with the transform set here, so it has to run in dark mode too.
        matrix = mocker.patch.object(view, "_calc_frame_matrix", return_value=np.eye(3))
        state = mocker.patch.object(module, "ui_state", SimpleNamespace(dark_mode=True))
        nv12.reset_mock()
        rect_draw.reset_mock()
        cameraview.CameraView._render(view, rect)
        nv12.assert_not_called()
        rect_draw.assert_called_once_with(rect, rl.BLACK)
        matrix.assert_called_once()
        assert view.frame is frame
        state.dark_mode = False
        cameraview.CameraView._render(view, rect)
        nv12.assert_called_once()
        assert nv12.call_args.args[-1]  # The waiting frame is converted, not an old one.
