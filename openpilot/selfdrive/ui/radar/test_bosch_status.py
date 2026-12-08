from openpilot.cereal import messaging
from openpilot.selfdrive.ui.radar.bosch_status import BoschRadarMonitor


def _radar_tracks_reader(*, measured=True):
  msg = messaging.new_message("radarTracks")
  points = msg.radarTracks.init("points", 1)
  points[0].trackId = 3
  points[0].dRel = 8.0
  points[0].yRel = 0.0
  points[0].vRel = 0.1
  points[0].measured = measured
  return msg.as_reader().radarTracks


def test_live_tracks_reads_measured():
  tracks = _radar_tracks_reader(measured=True)
  status = BoschRadarMonitor().update(0.0, [], tracks)
  assert status.tracks[0].track_id == 3
  assert status.tracks[0].measured is True


def test_unmeasured_live_track():
  tracks = _radar_tracks_reader(measured=False)
  status = BoschRadarMonitor().update(0.0, [], tracks)
  assert status.tracks[0].track_id == 3
  assert status.tracks[0].measured is False
