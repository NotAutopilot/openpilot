from opendbc.car.tesla.radar_interface import RadarInterface as NapRadarInterface


class RadarInterface(NapRadarInterface):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.CP_SP = CP_SP
