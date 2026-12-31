import unittest
from collections import defaultdict
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.values import CAR, HyundaiFlags


class TestAolHud(unittest.TestCase):
  def test_the_dash_shows_the_steering(self):
    """The steering symbol follows the steering, not the cruise control"""
    dbc = "hyundai_can_generated"
    cp = structs.CarParams()
    cp.carFingerprint = CAR.HYUNDAI_PALISADE
    cp.flags = int(HyundaiFlags.SEND_LFA)
    cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
    for enabled in (False, True):
      for lat_active in (False, True):
        with self.subTest(enabled=enabled, lat_active=lat_active):
          cc = structs.CarControl()
          cc.enabled = enabled
          cc.latActive = lat_active
          cc.hudControl.leftLaneVisible = cc.hudControl.rightLaneVisible = True
          controller = CarController({Bus.pt: dbc}, cp)
          msgs = controller.create_can_msgs(lat_active, 0, False, 0, 0, False, cc.hudControl, cc.actuators,
                                            SimpleNamespace(lkas11=defaultdict(int)), cc)
          self.assertEqual([m[0] for m in msgs], [0x340, 0x485])
          parser = CANParser(dbc, [("LKAS11", 0), ("LFAHDA_MFC", 0)], 0)
          parser.update([(0, msgs)])
          self.assertEqual(parser.vl["LKAS11"]["CF_Lkas_LdwsSysState"], 3 if lat_active else 4)
          self.assertEqual(parser.vl["LKAS11"]["CF_Lkas_FcwOpt_USM"], 2 if lat_active else 1)
          self.assertEqual(parser.vl["LFAHDA_MFC"]["LFA_Icon_State"], 2 if lat_active else 0)


if __name__ == "__main__":
  unittest.main()
