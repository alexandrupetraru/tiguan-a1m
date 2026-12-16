import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import zstandard
from openpilot.a1m.object_shadow import Sample
from openpilot.a1m.tests.test_object_shadow import MS, acc, event, packets
from tools.a1m.replay.coverage import COMPANIONS, Inventory, audit, motion, near


class TestObjectCoverage(unittest.TestCase):
  def test_two_sided_timing(self):
    times = [10, 20]
    self.assertFalse(near([], 9, 2))
    self.assertFalse(near(times, 8, 2))
    self.assertTrue(near(times, 9, 2))
    self.assertTrue(near(times, 21, 2))
    self.assertFalse(near(times, 22, 2))
    inv = Inventory("camera")
    for addr in COMPANIONS:
      inv.companions[addr, 4].append(20 * MS)
    self.assertTrue(inv.delivered(44 * MS, 4))
    self.assertFalse(inv.delivered(45 * MS, 4))
    self.assertFalse(inv.delivered(20 * MS, 5))
    del inv.companions[0xAF95405, 4]
    self.assertFalse(inv.delivered(20 * MS, 4))

  def test_velocity_estimate(self):
    window = [Sample(i * 60 * MS, None, None, 10., False, True, 200 - 3 * i) for i in range(11)]
    self.assertEqual(motion(window, 4, .20), "unknown")
    self.assertEqual(motion(window, 5, .20), "near_stationary")
    self.assertEqual(motion(window, 5, .17), "other")
    self.assertEqual(motion([replace(s, code=150) for s in window], 5, .20), "forward_motion")
    for change in ({"code": None}, {"ego": None}, {"code": 300}, {"time_ns": 200 * MS}):
      broken = window.copy()
      broken[5] = replace(window[5], **change)
      self.assertEqual(motion(broken, 5, .20), "unknown")

  def test_empty_with_status_and_media(self):
    word = (1 << 265) | (3 << 287) | (30 << 290)
    display = {"src": 2, "address": 0x300, "dat": word.to_bytes(48, "little")}
    extra = [{"src": 2, "address": addr, "dat": bytes(size)} for addr, size in COMPANIONS.items()]
    events = [event(0, can=[]), event(1, carState={"canValid": True, "standstill": True}),
              event(5, can=[display, *packets(2, False)]), event(20, can=extra),
              event(21, thumbnail={"timestampEof": 1006 * MS, "thumbnail": b"test"}),
              event(22, narrowRoadCameraState={"frameId": 2}), event(22, wideRoadCameraState={"frameId": 2, "image": b"pixels"}),
              event(23, narrowRoadEncodeIdx={"frameId": 2}), event(24, narrowRoadEncodeData={"data": b"data"}),
              event(25, valid=False, wideRoadEncodeData={"data": b"ignored"}),
              event(26, sendcan=[display]), event(28, can=[dict(display, src=130)])]
    with TemporaryDirectory() as d:
      path = Path(d) / "rlog.zst"
      path.write_bytes(zstandard.ZstdCompressor().compress(b"".join(events)))
      (path.parent / "fcamera.hevc").write_bytes(b"presence only")
      (path.parent / "ecamera.hevc").touch()
      result = audit(path, "gateway")
      self.assertEqual(result["media"]["fcamera.hevc"], 1)
      self.assertEqual(result["media"]["ecamera.hevc"], 0)
      self.assertEqual(result["media"]["qcamera.ts"], 0)
      self.assertEqual(result["stopped/0.20"], {"empty": 1})
      self.assertNotIn("moving", result)
      for key in ("ticks", "paired", "empty_with_companions", "display_detected", "display_car", "empty_near_thumbnail"):
        self.assertEqual(result["stopped_code_29_30"][key], 1)
      self.assertEqual(result["media"]["narrowRoadCameraState_with_pixels"], 0)
      self.assertEqual(result["media"]["wideRoadCameraState_with_pixels"], 1)
      self.assertEqual(result["media"]["narrowRoadEncodeIdx"], 1)
      self.assertEqual(result["media"]["narrowRoadEncodeData"], 1)
      self.assertEqual(result["media"]["wideRoadEncodeData"], 0)
      self.assertNotIn("range", audit(path, "camera"))

  def test_range_disagreement_and_missing_frames(self):
    display = {"src": 0, "address": 0x300, "dat": acc(102)}
    model = {"velocity": {"x": [9.]}, "leadsV3": [{"x": [21.52], "y": [-1.], "v": [0.], "prob": .9}]}
    events = [event(0, can=[]), event(1, carState={"canValid": True, "vEgo": 9.}), event(2, modelV2=model),
              event(2, carControl={"longActive": True}), event(5, can=[display, *packets(0, True)]),
              event(170, carState={"canValid": True, "vEgo": 9.}), event(171, can=[display])]
    with TemporaryDirectory() as d:
      path = Path(d) / "rlog.zst"
      path.write_bytes(zstandard.ZstdCompressor().compress(b"".join(events)))
      result = audit(path, "camera")
      self.assertEqual(result["active_moving/0.20"], {"within_3m": 1})
      self.assertEqual(result["moving/0.20"], {"within_3m": 1, "unavailable": 1})
      self.assertEqual(result["moving"]["all_four_companions"], 0)
      self.assertEqual(result["recorded_motion/near_stationary"], {"paired": 1, "empty": 0, "no_corridor": 0})
