import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import zstandard
from openpilot.a1m.object_shadow import Shadow, Vision, range_code
from openpilot.cereal import log
from tools.a1m.replay.object_view import write_view
from tools.a1m.replay.objects import replay, summary

MS = 1_000_000


def event(ms, valid=True, **kwargs):
  return log.Event.new_message(logMonoTime=(ms + 1000) * MS, valid=valid, **kwargs).to_bytes()


def acc(code):
  return (code << 290).to_bytes(48, "little")


def packets(bus, populated):
  # Synthetic two-list cycle. A reports a rear point at 20 m, B a side object at 4 m.
  neutral = 6400 << 12 | 4096 << 34 | 2048 << 55 | 2048 << 73 | 2048 << 123
  for base, x, y in ((0xAF95400, 20, 0), (0xAF95409, 4, -3)):
    for i in range(5):
      point = neutral
      if i == 0 and populated:
        point = (neutral + (x * 32 << 12) + (y * 32 << 34) + (13 * 16 << 55) |
                 1 | 6 << 8 | 64 << 144 | 128 << 159 | 1 << 191)
      yield {"src": bus, "address": base + i, "dat": (point << 16 | neutral << 233).to_bytes(64, "little")}


class TestObjectShadow(unittest.TestCase):
  def test_validity(self):
    for code in (0, 1, 2, 1000, 1023):
      self.assertIsNone(range_code(acc(code)))
    for code in (3, 999):
      self.assertEqual(range_code(acc(code)), code)
    self.assertIsNone(range_code(acc(3)[:-1]))
    lead = SimpleNamespace(x=[21.52], y=[-1], v=[15], prob=.6)
    model = SimpleNamespace(velocity=SimpleNamespace(x=[12]), leadsV3=[lead])
    self.assertEqual(Vision.from_model(model), Vision(20, 1, 3, .6))
    for field in ({"x": []}, {"y": []}, {"v": []}, {"v": [math.nan]}, {"x": [math.inf]}, {"prob": .5}, {"prob": 1.01}):
      model.leadsV3 = [SimpleNamespace(**(vars(lead) | field)), lead]
      self.assertIsNone(Vision.from_model(model))
    model.leadsV3 = []
    self.assertIsNone(Vision.from_model(model))

  def test_timing(self):
    s = Shadow("camera")
    v = Vision(20, 1, 3, .6)
    s.state = (MS, 10., False)
    s.model = (MS, v)
    s.control = (MS, True)
    self.assertIsNone(s.sample(0).ego)
    self.assertIsNone(s.sample(0).vision)
    self.assertFalse(s.sample(0).active)
    self.assertEqual(s.sample(100 * MS).ego, 10.)
    self.assertTrue(s.sample(100 * MS).active)
    self.assertIsNone(s.sample(101 * MS).ego)
    self.assertFalse(s.sample(101 * MS).active)
    self.assertEqual(s.sample(150 * MS).vision, v)
    self.assertIsNone(s.sample(151 * MS).vision)
    self.assertIsNone(s.on_acc(151 * MS, acc(100)).pair)
    self.assertFalse(s.stats["range"])

  def test_replay(self):
    model = {"velocity": {"x": [12.]}, "leadsV3": [{"x": [21.52], "y": [-1.], "v": [15.], "prob": .9}]}
    state = {"vEgo": 10., "canValid": True}
    frame = {"src": 2, "address": 0x300, "dat": acc(100)}
    data = b"".join([event(0, can=[]), event(3, modelV2=model), event(5, carControl={"longActive": True}),
                     event(10, can=[frame, *packets(130, False), *packets(2, True), *packets(0, False)]),
                     event(6, carState=state), event(20, sendcan=list(packets(2, True))),
                     event(30, valid=False, modelV2=model), event(31, valid=False, can=[]), event(32, can=[frame]),
                     event(40, carState={"canValid": False}), event(41, can=[frame])])
    with TemporaryDirectory() as d:
      path = Path(d) / "private-segment.zst"
      path.write_bytes(zstandard.ZstdCompressor().compress(data))
      samples = []
      stats = summary(replay(path, "gateway", samples).stats)
      self.assertEqual((stats["pairs"], stats["records"], stats["runs"]), (1, 2, 2))
      self.assertEqual((stats["active_moving_paired"], stats["active_moving_unavailable"]), (1, 1))
      self.assertEqual(stats["active_moving_corridor"], 1)
      self.assertNotIn("active_moving_B", stats)
      self.assertEqual(stats["moving_A_mae_017_m"], 3)
      self.assertEqual(stats["moving_A_mae_020_m"], 0)
      self.assertEqual(stats["A_vision_mae_x_m"], 0)
      self.assertEqual(stats["A_vision_mae_center_x_m"], 2)
      self.assertEqual(stats["A_vision_mae_y_m"], 1)
      self.assertEqual(stats["A_mae_v_rel_mps"], 0)
      self.assertIsNone(samples[-1].vision)
      self.assertIsNone(samples[-1].pair)
      self.assertIsNone(samples[-1].ego)
      camera = replay(path, "camera")
      self.assertEqual(camera.stats["empty_pairs"], 1)
      self.assertFalse(camera.stats["acc_ticks"])
      output = Path(d) / "view.html"
      write_view(output, "gateway", samples)
      page = output.read_text()
      self.assertNotIn(path.name, page)
      self.assertNotIn("__SAMPLES__", page)
      self.assertNotIn("__HARNESS__", page)
      self.assertIn('"tracks":null', page)
      with self.assertRaises(FileExistsError):
        write_view(output, "gateway", samples)
