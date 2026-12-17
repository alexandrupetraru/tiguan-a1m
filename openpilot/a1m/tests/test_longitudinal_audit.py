import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import zstandard

from openpilot.cereal import log
from tools.a1m.replay.longitudinal import Audit, MS, replay


def event(kind, time_ms, **values):
  msg = log.Event.new_message(logMonoTime=time_ms * MS, valid=True)
  msg.init(kind).from_dict(values)
  return msg


def factory(time_ms, status):
  msg = log.Event.new_message(logMonoTime=time_ms * MS, valid=True)
  msg.can = [{"address": 333, "src": 2, "dat": (status << 60).to_bytes(32, "little")}]
  return msg


class TestLongitudinalAudit(unittest.TestCase):
  def test_panda_latched_flag_vs_current_rate(self):
    a = Audit("gateway")
    for mode, rate in (("elm327", 18186), ("noOutput", 16000), ("noOutput", 0)):
      msg = log.Event.new_message(valid=True)
      msg.pandaStates = [{"safetyModel": mode, "faults": ["interruptRateCan2"], "canState1": {"irq1CallRate": rate},
                          "canState2": {"irq0CallRate": 20000}}]
      a.observe(msg)
    msg.valid = False
    a.observe(msg)
    self.assertEqual(a.stats["unknown_panda"], 1)
    self.assertEqual(a.stats["panda_can2_flag"], 3)
    self.assertEqual(a.stats["can1_elm_peak_irq"], 18186)
    self.assertEqual(a.stats["can1_elm_above_16000"], 1)
    self.assertEqual(a.stats["can1_other_peak_irq"], 16000)
    self.assertEqual(a.stats["can1_other_above_16000"], 0)

  def test_separate_sources(self):
    a = Audit("gateway")
    a.observe(event("carControl", 1, enabled=False))
    a.observe(event("carState", 2, canValid=True, accFaulted=False))
    a.frame(3 * MS, 267, 0, (3 << 88).to_bytes(48, "little"))
    a.observe(factory(4, 7))
    a.observe(event("carControl", 5, enabled=True, longActive=True))
    for bus in (0, 128, 192):
      a.frame(6 * MS, 333, bus, bytes(32))
    a.frame(7 * MS, 333, 0, ((4 << 77) | (1 << 56)).to_bytes(32, "little"), sent=True)
    a.observe(factory(24, 7))
    a.frame(25 * MS, 768, 2, bytes(48))
    a.frame(85 * MS, 768, 2, (50 << 290).to_bytes(48, "little"))
    a.frame(145 * MS, 768, 2, bytes(48))
    for key in ("acc_7_runs", "acc_7_active", "drive_off_requests", "start_bit_requests", "engagements_during_7", "range_codes_during_7"):
      self.assertEqual(a.stats[key], 1, key)
    for key in ("acc_7_frames", "acc_7_without_tsk_fault", "acc_7_reported_clear", "display_samples_during_7"):
      self.assertEqual(a.stats[key], 2, key)
    self.assertFalse(a.stats["acc_0_frames"])

  def test_awv_samples_are_not_durations_or_acc_faults(self):
    a = Audit("camera")
    a.observe(event("carControl", 0, enabled=True, longActive=True))
    for t, flag in [(10, 1), (30, 1), (50, 0), (1050, 1), (3050, 1)]:
      a.frame(t * MS, 219, 0, (flag << 17).to_bytes(48, "little"))
    self.assertEqual(a.stats["awv_1_runs"], 3)
    self.assertEqual(a.stats["awv_flag_samples"], 4)
    self.assertEqual(a.stats["awv_onset_active"], 1)
    self.assertEqual(a.stats["awv_onset_unknown"], 2)
    self.assertFalse(a.stats["acc_7_frames"])

  def test_cluster_bit_is_distinct_from_awv_and_other_display_bits(self):
    for harness, bus in (("gateway", 2), ("camera", 0)):
      a = Audit(harness)
      a.observe(event("carControl", 1, longActive=True))
      for src in (2 - bus, 128, 192):
        a.frame(2 * MS, 0x16A954AD, src, (0x8000).to_bytes(8, "little"))
      for t, value in [(3, 0x80), (203, 0x80), (243, 0x70), (283, 0x80), (683, 0x80)]:
        a.frame(t * MS, 0x16A954AD, bus, bytes([4, value]) + bytes(6))
      self.assertEqual(a.stats["hud_samples"], 5)
      self.assertEqual(a.stats["hud_flag_samples"], 4)
      self.assertEqual(a.stats["hud_1_runs"], 3)
      self.assertEqual(a.stats["hud_onset_active"], 1)
      self.assertEqual(a.stats["hud_onset_unknown"], 2)
      self.assertFalse(a.stats["awv_flag_samples"])

  def test_raw_pattern_before_or_after_moving_hud(self):
    a = Audit("gateway")
    hud = bytes.fromhex("04 80 00 00 fe 03 00 00")
    pattern = bytes.fromhex("ee 86 7f 60 18 01 00 02")
    a.observe(event("carState", 0, canValid=True, vEgo=8.))
    a.frame(1 * MS, 0x16A954AD, 2, hud)
    a.frame(11 * MS, 0x16A954C2, 2, pattern)
    a.frame(12 * MS, 0x16A954C2, 2, pattern)
    a.frame(13 * MS, 0x16A954AD, 2, hud)
    a.frame(14 * MS, 0x16A954C2, 2, bytes.fromhex("ee 86 7f 60 08 00 00 02"))
    a.frame(15 * MS, 0x16A954C2, 128, pattern)
    a.frame(100 * MS, 0x16A954AD, 2, hud)  # stale speed
    a.observe(event("carState", 110, canValid=True, vEgo=8.))
    a.frame(112 * MS, 0x16A954AD, 2, hud)  # exactly 100 ms is outside the window
    a.reset()
    a.frame(113 * MS, 0x16A954C2, 2, pattern)
    self.assertEqual(a.stats["unknown_radar_samples"], 4)
    self.assertEqual(a.stats["ee_samples"], 3)
    self.assertEqual(a.stats["moving_hud_samples"], 3)
    self.assertEqual(a.stats["moving_hud_near_ee"], 2)

  def test_standstill_and_hold_are_independent(self):
    a = Audit("gateway")
    a.observe(event("carControl", 0, enabled=True, longActive=True))
    for t, motion in [(1, 3), (2, 1), (3, 2), (4, 3), (5, 3), (105, 3)]:
      if t in (2, 5):
        a.frame(t * MS, 253, 0, (int(t == 5) << 53).to_bytes(8, "little"))
      a.frame(t * MS, 258, 0, (motion << 170).to_bytes(48, "little"))
    for signal in ("clear", "unknown", "set"):
      self.assertEqual(a.stats[f"stopped_active_hold_{signal}"], 1)

  def test_stale_malformed_or_invalid_input_breaks_association(self):
    a = Audit("gateway")
    a.observe(factory(1, 7))
    a.frame(2 * MS, 333, 2, bytes(8))
    a.frame(3 * MS, 768, 2, bytes(48))
    a.observe(factory(4, 7))
    invalid = factory(5, 2)
    invalid.valid = False
    a.observe(invalid)
    a.frame(6 * MS, 768, 2, bytes(48))
    a.observe(factory(125, 7))
    a.frame(225 * MS, 768, 2, bytes(48))
    self.assertEqual(a.stats["acc_7_runs"], 3)
    self.assertFalse(a.stats["display_samples_during_7"])
    self.assertEqual(a.stats["wrong_length"], 1)
    self.assertEqual(a.stats["invalid_can"], 1)

  def test_segment_order_and_gaps(self):
    with TemporaryDirectory() as root:
      paths = []
      for index, t in [(10, 40), (9, 20), (12, 60)]:
        path = Path(root) / f"synthetic--{index}" / "rlog.zst"
        path.parent.mkdir()
        path.write_bytes(zstandard.ZstdCompressor().compress(factory(t, 7).to_bytes()))
        paths.append(path)
      stats = replay(paths, "gateway")
      self.assertEqual(stats["segment_gaps"], 1)
      self.assertEqual(stats["acc_7_runs"], 2)
      with self.assertRaises(ValueError):
        replay([paths[0], paths[0]], "gateway")
      with self.assertRaises(ValueError):
        replay([paths[0], Path(root) / "other--0" / "rlog.zst"], "gateway")

  def test_gateway_handover_is_distinct_from_requests_and_faults(self):
    for step in (1, 9, 12):
      audit = Audit("gateway")
      audit.observe(event("carParams", 0, openpilotLongitudinalControl=True, pcmCruise=False))
      audit.observe(event("carControl", 1, enabled=False, longActive=False))
      audit.observe(factory(2, 7))
      before = ((15 << 8) | (2 << 60)).to_bytes(32, "little")
      after = ((((15 + step) & 15) << 8) | (2 << 60)).to_bytes(32, "little")
      audit.frame(3 * MS, 333, 0, before)
      audit.frame(5 * MS, 333, 0, after, sent=True)
      audit.frame(6 * MS, 333, 192, after)
      audit.frame(36 * MS, 333, 128, after)
      audit.frame(56 * MS, 333, 128, after)
      for key in ("params_software", "acc_7_frames", "acc_handovers", "rejected_acc", f"acc_counter_step_{step}",
                  "requests_while_disabled", "requests_while_inactive", "requests_during_7_reporting_ready"):
        self.assertEqual(audit.stats[key], 1, key)
      self.assertEqual(audit.stats["acc_handover_discontinuity"], int(step != 1))
      self.assertFalse(audit.stats["acc_2_frames"])

  def test_display_handover_is_not_off_text(self):
    audit = Audit("gateway")
    before = (510 << 150).to_bytes(48, "little")
    after = (2 << 208).to_bytes(48, "little")
    audit.frame(0, 768, 0, before)
    audit.frame(5 * MS, 768, 0, after, sent=True)
    audit.frame(80 * MS, 768, 128, after)
    for name in ("status", "heartbeat"):
      self.assertEqual(audit.stats[f"display_{name}_changed"], 1)
    self.assertFalse(audit.stats["display_extra_text_changed"] or audit.stats["echo_display_off_text"])
    audit.frame(100 * MS, 768, 0, before)
    audit.frame(250 * MS, 768, 128, (1 << 120).to_bytes(48, "little"))
    self.assertEqual(audit.stats["display_handover_gap"], 1)
    self.assertEqual(audit.stats["echo_display_off_text"], 1)
    self.assertEqual(audit.stats["display_handovers"], 1)

  def test_factory_hold_and_feedback_are_independent(self):
    for harness, bus in (("gateway", 2), ("camera", 0)):
      audit = Audit(harness)
      audit.frame(0, 313, 0, (1 << 35).to_bytes(32, "little"))
      audit.frame(1 * MS, 253, 0, bytes(8))
      for t in (2, 102):
        audit.frame(t * MS, 258, 0, (3 << 170).to_bytes(48, "little"))
        audit.frame(t * MS, 267, 0, (3 << 88).to_bytes(48, "little"))
        audit.frame(t * MS, 333, bus, ((3 << 60) | (1 << 77)).to_bytes(32, "little"))
      self.assertEqual(audit.stats["factory_stationary_hold_requests"], 2)
      for name in ("vmm_set", "hold_clear", "vmm_unknown", "hold_unknown"):
        self.assertEqual(audit.stats["stationary_" + name], 1)
