"""Gateway-only sensitivity analysis with the stock planner. No process, interface or actuator output."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from types import SimpleNamespace
import zstandard
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import get_lead
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.car.volkswagen.lead_observer import AccLeadTracker, ACC_LEAD_OFFSET


def compare(path):
  with path.open('rb') as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    data = stream.read()
  # Deliberately separate simulation parameters. Never alter the vehicle CarParams.
  config = SimpleNamespace(openpilotLongitudinalControl=True, longitudinalActuatorDelay=.3)
  vision, shadow = LongitudinalPlanner(config), LongitudinalPlanner(config)
  tracker = AccLeadTracker()
  estimate = None
  latest = car_time = 0.
  cs = None
  filters = [FirstOrderFilter(0., .2, .05) for _ in range(2)]
  counts = Counter(segments=1)
  for e in log.Event.read_multiple_bytes(data):
    t = e.logMonoTime * 1e-9
    kind = e.which()
    if kind == 'can':
      for frame in e.can:
        if frame.src == 2 and frame.address == 0x300 and len(frame.dat) == 48:
          latest = t
          estimate = tracker.update(t, ((int.from_bytes(frame.dat, 'little') >> 290) & 1023) * .17)
    elif kind == 'carState':
      cs, car_time = e.carState, t
    elif kind == 'modelV2':
      m = e.modelV2
      counts['models'] += 1
      if (cs is None or not 0 <= t - car_time < .15 or not e.valid or not m.velocity.x or len(m.leadsV3) < 2 or
          any(len(l.a) != len(ModelConstants.LEAD_T_IDXS) or not l.v or not l.x or not l.y for l in (m.leadsV3[0], m.leadsV3[1]))):
        counts['skipped'] += 1
        continue
      state = log.RadarState.new_message()
      for i, key in enumerate(('leadOne', 'leadTwo')):
        lead, filt = m.leadsV3[i], filters[i]
        filt.x = max(lead.prob, filt.update(lead.prob))
        setattr(state, key, get_lead(cs.vEgo, True, {}, lead, m.velocity.x[0], filt.x, low_speed_override=i == 0))
      active = bool(cs.cruiseState.enabled and not cs.brakePressed and not cs.gasPressed and 0 < cs.vCruise < 255)
      sm = {'carState': cs, 'modelV2': m, 'radarState': state, 'vehicleParameters': SimpleNamespace(roll=0.),
            'controlsState': log.ControlsState.new_message(longControlState='pid' if active else 'off'),
            'selfdriveState': log.SelfdriveState.new_message(personality='standard')}
      vision.update(sm)
      l = state.leadOne
      associated = False
      if estimate is not None and 0 <= t - latest < .15 and l.present:
        d, vr = estimate[0] - ACC_LEAD_OFFSET, estimate[1]
        if d > 0 and abs(d - l.dRel) < max(3., .1 * l.dRel) and abs(vr - l.vRel) < 3.:
          # Preserve the vision target, including its lateral coordinate, acceleration and confidence.
          l.dRel, l.vRel, l.vLead = d, vr, max(0., cs.vEgo + vr)
          associated = True
      shadow.update(sm)
      if not all(math.isfinite(p.output_a_target) and p.mpc.solution_status == 0 for p in (vision, shadow)):
        raise ValueError('invalid planner output')
      counts['evaluated'] += 1
      counts['moving'] += int(cs.vEgo > 1)
      counts['active_proxy'] += int(active)
      counts['moving_match'] += int(associated and cs.vEgo > 1)
      counts['active_moving_match'] += int(active and associated and cs.vEgo > 1)
      counts['fcw_disagree'] += int(vision.fcw != shadow.fcw)
      counts['stop_disagree'] += int(vision.output_should_stop != shadow.output_should_stop)
      counts['delta_over_0.2'] += int(abs(vision.output_a_target - shadow.output_a_target) > .2)
  return counts


if __name__ == '__main__':
  parser = argparse.ArgumentParser()
  parser.add_argument('paths', nargs='+', type=Path)
  total = Counter()
  for file in parser.parse_args().paths:
    total.update(compare(file))
    print(json.dumps(total), flush=True)
  if not total['evaluated']:
    raise SystemExit('no compatible model frames')
