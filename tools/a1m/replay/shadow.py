"""Offline v1.0 MPC comparison. Input is a private time-aligned vision/ACC_19 export.
No sockets, no car interface, no actuator messages. Speed and acceleration are open-loop.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from opendbc.car.volkswagen.lead_observer import ACC_LEAD_OFFSET


def compare(path):
  with np.load(path, allow_pickle=False) as data:
    rows = data['R']
    cols = list(data['cols'])
    gateway = bool(data['gateway'])
  stats = Counter(routes=1, frames=len(rows))
  # A is vision-only. B is the historical observer. Never promote B's unassociated targets.
  baseline, candidate = LongitudinalMpc(), LongitudinalMpc()
  last = None
  for t, v, a, seen, dist, speed, prob, tracked, d_b, speed_b, raw in rows[:, [cols.index(k) for k in
      ('t', 'v', 'a', 'lA', 'dA', 'vlA', 'probA', 'radB', 'dB', 'vlB', 'd19')]]:
    if last is None or not 0 < t - last < .15:
      baseline.reset()
      candidate.reset()
    last = t
    if not np.isfinite([v, a, dist, speed, prob, d_b, speed_b, raw]).all() or v <= 1:
      continue
    stats['moving'] += 1
    match = bool(tracked and seen and prob > .5 and .5 < raw < 170 and d_b > 0 and
                 abs(dist - (raw - ACC_LEAD_OFFSET)) < max(3., .1 * dist) and abs(speed - speed_b) < 3.)
    stats['matched'] += int(match)
    stats['unconfirmed'] += int(bool(tracked) and not match)
    outputs = []
    for mpc, use in ((baseline, False), (candidate, match)):
      state = log.RadarState.new_message()
      lead = state.leadOne
      lead.present = bool(seen)
      lead.dRel = float(d_b if use else dist)
      lead.vLead = float(speed_b if use else speed)
      lead.modelProb = float(prob)
      lead.aLeadTau = 1.5
      mpc.set_cur_state(v, a)
      mpc.set_weights()
      mpc.update(None, state)
      if mpc.solution_status or not np.isfinite(mpc.a_solution).all():
        raise ValueError('MPC solver failure')
      outputs.append(mpc.a_solution[2])
    if match:
      delta = outputs[1] - outputs[0]
      stats['more_braking_0.2'] += int(delta < -.2)
      stats['less_braking_0.2'] += int(delta > .2)
  return 'gateway' if gateway else 'camera', stats


if __name__ == '__main__':
  parser = argparse.ArgumentParser()
  parser.add_argument('paths', nargs='+', type=Path)
  result = {'gateway': Counter(), 'camera': Counter()}
  for file in parser.parse_args().paths:
    group, counts = compare(file)
    result[group].update(counts)
    print(json.dumps(result), flush=True)
