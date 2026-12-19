# A1M Tiguan radar assist

This package uses the factory `ACC_19` target range as rear-bumper-relative
range evidence for openpilot 1.0 longitudinal control on Tiguan Mk3 gateway
installs. It does not read or publish the unverified A/B object lists.

## Upstream touch points

Keep all behavior here and retain only these small hooks:

- `cereal/custom.capnp`: `CustomReserved0` is radar evidence and
  `CustomReserved1` is the fusion/authority status.
- `cereal/services.py`: registers those two reserved events for logging.
- `selfdrive/controls/radard.py`: optionally subscribes to evidence, runs
  `RadarAssist`, and publishes the status event.
- `selfdrive/controls/plannerd.py`: attaches `PlannerAssist` only in Assist
  mode.
- `selfdrive/controls/lib/longitudinal_planner.py`: asks the attached assist
  object to cap only `output_a_target_mpc` before the normal cruise/E2E
  minimum, and suppresses radar-only FCW.
- `system/manager/process_config.py`: starts `evidenced.py` onroad when the
  mode is Shadow or Assist.

`radard` remains the only `radarState` publisher. The stock MPC, LongControl,
controlsd, vehicle interface/controller, and Panda safety are unchanged.

## Modes

- Off: no evidence process and no optional services; stock behavior.
- Shadow: computes and logs the proposed lead/authority, never changes
  `radarState`, and does not attach the planner hook.
- Assist: publishes the fused lead and enables the bounded radar-only MPC cap.

The mode is stored in `A1mRadarAssistMode` and can change only offroad.

## Invariants

- Camera selects the target. Radar cannot create a matched lead without a
  plausible camera match, and radar does not amplify a lead the model places
  more than 1 m outside the ego-lane corridor.
- Matched fusion is never less cautious than the stock vision lead.
- A camera gap is bridged for at most 2 seconds on the same stable track.
- Radar-only requires age, observed motion, weather/far-range eligibility,
  and a matching road path. It never creates stop/hold/launch/FCW.
- Radar-only caps only the MPC candidate at `-1 m/s^2`, before the stock
  minimum with cruise and E2E candidates.
- ACC_19 supplies range only. The code does not derive braking acceleration
  from a noisy second derivative; the last camera acceleration is preserved
  through a bridge and radar-only uses zero acceleration.

Run unit tests with:

```sh
PYTHONPATH=. .venv/bin/python -m unittest openpilot.a1m.tests.test_radar_assist -v
```

Replay saved routes with:

```sh
PYTHONPATH=. .venv/bin/python tools/a1m/replay/radar_assist.py --quiet \
  /path/to/*/rlog.zst --output replay.json
```

Run Off, Shadow and Assist through the production `RadarD`,
`LongitudinalPlanner` and `LongControl` classes across the complete corpus:

```sh
PYTHONPATH=. .venv/bin/python tools/a1m/replay/radar_assist_modes.py \
  --jobs 6 --output radar_modes.json
```
