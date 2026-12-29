# Tiguan radar fusion

AutoSpeed also brakes for the vehicle that the car's own radar follows. This needs the gateway harness, openpilot
longitudinal control and the setting **Radar fusion** (`A1mRadarFusion`, on by default, changeable only offroad). With
the setting off the car behaves exactly as with the camera alone.

```
VW radar (ACC_19, ACC_18, object lists on bus 2)
  -> tiguan_radar.py in opendbc: one tracked target, or a radar error
  -> radarTracks -> radard: leadOne = camera lead, unchanged
                            leadTwo = radar target, if it is accepted and more urgent than the camera's second lead
  -> planner, MPC, car controller and safety code: unchanged
```

The planner follows the most cautious of both leads, the model and the set speed. A radar target can therefore add
braking and never acceleration. Traffic lights, launches and collision warnings only depend on the camera.

## Radar target

ACC_19 holds the distance to the vehicle that VW's ACC has selected, and nothing else. The constants are measured, not
taken from the DBC: 0.20 m per count, 3.55 m from the origin to the front bumper, received 0.2 s late. The DBC keeps
its 0.17 because openpilot sends the same signal to the cluster. Speed comes from a Kalman filter on the target's
position in the world and is usable 0.45 s after a new target appears.

The two object lists only contain moving vehicles. They add the lateral position and confirm a moving target. Missing
lists only remove that confirmation.

## When radard accepts it

| Situation | State | Action |
| --- | --- | --- |
| The camera sees a lead at the same distance (25 % or 5 m), whatever its speed | 2 | Brake for it |
| The camera sees nothing, the object lists have a moving vehicle there within 1.2 m of our path | 4 | Brake for it |
| Below 4 m/s, 0.75 to 25 m ahead | 3 | Brake for it, the stock low speed rule |
| Standing still behind a vehicle that the camera sees well | 1 | Camera only, it notices sooner that the vehicle moves |
| Lane change | 1 | Camera only |
| Stopped object that the camera does not see | 1 | No braking, optional prompt ([lead status](../../openpilot/a1m/radar_assist/README.md)) |

Most stopped objects that only the radar sees are not in the way, which is why they do not cause braking.

## Losing the radar

Missing, short or frozen radar messages are a `canError`. VW's own fault states 6 and 7, rejected ACC_18 frames, and
AWV reported as unavailable for 5 s are `accFaulted`. Both disengage and prevent engaging. No vehicle ahead is not an
error. AutoSpeed is therefore unavailable while the radar is blocked, for example by snow.

## Checking a drive

radard logs every decision in `customReserved1`. To compare a drive with and without the radar, list the recordings in
a CSV file with the columns `route,segment,factory_bus,rlog` and run

```sh
python tools/a1m/replay/fusion.py run segments.csv /tmp/fusion
python tools/a1m/replay/fusion.py report /tmp/fusion
python tools/a1m/replay/fusion.py closed-loop rlog.zst --start 10611.2
```

The first two keep the recorded motion, so the car does not react to the new plan. The last one simulates one approach
in which it does.

## Limits

- The radar offers one target, chosen by VW. With a wrong target or none, the camera is on its own.
- Beyond 80 m the radar and camera agree only about 70 to 75 % of the time.
- There are few recordings of stopped vehicles above 60 km/h. The railway crossing of drive 126 is the main one.
- A hard braking target is seen about half a second late. A close cut-in depends on the camera first.
