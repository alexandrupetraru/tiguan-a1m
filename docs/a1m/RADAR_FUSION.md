# Tiguan radar fusion

AutoSpeed also brakes for the vehicle that the car's own radar follows. This needs the gateway harness, openpilot
longitudinal control and the setting **Radar fusion** (`A1mRadarFusion`, on by default, changeable only offroad). With
the setting off the car behaves exactly as with the camera alone.

```
VW radar (ACC_19, ACC_18, object lists on bus 2)
  -> tiguan_radar.py in opendbc: one tracked target, or a radar error
  -> radarTracks -> radard: is the target trusted? leadOne and leadTwo stay the camera's
  -> customReserved1 -> planner: a third lead for the MPC, next to both camera leads
VW's own ACC request (ACC_18, ACC_19)
  -> tiguan_radar.py -> radard: does the camera or the object list support the vehicle?
  -> factory_acc.py in the planner: converted to openpilot's distance, one more candidate that can only brake
MPC solver, car controller and safety code: unchanged
```

The planner follows the most cautious of the three leads, VW's request, the model and the set speed. The radar can
therefore add braking and never take any away. Traffic lights only depend on the camera. If the camera has no second
lead, the radar target is also shown in its place (`leadTwo`), so that the A1M and the cluster show the vehicle.

openpilot's collision warning still looks at the camera's first lead only. It compares that lead with the planned path,
so it can come up to 0.4 s later, or not at all, when the radar already makes the plan brake harder. VW's own Front
Assist is not affected.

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
| Below 4 m/s, 0.75 to 25 m ahead | 3 | Brake for it, the stock low speed rule. It can also hold the car at a standstill |
| Standing still behind a vehicle that the camera sees well | 1 | Camera only, it notices sooner that the vehicle moves |
| Lane change | 1 | Camera only |
| Stopped object that the camera does not see | 1 | No braking, optional prompt ([lead status](../../openpilot/a1m/radar_assist/README.md)) |

Most stopped objects that only the radar sees are not in the way, which is why they do not cause braking.

## VW's own ACC request

VW's ACC keeps calculating while openpilot drives. Its radar measures speed directly, so it knows at once that a new
vehicle is slow or stopped. openpilot only receives the distance and needs about half a second for that.

The request depends on the distance level that is set in the car. Over 566 minutes in 31 drives it follows
`0.67 * (distance - gap) / speed + 0.23 * relative speed` within about 0.3 m/s², where the gap is 1.36 times the
distance that the car shows for the level. That factor comes from drives in which VW's ACC was in control. The driving profile itself is not
in the data. The gear program is its only trace: D and E give the same request on average and differ by at most
0.15 m/s² within a level, and there are only 35 seconds with S.

The request is used only when

- VW's ACC is active, follows a vehicle and does not brake for its set speed,
- radard has accepted the vehicle, or the camera sees one at that distance (probability 0.5, or 0.2 if VW asks for
  0.8 m/s² or more), and there is no lane change,
- this car is faster than 3 m/s and the driver does not accelerate.

It is converted to the distance that is set in openpilot, applied with at most 3 m/s³ and released with 1.5 m/s³.
Braking is limited to 1.25 m/s² more than the vehicle needs, or 1.5 m/s² while its speed is unknown, since VW's request
can grow to 3.5 m/s² when it is ignored for a while. Without a request everything works as described above.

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

## Compared with VW's ACC

193 approaches in 16 drives in which openpilot was in control and at least 1 m/s² of braking was needed, judged with
hindsight. Missing braking is the average shortfall over the following 1.5 s.

| | Needed braking covered within 3 s | Missing braking | Same, new vehicles (23) |
| --- | --- | --- | --- |
| Camera only | 62 % | 0.61 m/s² | 0.91 m/s² |
| Radar target only | 79 % | 0.57 m/s² | 0.78 m/s² |
| Radar target and VW's request | 88 % | 0.48 m/s² | 0.45 m/s² |
| VW's ACC, converted to openpilot's distance | 56 % | 0.70 m/s² | 0.37 m/s² |
| VW's ACC with its own setting, mostly level 4 or 5 | 92 % | 0.29 m/s² | 0.34 m/s² |

VW's ACC with a long distance brakes earlier than openpilot, because it keeps about twice the time gap. For new
vehicles it remains slightly ahead. The price of the request is a firmer feel: the 99.9th percentile of the command
jerk rises from 2.1 (camera only) and 2.5 to 3.0 m/s³.

## Limits

- This is based on recordings and simulations. VW's ACC is a tested product with its own safeguards, this is not.
- VW's request exists only while VW's ACC is active in the background. After a VW fault it stays away until a restart.
- The radar offers one target, chosen by VW. With a wrong target or none, the camera is on its own.
- Beyond 80 m the radar and camera agree only about 70 to 75 % of the time.
- There are few recordings of stopped vehicles above 60 km/h. The railway crossing of drive 126 is the main one.
- A hard braking target is seen about half a second late. A close cut-in depends on the camera first.
