# Slowing down for bends

The steering rack of the Tiguan Mk3 lets go once a second for a few hundredths of a second and then takes over again.
This is the car's own timing. Twice it did not take over again but latched a fault, and openpilot could not steer until
a restart. In 9.6 hours of steering:

| Lateral acceleration that openpilot asked for | Releases | Latched faults |
| --- | --- | --- |
| below 2.5 m/s² | 28,482 | 1 (drive 118, below 20 km/h with the driver turning the wheel) |
| 2.5 m/s² or more | 41 | 1 (drive 129, 2.6 m/s² at 64 km/h) |

Another Tiguan Mk3 latched at 2.6 m/s² as well. This is a small sample. It suggests staying below 2.5 m/s² and does not
prove that the rack is safe there.

## Setting

**Slow down for bends** (`A1mBendMode`) in the A1M settings, changeable only offroad. Only for the Tiguan Mk3.

| Mode | Aim | |
| --- | --- | --- |
| Off | | No slowdown and no warning |
| Normal (default) | 1.9 m/s² | Some margin below 2.5 |
| Aggressive | 2.0 m/s² | Slightly faster, almost no margin |

## Slowdown

[bend_speed.py](../../openpilot/selfdrive/controls/lib/bend_speed.py) is one more candidate of the planner. The planner
takes the lowest of all, so it can only slow the car down. It takes the curvature and distance of every point of the
model's path within 5 s, the speed that keeps the point at the aim, and the constant braking that reaches this speed in
time. It brakes with at most 2.5 m/s² and holds the speed inside the bend. The braking that is already under way counts,
and once no more is needed it comes off the brakes quickly, so that the car does not become slower than necessary. The
curvature of far points is raised by up to 30 %, because the model sees less of a bend the further away it is:

| Before the bend | The model saw at least 60 % of its real curvature (76 bends) |
| --- | --- |
| 2 s | 100 % |
| 3 s | 95 % |
| 4 s | 86 % |
| 6 s | 56 % |

Steering is not limited. A limit of 2.49 m/s² without slowing down would have made the car run more than half a metre
wide in 26 of 57 bends.

## Warning

[bend_alert.py](../../openpilot/a1m/bend_alert.py) warns if the bend still needs 2.5 m/s² or more within 3 s while
openpilot steers. That is mostly the case when the driver is on the accelerator, since the slowdown does nothing then.
While AutoSpeed controls the speed, its planned braking is taken into account. The A1M shows "Sharp bend: prepare to
take over" with its prompt sound. The instrument cluster shows VW's request to take over the steering with its gong
(`LDW_02`, text 8 and `LDW_Gong`). In drive 129 it would have come 3.7 s before the fault.

Other warnings go first. Silent information such as "Changing Lanes" does not: in drive 133 it hid the warning for two
seconds on an exit, and what was left of it came without sound.

## Checking drives

```sh
python -m tools.a1m.replay.bends segments.csv --list
```

It runs the real code on recordings, with a car that slows down. Result for 16.5 hours:

| | Normal | Aggressive |
| --- | --- | --- |
| Bends with AutoSpeed in control at 2.5 m/s² or more | 17 -> 0 of 22, highest 2.29 | 17 -> 0 of 22, highest 2.40 |
| Typical speed difference in these bends | 8 km/h | 6 km/h |
| Slower than the tightest point needs | 1.7 km/h, at most 5.4 | 1.6 km/h, at most 5.4 |
| Slowdowns without a real bend | 13 | 13 |
| Extra time | 21 s per hour | 19 s per hour |
| Warnings in 9.6 h of steering | 0 | 1 |

At the recorded speeds the warning would have come 70 times.

## Limits

- Bends with the driver on the accelerator, or without AutoSpeed, are only warned about.
- A bend that is hidden or tightens later than the model expects can still go over the limit.
- The simulation uses recorded roads and the model's recorded view of them. The feel and the sound in the cluster are
  not tested in the car.
