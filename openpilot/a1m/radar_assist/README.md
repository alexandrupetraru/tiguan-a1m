# Tiguan lead status

The optional A1M process reads VW dashboard range, factory ACC demand and
camera estimates. It publishes only `customReserved0`. Neither indication can
select a lead, command the car, hold a stop or start moving. Braking for the
radar target is the job of the [radar fusion](../../../docs/a1m/RADAR_FUSION.md).
The prompts only cover what it leaves to the driver.

Both indications can be missing, late or mistaken. An adjacent object can
look like a vehicle in the current lane. Keep watching traffic and brake
whenever needed, even if the display is clear.

## Offroad settings

| Lead status | What happens on the next drive |
| --- | --- |
| Off (default) | No optional evidence process or subscribers. |
| Log | Record evidence and candidate warning times silently. |
| A1M | Also display lead loss silently and give an amber prompt with the standard device sound for a rapid approach. |
| A1M + VW | Also request a single dashboard chime for the amber prompt. The device sound stays enabled. |

The choice is stored in `A1mLeadStatusMode`. It applies only to a Tiguan Mk3
gateway with openpilot longitudinal control. The previous Display choice
keeps its stored value 2 and now includes the A1M approach prompt. Dashboard
sound requires an explicit selection of value 3. The previous branch's
`A1mRadarAssistMode` value is independent. Check it before driving after
switching back, since the original branch will resume its saved behavior.

## Prepare to brake

This advisory covers a narrow case where vision still sees a vehicle but
appears to underestimate the closing speed. It requires all of the following
on a nearly straight road during active openpilot longitudinal control.

- A continuous VW `ACC_19` range with at least three decreases over a window
  of at least 420 ms, a settled track and a closing rate of at least 7 m/s
  and half the ego speed. The ratio of filtered distance to closing rate
  must be at most six seconds.
- A plausible central camera lead moving closer. The trend in the camera
  positions must corroborate at least two thirds of the estimated VW closing
  rate. The camera's reported relative speed must underestimate that rate
  by at least 4 m/s.
- An incoming, fresh, regulating `ACC_18` demand for at least 1 m/s² of
  braking, at least 1 m/s² stronger than the current command. The car
  and openpilot must still be doing little braking. Two different camera
  exposures and factory requests must support the disagreement.

The VW range is a dashboard value. The closing rate is estimated locally.
There is no independently verified lane or shared target ID. A lost lead,
stale data, turns, driver input, or hard braking can suppress the prompt.
This cannot cover every stopped vehicle or ensure comfortable stopping.

The original onset travels in `approachWarningNs`. Zero means no prompt.
A fresh onset can show the normal small amber alert for up to 1.5 seconds.
The one-shot sound request lasts up to 250 ms. Existing alerts take priority
and a suppressed prompt is never queued for later. The detector requires
three seconds clear of the trigger before rearming.

Only the VW option marks the prompt as `a1mApproachVw/warning`. A HUD-only
hook in `Controls.publish` forwards that marker's sound through
`hudControl.audibleAlert`. The pinned Tiguan controller requests
`LDW_Gong = 1` on one normal 10 Hz `LDW_02` frame, then requires a second of
quiet. It adds no takeover text or FCW indication and leaves `ACC_19` alone.
Cluster playback without text still needs confirmation on physical hardware.

The prompt stays silent while the radar fusion already brakes for the target.

### Stopped objects that the camera misses

With the radar fusion on, the same prompt appears once for a stopped radar
target that the camera does not see, when stopping for it would take at least
2 m/s² and nobody is braking yet. The fusion does not brake for these. In the
recorded drives (16 hours) this happened three times, and only one of them was
in the way.

## Lead unconfirmed

**Lead unconfirmed** means a previously matched camera lead is no longer
confirmed by vision while the VW range still appears continuous.
VW supplies a dashboard distance. The relative speed is estimated, and the
track number is generated locally. These signals cannot establish object
identity, lane, collision risk or whether the driver should brake. The status
can be absent in a real hazard or appear during an ordinary change of traffic.

The A1M display reads the existing UI inputs plus one nonblocking subscription.
The publisher forwards new measurements on receipt, with a 100 ms heartbeat
during silence. Repeated publications keep the original measurement time.
They cannot extend freshness or build up confirmation by themselves.

The A1M overlay draws the normal, single-line 3X banner at the bottom of the
road view. It leaves the speed display and navigation panel in place. Stock
alerts take priority. The banner never creates a selfdrive event or chime.

The banner requires active longitudinal control while moving at least 4 m/s.
The primary camera lead must match the VW range and estimated relative speed
for at least 500 ms. Raw probability must be at least 0.9 during acquisition,
distance at most 60 m and lateral offset at most 1 m. Distance agreement is
within the larger of 2 m and 10 percent, speed agreement within 2 m/s.
A brief confidence fade can retain an established match for 200 ms.

Both raw camera probabilities must then be at most 0.5 for at least 200 ms,
with neither stock lead displayed. Status expires two seconds after the loss
starts. Reacquisition, stale or inconsistent range, a changed track, driver
pedals, loss of active control or an existing alert suppress the indication.
The UI rejects measurements older than 150 ms. Its update timing can affect
availability. Always rely on direct observation of traffic.

## Maintenance

Keep the planner, RadarD, actuation and safety logic independent of both
indications. The two optional readers use nonblocking subscriptions outside
the stock health checks. RadarD publishes its decision about the radar target in
`customReserved1`. The evidence process only reads it to stay silent. Schema
version 1 of that message is from the previous branch.
The former Assist logic and planner adapter live under `tools/a1m/replay` for
offline comparisons of older recordings. The old replay CLIs reproduce the
previous branch and do not test the live display.

Run the dedicated status tests from a built checkout with

```sh
python -m unittest openpilot.a1m.tests.test_lead_status openpilot.a1m.tests.test_approach
python -m unittest opendbc.car.volkswagen.tests.test_tiguan_port.TestTiguanChime
```
