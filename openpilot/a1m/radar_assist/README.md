# Tiguan lead status

This branch uses comma v1.0 for the complete `selfdrive/controls` tree.
The Tiguan gateway port still handles the car and factory systems. A separate
A1M process reads VW ACC_19 distance for optional logging and a silent status
banner. Its only output is `customReserved0`. It never sends CAN, selects a lead,
changes acceleration, holds a stop, initiates a launch or changes stock alerts.

## Offroad settings

| Lead status | What happens on the next drive |
| --- | --- |
| Off (default) | No optional evidence process or UI subscription. |
| Log | Record VW distance and associated evidence. No banner. |
| Display | Record the same evidence and enable the banner. |

The choice is stored in `A1mLeadStatusMode`. It applies only to a Tiguan Mk3
gateway with openpilot longitudinal control. The previous branch's
`A1mRadarAssistMode` value is independent. Check it before driving after
switching back, since the original branch will resume its saved behavior.

## Meaning and limits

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

Keep the planner, RadarD, vehicle controller and safety sources independent of
this display. `customReserved1` remains registered to read historical logs.
The former Assist logic and planner adapter live under `tools/a1m/replay` for
offline comparisons of older recordings. The old replay CLIs reproduce the
previous branch and do not test the live display.

Run the dedicated status tests from a built checkout with

```sh
python -m unittest openpilot.a1m.tests.test_lead_status
```
