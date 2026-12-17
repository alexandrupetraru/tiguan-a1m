# Tiguan longitudinal replay checks

The vehicle port remains passive. This audit reads recordings only and does not change the vehicle interface, safety model, controls, ACC, warning forwarding or radar output. Do not infer sensor availability, automatic emergency braking (AEB) readiness or permission to engage from its counters.

## Run on a host

From the repository root in the [host environment](PROGRESS.md), pass the original full logs for **one** route. Select the physical layout independently of the logged vehicle configuration.

```sh
python -m tools.a1m.replay.longitudinal --harness gateway /path/to/route--*/rlog.zst
python -m tools.a1m.replay.longitudinal --harness camera /path/to/another-route--*/rlog.zst
python -m unittest openpilot.a1m.tests.test_longitudinal_audit
```

The [reader](../../tools/a1m/replay/longitudinal.py) sorts segment suffixes numerically and events within each segment by monotonic time. Mixed routes and duplicate numbers are errors. Missing interior segments, a truncated Cap'n Proto tail or no factory ACC frames yield exit status 2. A missing first or last file cannot be inferred. Check inventory and hashes separately. Bad lengths and invalid CAN clear context. No VIN, GPS, frame payload, road image or route name is emitted. Counters with no observations may be absent.

## Read the counters

* For gateway recordings, factory ACC_18, ACC_19, AWV_03 and both extended messages use bus 2. For camera recordings they use bus 0. TSK and brake signals use bus 0. Only logged sendcan to bus 0 counts as an outgoing ACC request. Echoes and rejections never count as a factory observation. A request does not establish receipt, acceptance or braking.
* ACC_18 status 6 and 7 are fault classifications in the current DBC. Neither identifies a diagnostic trouble code or its cause. Compare these with the recent Motor_51 TSK state, the logged carState fault flag, longitudinal activity, transitions from disabled to enabled and ACC_19 range codes. State joins expire after 100 ms. Missing data does not count as a clear fault. Engagements count rising edges with valid prior state.
* AWV_03 bit 17 and MEB_AWV_01 bit 15 have separate counters. The latter is labeled AWV_Enabled. Its semantics and polarity for this car need verification. A run starts on a set sample after a clear or a gap of at least 1.5 s for AWV, 350 ms for the cluster message or 100 ms for ACC. Sample counts do not measure dashboard warning duration.
* The unassigned message 0x16A954C2 sometimes contains the byte sequence `ee ?? 7f 60 18 01 00 02`. The middle wildcard is byte 1. The audit counts each flagged cluster sample above 1 m/s with fresh, valid vehicle state once if this sequence arrives less than 100 ms before or after it. This retrospective window was chosen from recorded examples. It has no runtime use. Counting samples during a prolonged indication is different from counting isolated pulses.
* ESC_50 motion state 3, ESP_21 hold confirmation, the requested ACC hold type and the drive-off bit are independent observations. A stopped car alone gives no evidence that the brake controller will hold it or that a restart is safe.

## Observations to preserve in regression tests

A gateway recording with the previous custom controller had five isolated moving cluster samples. All five coincided with the unassigned sequence. Two earlier custom gateway recordings had one each with the same coincidence. The sequence also occurred without a cluster pulse. A gateway recording with factory cruise selected had a prolonged indication, with only one match among 84 flagged moving samples. Seventeen camera-layout groups had no matching sequence among 7,887 frames on that address. Two groups were partial. AWV_03 flags occurred with both layouts. The comparison is observational and cannot separate configuration, traffic, sensor condition and harness effects.

Two custom gateway recordings show sustained factory ACC state 7, no accepted display ranges and additional engagements while the powertrain state and logged fault flag remain clear. One recording has 31,429 such factory frames and nine new engagements. The other has 19,624 and four. In the first recording the object banks continued reporting tracks, including during the missing display ranges. A separate pair of stops showed motion state 3 with no ESP hold confirmation and no outgoing drive-off request.

The newer recording also includes synchronized narrow and wide video, unlike the [earlier coverage set](COVERAGE.md). In a host-only camera replay of a closing vehicle, both the old and 1.0 plans reached −1 m/s² about half a second before driver braking. The replay used recorded car states and compressed video. It cannot predict closed-loop behavior. [Object geometry](OBJECTS.md), timing, target persistence and the velocity reference remain unvalidated for control.

## Before any change to vehicle output

1. Preserve diagnostic codes and freeze frames. Verify the hardware, wiring, factory sensor health and stock behavior independently. Correlate any available instrument-cluster evidence with both warning channels.
2. Keep factory status, TSK, sensor availability, data freshness and operator alerts separate. Test missing, stale, contradictory and recovering states in a non-actuating environment. A normal TSK value cannot establish factory radar health.
3. Validate standstill, actual hold acknowledgement, release, driver intent, accelerator override, cancellation and rollback prevention on an instrumented bench or controlled facility with qualified personnel. Never fabricate hold confirmation.
4. Use independent range and motion references for lead approach, stopped targets, off-path vehicles, lane changes and sensor loss. Check the entire time history, including when a target is missing. Require independent safety review and hardware tests before reassessing readiness. Passing host tests alone is insufficient.
