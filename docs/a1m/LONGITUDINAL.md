# Tiguan longitudinal replay checks

The vehicle port remains passive. The recording audit and the receive interface are separate checks. Do not infer sensor availability, automatic emergency braking (AEB) readiness or permission to engage from their counters.

## What changed in the passive interface

The [factory state reader](../../opendbc_repo/opendbc/car/volkswagen/tiguan_acc.py) observes the selected ACC source and the powertrain state independently. A fault from either suppresses cruise availability, the displayed set speed and the range estimate. Short, oversized or parser-rejected frames and stale data cannot renew status. A known fault survives a missing sample. Restoring set speed requires a new display frame. The range estimator has to reacquire the target.

Stopped regulation requires both statuses at 3, stationary wheels, ESC motion state 3, a hold request and a current VMM_02 hold indication. This is a conservative observation for replay. It cannot authorize brake release. ESP_21 remains an independent observation. The stock FCW and AEB signals remain separate. No warning suppression, transmit control, automatic restart or panda policy was added.

## Run on a host

From the repository root in the [host environment](PROGRESS.md), pass the original full logs for **one** route. Select the physical layout independently of the logged vehicle configuration.

```sh
python -m tools.a1m.replay.longitudinal --harness gateway /path/to/route--*/rlog.zst
python -m tools.a1m.replay.longitudinal --harness camera /path/to/another-route--*/rlog.zst
python -m tools.a1m.replay.routes --gateway /path/to/route--*/rlog.zst
python -m tools.a1m.replay.routes --no-gateway /path/to/another-route--*/rlog.zst
python -m unittest openpilot.a1m.tests.test_longitudinal_audit
```

The [reader](../../tools/a1m/replay/longitudinal.py) sorts segment suffixes numerically and events within each segment by monotonic time. Mixed routes and duplicate numbers are errors. Missing interior segments, a truncated Cap'n Proto tail or no factory ACC frames yield exit status 2. A missing first or last file cannot be inferred. Check inventory and hashes separately. Bad lengths and invalid CAN clear context. No VIN, GPS, frame payload, road image or route name is emitted. Counters with no observations may be absent.

## Read the counters

* For gateway recordings, factory ACC_18, ACC_19, AWV_03 and both extended messages use bus 2. For camera recordings they use bus 0. TSK and brake signals use bus 0. Only logged sendcan to bus 0 counts as an outgoing ACC request. Echoes and rejections never count as a factory observation. A request does not establish receipt, acceptance or braking.
* ACC_18 status 6 and 7 are fault classifications in the current DBC. Neither identifies a diagnostic trouble code or its cause. Compare these with the recent Motor_51 TSK state, the logged carState fault flag, longitudinal activity, transitions from disabled to enabled and ACC_19 range codes. State joins expire after 100 ms. Missing data does not count as a clear fault. Engagements count rising edges with valid prior state.
* AWV_03 bit 17 and MEB_AWV_01 bit 15 have separate counters. The latter is labeled AWV_Enabled. Its semantics and polarity for this car need verification. A run starts on a set sample after a clear or a gap of at least 1.5 s for AWV, 350 ms for the cluster message or 100 ms for ACC. Sample counts do not measure dashboard warning duration.
* The unassigned message 0x16A954C2 sometimes contains the byte sequence `ee ?? 7f 60 18 01 00 02`. The middle wildcard is byte 1. The audit counts each flagged cluster sample above 1 m/s with fresh, valid vehicle state once if this sequence arrives less than 100 ms before or after it. This retrospective window was chosen from recorded examples. It has no runtime use. Counting samples during a prolonged indication is different from counting isolated pulses.
* ESC_50 motion state 3, ESP_21 hold confirmation, VMM_02 hold, the requested ACC hold type and the drive-off bit are independent observations. A stopped car alone gives no evidence that the brake controller will hold it or that a restart is safe.
* Compare effective carParams with requests sent during disengagement. The gateway handover compares the last physical bus 0 frame with the first echo less than 150 ms later. A counter discontinuity or changed ACC_19 field identifies a change at the handover. Neither decodes cluster text. Check the separate extra-text code 1 counters on factory, software and echo sources.
* Panda reports the firmware flag interruptRateCan2 separately from canState1 interrupt rates. The recorded STM32H7 build uses 16,000 calls/s per interrupt. The audit separates ELM327 and other safety modes. Rates are sampled over one-second windows, so repeated observations do not count distinct spikes. The temporary flag can persist. The channel number alone cannot locate a wire or prove the cause of an ACC fault.

## Observations to preserve in regression tests

Two gateway sessions using factory control had a counter step of one and unchanged display status and heartbeat at handover. Three using software control showed steps of 9, 12 and 9 and changes in both display fields. None had the specific extra-text code for ACC off. One software session made 23,544 of 71,927 requests with controls disabled. All 31,430 requests joined to factory state 7 advertised a status in 2–4. These counts describe the old software. The handover is a candidate for the startup notification. The text, its trigger and the later Front Assist warnings remain unconfirmed.

Across three camera recordings with factory ACC, VMM_02 hold was set and ESP_21 confirmation was clear in all 25,210 observed stationary hold-request frames. In a software gateway run VMM_02 was set in 50 of 264 comparable factory-side frames. These are repeated frames. Actual brake pressure and release intent are unknown.

The regression replay of 128 available segments from eight drives produced 136,779 batched updates and no controller messages. All 18,865 observed state-7 updates raised the fault, including 18,819 with powertrain state 2–4. Two historical camera groups were incomplete. One starts late and one has an interior gap. The per-segment reader initializes independently. The raw audit reports the interior gap and exits 2.

A gateway recording with the previous custom controller had five isolated moving cluster samples. All five coincided with the unassigned sequence. Two earlier custom gateway recordings had one each with the same coincidence. The sequence also occurred without a cluster pulse. A gateway recording with factory cruise selected had a prolonged indication, with only one match among 84 flagged moving samples. Seventeen camera-layout groups had no matching sequence among 7,887 frames on that address. Two groups were partial. AWV_03 flags occurred with both layouts. The comparison is observational and cannot separate configuration, traffic, sensor condition and harness effects.

Two custom gateway recordings show sustained factory ACC state 7, no accepted display ranges and additional engagements while the powertrain state and logged fault flag remain clear. One recording has 31,429 such factory frames and nine new engagements. The other has 19,624 and four. In the first recording the object banks continued reporting tracks, including during the missing display ranges. A separate pair of stops showed motion state 3 with no ESP hold confirmation and no outgoing drive-off request.

The newer recording also includes synchronized narrow and wide video, unlike the [earlier coverage set](COVERAGE.md). In a host-only camera replay of a closing vehicle, both the old and 1.0 plans reached −1 m/s² about half a second before driver braking. The replay used recorded car states and compressed video. It cannot predict closed-loop behavior. [Object geometry](OBJECTS.md), timing, target persistence and the velocity reference remain unvalidated for control.

## Before any change to vehicle output

1. Preserve diagnostic codes and freeze frames. Verify the hardware, wiring, factory sensor health and stock behavior independently. Correlate any available instrument-cluster evidence with both warning channels.
2. Keep factory status, TSK, sensor availability, data freshness and operator alerts separate. Test missing, stale, contradictory and recovering states in a non-actuating environment. A normal TSK value cannot establish factory radar health.
3. Validate standstill, actual hold acknowledgement, release, driver intent, accelerator override, cancellation and rollback prevention on an instrumented bench or controlled facility with qualified personnel. Never fabricate hold confirmation.
4. Use independent range and motion references for lead approach, stopped targets, off-path vehicles, lane changes and sensor loss. Check the entire time history, including when a target is missing. Require independent safety review and hardware tests before reassessing readiness. Passing host tests alone is insufficient.
