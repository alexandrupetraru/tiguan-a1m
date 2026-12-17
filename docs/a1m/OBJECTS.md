# Tiguan object replay

This is an offline diagnostic for MQB Evo Gen 2 recordings. It reads stored events on the host. It has no socket, publisher, vehicle interface or startup hook. Openpilot does not consume any of these estimates. The Tiguan remains passive with `noOutput`, factory ACC and `radarUnavailable`. Jetlink and manual vehicle and harness selection are unchanged.

## Run from the fork root

Use the host environment from [PROGRESS.md](PROGRESS.md). Select the physical receive layout explicitly for each batch. Camera selects bus 0 and gateway selects bus 2. A folder name or recorded configuration can be misleading. The tool excludes `sendcan`, echo buses and the opposite layout.

```sh
python -m tools.a1m.replay.objects --harness gateway --html /tmp/gateway.html /path/to/segment/rlog.zst
python -m tools.a1m.replay.objects --harness camera /path/to/camera-segments/*/rlog.zst
python -m unittest openpilot.a1m.tests.test_object_shadow opendbc.car.volkswagen.tests.test_tiguan_objects
```

The optional HTML file takes one segment and a new filename. Open it locally. Click the plots, step, play or jump to the next empty pair with a range. Switch between reported points and estimated centers. The view follows ACC message times and includes object snapshots when the ACC stream is absent. Its coverage count includes all available ranges regardless of car state. The JSON summary uses additional validity filters described below.

Keep generated reports private. The viewer embeds segment-relative motion and object positions. It omits input paths, absolute times, vehicle identifiers, coordinates of the drive, images and CAN payloads. Run separate batches for different layouts. Each file resets state and track IDs. Only the readable prefix of a truncated Cap'n Proto segment is used. Check `partial_segments` and `segments_without_pairs`. No pairs across the entire batch gives a nonzero exit status.

## Decoder contract

The pinned [opendbc module](https://github.com/alexandrupetraru/opendbc/blob/290682fb85357b32c9558f0d820278062b0d5105/opendbc/car/volkswagen/tiguan_objects.py) consumes timestamped received frames. Each list has five 64-byte messages with two 217-bit slots per message. A uses 0xAF95400 through 0xAF95404, B uses 0xAF95409 through 0xAF9540D. All five counters must agree within a span under 40 ms. A pair requires equal counters and completion times less than 25 ms apart. The decoder rejects inconsistent occupied slots, unknown references, duplicates and malformed groups. The `rejected` count includes discarded partial assemblies at segment boundaries.

* A snapshot is available for less than 150 ms. An unavailable snapshot is distinct from a complete pair with all slots empty. Neither proves a clear road.
* A track run follows the list and local ID across slot changes. Continuity requires a consecutive modulo-16 counter, 15–85 ms between updates and an age increment saturating at 126. Gaps, reuse or missing IDs start new runs. Records in A and B may overlap physically. Never add list counts to estimate unique traffic.
* Estimated centers rotate the inferred reference offset by the reported heading and subtract it from the reported point. Codes 1–8 follow the perimeter clockwise from the front left. Code 9 is provisionally center-like. Both coordinates are retained. The center is distinct from bumper distance.
* Speed appears to be ground-relative in vehicle-aligned axes and positive lateral position appears to be left. The raw score has no calibrated probability. Sensor identity, field semantics, integrity checks, health and completeness are unverified.

## Reading the comparisons

[Shadow](../../openpilot/a1m/object_shadow.py) evaluates each list separately. It picks the nearest reported point with x above 1 m and absolute y at most 1.5 m, independently of vision and ACC. This straight corridor misses curves and can contain unrelated traffic. The `_multiple` counters flag ambiguity. Mean absolute differences describe disagreements between measurements, including mismatched targets. They cannot establish accuracy or validate lead selection.

| Metric | Unit and filter |
| --- | --- |
| `pairs`, `records`, `runs` | Complete paired cycles, occupied slots across those cycles and uninterrupted local ID runs |
| `vision_pairs`, `vision_empty` | Paired cycles with the first valid recorded model prediction above 0.5 probability, and those with both lists empty |
| `A_vision`, `B_vision` | Cycles with that prediction and a corridor candidate in the named list |
| `A_vision_mae_x_m`, `A_vision_mae_center_x_m`, `A_vision_mae_y_m` | Mean absolute differences from vision for reported x, estimated center x and reported y in meters |
| `A_velocity`, `A_mae_v_rel_mps` | Comparisons with valid ego speed and mean absolute difference in relative speed |
| `range`, `moving`, `stopped`, `active_moving` | ACC_19 ticks with a range and recent valid CAN state, then subsets above 1 m/s, at recorded standstill, or above 1 m/s with recorded longActive |
| `_paired`, `_unavailable`, `_empty`, `_corridor`, `_vision` | Ticks in that group with fresh pairs, missing pairs, empty pairs, a corridor candidate in either list, or an eligible vision prediction alongside a fresh pair |
| `moving_A_mae_017_m`, `moving_A_mae_020_m` | Mean absolute distances between A's reported x and the two ACC scale interpretations in meters while moving |

Equivalent fields apply to list B. A missing comparison key means there were no observations. Means are calculated after combining segments. Repeated samples in one encounter are correlated.

The first `modelV2.leadsV3` prediction must be valid, finite and under 150 ms old. The comparison uses the v1.0 camera offset, reverses model y and subtracts model ego velocity from lead velocity. Object relative speed subtracts measured ego speed. These are historical model outputs, with no new v1.0 inference or fused `radarState` input. The car state and recorded control flag must each be under 100 ms old when used. Only raw ACC_19 codes 3–999 count as ranges. The DBC stays at 0.17 m per count. The 0.20 alternative is diagnostic only.

## Validation and limit

The [closing-speed audit](../../tools/a1m/replay/approach.py) uses eleven consecutive observations spanning at least 400 ms. It resets on missing data, reference or identity changes and irregular timing. It compares the slope of X with reported longitudinal velocity both directly and after subtracting ego speed. Subtracting ego speed fit better in 20,593 of 21,112 moving windows for A and 17,518 of 17,896 for B on one gateway drive. Even with that interpretation, 1,960 A and 1,487 B windows disagreed with the measured slope by over 1 m/s.

For pairs with both residuals at most 1 m/s, both X values above 1 m, closing above 3 m/s, X separation at most 3 m and slopes within 1 m/s, 894 of 2,134 comparisons differed laterally by over 1.5 m. The counters include repeated samples and multiple pairings. They do not measure a false-positive rate or establish that both banks refer to one vehicle. This test never chooses a target.

The streaming decoder reproduced the earlier batch analysis across 256 private segments including two readable prefixes. All 290,981 paired timestamps, 564,577 occupied records and 13,448 local ID runs agreed. The field comparison included both lists, slot changes and reference-point geometry. Both implementations derive from the same recordings. Agreement is a regression check, without independent ground truth.

In two historical gateway encounters during active moving longitudinal operation, 209 of 280 range samples had fresh, empty lists. Just 44 had a corridor candidate. None had an eligible recorded model prediction. Outside active operation, all 3,386 paired standstill range samples in those drives were empty, including 3,279 with a vision prediction. These observations cannot establish a harness effect or reliable stopping and following.

See the [coverage analysis](COVERAGE.md) for time-matched images, motion estimates and the limits of the saved data. Keep the lists out of radar fusion, planning and actuation.
