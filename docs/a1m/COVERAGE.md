# When the Tiguan object lists are empty

The lists are useful for offline analysis. They can omit a vehicle directly ahead even when both lists and four companion messages are arriving. Do not feed these observations into a lead selector. The Tiguan remains passive, with factory ACC, manual harness selection and no vehicle command output.

## Reproduce the checks

Use the host environment from [PROGRESS.md](PROGRESS.md). The [decoder notes](OBJECTS.md) describe the receive buses, time windows and reference geometry. Run each physical layout separately. Include full rlogs only, with each segment supplied once.

```sh
python -m tools.a1m.replay.coverage --harness gateway /path/to/gateway/*/rlog.zst
python -m tools.a1m.replay.coverage --harness camera /path/to/camera/*/rlog.zst
python -m unittest openpilot.a1m.tests.test_object_coverage openpilot.a1m.tests.test_object_shadow
```

[The audit](../../tools/a1m/replay/coverage.py) prints aggregate JSON and never starts a device service. It uses future observations to compare message times and estimate motion. It must stay offline. It processes one segment at a time and resets at file boundaries. A batch with no coherent pairs exits with an error. When combining files, inspect the partial and no-pair counts before interpreting the totals.

### Reading the results

* `media` counts valid recorded predictions, calibrations, camera states, states with pixels, nonempty encoded video payloads and index messages. The file counters check for nonempty adjacent road videos. Video stored elsewhere needs a separate inventory. An encoder index only describes a frame. A thumbnail is an occasional still.
* `range` requires a received ACC_19 code from 3 to 999 and a valid recent CAN state. Moving, active moving and stopped subsets use the definitions in [OBJECTS.md](OBJECTS.md). The code 29–30 subset was chosen after observing the gateway stop. It is an exploratory comparison.
* `display_detected`, `display_car` and `relevant_object_nonzero` refer to three separate DBC fields. They describe the recorded display data. None establishes that factory ACC was engaged, that a target was in lane or that it was selected for braking.
* `all_four_companions` requires a fresh pair and valid-length 0xAF95405, 0xAF95406, 0xAF9540E and 0xAF9540F frames on the same bus. Each must have the same low nibble of byte 1 within 25 ms of pair completion. This checks delivery. The counter alone gives no assurance of sensor health. `empty_near_thumbnail` counts empty range ticks within 30 ms of a recorded thumbnail exposure.
* Each scale group partitions ticks into unavailable, empty, outside the geometric corridor, different range or within 3 m. The comparator chooses the closest reported point with x greater than 1 m and absolute y at most 1.5 m, independently of the ACC range. Both 0.17 and 0.20 m/count are evaluated. The DBC stays unchanged. These diagnostic thresholds have no control meaning.
* For moving samples, the motion estimate adds integrated ego travel to the change in displayed range and divides by elapsed time. The centered window spans five ticks each way, normally about 0.6 s. Missing ranges, missing state, intervals outside 30–90 ms and jumps over 3 m reject the window. A change of target, turning or quantization can still distort the estimate.
* `recorded_motion` uses the recorded first eligible model lead at 10–60 m, measured ego speed and the model's relative velocity. This check also requires a range, valid moving state and fresh lists. It is independent of the assumed ACC scale. For both motion checks, near stationary means absolute estimated speed at most 1 m/s and forward motion means above 3 m/s. Intermediate and approaching observations remain separate.

## Findings from the saved recordings

In two moving encounters with the older fork's longitudinal control active, all 280 range ticks had a fresh pair and all four companion messages. Both lists were empty on 209 ticks. On 27 more ticks, all records lay outside the corridor. The remaining 44 had a corridor point within 3 m under the 0.20 scale. None did under 0.17. Neither encounter had an eligible historical vision prediction during these ticks.

* In the first encounter the last reported point was about 101 m ahead. The range continued on 174 ticks after both lists emptied. Across the entire archive, only 79 of 564,577 occupied records had reported x at or above 100 m. The maximum was 106.72 m. This suggests limited coverage at long range, without establishing an exact cutoff.
* In the second encounter only a nearby side object appeared. Over about 2.82 s the Tiguan traveled 25.31 m as the range code fell from 227 to 100. The implied target speed is about −0.03 m/s at 0.20, or 1.32 m/s at 0.17, assuming an unchanged target and reference. No synchronized video establishes the identity of this target.
* At standstill, three separate thumbnails during a single prolonged stop showed a car directly ahead. The nearest range ticks had empty lists, all companion frames and a historical vision prediction. Another stopped scene on the camera harness also showed a car ahead with empty lists. These images only support the sampled instants.
* In the parked gateway recordings with moving objects, all 156 paired range ticks had some record. The Tiguan being stationary by itself does not explain the omissions.

### Camera-drive comparison while the Tiguan was moving

The table shows how often both lists were empty among paired range samples in the 10–60 m band. The two scale interpretations can include different samples. The last row uses the recorded vision estimate for both distance and motion.

| Basis | Near-stationary estimate | Forward-motion estimate |
| --- | ---: | ---: |
| ACC at 0.17 | 306 / 926 (33.0%) | 40 / 45,241 (0.09%) |
| ACC at 0.20 | 310 / 1,635 (19.0%) | 29 / 43,024 (0.07%) |
| Historical model | 161 / 553 (29.1%) | 25 / 41,807 (0.06%) |

Removing any one camera route kept the historical-model empty fraction between 22.4% and 35.2% for likely stationary leads and below 0.09% for moving leads. These are repeated observations from one car. An occupied list may contain unrelated traffic. The comparison supports a motion-related coverage difference. It cannot establish the factory filtering policy or the probability of detecting a particular car.

The two gateway routes had 3,386 paired standstill samples with range codes 29–30, all empty. The camera archive had 397 comparable ticks, with 388 empty and nine outside the corridor. The 388 came from one stop. A wiring-only explanation does not account for both observed layouts.

## What remains unvalidated

A [later gateway audit](LONGITUDINAL.md) includes paired video and additional cases with missing display ranges. The following limitations describe the original archive.

The earlier gateway recordings in this coverage set contain indices and thumbnails but no matching frame sequences for a new v1.0 inference pass. The model outputs in this report are historical. The archived low-resolution camera clips are from another drive. Reproducing the two-camera input needs the matching narrow and wide video streams, their frame indices, calibration and vehicle state for the same segments. Check actual frame counts, timestamp alignment and preceding context before running the pinned model.

The next useful evidence is synchronized ordinary driving with the gateway harness and factory ACC, including stationary and moving traffic under comparable conditions. The archived factory gateway drives lacked moving ego samples above 1 m/s. Keep timestamps for a range of scenes, including changes of lead and instances where a vehicle is near the road edge. Verify target identity against images independently of the CAN comparisons. No result here validates braking, following, steering or sensor integrity.
