# Tiguan A1M development results

## Scope and reproducibility

This is a research fork from comma v1.0. The gateway Tiguan port is implemented and host/replay tested offline; on-car actuation remains blocked until device and vehicle validation are explicitly approved. The reference branch is upstream-v1.0 at 8773a6b3f7a92479638e2e97829a10d067f61e27. The separate vehicle branch is [tiguan-a1m-v1.0](https://github.com/alexandrupetraru/opendbc/tree/tiguan-a1m-v1.0), based at d6058682997ba46ab462b9d9ecf58fae42564d01 with the MQBEVO active-port commit `7423680cd69fa514498f2816a5a30044fd80c1bf`. Jetlink v0.11.0 is pinned at 2a7b0bac4e38672a962ccd1644d4932ef8b732ee. Panda branch `tiguan-a1m-v1.0` starts from upstream `2ac5253` with the gateway queue commit `9537533818d0503feac482050d63a941bedd071d`. The previous working source was tiguan-mk3-jetlink-merge at 5fe3d9b6df, with opendbc 9c709c1c. It was not changed.

| Area | Result | Evidence and limits |
| --- | --- | --- |
| Host build | PASS | Apple Silicon, Python 3.12, frozen environment, scons -j4. No AGNOS build or flash. |
| Host checks | PASS | 133 tests, one skipped. Includes A1M manual-selection settings, integration, upstream controls, navigation, translations and params. The macOS replay harness uses a temporary params directory and one shutdown signal to avoid racing a second signal against process exit. |
| Jetlink | PASS on CPU | 742 passed, one skipped, 201 subtests passed. Used CPU Clang since the default backend could not load LLVM. Real USB, iOS, GPU, power and sustained timing remain untested. |
| opendbc | PASS on host | 32 Volkswagen/Tiguan tests, 98 subtests. Full car/interface suite: 732 passed, 346 skipped, 10,657 subtests. Safety suite: 4,080 tests, 408 skips, 100% line/branch coverage, including MQBEVO stock/long, AWV forwarding/gating and curvature wind-down/re-engagement checks. |
| 3X visuals | PARTIAL | 2160 × 1080 host matrix using real route 106 road/state values: home, A1M settings, passive badge, active engaged turning with lead, override, disengaged-active and small/mid/full/FCW alerts. The active frame asserts the comma 3X steering-usage-to-limit torque bar, rotated steering wheel, longitudinal lead indicator, confidence ball and driver monitor; passive and alert frames assert active instruments are hidden. Private road contrast, device frame rate, touch and full alert review remain open. |
| Native actuation | OFFLINE PASS, ON-CAR BLOCKED | All 33 routes / 336 segments replayed through the 1.0 state/controller: 1,915,951 samples, 748,277 MQBEVO safety-approved output frames, zero rejected frames, zero active requests while faulted, zero acceleration/curvature violations, zero radar points. Stock-ACC lateral replay on its 6 eligible gateway routes emitted 154,102 safety-approved frames with zero rejects. Representative full `card` process replays selected the active gateway profile and emitted only expected frames. Synthetic tests cover stock AEB/FCW and low-rate/stale checks. No device deployment, flash, vehicle validation or road test has been performed. |
| Device | BLOCKED | A1M recordings confirm tizi, tres, ox03c10 and AGNOS 20.6 on the old build. Release launch_env.sh expects 20.8. No OS upgrade or v1.0 launch on hardware. See [recovery](RECOVERY.md). |

## What runs

The MQB Evo Gen 2 DBC, decoder, observer, active state/controller and MQBEVO safety mode are in opendbc/car/volkswagen and opendbc/safety. Automatic VIN/firmware identification remains optional; manual `A1mVehicle=Tiguan Mk3` plus explicit `A1mHarness` selection is the supported owner workflow and is validated by CAN-FD message lengths before active construction. Camera remains passive/dashcam-only. Gateway is active-capable only when the explicit layout check passes and Alpha longitudinal is enabled for longitudinal control; with Alpha off it retains stock ACC and can provide lateral control. Automatic/unknown configurations stay passive.

The default Tiguan configuration remains dashcamOnly, passive, noOutput and radarUnavailable. The explicit validated Gateway profile removes `dashcamOnly`/`passive`, selects `volkswagenMqbEvo` safety, and uses the upstream controller path with Tiguan state and longitudinal adaptations. `radarUnavailable=True` is intentional: no A/B or `ACC_19` point is ever published, so OpenPilot lead selection stays vision-only while factory radar/Front Assist remains powered. There is no ICBM, SCC-L, MADS, button emulation or radar disable. No claim is made about physical harness transparency or factory safety behavior in a real car.

Jetlink remains off by default. A1M settings select USB or iPhone/iPad and optional iOS charging offroad. Selecting either port mode turns off ADB. Wi-Fi mode is developer-only. The upstream host supplies its own model selection. Early warp is disabled. Local model fallback resets both recurrent buffers. Only a passive session may attach the external model. Upstream monitoring and process failure handling remain enabled.

The 3X UI keeps the existing speed display, alert renderer and camera preview. It adds release driver monitoring graphics, the rotating steering wheel, the comma 3X steering-usage-to-limit torque bar, longitudinal indicator, confidence, offroad card fade, a dynamic passive badge, tizi night dimming and Romanian translations. Instruments that indicate active control stay hidden in passive mode and are rendered/tested in the active host frame and full alert matrix. The optional right-side navigation panel defaults off. On tizi the switch requires a configured Mapbox token. The display also requires a destination, fresh GPS and a live valid instruction. Upstream navd handles routing. Provider acceptance and actual coverage have not been verified. This is not a new destination-entry service. Never commit tokens.

## Road-test readiness

The [gateway harness audit and ARM bench](GATEWAY.md) compare direct and bridged traffic and test an isolated scheduling change. Electrical integrity and real transmission timing remain unresolved.

At this v1.0 pin the ID.4 Gen 2 gateway profile uses the MEB safety policy, steering, native longitudinal control and automatic resume. Its [distance reader](../../opendbc_repo/opendbc/car/volkswagen/radar_interface.py) consumes camera-published filtered tracks for up to two objects per lane. The Tiguan implementation deliberately does not transfer those radar permissions; it uses vision-only OpenPilot lead selection and preserves factory radar/AEB. The explicit Gateway Tiguan profile is implemented and offline-tested, while Camera remains dashcam-only. No Tiguan build has been deployed or validated on the car.

[Factory ACC and hold replay](LONGITUDINAL.md) now checks faults on both status sources and compares startup with and without the old Alpha mode. A separate [closing-speed check](OBJECTS.md) found material differences in lateral position. Do not feed the candidate object lists into controls.

The passive controller returning no messages is only one part of startup. Upstream [vehicle identification](../../opendbc_repo/opendbc/car/car_helpers.py) can issue diagnostic requests during [ELM327 mode](../../openpilot/selfdrive/pandad/panda_safety.cc) before final noOutput configuration. All five gateway recordings showed high interrupt rates in that initial mode, on both software and factory ACC. Bench validation must include startup and relay transitions. Do not infer bus silence from a controller-only replay.

1. Complete [recovery and compatibility checks](RECOVERY.md) off the vehicle. Resolve the 20.6 and 20.8 mismatch without an implicit updater or flash. Verify the actual firmware, power, camera synchronization, touch, alerts, audio, thermal behavior, shutdown and Jetlink fallback with a recoverable bench setup.
2. Before any passive drive, independently verify diagnostic startup traffic, CAN health, physical harness transparency, stock ACC, FCW and AEB. Preserve vehicle fault history. Require separate authorization for device changes. Limit a first recording to passive observation with no control outputs.
3. Before any active test, use the explicit Gateway profile and verify target identity, harness topology, timing, stock ACC/FCW/AEB and the MQBEVO safety policy on an isolated bench. Active testing would start at a closed facility under qualified supervision; the host and recorded-route tests do not certify the vehicle.

## Private replay

[Coverage analysis](COVERAGE.md) checks data delivery, stopped scenes, motion estimates and the availability of video for a fresh v1.0 replay. The recorded object lists can be empty in front of a visible stationary car on either harness.

[Object list diagnostics](OBJECTS.md) add an opt-in, offline decoder and HTML viewer for both receive layouts. The new comparison uses recorded model predictions and factory range samples, independently of the earlier planner experiments below. The object lists lack dependable coverage of stopped and distant targets. They remain disconnected from the driving stack.

The following historical baseline predates the independent fault and hold reader. The decoder replay forces the research platform from the known dataset, without assuming live identification succeeds. Inputs were 256 compressed rlog segments. Two ended with incomplete messages. Readable prefixes were retained. CAN was batched into roughly 50 ms samples with per-segment initialization. Counts include startup. The automatic receive bus is selected once, from the first second. No output frames were returned by the passive controller. These are software observations only.

| Group | Segments | CAN-valid / sampled | Valid moving curvature samples | Inhibited |
| --- | ---: | ---: | ---: | ---: |
| Historical camera group, auto | 229 | 238,796 / 244,506 | 167,340 | 54,716 |
| Gateway group, auto | 27 | 24,417 / 28,361 | 9,970 | 1,749 |
| Same gateway group, explicit | 27 | 28,059 / 28,361 | 10,578 | 1,997 |

The camera group had five gateway-like starts. Four gateway starts did not satisfy the exclusive bus-2 rule. Do not infer the physical connection from a folder name or these counts. Missing AWV_03 or ACC_19 remained invalid. Curvature exercised the stock v1.0 class on recorded model targets using zero roll and offset, a feedforward-only configuration and no actuator. The shadow harness inhibits on reported overrides or steering faults. This tests computation and finite output, not vehicle tuning or closed-loop accuracy.

A second replay ran two v1.0 MPCs on 22 historical aligned exports, one vision-only and one substituting the prior observer's distance and speed for associated targets. Moving means speed above 1 m/s. The screen required a vision lead above 0.5 probability, usable range, distance agreement within 3 m or 10 percent and speed agreement within 3 m/s. These are exploratory criteria. The historical exports are neither ground truth nor fresh model inference. This simplified lead-only replay omits full model acceleration trajectories, lateral association, the second lead, cruise limits, actuator dynamics and closed-loop feedback. It does not evaluate FCW equivalence.

| Group | Moving frames | Matched | Unconfirmed tracked | More braking by over 0.2 m/s² | Less braking by over 0.2 m/s² |
| --- | ---: | ---: | ---: | ---: | ---: |
| Camera, 18 routes | 183,230 | 44,801 | 27,663 | 456 | 0 |
| Gateway, 4 routes | 11,589 | 31 | 0 | 9 | 0 |

Gateway agreement totals about 1.55 seconds at 20 Hz. ACC_19 supplies cluster range without lateral position. Never assume a centered object, inject a radar-only lead or infer reliable braking from these counts. A gateway port still needs independent validation of lead identity, dropout, stopped targets, cut-ins, curves, driver override, factory assistance, degraded sensing, fault handling and vehicle safety on controlled equipment. Retain the output block until then.

## Full gateway planner replay

A separate run of python -m tools.a1m.replay.gateway over the 27 gateway rlogs used the v1.0 longitudinal planner twice, with vision leads and with range and relative speed substituted only when they agreed with a vision lead. Both used the same recorded model outputs, upstream vision lead decoding, zero roll, standard personality and a simulated 0.3 s actuator delay. A proxy for engagement required factory cruise enabled, a valid set speed and neither pedal pressed. It was never sent to any controller. Each segment starts fresh. This is a sensitivity test with recorded inputs, no re-inference, and no feedback from a physical car.

Of 29,695 model messages, 22,119 passed the timing, validity and input shape checks. The remaining 7,576 were skipped. Of the 8,806 moving samples, only 23 met the association criteria. **Zero moving matches coincided with the engagement proxy.** Across all evaluated samples the two runs differed by over 0.2 m/s² on seven frames, with zero disagreements in predicted stop or collision warning flags. There is no useful evidence here for braking reliability during engagement. These numbers differ from the aligned-export test because the inputs, filter, time checks and simulation differ.

## Host commands

Use a fresh development clone with recursive submodules and upstream LFS assets. Run from the repository root in the frozen Python environment, with pytest available for Jetlink.

```sh
scons -j4
DEV=CPU:CLANG python -m tools.a1m.validation.host
python -m tools.a1m.validation.ui
python -m tools.a1m.validation.ui_matrix --help
python -m tools.a1m.validation.active_replay --help
python -m tools.a1m.validation.card_process --help
(cd jetlink_repo && DEV=CPU:CLANG python -m pytest -q tests/openpilot)
(cd opendbc_repo && python -m unittest discover -s opendbc/car/volkswagen/tests)
(cd opendbc_repo && python -m pytest -q -o addopts="" opendbc/car/tests)
(cd opendbc_repo && bash opendbc/safety/tests/test.sh)
python -m tools.a1m.upstream.audit
python -m openpilot.a1m.device.preflight docs/a1m/inventory.example.json
```

The last command always exits 2. For private data, pass rlog.zst paths to python -m tools.a1m.replay.routes with no override, --gateway or --no-gateway. Pass aligned .npz exports to python -m tools.a1m.replay.shadow. Store inputs and intermediate output outside Git. Only anonymized totals belong in reports.

For private route validation, `tools.a1m.validation.active_replay` takes roots or rlog files and writes JSON; `tools.a1m.validation.ui_matrix` accepts a recorded segment and optional local road still; `tools.a1m.validation.card_process` replays the full `card` process against an rlog with temporary Params. None of these tools opens a device socket. Keep private input paths and generated artifacts outside Git.

## Upgrades

Fetch the proposed upstream release into a separate local ref. Pass the ref to python -m tools.a1m.upstream.audit. It verifies the current model contents, lists changed gitlinks and flags overlapping paths without merging. It cannot certify behavioral compatibility. Start a new development branch at the new official tag and a new vehicle branch from its exact opendbc pin. Reapply the narrow integration commits, review schema, controller, safety, model ABI and AGNOS changes, regenerate model hashes and run all checks. Keep release reference branches immutable. Package clean commits with python -m tools.a1m.release.package followed by a new output ZIP path. Never automatically promote a candidate.
