# Tiguan gateway harness and forwarding experiment

This is a local, offline experiment. The production Panda pin, build and safety policy are unchanged. The Tiguan remains passive. No code in the running stack imports these tools. This experiment provides no clearance for actuation, installation or road tests.

## Compare the same physical installation across startup

The [harness audit](../../tools/a1m/gateway/audit.py) reads one complete legacy MQB Evo gateway route. Run it from the fork root using the existing host environment. Keep the inputs and optional output with CAN payloads private.

```sh
umask 077
export PYTHONPATH="$PWD/opendbc_repo:$PWD"
.venv/bin/python -m tools.a1m.gateway.audit --fixtures "$PRIVATE/cases.json" "$ROUTE_ROOT"/"$ROUTE"--*/rlog.zst > "$PRIVATE/audit.json"
```

Use a private working directory for PRIVATE and the route prefix before the segment suffix for ROUTE. Each route needs a separate output location. The recording must start in noOutput or elm327, switch to legacy safety model 29, and show bus 2 radar headers and the corresponding change in SYNC traffic. The legacy [mode handler](https://github.com/sunnyhaibin/panda/blob/fd711f9f770b05b401061e5f51cd5853a002934e/board/main.c) commands the relay during that transition. The audit checks the observed topology as well. This comparison cannot separate electrical changes from software forwarding.

- Read 0x0A5 type 0x20 on bus 0. Compare identical duration intervals either side of the startup transition, omitting 350 ms at the boundaries. For each of 0x0AF95405 and 0x0AF95406 on bus 2, interpret bits 30–59 as nanoseconds and 62–93 as seconds. Measure the first to third header after the nearest header and compare with 101.272 ms. The fields, sample selection and 1.5 ms shortfall cutoff are exploratory.
- Inspect controller counters, Panda supply and harness status around short 0x16A954C2 status changes. These are candidate events. The dashboard text and ECU diagnostic reason are unavailable. Monitor factory message counter continuity after startup. Match both clock message types to byte-identical submissions within 40 ms. A Panda echo records a buffer submission before wire completion.
- Keep physical FDCAN numbering distinct from logical bus numbers. In the legacy source the interruptRateCan2 flag corresponds to hardware index 1. Indices 0 and 2 can exchange logical roles with orientation. A persistent flag alone does not date a fault. Legacy orientation measurements can remain latched during interception.
- Reject missing segments, invalid batches and unsupported startup topologies. Review sampling gaps, absolute sample counts and time coverage before interpreting a zero count. Four-bit counters wrap. An electrical disturbance shorter than the sampling interval may escape collection.

## Reproduce the driver bench

The [bench](../../tools/a1m/gateway/bench.py) copies two headers from a clean Panda board tree at 2ac5253ddb7f7533b7f082796cb7016ef71fdd1e. It applies the [overlay](../../tools/a1m/gateway/panda.patch) in a temporary directory, builds stock and candidate driver objects with ARM-capable Clang and links only the functions under test with LLD. The script can also find ld.lld in a Rust toolchain. The test linker script uses virtual addresses and omits the device boot path.

```sh
uv run --no-project --python 3.12 --with unicorn==2.1.4 --with pyelftools==0.32 python tools/a1m/gateway/bench.py
uv run --no-project --python 3.12 --with unicorn==2.1.4 --with pyelftools==0.32 python tools/a1m/gateway/bench.py \
  --fixtures "$PRIVATE/cases.json" --output "$PRIVATE/scenarios.csv"
```

The Cortex-M7 emulator exercises initialization, both orientations, all three buses, queue wrap and capacity, checksum rejection, hardware and software priority guards, follow-up ordering, completion flags and returned bytes. Scripted registers model a full FIFO. The most recent preceding submission is treated as its occupant. Later submissions between SYNC reception and the matching echo are treated as older queued traffic. Bus 2 receives in that interval contribute to the byte span only. Scenarios use the highest positive span in the preceding half second. Some events have no reconstructable queue.

The proposed [selection rule](../../tools/a1m/gateway/gateway_slot.h) considers only an already queued bus 0 to bus 2 standard CAN-FD clock frame with a 16-byte payload and type 0x20 or 0x28. With a full hardware FIFO it may select the last entry when the FIFO and every earlier queued frame lose arbitration to that ID. More than eight earlier queued entries forces ordinary FIFO handling. No clock is generated, retimed, filtered or rewritten. Existing checks still apply. The experiment also limits write-one-to-clear acknowledgements to serviced interrupt flags. This should be evaluated separately from scheduling in hardware.

Only logical bus 2 exchanges one of 46 RX slots for a dedicated TX buffer. The regular FIFO still has one slot as described in [ST ES0491 section 2.22.2](https://www.st.com/resource/en/errata_sheet/es0491-stm32h72xx73xx-device-errata-stmicroelectronics.pdf#page=34). The mixed-buffer model follows the [Bosch M_CAN manual, section 3.5.5](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=86). Check the actual Konik chip, silicon revision, transceivers and box before extrapolating.

## When the panda loses power

On 30 December 2026 the panda lost power twice in the first minute after the A1M had started. The A1M itself kept
running and the panda was back within a second (reset code `0x00fa0000`, power-on; the LTE modem disappeared in the
same instant). After that the car rejected every ACC message, in all five starts of the day: no vehicle ahead in the
cluster, start-stop and Front Assist unavailable, ACC faulted until the ignition was switched off.

A restarted panda has forgotten `set_can_fd_auto()`, which pandad called only when it connected. It then sends our
32 byte ACC_18 as a classic CAN frame with 8 bytes, and reports no error. Messages that it forwards are not affected.

| | 56 older starts, 41 with a takeover | 30 December |
| --- | --- | --- |
| Panda started again after pandad had connected | 0 | 5 of 5 |
| Radar answers our identification request (0x757) | 56 | 0 of 5 |
| Gateway marks ACC_18 as bad (0x3DC bit 59) right after the takeover | 0 | 5 of 5 |
| Brake system rejects ACC (0x139 bit 38) 0.15 s after the takeover | 0 | 5 of 5 |

pandad now restores the setting as soon as it sees a restarted panda, and marks messages of more than 8 bytes as CAN FD
itself. The car can remember the fault: on that day the radar only started healthy again after 12 minutes of driving.

`panda restarted after ... s` in the log, or `pandaStates.uptime` that falls or is shorter than pandad has been running,
means that the A1M's power supply has to be checked: the plugs, the fuse and the joints of the harness.

## What remains unverified

In six legacy gateway recordings the matched startup windows had 0 shortfalls in 678 valid direct samples and 14 in 682 bridged samples. All 26 candidate status windows had continuous sampled traffic without new reported errors on the two data legs. Under the assumed busy queue, the candidate issued a separate request in 18 scenarios and waited behind higher-priority traffic in eight. These are descriptive counts from correlated observations. They provide no estimate of prevented warnings or an ECU threshold.

The emulator cannot establish FIFO occupancy, electrical behavior, interrupt timing, actual arbitration, retries or delivery deadlines. A smaller RX FIFO and different submission order can introduce regressions. Use an isolated, instrumented bench with a verified reference harness and the actual assembly at fixed firmware, then compare implementations at fixed wiring. Record synchronized on-wire times, waveforms, loss, resets, priority inversions, all other message deadlines and fail-safe behavior. Preserve vehicle fault history and independently verify stock ACC, FCW and AEB. See the [port checklist](https://github.com/commaai/opendbc/blob/master/docs/CAR_PORTING_CHECKLIST.md) and [readiness gates](PROGRESS.md#road-test-readiness).
