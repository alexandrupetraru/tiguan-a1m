# Tiguan A1M development contract

Start from comma v1.0 (8773a6b3f7a92479638e2e97829a10d067f61e27) with opendbc 66b40028, panda 2ac5253d and Jetlink API 4. Keep develop independent of sunnypilot. This project targets a Konik A1M, Tiguan Mk3 CT and optional external Jetlink host. Keep upstream controls and monitoring intact. No ICBM, SCC-L, MADS, automated button presses or disabling factory radar. Preserve stock ACC on camera and gateway. Native longitudinal is a gateway-only development target.

Implementation status (18 December 2026): the offline MQBEVO gateway port, manual platform/harness selector, vision-only radar boundary, safety policy, longitudinal hold/fault guards and Panda gateway queue are implemented and host/replay tested. All 336 recorded segments across 33 owner routes replayed through the 1.0 state/controller with zero MQBEVO safety-frame rejections, zero active requests while faulted and zero radar points; the 3X UI/alert matrix and representative full `card` process replays passed. A1M device deployment and vehicle actuation remain blocked by the gates below, the AGNOS compatibility check and explicit owner authorization.

## Work and gates

1. Reproduce upstream build, validate all pins and models. Capture failures separately.
2. Port MQB Evo Gen 2 DBC, platform and offline state decoding. Require independent identity beyond the shared radar for automatic operation; accept explicit manual platform plus Camera/Gateway selection only after CAN layout validation. The Camera harness remains passive; the Gateway harness is active-capable. Unknown configurations stay passive.
3. Exercise curvature and native longitudinal offline. Evaluate ACC_19 in shadow against a vision baseline using all available private routes. Never treat missing lateral data as a centered target. Preserve collision warnings. Require full safety review, negative tests and independent hardware validation before controls.
4. Isolate Jetlink USB and iOS, optional charging and developer Wi-Fi. Test host selection, two-buffer resets, loss and local fallback. No online model switch into external control. Verify camera timing before early warp.
5. Keep the 3X layout and port release visuals, alerts, preview and navigation with capability checks. Validate layout, translations and frame time.
6. Verify A1M firmware, cameras, USB, power, GPS, thermal and ignition behavior. Produce a reproducible package and rollback manifest. A software rollback cannot restore firmware.
7. For upgrades compare all local patches and dependency changes, repeat suites and require explicit promotion. No device action, automatic deployment or stable channel during development.

Reference commits for historical regression cases are 5fe3d9b6df, 9968bed68f, 8080edc3a4 and 77bff572d3, with opendbc 9c709c1c, b010f7f6, bf6fa250 and aa720fa1. Keep recordings, identity data, keys and firmware dumps outside the repository. Record PASS, FAIL, BLOCKED or NOT RUN with evidence.
