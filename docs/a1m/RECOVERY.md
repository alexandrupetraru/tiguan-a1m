# Source recovery and future device staging

This package contains two binary-safe Git patches and a JSON manifest. It requires the exact base repositories, pinned submodules and LFS objects. It contains no models, executable installer, device files, calibration, logs or credentials. The patches reconstruct Git trees, not commit history. The builder checks both forward and reverse application in fresh temporary indexes and compares tree hashes.

## Offline recovery

Use separate disposable clones. Check the SHA-256 digests in the manifest before applying either patch. In the opendbc clone at the specified base, check and apply opendbc.patch with git apply --index --check followed by git apply --index. Do the same for openpilot.patch at the openpilot base. An independent checkout of each manifest pin is needed for submodules. For exact commit identities fetch the published heads and check out the manifest revisions. The package does not embed Jetlink or its host application.

To undo a reconstructed source tree, check for unrelated work first. In the same disposable clones, use git apply --reverse --index --check followed by git apply --reverse --index for each respective patch, then verify every base gitlink and model hash. A clean clone of the upstream reference is a second recovery path. Never apply these patches to an existing sunnypilot checkout.

## Device gate

No live install is authorized. The development launcher exits on AGNOS before running the updater. The inventory fixture reflects earlier observations, with unknown checks left null. The offline preflight deliberately exits with status 2. A host build is insufficient to release a device build.

The comma 1.0 MQBEVO gateway source port is likewise not a device deployment. The existing Sunnypilot A1M at `192.168.100.144` has not been flashed or modified by the offline port; any future deployment must be a separately authorized, backed-up, rollback-tested operation. The AGNOS 20.6/20.8 mismatch and off-vehicle bench gate remain unresolved.

Before any separately authorized staging, verify a recovery console, available space, the exact OS and panda firmware, camera timing, thermals, USB behavior, GPS and reliable offroad shutdown on a bench. Confirm the currently deployed commit and every dependency on the actual device. Back up the entire working installation and private params locally, verify the backup digest and test restoring it to a spare location. Never upload that snapshot. Keep the existing boot path, data partition and inactive slot intact.

A future installer must use a separate sibling tree, isolated params and an atomic switch with automatic fallback on first-start failure. Reject any firmware or OS transition, unavailable recovery path, bad hash, active ignition or unknown compatibility. Validate cold boots and full rollback with physical recovery available before enabling any switch. Restore the original checkout, submodules and private params as one unit. A Git rollback cannot reverse an OS or panda flash. No stable branch, automatic promotion or device payload is provided.
