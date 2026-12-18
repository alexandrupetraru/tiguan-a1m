#!/usr/bin/env bash
set -euo pipefail

REPO=/data/openpilot
BACKUP="${TIGUAN_ROLLBACK_BACKUP:-/data/tiguan-gateway-rollback/20261218-tiguan-1p0}"

ROOT_BRANCH=tiguan-longitudinal-fault-guard-device
ROOT_COMMIT=153446800ffc847cc50ece7c50b9a5ee95c6d60e
OPENDBC_BRANCH=tiguan-longitudinal-fault-guard
OPENDBC_COMMIT=ea4de4cd75cc6a1d564d430362f78e6c5d6d697d
PANDA_BRANCH=tiguan-gateway-trace
PANDA_COMMIT=f95146bbe9ba053bd6df17a62173d45416d4053b

offroad="$(tr -d '\0\r\n' < /data/params/d/IsOffroad 2>/dev/null || true)"
engaged="$(tr -d '\0\r\n' < /data/params/d/IsEngaged 2>/dev/null || true)"
if [[ "$offroad" != "1" || "$engaged" == "1" ]]; then
  echo "Refusing rollback: device must be offroad and not engaged (IsOffroad=$offroad IsEngaged=$engaged)." >&2
  exit 1
fi

for required in \
  "$BACKUP/launch_chffrplus.sh" \
  "$BACKUP/launch_env.sh" \
  "$BACKUP/launch_openpilot.sh" \
  "$BACKUP/params.tar.gz" \
  "$BACKUP/panda-board-obj.tar.gz" \
  "$BACKUP/bundles/tiguan-1p0-root-full.bundle" \
  "$BACKUP/bundles/tiguan-1p0-opendbc-full.bundle" \
  "$BACKUP/bundles/tiguan-1p0-panda-full.bundle"; do
  if [[ ! -f "$required" ]]; then
    echo "Missing rollback asset: $required" >&2
    exit 1
  fi
done

echo "Stopping the staged openpilot services before restoring files."
pkill -TERM -f '^/data/openpilot/launch_chffrplus\.sh$' 2>/dev/null || true
pkill -TERM -f '^.*openpilot/system/manager/manager\.py' 2>/dev/null || true
pkill -TERM -f '^.*openpilot/selfdrive/pandad/pandad' 2>/dev/null || true
for _ in $(seq 1 20); do
  if ! pgrep -f '^.*openpilot/system/manager/manager\.py' >/dev/null 2>&1; then
    break
  fi
  sleep 0.25
done

fetch_if_missing() {
  local repo="$1"
  local commit="$2"
  local bundle="$3"
  if ! git -C "$repo" cat-file -e "${commit}^{commit}" 2>/dev/null; then
    git -C "$repo" fetch "$bundle" '+refs/heads/*:refs/remotes/rollback/*' '+refs/tags/*:refs/tags/*'
  fi
  git -C "$repo" cat-file -e "${commit}^{commit}"
}

fetch_if_missing "$REPO" "$ROOT_COMMIT" "$BACKUP/bundles/tiguan-1p0-root-full.bundle"
git -C "$REPO" checkout -f -B "$ROOT_BRANCH" "$ROOT_COMMIT"

fetch_if_missing "$REPO/opendbc_repo" "$OPENDBC_COMMIT" "$BACKUP/bundles/tiguan-1p0-opendbc-full.bundle"
git -C "$REPO/opendbc_repo" checkout -f -B "$OPENDBC_BRANCH" "$OPENDBC_COMMIT"

fetch_if_missing "$REPO/panda" "$PANDA_COMMIT" "$BACKUP/bundles/tiguan-1p0-panda-full.bundle"
git -C "$REPO/panda" checkout -f -B "$PANDA_BRANCH" "$PANDA_COMMIT"

git -C "$REPO" submodule update --init --recursive
# Reattach the two hardware submodules to their original named branches after
# the recursive update pins every submodule at the superproject gitlink.
git -C "$REPO/opendbc_repo" checkout -f -B "$OPENDBC_BRANCH" "$OPENDBC_COMMIT"
git -C "$REPO/panda" checkout -f -B "$PANDA_BRANCH" "$PANDA_COMMIT"

install -m 0755 "$BACKUP/launch_chffrplus.sh" "$REPO/launch_chffrplus.sh"
install -m 0755 "$BACKUP/launch_env.sh" "$REPO/launch_env.sh"
install -m 0755 "$BACKUP/launch_openpilot.sh" "$REPO/launch_openpilot.sh"
install -m 0644 "$BACKUP/.overlay_init" "$REPO/.overlay_init"
if [[ -f "$BACKUP/continue.sh" ]]; then
  install -m 0755 "$BACKUP/continue.sh" /data/continue.sh
fi

rm -f /data/tiguan-a1m-staged
rm -rf /data/params/d_tmp
tar -xzf "$BACKUP/params.tar.gz" -C /data
rm -f /data/params/d/A1mVehicle /data/params/d/A1mHarness /data/params/d/A1mDevice

rm -rf "$REPO/panda/board/obj"
mkdir -p "$REPO/panda/board/obj"
tar -xzf "$BACKUP/panda-board-obj.tar.gz" -C "$REPO/panda/board"

# The pre-deployment setup had the passive trace recorder enabled.
rm -f /data/tiguan-trace/disabled
sync

test "$(git -C "$REPO" rev-parse HEAD)" = "$ROOT_COMMIT"
test "$(git -C "$REPO/opendbc_repo" rev-parse HEAD)" = "$OPENDBC_COMMIT"
test "$(git -C "$REPO/panda" rev-parse HEAD)" = "$PANDA_COMMIT"
echo "Rollback restored. Reboot the device so the old Panda firmware and launcher take effect."
