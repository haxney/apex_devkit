#!/usr/bin/env bash
# Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
#
# Build a self-contained field kit for a flight test: the reference-device
# dashboard (switch profiles) and the flight-log reader, each with its own
# Python 3.13 and pyserial, plus the flight-test profiles. The kit runs with no
# Bazel, no compiler and no network. Run this while online, from the repo:
#
#   reference_device/tools/make_offline_kit.sh [KIT_DIR]   # default ~/apex_flight_kit
#
# Then, in the field:
#
#   cd ~/apex_flight_kit
#   ./apex_device_tui --profile flight_test_profiles/3_gpio_handshake.txt
#   ./apex_flight_log            # logs land in ./logdump/device
#
# The launchers start from /usr/bin/python3 (Xcode command-line tools) and the
# bundled Python matches this machine's OS and CPU: build the kit on the
# machine (or the same kind of machine) that goes to the field.

set -euo pipefail

TARGETS=(apex_device_tui apex_flight_log)
PKG=reference_device/tools

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
kit=${1:-"$HOME/apex_flight_kit"}
case $kit in /*) ;; *) kit="$PWD/$kit" ;; esac

cd "$repo"
echo "building ${TARGETS[*]} ..."
bazel build "${TARGETS[@]/#///$PKG:}"
bin=$(bazel info bazel-bin 2>/dev/null)/$PKG

# Assemble beside the kit, then swap it in, so a failed run never leaves a
# half-copied kit behind. Logs and saved profiles from an old kit carry over.
stage=$(mktemp -d "$(dirname "$kit")/.apex_flight_kit.XXXXXX")
trap 'rm -rf "$stage"' EXIT

echo "copying into $kit ..."
for t in "${TARGETS[@]}"; do
  # -L: the runfiles trees are symlinks into Bazel's cache; copy real files.
  cp -RL "$bin/$t" "$bin/$t.runfiles" "$bin/$t.repo_mapping" "$bin/$t.runfiles_manifest" "$stage/"
done
cp -R flight_test_profiles "$stage/"

# Smoke test with a bare environment: no Bazel variables, no user PATH.
for t in "${TARGETS[@]}"; do
  if ! (cd "$stage" && env -i HOME="$HOME" PATH=/usr/bin:/bin TERM=dumb "./$t" --help >/dev/null 2>&1); then
    echo "error: $t does not start from the kit (try: cd $stage && ./$t --help)" >&2
    trap - EXIT
    exit 1
  fi
done

if [[ -d $kit ]]; then
  for keep in logdump apex_device_profile.txt; do
    [[ -e $kit/$keep ]] && mv "$kit/$keep" "$stage/"
  done
  rm -rf "$kit"
fi
mv "$stage" "$kit"
trap - EXIT

rev=$(git rev-parse --short HEAD 2>/dev/null || echo unknown)
git diff --quiet HEAD -- 2>/dev/null || rev="$rev+dirty"
echo "built from $rev on $(date '+%Y-%m-%d %H:%M')" > "$kit/VERSION"

echo "kit ready: $kit ($(du -sh "$kit" | cut -f1), $(cat "$kit/VERSION"))"
echo "  cd $kit && ./apex_device_tui --profile flight_test_profiles/<profile>.txt"
echo "  cd $kit && ./apex_flight_log"
