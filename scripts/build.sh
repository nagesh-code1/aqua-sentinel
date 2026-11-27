#!/bin/bash
# Build the workspace and run unit tests. Usage: bash scripts/build.sh [--test] [packages...]
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")/.."
# files edited from Windows (\\wsl.localhost) lose +x; restore it for scripts and nodes
find src -path '*/test/*.py' -o -path '*/scripts/*.py' -o -path '*/nodes/*.py' | xargs -r chmod +x
chmod +x scripts/*.sh 2>/dev/null
TEST=0; PKGS=()
for a in "$@"; do [ "$a" = "--test" ] && TEST=1 || PKGS+=("$a"); done
SEL=(); [ ${#PKGS[@]} -gt 0 ] && SEL=(--packages-select "${PKGS[@]}")
colcon build --symlink-install "${SEL[@]}" --event-handlers console_direct- 2>&1 | tail -15 || exit 1
[ ${PIPESTATUS[0]} -ne 0 ] && exit 1
if [ $TEST -eq 1 ]; then
  source install/setup.bash
  colcon test "${SEL[@]}" --event-handlers console_direct- >/dev/null 2>&1
  colcon test-result --verbose --all | tail -25
fi
