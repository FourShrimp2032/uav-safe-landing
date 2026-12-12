#!/usr/bin/env bash
# Runs ON the Raspberry Pi. Sent there from the Mac with:
#   COPYFILE_DISABLE=1 tar czf - ros2_ws/src/safe_landing scripts/deploy_on_pi.sh | ssh <pi> \
#     'rm -rf ~/deploy_safe_landing && mkdir -p ~/deploy_safe_landing && \
#      tar xzmf - --warning=no-unknown-keyword -C ~/deploy_safe_landing && bash ~/deploy_safe_landing/scripts/deploy_on_pi.sh'
#
# 1. Reports what is on the Pi.
# 2. Puts the C++ package in ~/uav-safe-landing-cpp/ros2_ws/src/safe_landing and points the
#    workspace (~/ros2_ws/src/safe_landing) at it. The old package is not deleted: a real
#    directory is moved to a backup, a link is just re-pointed, and the rollback command is printed.
# 3. Builds it and runs the tests. Ends with READY or FAILED.
set -uo pipefail
NEW="$(cd "$(dirname "$0")/.." && pwd)/ros2_ws/src/safe_landing"
WS="${DEPLOY_WS:-$HOME/ros2_ws}"
DEST="$HOME/uav-safe-landing-cpp/ros2_ws/src/safe_landing"
LINK="$WS/src/safe_landing"
TS=$(date +%Y%m%d_%H%M%S)
LOG="$HOME/deploy_safe_landing_$TS.log"
exec > >(tee "$LOG") 2>&1

echo "== Pi =="
uname -srm; . /etc/os-release; echo "$PRETTY_NAME"; date
free -h | sed -n 2p; df -h "$HOME" | tail -1

echo "== ROS =="
DISTRO=${ROS_DISTRO:-$(ls /opt/ros 2>/dev/null | head -1)}
if [ -z "$DISTRO" ] || ! command -v colcon >/dev/null; then echo "no ROS 2 or colcon"; echo "FAILED"; exit 1; fi
set +u; source "/opt/ros/$DISTRO/setup.bash"; set -u
echo "distro: $DISTRO"

echo "== safe_landing sources (build/ install/ log/ ignored) =="
find "$HOME" \( -path "$HOME/deploy_safe_landing" -o -path '*/build' -o -path '*/install' -o -path '*/log' \
  -o -name '.*' \) -prune -o -name package.xml -print 2>/dev/null \
  | xargs -r grep -l "<name>safe_landing</name>" | xargs -r -n1 dirname | sed 's/^/  /'
echo "workspace: $WS"; ls -la "$WS/src" 2>/dev/null | sed 's/^/  /'
echo "== anything that starts the node by itself =="
systemctl list-unit-files 2>/dev/null | grep -iE 'landing|mavros|ros' | sed 's/^/  /' || true
crontab -l 2>/dev/null | grep -iE 'landing|ros2' | sed 's/^/  cron: /' || true

echo "== install =="
ROLLBACK=""
mkdir -p "$WS/src"
if [ -L "$LINK" ]; then
  OLD=$(readlink -f "$LINK"); echo "workspace link pointed at: $OLD"
  ROLLBACK="ln -sfn '$OLD' '$LINK'"
elif [ -d "$LINK" ]; then
  OLD="$HOME/safe_landing_backup_$TS"; mv "$LINK" "$OLD"; echo "moved old package to: $OLD"
  ROLLBACK="rm '$LINK' && mv '$OLD' '$LINK'"
fi
if [ -n "${OLD:-}" ] && [ -f "$OLD/config/params.yaml" ]; then
  echo "-- params.yaml, old (Pi) vs new. '-' lines are values set in the old package:"
  diff -u "$OLD/config/params.yaml" "$NEW/config/params.yaml" | head -80 || true
fi
if [ -d "$DEST" ]; then
  mv "$DEST" "${DEST}_old_$TS"; echo "previous C++ copy kept at ${DEST}_old_$TS"
  # Redeploy: the link pointed at the copy that was just moved, so roll back to that.
  if [ "${OLD:-}" = "$(readlink -f "$DEST" 2>/dev/null || echo "$DEST")" ] || [ "${OLD:-}" = "$DEST" ]; then
    OLD="${DEST}_old_$TS"; ROLLBACK="ln -sfn '$OLD' '$LINK'"
  fi
fi
mkdir -p "$(dirname "$DEST")"
cp -r "$NEW" "$DEST"
find "$DEST" -exec touch {} +   # this Pi's clock is off: give the files its own time
ln -sfn "$DEST" "$LINK"
echo "workspace link now -> $(readlink -f "$LINK")"
rm -rf "$WS/build/safe_landing" "$WS/install/safe_landing"   # old Python build would shadow it

echo "== build (a few minutes on a Pi 5) =="
cd "$WS"
if ! MAKEFLAGS=-j2 colcon build --packages-select safe_landing --parallel-workers 1 \
     --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON 2>&1 | tail -25; then
  echo "-- compiler errors:"
  grep -E "error|Error" "$WS/log/latest_build/safe_landing/stdout_stderr.log" 2>/dev/null | head -40
  echo "rollback: $ROLLBACK && cd $WS && colcon build --packages-select safe_landing"
  echo "FAILED (build)"; exit 1
fi

echo "== tests (5-8 minutes on a Pi 5: ~1300 bare-ground scenes and 8 closed-loop flights) =="
colcon test --packages-select safe_landing >/dev/null 2>&1
colcon test-result --verbose 2>&1 | tail -15
TESTS_OK=$?
set +u; source "$WS/install/setup.bash"; set -u
ros2 pkg executables safe_landing
LAUNCH_OK=1
ros2 pkg executables safe_landing | grep -q landing_node || LAUNCH_OK=0
ros2 launch safe_landing ardupilot.launch.py --show-args >/dev/null 2>&1 || LAUNCH_OK=0
[ $LAUNCH_OK -eq 1 ] && echo "landing_node + ardupilot.launch.py: OK" || echo "landing_node or ardupilot.launch.py: NOT OK"

echo "rollback if needed: $ROLLBACK && cd $WS && colcon build --packages-select safe_landing"
echo "log: $LOG"
if [ $TESTS_OK -eq 0 ] && [ $LAUNCH_OK -eq 1 ]; then echo "READY"; else echo "FAILED (tests or launch)"; fi
