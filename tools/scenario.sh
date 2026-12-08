#!/usr/bin/env bash
#
# Flies one scripted test unattended and exits 0 on PASS, 1 on FAIL or TIMEOUT.
#
#   ./tools/scenario.sh rise                      # AirshipTest1 at LC-39A, full cells, must climb
#   ./tools/scenario.sh heavy                     # half the helium, must stay down
#   ./tools/scenario.sh hover                     # climb, set neutral helium, must stay up and unfrozen
#   ./tools/scenario.sh drop AirshipTest6 40      # heavy with water, dumps it, must climb
#   ./tools/scenario.sh cruise AirshipTest4 90    # fans, then right rudder
#   ./tools/scenario.sh hybrid AirshipTest5 120   # 10% heavy: tilted fans, then wings
#   ./tools/scenario.sh rise AirshipTest2 90      # the stretched envelope, for 90 s
#   ./tools/scenario.sh rise AirshipTest1 60 --no-deploy
#   ./tools/scenario.sh power AirshipTest8 120 --keep-open   # leave KSA running to watch; the
#                                                            # player has control after the verdict
#
# The mod reads the request from logs/airships_scenario.txt and writes SCENARIO lines to
# logs/LTAK.log. settings.toml is backed up and restored, because the game rewrites it on
# exit; the welcome popup and the update check are turned off for the run.
#
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USERDIR="${KSA_USER_DIR:-$USERPROFILE/Documents/My Games/Kitten Space Agency}"
STARMAP_DIR="${STARMAP_DIR:-$USERPROFILE/Tools/StarMap}"
MODE="${1:-rise}"
CRAFT="${2:-AirshipTest1}"
SECONDS_TO_FLY="${3:-60}"
DEPLOY=1
KEEP_OPEN=0
for a in "$@"; do
    [[ "$a" == "--no-deploy" ]] && DEPLOY=0
    [[ "$a" == "--keep-open" ]] && KEEP_OPEN=1
done
# The flattened pad at LC-39A. Launch sites live inside terrain decals, not as named locations.
# 50 m west of LC-39A's centre (28.6083, -80.6041): clear of the pad. 1 deg of longitude is
# 97.7 km at this latitude.
LOCATION="${AIRSHIPS_LOCATION:-28.6083,-80.6046}"
TIMEOUT="${AIRSHIPS_TIMEOUT:-$(( SECONDS_TO_FLY + 240 ))}"

LOG="$USERDIR/logs/LTAK.log"
SETTINGS="$USERDIR/settings.toml"
BACKUP="$(mktemp)"

if ps -W 2>/dev/null | grep -qiE '[\/](KSA|StarMap)(\.exe)?$'; then
    echo "error: KSA is already running; refusing to kill somebody's session." >&2
    exit 1
fi

(( DEPLOY )) && "$REPO/tools/deploy.sh"

cp "$SETTINGS" "$BACKUP"
cleanup() {
    if (( KEEP_OPEN )); then
        # Settings go back only once the player has closed the game, which rewrites them on exit.
        while ps -W 2>/dev/null | grep -qiE '[\/](KSA|StarMap)(\.exe)?$'; do sleep 5; done
    fi
    taskkill //IM StarMap.exe //F >/dev/null 2>&1 || true
    taskkill //IM KSA.exe //F >/dev/null 2>&1 || true
    sleep 2
    cp "$BACKUP" "$SETTINGS"
    rm -f "$BACKUP"
}
trap cleanup EXIT

sed -i -e 's/^vsync = true/vsync = false/' -e 's/^welcomePopup = true/welcomePopup = false/' -e 's/^checkForUpdates = true/checkForUpdates = false/' "$SETTINGS"
echo "$CRAFT $LOCATION $MODE $SECONDS_TO_FLY $( (( KEEP_OPEN )) && echo keep ) ${AIRSHIPS_EXTRA:-}" > "$USERDIR/logs/airships_scenario.txt"
rm -f "$LOG"

echo "launching $STARMAP_DIR/StarMap.exe: $MODE $CRAFT at $LOCATION for ${SECONDS_TO_FLY}s"
( cd "$STARMAP_DIR" && ./StarMap.exe >/dev/null 2>&1 & )

start=$(date +%s)
verdict=TIMEOUT
while (( $(date +%s) - start < TIMEOUT )); do
    sleep 3
    [[ -f "$LOG" ]] || continue
    if grep -q "SCENARIO END" "$LOG"; then
        grep -q "SCENARIO PASS" "$LOG" && verdict=PASS || verdict=FAIL
        break
    fi
done

grep -E "SCENARIO|ERROR|patched" "$LOG" 2>/dev/null || echo "(no mod log at $LOG)"
# A hook that failed to install makes the run meaningless, whatever the craft did (KSA 2026.11
# update: the rise test "passed" with every hook missing).
if grep -qE "patch .* failed|patching failed" "$LOG" 2>/dev/null; then
    echo "a mod hook failed to install; see $LOG" >&2
    verdict=FAIL
fi
echo "VERDICT $verdict"
[[ "$verdict" == PASS ]]
