#!/usr/bin/env bash
#
# Builds the mod and installs it into KSA's user mods folder, plus the test craft into the
# vehicle library, and makes sure the game's manifest enables it.
#
#   ./tools/deploy.sh
#
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USERDIR="${KSA_USER_DIR:-$USERPROFILE/Documents/My Games/Kitten Space Agency}"
export PATH="$USERPROFILE/.dotnet:$PATH"

if ps -W 2>/dev/null | grep -qiE '[\/](KSA|StarMap)(\.exe)?$'; then
    echo "error: KSA is running; it locks the mod DLL. Close it first." >&2
    exit 1
fi

# A failed build must stop the deploy: the old DLL is still in bin/ and would ship silently.
if ! BUILD_LOG="$(dotnet build "$REPO/src/Airships/Airships.csproj" -c Release -v quiet -nologo 2>&1)"; then
    echo "$BUILD_LOG" | grep -E " error " | sort -u >&2
    echo "error: build failed; nothing deployed" >&2
    exit 1
fi
echo "$BUILD_LOG" | grep -E " warning " | sort -u || true
OUT="$REPO/src/Airships/bin/Release/net10.0"

# The mod is LTAK (Lighter Than Air Kitten); it was installed as "Airships" before 2026-10-06.
rm -rf "$USERDIR/mods/Airships"
DEST="$USERDIR/mods/LTAK"
rm -rf "$DEST"
mkdir -p "$DEST"
cp "$OUT/LTAK.dll" "$OUT/mod.toml" "$OUT"/Airships*.xml "$DEST/"
cp -r "$OUT/Meshes" "$OUT/Textures" "$OUT/Animations" "$DEST/"

for craft in "$REPO"/tools/testcraft/*/; do
    name="$(basename "$craft")"
    mkdir -p "$USERDIR/Vehicles/$name"
    cp "$craft"/* "$USERDIR/Vehicles/$name/"
done

MANIFEST="$USERDIR/manifest.toml"
sed -i 's/^id = "Airships"$/id = "LTAK"/' "$MANIFEST"
if ! grep -q 'id = "LTAK"' "$MANIFEST"; then
    printf '\n[[mods]]\nid = "LTAK"\nenabled = true\n' >> "$MANIFEST"
    echo "enabled LTAK in $MANIFEST"
fi
echo "deployed to $DEST"
