#!/bin/bash
# Installs scene/football_5v5_K1.bscene into Booster Studio's simulator library so that the
# project (.booster-studio/project.json pins scene "football_5v5_K1") can load it.
#   bash tools/install_5v5_scene.sh            # copy (regenerates the scene first if missing)
#   bash tools/install_5v5_scene.sh --remove   # delete the installed scene again
# Alternative without this script: Booster Studio simulator panel -> scene library -> Import ->
# choose scene/football_5v5_K1.bscene.
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
SCENE="$HERE/scene/football_5v5_K1.bscene"
for d in "$HOME/Library/Application Support/Booster Studio/simulator-library/scenes" \
         "$HOME/.config/Booster Studio/simulator-library/scenes" \
         "$HOME/.local/share/Booster Studio/simulator-library/scenes"; do
  if [ -f "$d/football_match_pitch_6_K1.bscene" ]; then LIB="$d"; break; fi
done
if [ -z "${LIB:-}" ]; then
  echo "Booster Studio simulator library not found (open Booster Studio once, or import the scene from the UI)." >&2
  exit 1
fi
DEST="$LIB/football_5v5_K1.bscene"
if [ "${1:-}" = "--remove" ]; then
  if [ -f "$DEST" ]; then mv "$DEST" "$HOME/.Trash/football_5v5_K1.bscene.$(date +%s)" 2>/dev/null || rm "$DEST"; echo "removed $DEST"; else echo "not installed"; fi
  exit 0
fi
[ -f "$SCENE" ] || python3 "$HERE/tools/make_5v5_scene.py"
if [ -f "$DEST" ] && cmp -s "$SCENE" "$DEST"; then
  echo "already installed: $DEST"
  exit 0
fi
if [ -f "$DEST" ]; then
  echo "a different football_5v5_K1.bscene exists in the library; moving it to the Trash first"
  mv "$DEST" "$HOME/.Trash/football_5v5_K1.bscene.$(date +%s)"
fi
cp "$SCENE" "$DEST.tmp" && mv "$DEST.tmp" "$DEST"
echo "installed $DEST"
echo "Restart Booster Studio (or reopen the project) so the scene library is re-read."
