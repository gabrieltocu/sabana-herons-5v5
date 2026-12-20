#!/bin/bash
# Offline checks for sabana_herons_5v5 (no Booster Studio needed).
#   bash tools/check.sh
set -euo pipefail
cd "$(dirname "$0")/.."
python3 -m py_compile src/*.py src/*/*.py tools/*.py
[ -f scene/football_5v5_K1.bscene ] || python3 tools/make_5v5_scene.py
if python3 -c "import pytest" 2>/dev/null; then
  python3 -m pytest tests -q -p no:cacheprovider
else
  echo "pytest not installed: skipping unit tests"
fi
echo "Sabana 3v3 strategy, Booster referee: $(python3 tools/dryrun_match.py | tail -1)"
echo "5v5 vs Booster template:             $(python3 tools/dryrun_5v5.py | tail -1)"
echo "5v5 mirror (Sabana vs Sabana):        $(SOCCER_TEAM2_STRATEGY=sabana_v2 python3 tools/dryrun_5v5.py | tail -1)"
echo "5v5, official HSL GC (UDP):           $(python3 tools/dryrun_5v5.py --hsl | tail -1)"
if [ -x /tmp/mjvenv/bin/python ]; then
  echo "scene validated by Booster's simulator code: $(/tmp/mjvenv/bin/python tools/validate_5v5_scene.py | tail -1)"
fi
find . -name __pycache__ -type d -prune -exec rm -rf {} +
