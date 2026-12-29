#!/bin/sh
# Rebuilds every generated file from scan/keyfob.stl.
#   ./build.sh              fabrication files, drawing, Blender + FreeCAD models
#   ./build.sh --render     ... plus media/keyfob_jacket_fold.mp4 (several minutes)
#   ./build.sh --stills     ... plus preview PNGs (build/stills, media/preview.png)
#   ./build.sh --analysis   ... plus tab/slot alignment + CalculiX clamp FEA (~10 min)
#   ./build.sh --preview    drawing only, into build/preview (nothing else is touched)
# Override tool locations with FREECAD_BIN / BLENDER (defaults are the macOS app bundles).
set -e
cd "$(dirname "$0")"
FREECAD_BIN=${FREECAD_BIN:-/Applications/FreeCAD.app/Contents/Resources/bin}
BLENDER=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
export FREECAD_BIN

for a in "$@"; do
  if [ "$a" = "--preview" ]; then
    "$FREECAD_BIN/python" src/jacket/make_jacket.py --preview
    exit 0
  fi
done

echo "[1/3] flat pattern + drawing (FreeCAD Python)"
"$FREECAD_BIN/python" src/jacket/make_jacket.py
echo "[2/3] fold animation (Blender)"
"$BLENDER" -b --python src/blender/blender_fold.py -- "$@" | grep -E "saved blend|Error|Traceback" || true
echo "[3/3] FreeCAD document"
"$FREECAD_BIN/freecadcmd" src/freecad/make_fcstd.py > /dev/null

for a in "$@"; do
  if [ "$a" = "--analysis" ]; then
    echo "[+] tab/slot alignment"
    "$FREECAD_BIN/python" src/analysis/tab_alignment.py > /dev/null
    echo "[+] clamp FEA (CalculiX) + tab hand calcs"
    "$FREECAD_BIN/python" src/analysis/fea_clamp.py > /dev/null
    "$FREECAD_BIN/python" src/analysis/tab_strength.py > /dev/null
  fi
done
echo "done"
