#!/bin/sh
# Rebuilds every generated file from scan/keyfob.stl.
#   ./build.sh            fabrication files, drawing, Blender + FreeCAD models
#   ./build.sh --render   ... plus media/keyfob_jacket_fold.mp4 (several minutes)
#   ./build.sh --stills   ... plus preview PNGs (build/stills, media/preview.png)
# Override tool locations with FREECAD_BIN / BLENDER (defaults are the macOS app bundles).
set -e
cd "$(dirname "$0")"
FREECAD_BIN=${FREECAD_BIN:-/Applications/FreeCAD.app/Contents/Resources/bin}
BLENDER=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}

echo "[1/3] flat pattern + drawing (FreeCAD Python)"
"$FREECAD_BIN/python" src/jacket/make_jacket.py
echo "[2/3] fold animation (Blender)"
"$BLENDER" -b --python src/blender/blender_fold.py -- "$@" | grep -E "saved blend|Error|Traceback" || true
echo "[3/3] FreeCAD document"
"$FREECAD_BIN/freecadcmd" src/freecad/make_fcstd.py > /dev/null
echo "done"
