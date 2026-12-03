#!/usr/bin/env bash
# MiraiMall into CARLA 0.9.16: the map (package Mall) and the lift props (package MallProps).
#
#   maps/mall/import_mall.sh build <build dir>     on the PC with the CARLA source tree + UE 4.26:
#                                                  import, glass / lamps (ue_mall.py), cook both
#                                                  packages into $CARLA_SRC/Dist/{Mall,MallProps}_cooked.
#                                                  Never touches the packaged CARLA (it may be running).
#   maps/mall/import_mall.sh install <cooked root> on the PC that runs it, CARLA STOPPED: copies
#                                                  <cooked root>/{Mall,MallProps}_cooked into this CARLA.
#
# The build dir comes from export_mall.py (MiraiMall.fbx, textures/, lamps.json, props/) and
# make_xodr.py (MiraiMall.xodr). Steps mirror maps/build_map.sh (map) and
# delivery/assets/build_lastmilehub.sh (props). Map guide: chapter "MiraiMall".
#
# ミライモールを CARLA へ（マップと昇降機プロップ）。build はソースツリーのある PC で、install は CARLA 停止中に。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
HIL="$(cd "$HERE/../.." && pwd)"
CARLA_ROOT="$(cd "$HIL/../.." && pwd)"
CARLA_SRC="${CARLA_SRC:-$HOME/Documents/Dinesh-carla-copy/carla}"
export UE4_ROOT="${UE4_ROOT:-$HOME/UnrealEngine_4.26}"
EDITOR="$UE4_ROOT/Engine/Binaries/Linux/UE4Editor"
UPROJECT="$CARLA_SRC/Unreal/CarlaUE4/CarlaUE4.uproject"
CONTENT="$CARLA_SRC/Unreal/CarlaUE4/Content"
PY="$CARLA_ROOT/carla-venv/bin/python"
NAME=MiraiMall; PKG=Mall; PPKG=MallProps
PROPS=(MallLiftCar MallLiftDoor)
step() { printf '\n== %s\n' "$*"; }
MODE="${1:-}"; ARG="${2:-}"

if [ "$MODE" = install ]; then
    COOKROOT="$(cd "$ARG" && pwd)"
    if pgrep -f CarlaUE4-Linux-Shipping >/dev/null; then
        echo "CARLA is running: stop it first (packages are read at server start)"; exit 1
    fi
    for P in $PKG $PPKG; do
        S="$COOKROOT/${P}_cooked/CarlaUE4/Content/$P"
        [ -d "$S" ] || { echo "missing $S"; exit 1; }
        rm -rf "$CARLA_ROOT/CarlaUE4/Content/$P"
        cp -r "$S" "$CARLA_ROOT/CarlaUE4/Content/$P"
        echo "installed $P"
    done
    CACHE="${CARLA_CACHE:-$HOME/carlaCache}/0.9.16/$PKG/Maps/$NAME"
    [ -d "$CACHE" ] && rm -rf "$CACHE" && echo "cleared the client cache $CACHE"
    ls "$CARLA_ROOT/CarlaUE4/Content/$PKG/Maps/$NAME"
    cat "$CARLA_ROOT/CarlaUE4/Content/$PPKG/Config/$PPKG.Package.json"
    echo "done: start CARLA, the launcher lists MiraiMall"
    exit 0
fi
[ "$MODE" = build ] || [ "$MODE" = props ] || { echo "usage: $0 build|props <build dir> | install <cooked root>"; exit 2; }
SRC="$(cd "$ARG" && pwd)"
for f in "$NAME.fbx" "$NAME.xodr" lamps.json props/MallLiftCar.fbx props/MallLiftDoor.fbx; do
    [ -f "$SRC/$f" ] || { echo "missing $SRC/$f (run export_mall.py and make_xodr.py)"; exit 1; }
done
[ -x "$EDITOR" ] || { echo "no UE4 editor at $EDITOR"; exit 1; }

# ---- the map (as build_map.sh steps 1-3); "props" skips to the props / props はプロップのみ ----
if [ "$MODE" = build ]; then
STAGE="$CARLA_SRC/Import/$PKG"
PARK="$CARLA_SRC/Import_parked_mall"
COOKED="$CARLA_SRC/Dist/${PKG}_cooked"
ENGINE_INI="$CARLA_SRC/Unreal/CarlaUE4/Config/DefaultEngine.ini"
step "1/7 stage $NAME ($PKG)"
rm -rf "$STAGE" "$CONTENT/$PKG/Maps/$NAME"
rm -rf "$CONTENT/$PKG/Static/"*/"$NAME"
mkdir -p "$STAGE" "$CONTENT/$PKG/Maps"
cp "$SRC/$NAME.fbx" "$SRC/$NAME.xodr" "$STAGE/"
cp -r "$SRC/textures" "$STAGE/"
cat > "$STAGE/$PKG.json" <<JSON
{"maps": [{"name": "$NAME", "source": "./$NAME.fbx", "use_carla_materials": false, "xodr": "./$NAME.xodr"}], "props": []}
JSON

step "2/7 import (only this package in Import/)"
mkdir -p "$PARK"
sed -i 's/r.GenerateMeshDistanceFields=True/r.GenerateMeshDistanceFields=False/' "$ENGINE_INI"
restore() {
    sed -i 's/r.GenerateMeshDistanceFields=False/r.GenerateMeshDistanceFields=True/' "$ENGINE_INI" 2>/dev/null || true
    [ -d "$PARK" ] && find "$PARK" -mindepth 1 -maxdepth 1 -exec mv -t "$CARLA_SRC/Import/" {} + 2>/dev/null
    rmdir "$PARK" 2>/dev/null || true
}
trap restore EXIT
find "$CARLA_SRC/Import" -mindepth 1 -maxdepth 1 ! -name "$PKG" ! -name README.md -exec mv -t "$PARK/" {} +
IMPORT_PY="Util/BuildTools/Import.py"; [ -f "$CARLA_SRC/Util/Tools/Import.py" ] && IMPORT_PY="Util/Tools/Import.py"
(cd "$CARLA_SRC" && "$PY" "$IMPORT_PY" --package "$PKG") > "$SRC/import.log" 2>&1 || true
restore; trap - EXIT
grep -E "Success - |Failure - |already exists" "$SRC/import.log" | tail -3 || true
ls "$CONTENT/$PKG/Maps/$NAME/" || { echo "import failed: no map (see $SRC/import.log; a NaN OpenDriveActor: run again)"; exit 1; }

step "3/7 glass + lamp materials"
(cd "$CARLA_SRC/Unreal/CarlaUE4" && MALL_STEP=materials MALL_PKG=$PKG MALL_MAP=$NAME \
    "$EDITOR" "$UPROJECT" -run=pythonscript -script="$HERE/ue_mall.py" -unattended -nosplash -nullrhi) \
    > "$SRC/ue_mall_materials.log" 2>&1 || true
grep "\[ue_mall\]" "$SRC/ue_mall_materials.log" | tail -2
grep -q "\[ue_mall\] materials done" "$SRC/ue_mall_materials.log" || { echo "materials step failed"; exit 1; }

step "4/7 lamps in the level"
(cd "$CARLA_SRC/Unreal/CarlaUE4" && MALL_STEP=level MALL_PKG=$PKG MALL_MAP=$NAME MALL_LAMPS="$SRC/lamps.json" \
    "$EDITOR" "$UPROJECT" -run=pythonscript -script="$HERE/ue_mall.py" -unattended -nosplash -nullrhi) \
    > "$SRC/ue_mall_level.log" 2>&1 || true
grep "\[ue_mall\]" "$SRC/ue_mall_level.log" | tail -2
grep -q "\[ue_mall\] [1-9][0-9]* of [0-9]* lamps placed" "$SRC/ue_mall_level.log" || { echo "lamp step failed"; exit 1; }

step "5/7 cook the map"
rm -rf "$COOKED"
(cd "$CARLA_SRC/Unreal/CarlaUE4" && "$EDITOR" "$UPROJECT" -run=cook \
    -map="/Game/$PKG/Maps/$NAME/$NAME" -cooksinglepackage -targetplatform="LinuxNoEditor" \
    -OutputDir="$COOKED" -iterate -ini:Engine:[/Script/Engine.RendererSettings]:r.GenerateMeshDistanceFields=False) \
    > "$SRC/cook_map.log" 2>&1 || true
grep -E "Success - |Failure - " "$SRC/cook_map.log" | tail -1
D="$COOKED/CarlaUE4/Content/$PKG"
[ -d "$D/Maps/$NAME" ] || { echo "cook failed (see $SRC/cook_map.log)"; exit 1; }
for d in OpenDrive Nav; do      # plain files the cook skips / cook が扱わないファイル
    [ -d "$CONTENT/$PKG/Maps/$NAME/$d" ] && mkdir -p "$D/Maps/$NAME/$d" && cp -r "$CONTENT/$PKG/Maps/$NAME/$d/." "$D/Maps/$NAME/$d/"
done
mkdir -p "$D/Config"
cat > "$D/Config/$PKG.Package.json" <<JSON
{"props": [], "maps": [{"name": "$NAME", "path": "/Game/$PKG/Maps/$NAME", "use_carla_materials": false}]}
JSON
cp "$D/Config/$PKG.Package.json" "$CONTENT/$PKG/Config/$PKG.Package.json" 2>/dev/null || true

fi
COOKED="$CARLA_SRC/Dist/${PKG}_cooked"
# ---- the props (as build_lastmilehub.sh steps 1-4, 7) -------------------------------------
PSTAGE="$CARLA_SRC/Dist/${PPKG}_stage"
PCOOKED="$CARLA_SRC/Dist/${PPKG}_cooked"
step "6/7 props ${PROPS[*]}"
rm -rf "$PSTAGE" "$CONTENT/$PPKG"
mkdir -p "$PSTAGE"
cp "$SRC"/props/*.fbx "$PSTAGE/"
cp -r "$SRC/textures" "$PSTAGE/" 2>/dev/null || true
python3 -I - "$PSTAGE" "$PPKG" "${PROPS[@]}" <<'EOF'
import json, os, sys
stage, pkg, names = sys.argv[1], sys.argv[2], sys.argv[3:]
props = [{"name": n, "size": "medium", "source": "./%s.fbx" % n, "tag": "Car"} for n in names]
json.dump({"maps": [], "props": props}, open(os.path.join(stage, pkg + ".json"), "w"), indent=2)
EOF
(cd "$PSTAGE" && "$PY" "$HIL/delivery/assets/import_props_package.py" "$CARLA_SRC" "$PSTAGE/$PPKG.json") \
    > "$SRC/props_import.log" 2>&1 || true
sed -i -E 's#/([A-Za-z0-9]+)\.\1"#/\1_\1.\1_\1"#' "$CONTENT/$PPKG/Config/$PPKG.Package.json"
(cd "$CARLA_SRC/Unreal/CarlaUE4" && "$EDITOR" "$UPROJECT" -run=PrepareAssetsForCooking \
    -PackageName="$PPKG" -OnlyPrepareMaps=false) > "$SRC/props_prepare.log" 2>&1 || true
sed -i -E 's#/([A-Za-z0-9]+)\.\1"#/\1_\1.\1_\1"#' "$CONTENT/$PPKG/Config/$PPKG.Package.json"
(LMP_PKG=$PPKG "$EDITOR" "$UPROJECT" -run=pythonscript -script="$HIL/delivery/assets/strip_collision.py") \
    > "$SRC/props_collision.log" 2>&1 || true
cat "$CONTENT/$PPKG/Config/$PPKG.Package.json"

step "7/7 cook the props"
rm -rf "$PCOOKED"
MAPS="$(cat "$CONTENT/MapPathsLinux.txt")"
for n in "${PROPS[@]}"; do MAPS="$MAPS+/Game/$PPKG/Static/Car/$n/${n}_$n"; done
(cd "$CARLA_SRC/Unreal/CarlaUE4" && "$EDITOR" "$UPROJECT" -run=cook -map="$MAPS" -cooksinglepackage \
    -targetplatform="LinuxNoEditor" -OutputDir="$PCOOKED" -iterate) > "$SRC/props_cook.log" 2>&1 || true
grep -E "Success - |Failure - " "$SRC/props_cook.log" | tail -1
for n in "${PROPS[@]}"; do
    ls "$PCOOKED/CarlaUE4/Content/$PPKG/Static/Car/$n/${n}_$n.uasset" > /dev/null || { echo "prop $n not cooked"; exit 1; }
done
mkdir -p "$PCOOKED/CarlaUE4/Content/$PPKG/Config"
cp "$CONTENT/$PPKG/Config/$PPKG.Package.json" "$PCOOKED/CarlaUE4/Content/$PPKG/Config/"
echo
echo "built: $COOKED and $PCOOKED"
echo "next (CARLA stopped on the target PC): maps/mall/import_mall.sh install $CARLA_SRC/Dist"
