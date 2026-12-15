#!/usr/bin/env bash
# get_assets.sh: downloads what the futuristic look needs and cannot be pasted as text:
#   1. three fonts (Rajdhani, Orbitron, Share Tech Mono - all SIL Open Font License 1.1) into assets/fonts/
#   2. the PX4 Vision meshes (BSD-3-Clause), converted to small .glb files in assets/models/
# Run from the fc folder:   bash tools/get_assets.sh
# Needs: curl, python3 and   pip install trimesh pycollada numpy   (step 2 only; step 1 works without them)
# The program also runs without any of this: it falls back to the Roboto font and to the camera drone.
set -u
cd "$(dirname "$0")/.."
G=https://raw.githubusercontent.com/google/fonts/main/ofl
P=https://raw.githubusercontent.com/PX4/PX4-gazebo-models/main
ok=1
get() {   # get <url> <file> <minimum bytes>
    curl -fsSL --retry 2 -o "$2.part" "$1" && [ "$(wc -c < "$2.part")" -ge "$3" ] && mv "$2.part" "$2" && echo "ok    $2" || { rm -f "$2.part"; echo "FAIL  $2  ($1)"; ok=0; }
}
mkdir -p assets/fonts assets/models assets/src/px4vision
get "$G/rajdhani/Rajdhani-Medium.ttf"            assets/fonts/Rajdhani-Medium.ttf         100000
get "$G/sharetechmono/ShareTechMono-Regular.ttf" assets/fonts/ShareTechMono-Regular.ttf    10000
get "$G/orbitron/Orbitron%5Bwght%5D.ttf"         "assets/fonts/Orbitron[wght].ttf"        10000
get "$G/rajdhani/OFL.txt"                        assets/fonts/OFL_Rajdhani.txt              500
get "$G/sharetechmono/OFL.txt"                   assets/fonts/OFL_ShareTechMono.txt         500
get "$G/orbitron/OFL.txt"                        assets/fonts/OFL_Orbitron.txt              500
get "$P/LICENSE"                                 assets/models/LICENSE_px4vision.txt        500
for f in body iris_prop_ccw iris_prop_cw; do
    get "$P/models/px4vision/meshes/$f.dae"      assets/src/px4vision/$f.dae               100000
done
if [ "$ok" = 1 ]; then
    python3 tools/make_vision_assets.py assets/src/px4vision assets/models && echo "done: fonts and PX4 Vision model are in place" \
        || echo "the mesh conversion failed: run   pip install trimesh pycollada numpy   and then this script again"
else
    echo "some downloads failed (see FAIL lines above): check the internet connection and run this script again"
fi
