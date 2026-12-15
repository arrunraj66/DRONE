#!/bin/sh
# get_mavlink.sh: copy the MAVLink C headers into third_party/mavlink (piece 39).
# These are the generated C headers of the MAVLink project (MIT licence, github.com/mavlink/c_library_v2).
# Only the common message set is copied (common + minimal + standard): 7 MB. Run it from ~/drone_cube/fc.
set -e
PIN=02611a3425372d1e52b6de2b51036048ea3d6ec1        # the exact version the tests were run against
if [ -f third_party/mavlink/common/mavlink.h ]; then echo "third_party/mavlink is already there"; exit 0; fi
TMP=$(mktemp -d)
git init --quiet "$TMP/m"
git -C "$TMP/m" fetch --quiet --depth 1 https://github.com/mavlink/c_library_v2.git "$PIN"      # only that one version, not the whole history
git -C "$TMP/m" checkout --quiet FETCH_HEAD
mkdir -p third_party/mavlink
cp "$TMP"/m/*.h third_party/mavlink/
cp -r "$TMP/m/common" "$TMP/m/minimal" "$TMP/m/standard" third_party/mavlink/
rm -rf "$TMP"
echo "copied: $(ls third_party/mavlink/common | wc -l) files in common/"
