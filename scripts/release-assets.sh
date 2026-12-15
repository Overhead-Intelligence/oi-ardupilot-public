#!/bin/bash
# release-assets.sh - build this repository's GitHub release assets for a tag.
#
# CONTRACT (the release hook of the SW release buttons; see
# Overhead-Intelligence/.github-private, sw/README.md):
#   argv[1]  the tag being released, e.g. v1.0.0
#   cwd      the repository root, checked out at the release commit, with the
#            annotated tag present locally (not pushed yet); VERSION equals the
#            tag without the leading v. Submodules are NOT checked out.
#   host     a clean GitHub-hosted ubuntu-24.04 runner: sudo apt-get works,
#            no Arm toolchain and no ArduPilot Python packages are preinstalled;
#            GH_TOKEN can read this repository
#   stdout   one path per line of a file to attach to the release, nothing else
#   stderr   progress
#   exit 0   success. Non-zero and the release is NOT created: a published
#            GitHub release is immutable, so a release missing its firmware
#            cannot be repaired afterwards. Fail loudly and early instead.
#
# "SW 3. Release" runs this before creating the release; "SW 2. Prepare release"
# runs it as a preview on the release pull request's commit, so a hook that
# would fail shows up on the pull request rather than at release time.
#
# Why this repository needs one: the flashable .apj IS the deliverable. Nothing
# downstream builds this firmware, so a release with no image attached sends a
# pilot to a page that carries no firmware.
#
# What it does: checks that the tag, VERSION and the checkout agree; installs
# the Arm toolchain ArduPilot pins and the Python packages waf needs; builds
# ArduPlane for each board in BOARDS from this commit, stamped with
# AP_CUSTOM_FIRMWARE_STRING; checks that each image carries its board's id and
# that the locked build's bootloader is the pinned one; and prints the images,
# a manifest and a checksum file.
#
# The firmware reports both identities without either being written twice here:
# AP_CUSTOM_FIRMWARE_STRING replaces the firmware string and ArduPilot keeps the
# original alongside it, so the banner and the dataflash log read
#   OI-1.0.0 (abcd1234) [ArduPlane V4.7.2]
#
# NOTE for anyone adding this file back after it is removed: ArduPilot's
# .gitignore ignores /scripts/, so a plain `git add scripts/release-assets.sh`
# does nothing and the release then fails with "No such file". Use `git add -f`.
# A tracked file is never ignored, so this only bites on the first add.

set -euo pipefail

# Boards to build. Each produces its own images and its own lines in the
# manifest. A new board also needs a line in board_id_for below.
#
#   CubeOrangePlus       the open build: any firmware can be loaded over it
#   CubeOrangePlus-ODID  the locked Remote ID build: its own board id, Remote ID
#                        compiled in and the DID_ENABLE / DID_OPTIONS parameters
#                        read-only. It only loads on a board that already
#                        carries the ODID bootloader.
BOARDS=(CubeOrangePlus CubeOrangePlus-ODID)
VEHICLE_TARGET="plane"
VEHICLE_BIN="arduplane"

# AP_Periph firmware for OI's DroneCAN nodes, built from the same commit so a
# node's firmware has the same fixes as the autopilot's. Release files are
# ap_periph-<board>-<tag>.apj (flash from a ground station's DroneCAN page) and
# .bin (raw image). A new board also needs a line in board_id_for below.
#
#   MatekL431-AUAV  the DroneCAN airspeed and barometer node on the pitot mast
#                   (OI's CAN airspeed board, which runs the stock Matek build).
#                   It needs upstream commit 8fb11783c7 (AUAV poll 40 ms to
#                   50 ms), which no 4.7 release has: without it the node now and
#                   then sends one empty static-pressure sample marked healthy.
PERIPH_BOARDS=(MatekL431-AUAV)

# Board-definition lines added to a node build, on top of the stock hwdef.
#   MatekL431-AUAV  OI's board carries the AUAV-L10D (10 inH2O), so ARSPD_TYPE
#                   defaults to 17 (AUAV-10in). The stock default, 19
#                   (AUAV-30in, Matek's own part), reads 3 times the real
#                   pressure on OI's board. CAN_BAUDRATE defaults to 500000,
#                   the speed of the SkyLord bus the node sits on (stock is
#                   1000000). Values set on a node are kept.
periph_hwdef_for() {
    case "$1" in
        MatekL431-AUAV) printf 'undef HAL_AIRSPEED_TYPE_DEFAULT\ndefine HAL_AIRSPEED_TYPE_DEFAULT 17\ndefine AP_PERIPH_CAN_BAUDRATE_DEFAULT 500000\n' ;;
        *) ;;
    esac
}
PERIPH_BIN="AP_Periph"
PERIPH_ASSET="ap_periph"

# periph-manifest.json lists the node images in the layout of ArduPilot's
# firmware manifest (manifest.json), so a ground station that already reads
# that can read this one too. OI's QGroundControl fetches it from
# releases/latest/download/periph-manifest.json and offers OI's image for these
# boards instead of ArduPilot's. The URLs point at this release's files.
RELEASE_URL="https://github.com/Overhead-Intelligence/oi-ardupilot-public/releases/download"

# The board id each build must carry (Tools/AP_Bootloader/board_types.txt). It
# is written here as well so that the check below does not read its expected
# value from the same hwdef it is checking.
board_id_for() {
    case "$1" in
        CubeOrangePlus)      echo 1063 ;;
        CubeOrangePlus-ODID) echo 11063 ;;
        MatekL431-AUAV)      echo 1062 ;;
        *) fail "no board id listed for $1 in board_id_for" ;;
    esac
}

# A locked board's bootloader refuses any image built for another board id.
is_locked() { [[ "$1" == *-ODID ]]; }

# The name a board's release files carry. The open build's is the board name.
# The locked build's leads with ODID-L, so that nobody reads it as the board's
# ordinary firmware and so that it lists after the open build's: GitHub lists a
# release's files by name, and a tool that takes the first .apj whose name
# contains "CubeOrangePlus" then still gets the open image. Such a tool should
# match the whole name all the same; the order only keeps one that does not
# from offering the locked image to an open board. The output section below
# fails the release if the order is ever lost.
asset_stem() {
    case "$1" in
        CubeOrangePlus-ODID) echo "ODID-L-CubeOrangePlus" ;;
        *) echo "$1" ;;
    esac
}

# The bootloader the locked build embeds, and the one a board must carry before
# the locked image is loaded on it. Pinned by content because the firmware can
# rewrite a board's bootloader from this file ("update bootloader" in a ground
# station): the copy upstream ships for this board reports the open board's id
# (ArduPilot/ardupilot pull request 33897), and a board rewritten with that one
# no longer boots the locked image. A rebase onto a newer upstream release must
# not change this file without this line changing with it.
ODID_BL="Tools/bootloaders/CubeOrangePlus-ODID_bl.bin"
ODID_BL_SHA256="4ceada796511223c1fae38a61b09f9a7c2c05fa2b189fbfd15083c934347ce8a"

# The Arm toolchain ArduPilot pins
# (Tools/environment_install/install-prereqs-ubuntu.sh).
ARM_ROOT="gcc-arm-none-eabi-10-2020-q4-major"
ARM_TARBALL="${ARM_ROOT}-x86_64-linux.tar.bz2"
ARM_URL="https://firmware.ardupilot.org/Tools/STM32-tools/${ARM_TARBALL}"

say()  { echo "release-assets.sh: $*" >&2; }
fail() { echo "release-assets.sh: ERROR: $*" >&2; exit 1; }

cd "$(dirname "$0")/.."
REPO_ROOT="$PWD"
OUT="$REPO_ROOT/release-assets"

# ---------------------------------------------------------------- checks

TAG="${1:?usage: release-assets.sh <tag>}"
[[ "$TAG" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]] || fail "the tag must be vX.Y.Z (got '$TAG')"
VER="${TAG#v}"

[ -f VERSION ] || fail "no VERSION file at the repository root"
file_ver="$(tr -d ' \t\r\n' < VERSION)"
[ "$file_ver" = "$VER" ] || fail "VERSION says $file_ver but the tag is $TAG"

# The image must be built from the tagged commit, unmodified, so that the
# release's firmware is that release's code.
tag_commit="$(git rev-parse -q --verify "refs/tags/$TAG^{commit}")" ||
    fail "tag $TAG is not present in this checkout"
head_commit="$(git rev-parse HEAD)"
[ "$tag_commit" = "$head_commit" ] ||
    fail "$TAG is on ${tag_commit:0:7} but the checkout is at ${head_commit:0:7}"
git diff --quiet --ignore-submodules=dirty HEAD -- ||
    fail "the checkout has uncommitted changes to tracked files; the image would not be $TAG's code"

AP_BASE="$(sed -n 's/^#define THISFIRMWARE "\(.*\)"$/\1/p' ArduPlane/version.h)"
[ -n "$AP_BASE" ] || fail "could not read THISFIRMWARE from ArduPlane/version.h"
FWSTR="OI-${VER}"
say "building $TAG ($FWSTR) on $AP_BASE at ${head_commit:0:8}"

# Checked before the toolchain is installed: a wrong bootloader is a reason to
# stop, and there is no point building for half an hour first.
[ -s "$ODID_BL" ] || fail "$ODID_BL is missing"
bl_sha="$(sha256sum "$ODID_BL" | cut -d' ' -f1)"
[ "$bl_sha" = "$ODID_BL_SHA256" ] ||
    fail "$ODID_BL is not the pinned bootloader (sha256 $bl_sha, expected $ODID_BL_SHA256)"

# ---------------------------------------------------------------- toolchain

if ! command -v arm-none-eabi-gcc >/dev/null 2>&1; then
    say "installing the pinned Arm toolchain ($ARM_ROOT)"
    mkdir -p "$HOME/opt"
    curl -fsSL --retry 3 --retry-delay 5 -o "$HOME/opt/$ARM_TARBALL" "$ARM_URL" ||
        fail "could not download $ARM_URL"
    tar xjf "$HOME/opt/$ARM_TARBALL" -C "$HOME/opt" || fail "could not unpack $ARM_TARBALL"
    rm -f "$HOME/opt/$ARM_TARBALL"
    export PATH="$HOME/opt/$ARM_ROOT/bin:$PATH"
fi
command -v arm-none-eabi-gcc >/dev/null 2>&1 || fail "arm-none-eabi-gcc is still not on PATH"
ARM_VER="$(arm-none-eabi-gcc -dumpversion)"
say "arm-none-eabi-gcc $ARM_VER"

# Ubuntu 24.04 refuses pip into the system interpreter (PEP 668), so waf's
# Python packages go in a virtualenv whose bin/ leads PATH; ./waf then runs
# under that interpreter (its shebang is /usr/bin/env python3).
#
# The import name is "em", not "empy": the empy distribution provides a module
# called em, which is what waf imports. Testing for "import empy" looks right,
# always fails, and makes a correct install read as a broken one.
# pyserial is needed by a build with Remote ID in it: such an image carries an
# app descriptor, and the step that writes it imports Tools/scripts/uploader.py.
if ! python3 -c "import em, serial" >/dev/null 2>&1; then
    say "installing waf's Python packages in a virtualenv"
    python3 -m venv "$HOME/ap-venv" || fail "could not create the virtualenv"
    "$HOME/ap-venv/bin/python" -m pip install --quiet --upgrade pip ||
        fail "could not upgrade pip in the virtualenv"
    "$HOME/ap-venv/bin/python" -m pip install --quiet \
        "empy==3.3.4" pymavlink pyserial future lxml pexpect intelhex ||
        fail "could not install waf's Python packages"
    export PATH="$HOME/ap-venv/bin:$PATH"
fi
python3 -c "import em, pymavlink, serial" >/dev/null 2>&1 ||
    fail "empy (module em), pymavlink and pyserial are still not importable by $(command -v python3)"

# Full (not shallow) submodules: a shallow fetch cannot always reach the exact
# commit a submodule is pinned to, and a release build is the wrong place to
# find that out.
say "checking out submodules"
git submodule update --init --recursive --jobs 4 >&2 || fail "submodule checkout failed"

# ---------------------------------------------------------------- build

HWDEF="$(mktemp -t oi-hwdef-XXXXXX.dat)"
trap 'rm -f "$HWDEF"' EXIT
printf 'define AP_CUSTOM_FIRMWARE_STRING "%s"\n' "$FWSTR" > "$HWDEF"

rm -rf "$OUT"
mkdir -p "$OUT"
MANIFEST="$OUT/build-manifest.txt"
{
    echo "Overhead Intelligence ArduPlane and AP_Periph firmware"
    echo "tag:              $TAG"
    echo "commit:           $head_commit"
    echo "upstream base:    $AP_BASE"
    echo "firmware string:  $FWSTR"
    echo "built:            $(date -u +%Y-%m-%dT%H:%MZ)"
    echo "toolchain:        arm-none-eabi-gcc $ARM_VER"
    echo
} > "$MANIFEST"

for BOARD in "${BOARDS[@]}"; do
    say "configuring $BOARD"
    ./waf configure --board "$BOARD" --extra-hwdef="$HWDEF" >&2 ||
        fail "waf configure failed for $BOARD"
    say "building $VEHICLE_TARGET for $BOARD"
    ./waf "$VEHICLE_TARGET" >&2 || fail "waf $VEHICLE_TARGET failed for $BOARD"

    bindir="build/$BOARD/bin"
    base="${VEHICLE_BIN}-$(asset_stem "$BOARD")-${TAG}"

    # The board id in the image is what a bootloader checks. An image carrying
    # the wrong one either cannot be loaded or loads on the wrong kind of board.
    [ -s "$bindir/${VEHICLE_BIN}.apj" ] ||
        fail "$bindir/${VEHICLE_BIN}.apj is missing or empty after a successful build"
    want_id="$(board_id_for "$BOARD")"
    got_id="$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["board_id"])' \
        "$bindir/${VEHICLE_BIN}.apj")" || fail "could not read board_id from the $BOARD image"
    [ "$got_id" = "$want_id" ] ||
        fail "the $BOARD image carries board id $got_id, expected $want_id"

    # The locked build ships as the .apj alone. An image with a bootloader,
    # written over DFU, would turn any board into a locked one without checking
    # what it is; the bootloader goes on separately, one identified board at a
    # time.
    if is_locked "$BOARD"; then
        files=("${VEHICLE_BIN}.apj:${base}.apj")
    else
        files=("${VEHICLE_BIN}.apj:${base}.apj" \
               "${VEHICLE_BIN}.bin:${base}.bin" \
               "${VEHICLE_BIN}_with_bl.hex:${base}_with_bl.hex")
    fi
    for src_dst in "${files[@]}"; do
        src="$bindir/${src_dst%%:*}"
        dst="$OUT/${src_dst##*:}"
        [ -s "$src" ] || fail "$src is missing or empty after a successful build"
        cp "$src" "$dst"
    done

    flash="$(wc -c < "$bindir/${VEHICLE_BIN}.bin" | tr -d ' ')"
    {
        echo "$BOARD"
        echo "  board id:               $got_id"
        echo "  flash (${VEHICLE_BIN}.bin):  $flash bytes"
        if is_locked "$BOARD"; then
            echo "  ${base}.apj            locked Remote ID build: loads only on a board"
            echo "                          that carries the ODID bootloader, and such a"
            echo "                          board accepts no other build"
            echo "  bootloader sha256:      $ODID_BL_SHA256"
            echo "                          ($ODID_BL at this commit)"
        else
            echo "  ${base}.apj            flash from a ground station"
            echo "  ${base}.bin            raw image"
            echo "  ${base}_with_bl.hex    image with bootloader, for a bare board over DFU"
        fi
        echo
    } >> "$MANIFEST"
    say "$BOARD built, board id $got_id, $flash bytes of flash"
done

PERIPH_LIST="$(mktemp -t oi-periph-XXXXXX.tsv)"
trap 'rm -f "$HWDEF" "$PERIPH_LIST"' EXIT
PERIPH_VER="$(sed -n 's/^#define THISFIRMWARE "AP_Periph \(.*\)"$/\1/p' Tools/AP_Periph/version.h)"
[ -n "$PERIPH_VER" ] || fail "could not read THISFIRMWARE from Tools/AP_Periph/version.h"

# The DroneCAN node images. No image with a bootloader: the board's bootloader
# (Tools/bootloaders/<board>_bl.hex) goes on once, over SWD, and the firmware is
# then loaded over CAN.
for BOARD in "${PERIPH_BOARDS[@]}"; do
    say "configuring $BOARD"
    PERIPH_HWDEF="$(mktemp -t oi-periph-hwdef-XXXXXX.dat)"
    periph_hwdef_for "$BOARD" > "$PERIPH_HWDEF"
    ./waf configure --board "$BOARD" --extra-hwdef="$PERIPH_HWDEF" >&2 || fail "waf configure failed for $BOARD"
    rm -f "$PERIPH_HWDEF"
    if [ "$BOARD" = "MatekL431-AUAV" ]; then
        grep -q '^#define HAL_AIRSPEED_TYPE_DEFAULT 17$' "build/$BOARD/hwdef.h" ||
            fail "$BOARD: the ARSPD_TYPE default 17 did not reach the board definition"
        grep -q '^#define AP_PERIPH_CAN_BAUDRATE_DEFAULT 500000$' "build/$BOARD/hwdef.h" ||
            fail "$BOARD: the CAN_BAUDRATE default 500000 did not reach the board definition"
    fi
    say "building AP_Periph for $BOARD"
    ./waf AP_Periph >&2 || fail "waf AP_Periph failed for $BOARD"

    bindir="build/$BOARD/bin"
    base="${PERIPH_ASSET}-${BOARD}-${TAG}"
    [ -s "$bindir/${PERIPH_BIN}.apj" ] ||
        fail "$bindir/${PERIPH_BIN}.apj is missing or empty after a successful build"
    want_id="$(board_id_for "$BOARD")"
    got_id="$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["board_id"])' \
        "$bindir/${PERIPH_BIN}.apj")" || fail "could not read board_id from the $BOARD image"
    [ "$got_id" = "$want_id" ] ||
        fail "the $BOARD image carries board id $got_id, expected $want_id"
    for ext in apj bin; do
        [ -s "$bindir/${PERIPH_BIN}.$ext" ] ||
            fail "$bindir/${PERIPH_BIN}.$ext is missing or empty after a successful build"
        cp "$bindir/${PERIPH_BIN}.$ext" "$OUT/${base}.$ext"
    done

    flash="$(wc -c < "$bindir/${PERIPH_BIN}.bin" | tr -d ' ')"
    printf '%s\t%s\n' "$BOARD" "${base}.bin" >> "$PERIPH_LIST"
    {
        echo "$BOARD (AP_Periph, DroneCAN node)"
        echo "  board id:               $got_id"
        echo "  flash (${PERIPH_BIN}.bin):   $flash bytes"
        echo "  ${base}.apj   flash over CAN from a ground station"
        echo "  ${base}.bin   raw image"
        echo "  bootloader:             Tools/bootloaders/${BOARD%%-*}_bl.hex (stock), SWD, first flash only"
        periph_hwdef_for "$BOARD" | sed 's/^/  hwdef added:            /'
        echo
    } >> "$MANIFEST"
    say "$BOARD built, board id $got_id, $flash bytes of flash"
done

python3 - "$PERIPH_LIST" "$OUT/periph-manifest.json" "$PERIPH_VER" "$head_commit" "$RELEASE_URL/$TAG" "$TAG" <<'PY' ||
import json, sys
rows, out, ver, sha, url, tag = sys.argv[1:7]
fw = []
for line in open(rows):
    board, name = line.rstrip("\n").split("\t")
    fw.append({
        "platform": board,
        "mav-type": "CAN_PERIPHERAL",
        "mav-firmware-version-type": "OFFICIAL",
        "mav-firmware-version": ver,
        "git-sha": sha,
        "format": "bin",
        "url": url + "/" + name,
        "oi-release": tag,
    })
json.dump({"format-version": "1.0.0", "firmware": fw}, open(out, "w"), indent=1)
PY
    fail "could not write periph-manifest.json"

# ---------------------------------------------------------------- output

cd "$OUT"

# The open image must list first among the .apj files that carry the board name
# (see asset_stem). GitHub sorts a release's files by name without regard to
# case, which is what sort -f does here.
open_apj="${VEHICLE_BIN}-$(asset_stem CubeOrangePlus)-${TAG}.apj"
first_apj="$(ls -1 -- *.apj | grep -i 'CubeOrangePlus' | LC_ALL=C sort -f | head -n 1)" || true
[ "$first_apj" = "$open_apj" ] ||
    fail "$first_apj would list before $open_apj, so a tool that takes the first match would offer it to an open board (see asset_stem)"

sha256sum ./*.apj ./*.bin ./*_with_bl.hex build-manifest.txt periph-manifest.json | sed 's| \./| |' > SHA256SUMS.txt

for f in *; do
    printf '%s\n' "$OUT/$f"
done
say "attaching $(ls -1 | wc -l | tr -d ' ') files"
