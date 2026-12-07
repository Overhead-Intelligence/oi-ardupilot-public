#!/bin/bash
# build-odid-dev.sh - build the CubeOrangePlus-ODID-DEV image of this branch.
#
# This file exists only on the odid-unlocked branch (see README.md, "This
# branch: Remote ID development build"). It builds ArduPlane for the ordinary
# CubeOrangePlus board with Remote ID compiled in and nothing locked: the
# stock board id, the stock bootloader, every DID_ parameter writable.
#
# It is NOT a release build and its output is NOT for normal flight. The
# release builds are made by scripts/release-assets.sh on a version branch.
#
#   cwd      anywhere; the script works from the repository root
#   host     a clean GitHub-hosted ubuntu-24.04 runner, or a Linux machine that
#            already has the Arm toolchain and waf's Python packages
#   stdout   one path per line of a file to keep, nothing else
#   stderr   progress
#
# NOTE: ArduPilot's .gitignore ignores /scripts/, so adding this file again
# after a removal needs `git add -f`.

set -euo pipefail

BOARD="CubeOrangePlus"
BOARD_ID=1063
NAME="CubeOrangePlus-ODID-DEV"
VEHICLE_TARGET="plane"
VEHICLE_BIN="arduplane"

# The Arm toolchain ArduPilot pins
# (Tools/environment_install/install-prereqs-ubuntu.sh).
ARM_ROOT="gcc-arm-none-eabi-10-2020-q4-major"
ARM_TARBALL="${ARM_ROOT}-x86_64-linux.tar.bz2"
ARM_URL="https://firmware.ardupilot.org/Tools/STM32-tools/${ARM_TARBALL}"

say()  { echo "build-odid-dev.sh: $*" >&2; }
fail() { echo "build-odid-dev.sh: ERROR: $*" >&2; exit 1; }

cd "$(dirname "$0")/.."
REPO_ROOT="$PWD"
OUT="$REPO_ROOT/odid-dev-build"

# ---------------------------------------------------------------- checks

[ -f VERSION ] || fail "no VERSION file at the repository root"
VER="$(tr -d ' \t\r\n' < VERSION)"
[[ "$VER" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || fail "VERSION is '$VER', expected X.Y.Z"

head_commit="$(git rev-parse HEAD)"
SHORT="${head_commit:0:8}"
AP_BASE="$(sed -n 's/^#define THISFIRMWARE "\(.*\)"$/\1/p' ArduPlane/version.h)"
[ -n "$AP_BASE" ] || fail "could not read THISFIRMWARE from ArduPlane/version.h"

# The string a ground station shows in its banner and that the dataflash log
# records, so a board running this build is never taken for a release.
FWSTR="OI-${VER}-ODID-DEV"
say "building $FWSTR on $AP_BASE at $SHORT"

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

# The empy distribution's module is called "em" (see scripts/release-assets.sh).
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

say "checking out submodules"
git submodule update --init --recursive --jobs 4 >&2 || fail "submodule checkout failed"

# ---------------------------------------------------------------- build

# Remote ID is a compile-time switch, off in the ordinary build. Turning it on
# here, on the ordinary board, is the whole difference from the open release
# build: no ODID board id, no read-only parameters.
HWDEF="$(mktemp -t oi-hwdef-XXXXXX.dat)"
trap 'rm -f "$HWDEF"' EXIT
{
    printf 'define AP_CUSTOM_FIRMWARE_STRING "%s"\n' "$FWSTR"
    printf 'define AP_OPENDRONEID_ENABLED 1\n'
} > "$HWDEF"

say "configuring $BOARD"
./waf configure --board "$BOARD" --extra-hwdef="$HWDEF" >&2 || fail "waf configure failed"
say "building $VEHICLE_TARGET"
./waf "$VEHICLE_TARGET" >&2 || fail "waf $VEHICLE_TARGET failed"

bindir="build/$BOARD/bin"
apj="$bindir/${VEHICLE_BIN}.apj"
bin="$bindir/${VEHICLE_BIN}.bin"
[ -s "$apj" ] || fail "$apj is missing or empty after a successful build"
[ -s "$bin" ] || fail "$bin is missing or empty after a successful build"

# It must still be an image for the open board...
got_id="$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["board_id"])' "$apj")" ||
    fail "could not read board_id from $apj"
[ "$got_id" = "$BOARD_ID" ] || fail "the image carries board id $got_id, expected $BOARD_ID"

# ...and Remote ID must really be in it: a build that silently dropped the
# define would look the same from outside.
grep -a -q "ODID: lost transmitter" "$bin" ||
    fail "the image has no Remote ID code in it (AP_OPENDRONEID_ENABLED did not take effect)"
grep -a -q "$FWSTR" "$bin" || fail "the image does not carry the firmware string $FWSTR"

# ---------------------------------------------------------------- output

rm -rf "$OUT"
mkdir -p "$OUT"
base="${VEHICLE_BIN}-${NAME}-v${VER}-${SHORT}"
cp "$apj" "$OUT/${base}.apj"

flash="$(wc -c < "$bin" | tr -d ' ')"
cat > "$OUT/NOT-FOR-FLIGHT.txt" <<EOF
Overhead Intelligence ArduPlane firmware: Remote ID DEVELOPMENT build

${base}.apj

FOR DEVELOPMENT AND BENCH TESTING ONLY. NOT A RELEASE. NOT FOR NORMAL FLIGHT.

Remote ID is compiled in but nothing is locked: it can be switched off, and any
other firmware can be loaded over this one. An aircraft that has to comply with
Remote ID rules flies the locked release build (CubeOrangePlus-ODID-L), not this.

built from:       branch odid-unlocked, commit $head_commit
release it tracks: v$VER
upstream base:    $AP_BASE
firmware string:  $FWSTR
board:            $BOARD (board id $got_id, stock bootloader)
flash:            $flash bytes
built:            $(date -u +%Y-%m-%dT%H:%MZ)
toolchain:        arm-none-eabi-gcc $ARM_VER
EOF

cd "$OUT"
sha256sum "./${base}.apj" NOT-FOR-FLIGHT.txt | sed 's| \./| |' > SHA256SUMS.txt

for f in *; do
    printf '%s\n' "$OUT/$f"
done
say "$FWSTR built, $flash bytes of flash"
