#!/bin/bash
#
# Put the GPU userland on an already-written iOS root.
#
#   userland/install-gpu.sh [ROOT] [ARTIFACT_DIR ...]
#
# ROOT defaults to /media/$USER/iOSRoot, the mounted HFS+ volume the phone boots
# from. The artifact directories are the unpacked `mesa-ios` and `userland-gpu`
# CI artifacts; any directory given is searched for the files below, so passing
# both at once is fine.
#
# What this does, and why each piece is needed:
#
#   /redwood/lib/libOSMesa.8.dylib    Mesa, built with softpipe and panfrost
#   /redwood/lib/libredwood-gl.dylib  the EAGL shim (userland/src/eagl.c) that
#                                     replaces EAGLContext's methods
#   /usr/local/lib/libbbload.dylib    inserted into backboardd; loads OpenGLES
#                                     first, then libredwood-gl
#   /usr/libexec/bbwrap               the stand-in that does the insertion
#   /usr/libexec/backboardd.real      the real backboardd, moved aside
#   /usr/local/etc/bbwrap.conf        what bbwrap inserts
#   the launchd plist for backboardd  Program -> /usr/libexec/bbwrap
#
# After this, boot with `rosemarygpu=5` in the shim's cmdline: that is the mode
# where rosemary_mali.c keeps the powered GPU, publishes the RedwoodMali
# service, and answers the panfrost requests the DRM layer sends.
#
set -euo pipefail

ROOT=${1:-/media/$USER/iOSRoot}
[[ $# -ge 1 ]] && shift
ARTS=("$@")
[[ ${#ARTS[@]} -gt 0 ]] || ARTS=("$HOME/Downloads")

if [[ ! -d $ROOT/System/Library/LaunchDaemons ]]; then
	echo "not an iOS root: $ROOT" >&2
	exit 1
fi

find_in() {          # find_in NAME [NAME ...]
	local n
	for n in "$@"; do
		local hit
		hit=$(find "${ARTS[@]}" -maxdepth 3 -name "$n" -type f 2>/dev/null | head -1)
		if [[ -n $hit ]]; then
			echo "$hit"
			return 0
		fi
	done
	return 1
}

install_one() {      # install_one SRC DESTDIR [MODE]
	local src=$1 dest=$2 mode=${3:-0755}

	mkdir -p "$dest"
	cp -f "$src" "$dest/"
	chmod "$mode" "$dest/$(basename "$src")"
	echo "  $(basename "$src") -> $dest"
}

echo "root:      $ROOT"
echo "artifacts: ${ARTS[*]}"

echo "== libraries =="
GL=$(find_in libredwood-gl.dylib) || { echo "no libredwood-gl.dylib in the artifacts" >&2; exit 1; }
OSMESA=$(find_in libOSMesa.8.dylib libOSMesa.dylib) || { echo "no libOSMesa in the artifacts" >&2; exit 1; }
BBLOAD=$(find_in libbbload.dylib) || { echo "no libbbload.dylib in the artifacts" >&2; exit 1; }
BBWRAP=$(find_in bbwrap) || { echo "no bbwrap in the artifacts" >&2; exit 1; }
install_one "$OSMESA" "$ROOT/redwood/lib" 0755
install_one "$GL"     "$ROOT/redwood/lib" 0755
install_one "$BBLOAD" "$ROOT/usr/local/lib" 0755
install_one "$BBWRAP" "$ROOT/usr/libexec" 0755

echo "== backboardd =="
if [[ ! -f $ROOT/usr/libexec/backboardd.real ]]; then
	cp -f "$ROOT/usr/libexec/backboardd" "$ROOT/usr/libexec/backboardd.real"
	echo "  backboardd -> backboardd.real"
else
	echo "  backboardd.real already in place (kept)"
fi

mkdir -p "$ROOT/usr/local/etc"
printf '%s\n' '/usr/local/lib/libbbload.dylib' > "$ROOT/usr/local/etc/bbwrap.conf"
echo "  bbwrap.conf: /usr/local/lib/libbbload.dylib"

echo "== launchd plist =="
python3 - "$ROOT/System/Library/LaunchDaemons/com.apple.backboardd.plist" <<'PY'
import plistlib, sys

path = sys.argv[1]
with open(path, 'rb') as f:
    d = plistlib.load(f)
old = d.get('Program')
d['Program'] = '/usr/libexec/bbwrap'
if d.get('ProgramArguments'):
    args = list(d['ProgramArguments'])
    if args:
        args[0] = '/usr/libexec/bbwrap'
    d['ProgramArguments'] = args
with open(path, 'wb') as f:
    plistlib.dump(d, f, fmt=plistlib.FMT_BINARY)
print('  Program: %s -> /usr/libexec/bbwrap' % old)
PY

echo "== done =="
cat <<'EOT'

Boot with the GPU kept on: add `rosemarygpu=5` to the shim's cmdline (the
command used to build the image with tools/mkpayload.py).

After the boot, these say how far it got:

    /var/tmp/bbwrap.log      whether bbwrap was started and what it inserted
    /var/tmp/bbload.log      whether libredwood-gl was loaded into backboardd
    /var/tmp/redwood-gl.log  the EAGL shim's own lines ("redwood-gl: ...")
    sysctl kern.rosemary.mali          1 ready, 2 tables, 3 a job ran, 4 after reset
    sysctl kern.rosemary.mali_jobs     jobs finished / failed
    tools/sweet-log-pull.sh            the kernel log, which has the GPU probe

If the UI comes up drawn by the GPU, the frame counters in the kernel log
(`SWEET FB: frames ... presents=`) stop tracking the CPU copy and follow the
compositor's swaps.
EOT