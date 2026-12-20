#!/usr/bin/env bash
# Pull 64-bit Raspberry Pi OS headers and libraries into a host sysroot.
# Run this on WSL or Linux, from any directory. Repeat it after you install or
# remove libraries on the Pi.
set -euo pipefail

SYSROOT="${SYSROOT:-$HOME/rpi-sysroot}"

if [[ -z "${PI:-}" ]]; then
  echo "Set PI to the board login, for example:" >&2
  echo "  PI=pi@<PI_HOST> $0" >&2
  exit 1
fi

mkdir -p "$SYSROOT/usr/include" "$SYSROOT/usr/lib" "$SYSROOT/usr/share/pkgconfig"

# One SSH login for the whole script. sudo on the Pi asks for a password, and
# rsync cannot carry that prompt, so root-only files are skipped (exit 23).
CTRL=/tmp/rpi-sysroot-ssh-$$
mkdir -p "$CTRL"
chmod 700 "$CTRL"
cleanup() {
  ssh -o ControlPath="$CTRL/cm" -O exit "$PI" 2>/dev/null || true
  rm -rf "$CTRL"
}
trap cleanup EXIT
SSH_OPTS="-o ControlMaster=auto -o ControlPersist=120 -o ControlPath=$CTRL/cm"

echo "Connecting to $PI"
ssh $SSH_OPTS -fN "$PI"

echo "Installing rsync on $PI if it is missing"
ssh $SSH_OPTS -t "$PI" 'command -v rsync >/dev/null || { sudo apt update && sudo apt install -y rsync; }'

# --no-owner/--no-group skips chown on the PC, which a normal user cannot do.
# Exit 23 means a few root-only files were skipped. Linking does not need them,
# and the symlink repair below still runs.
sync_tree() {
  local status=0
  rsync -aHvz --delete --no-owner --no-group \
    -e "ssh $SSH_OPTS" \
    "$@" || status=$?
  if [[ $status -eq 23 ]]; then
    echo "rsync skipped some files; continuing with the rest of the tree" >&2
  elif [[ $status -ne 0 ]]; then
    exit "$status"
  fi
}

# Current 64-bit Raspberry Pi OS merges /lib into /usr/lib. A real /lib
# directory means an older image, and those files have to be copied too.
lib_link=$(ssh $SSH_OPTS "$PI" 'if [ -L /lib ]; then printf "LINK:%s\n" "$(readlink /lib)"; else printf "LINK:NONE\n"; fi' | sed -n 's/^LINK://p')
echo "/lib on the Pi: ${lib_link}"

sync_tree "$PI:/usr/include/" "$SYSROOT/usr/include/"

sync_tree --exclude='firmware/' --exclude='modules/' --exclude='cups/backend/' \
  "$PI:/usr/lib/" "$SYSROOT/usr/lib/"

sync_tree "$PI:/usr/share/pkgconfig/" "$SYSROOT/usr/share/pkgconfig/"

if [[ "$lib_link" == "NONE" ]]; then
  if [[ -L "$SYSROOT/lib" ]]; then
    rm "$SYSROOT/lib"
  fi
  mkdir -p "$SYSROOT/lib"
  sync_tree --exclude='firmware/' --exclude='modules/' \
    "$PI:/lib/" "$SYSROOT/lib/"
else
  # ln into an existing directory would create the link inside it.
  if [[ -e "$SYSROOT/lib" && ! -L "$SYSROOT/lib" ]]; then
    rm -rf "$SYSROOT/lib"
  fi
  ln -sfn usr/lib "$SYSROOT/lib"
fi

# Absolute symlinks still point at the Pi's root. Point them into the sysroot.
python3 - "$SYSROOT" <<'PY'
import os, sys
top = os.path.abspath(sys.argv[1])
for dirpath, dirnames, filenames in os.walk(top):
    for name in dirnames + filenames:
        path = os.path.join(dirpath, name)
        if not os.path.islink(path):
            continue
        target = os.readlink(path)
        if not target.startswith("/") or target.startswith(top):
            continue
        os.unlink(path)
        os.symlink(os.path.relpath(top + target, dirpath), path)
PY

echo "Sysroot is $SYSROOT"
cat <<EOF

Compile against it with:

  export PKG_CONFIG_SYSROOT_DIR="$SYSROOT"
  export PKG_CONFIG_LIBDIR="$SYSROOT/usr/lib/aarch64-linux-gnu/pkgconfig:$SYSROOT/usr/share/pkgconfig"
  unset PKG_CONFIG_PATH
  aarch64-linux-gnu-g++ --sysroot="$SYSROOT" -mcpu=cortex-a53 hello.cpp -o hello
EOF
