#!/usr/bin/env bash
# One-shot lab setup for the RX200 machine (Linux or WSL2). Safe to re-run.
# Usage: bash lab_setup.sh [workdir]   (default ~/autorob)
#        DRIVER_ONLY=1 bash lab_setup.sh   (lab PC: just this repo; runtimes + panel stay on your laptop)
set -u
DIR="${1:-$HOME/autorob}"
USER_GH=ArjunChavan2
REPOS="${DRIVER_ONLY:+Robot-Interfacing}"
[ -n "$REPOS" ] || REPOS="A-Star-Path-Planning Pendularm Forward-Kinematics Inverse-Kinematics Motion-Planning Robot-Interfacing"
ok()   { echo "  ok    $*"; }
warn() { echo "  WARN  $*"; }

OS="$(uname -s)"  # Linux/WSL2 is the tested path; macOS uses a port added to the driver and is untested on a real U2D2
mkdir -p "$DIR" && cd "$DIR" || exit 1

echo "1. Repos in $DIR"
for r in $REPOS; do
  if [ -d "$r/.git" ]; then git -C "$r" pull --ff-only -q && ok "$r updated" || warn "$r: pull failed (local changes?)"
  else git clone -q "https://github.com/$USER_GH/$r.git" && ok "$r cloned" || warn "$r: clone failed"; fi
done

echo "2. Tools"
for t in python3 make git; do command -v $t >/dev/null && ok "$t" || warn "$t missing: sudo apt install $t"; done

echo "3. Arm hardware"
if [ "$OS" = Darwin ]; then
  ls /dev/cu.usbserial-* >/dev/null 2>&1 && ok "serial: $(ls /dev/cu.usbserial-* | tr '\n' ' ')" \
    || warn "no /dev/cu.usbserial-*: plug in the U2D2 and the 12 V supply"
else
  ls /dev/ttyUSB* >/dev/null 2>&1 && ok "serial: $(ls /dev/ttyUSB* | tr '\n' ' ')" \
    || warn "no /dev/ttyUSB*: plug in the U2D2 and the 12 V supply (WSL2: usbipd attach it first)"
  id -nG | grep -qw dialout && ok "in dialout group" \
    || warn "not in dialout: sudo usermod -aG dialout \$USER, then log out and in (or: newgrp dialout)"
fi

echo "4. Safe checks (the arm does not move)"
if [ -d Robot-Interfacing/rx200_driver ]; then
  (cd Robot-Interfacing/rx200_driver && make test 2>&1 | tail -1)
  (cd Robot-Interfacing/rx200_driver && timeout 20 make scan 2>&1 | tail -8) || warn "scan failed or timed out"
fi
[ -n "${DRIVER_ONLY:-}" ] || (cd Robot-Interfacing && python3 -m unittest discover -s panel/tests 2>&1 | tail -1)

cat <<MSG

Done. Order for the lab (videos):
  1. Panel:  cd $DIR/Robot-Interfacing && python3 panel/server.py   -> http://127.0.0.1:8810
  2. Runtime for the project you are filming (second terminal), e.g. P3: cd $DIR/Forward-Kinematics && make arm
  3. Driver (one at a time, never teach+drive together):
       make dry-run   watch first, arm stays limp
       make drive     panel sliders / Reach / P2 relay move the arm
       make arm       P3 choreography closed loop (runtime: Forward-Kinematics 'make arm')
  4. In the panel tick Armed only after dry-run looks right. Hold stops motion; the 12 V switch is the real e-stop.
MSG
