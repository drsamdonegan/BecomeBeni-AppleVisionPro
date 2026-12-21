#!/bin/zsh
# BecomeBeni: the one window. Return starts FPV (open BecomeBeni on the Vision Pro; it finds this Mac
# by itself). PRACTICE, STAND, SIT, CALIBRATE; QUIT closes. The Mac stays awake while it is open.
set -u
umask 077
cd "$(dirname "$0")"
if [[ ! -x bridge/.venv/bin/python ]]; then
  print "Install the paired bridge first. See README.md."
  exit 1
fi
# One benibridge program at a time: Beni takes one owner session.
others=$(ps -axo pid=,etime=,command= | grep -E "[b]enibridge" | grep -v "$$")
if [[ -n "$others" ]]; then
  print "Another Beni program is running. Close it first, then open BecomeBeni again:"
  print -- "$others" | while read -r pid etime rest; do
    name=$(print -- "$rest" | grep -oE "benibridge[.a-z_]*" | head -1)
    print "  $name  (pid $pid, running $etime)"
  done
  exit 1
fi
cd bridge
folder=".build/pitch-reports"
mkdir -p "$folder"
exec caffeinate -dims .venv/bin/python -u -m benibridge.standing_console "$folder" --fpv
