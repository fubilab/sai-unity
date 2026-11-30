#!/bin/bash
# Full-screen flat color on the ARML projector, for hand tracking tests under projection.
# Usage: projector_bg.sh black|white|gray|red|green|blue|skin|off [output]
# The window goes full screen on the xrandr output (default: the 1280x800 one, i.e. the projector), so it works with
# extended and mirrored displays. Needs the desktop session of the user on :0.
color=${1:?color}; output=${2:-}
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}
pidfile=/tmp/projector_bg.pid
[ -s $pidfile ] && kill "$(cat $pidfile)" 2>/dev/null; rm -f $pidfile
[ "$color" = off ] && exit 0
case $color in
  black) rgb="0 0 0";; white) rgb="1 1 1";; gray) rgb="0.5 0.5 0.5";;
  red) rgb="1 0 0";; green) rgb="0 1 0";; blue) rgb="0 0 1";; skin) rgb="0.88 0.67 0.55";;
  *) echo "unknown color $color"; exit 1;;
esac
[ -z "$output" ] && output=$(xrandr | awk '/ connected/ && /1280x800\+/ {print $1; exit}')
geometry=$(xrandr | awk -v o="$output" '$1 == o { for (i = 1; i <= NF; i++) if ($i ~ /^[0-9]+x[0-9]+\+[0-9]+\+[0-9]+$/) print $i }')
[ -z "$geometry" ] && { echo "output $output not found"; exit 1; }
setsid nohup python3 - "$geometry" $rgb projector_bg_window > /dev/null 2>&1 < /dev/null <<'EOF' &
import re, sys
import gi
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk, Gdk
w, h, x, y = map(int, re.match(r"(\d+)x(\d+)\+(\d+)\+(\d+)", sys.argv[1]).groups())
r, g, b = map(float, sys.argv[2:5])
win = Gtk.Window(title="projector_bg_window")
win.set_decorated(False)
win.override_background_color(Gtk.StateFlags.NORMAL, Gdk.RGBA(r, g, b, 1))
win.move(x, y)
win.resize(w, h)
win.show_all()
win.fullscreen()
win.get_window().set_cursor(Gdk.Cursor.new_from_name(win.get_display(), "none"))
win.connect("destroy", Gtk.main_quit)
Gtk.main()
EOF
echo $! > $pidfile
