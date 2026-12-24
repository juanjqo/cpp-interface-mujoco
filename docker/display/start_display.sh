#!/bin/bash
# Starts the X server :1 (with its VNC server), a window manager, and noVNC on port 6080. If one of them stops, the
# container stops.
set -e

# Left by a container that did not stop cleanly
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1

# -ac: the demo connects from another container, through the socket in /tmp/.X11-unix (there is no TCP port).
# The VNC server has no password, so it only listens inside this container: noVNC is the way in.
Xvnc :1 -geometry "${DISPLAY_SIZE:-1920x1200}" -depth 24 -ac -nolisten tcp \
    -SecurityTypes None -localhost -rfbport 5900 -AlwaysShared &

for _ in $(seq 100); do
    [ -S /tmp/.X11-unix/X1 ] && break
    sleep 0.1
done

DISPLAY=:1 openbox &
websockify --web /usr/share/novnc 6080 localhost:5900 &

trap 'kill $(jobs -p) 2>/dev/null; exit 0' TERM INT
wait -n
