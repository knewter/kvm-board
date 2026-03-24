#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via Xvfb + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
set -euo pipefail

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
DISPLAY_NUM="${XVFB_DISPLAY:-99}"
export DISPLAY=":${DISPLAY_NUM}"

cleanup() {
  jobs -p | xargs -r kill 2>/dev/null
  exit
}
trap cleanup EXIT INT TERM

# Kill any stale Xvfb on this display
pkill -f "Xvfb :${DISPLAY_NUM}" 2>/dev/null
sleep 0.5

# Start virtual X display
Xvfb ":${DISPLAY_NUM}" -screen 0 1920x1080x24 -nolisten tcp 2>/dev/null &

# Wait for Xvfb to be ready
for i in $(seq 1 10); do
  xdpyinfo -display ":${DISPLAY_NUM}" >/dev/null 2>&1 && break
  sleep 0.5
done

# Connect VNC viewer inside Xvfb
vncviewer -FullScreen -ViewOnly \
  -AlertOnFatalError=0 -ReconnectOnError=0 \
  "${VNC_HOST}:$(( VNC_PORT - 5900 ))" 2>/dev/null &
sleep 2

# Capture Xvfb and encode to H.264, output to stdout
ffmpeg -nostdin -loglevel error \
  -f x11grab -framerate 30 -video_size 1920x1080 -i ":${DISPLAY_NUM}" \
  -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
  -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
  -f mpegts pipe:1
