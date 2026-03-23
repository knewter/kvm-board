#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via Xvfb + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
set -euo pipefail

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
DISPLAY_NUM="${XVFB_DISPLAY:-99}"
export DISPLAY=":${DISPLAY_NUM}"

XVFB_PID="" VNC_PID=""

cleanup() {
  [ -n "$VNC_PID" ] && kill "$VNC_PID" 2>/dev/null
  [ -n "$XVFB_PID" ] && kill "$XVFB_PID" 2>/dev/null
  exit
}
trap cleanup EXIT INT TERM

# Start virtual X display
Xvfb ":${DISPLAY_NUM}" -screen 0 1920x1080x24 -nolisten tcp 2>/dev/null &
XVFB_PID=$!
sleep 1

# Connect VNC viewer headlessly inside Xvfb
vncviewer -FullScreen -ViewOnly \
  -AlertOnFatalError=0 -ReconnectOnError=0 \
  "${VNC_HOST}:$(( VNC_PORT - 5900 ))" 2>/dev/null &
VNC_PID=$!
sleep 2

# Capture the Xvfb display and encode to H.264
# Use 1920x1080 to match Xvfb — vncviewer will center/scale the VNC content
exec ffmpeg -nostdin -loglevel error \
  -f x11grab -framerate 30 -video_size 1920x1080 -i ":${DISPLAY_NUM}" \
  -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
  -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
  -f mpegts pipe:1
