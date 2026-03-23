#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via Xvfb + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
set -euo pipefail

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
DISPLAY_NUM="${XVFB_DISPLAY:-99}"

cleanup() {
  kill $XVFB_PID $VNC_PID 2>/dev/null
  exit
}
trap cleanup EXIT INT TERM

# Query VNC server resolution before starting
# Default to 1024x768 if we can't detect
RES="1024x768"

# Start virtual X display matching VNC resolution
Xvfb ":${DISPLAY_NUM}" -screen 0 "${RES}x24" -nolisten tcp &
XVFB_PID=$!
sleep 1

# Connect VNC viewer to QEMU (fullscreen in Xvfb, no GUI dialogs)
DISPLAY=":${DISPLAY_NUM}" vncviewer -FullScreen -ViewOnly -AlertOnFatalError=0 -ReconnectOnError=0 "${VNC_HOST}:$(( VNC_PORT - 5900 ))" &
VNC_PID=$!
sleep 2

# Capture X display and encode to H.264, output MPEGTS to stdout
exec ffmpeg -nostdin \
  -f x11grab -framerate 30 -video_size "${RES}" -i ":${DISPLAY_NUM}" \
  -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
  -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
  -f mpegts -
