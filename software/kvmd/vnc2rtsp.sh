#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via Xvfb + vncviewer + x11grab.
# Outputs raw H.264 to stdout for go2rtc exec source.
set -euo pipefail

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
DISPLAY_NUM="${XVFB_DISPLAY:-99}"
XVFB_RES="${XVFB_RES:-1024x768x24}"

cleanup() {
  kill $XVFB_PID $VNC_PID 2>/dev/null
  exit
}
trap cleanup EXIT INT TERM

# Start virtual X display
Xvfb ":${DISPLAY_NUM}" -screen 0 "${XVFB_RES}" -nolisten tcp &
XVFB_PID=$!
sleep 1

# Connect VNC viewer to QEMU (fullscreen in Xvfb, no GUI dialogs)
DISPLAY=":${DISPLAY_NUM}" vncviewer -FullScreen -ViewOnly -AlertOnFatalError=0 -ReconnectOnError=0 "${VNC_HOST}:$(( VNC_PORT - 5900 ))" &
VNC_PID=$!
sleep 2

# Capture X display and encode to H.264, output raw MPEGTS to stdout
exec ffmpeg -nostdin \
  -f x11grab -framerate 30 -video_size "${XVFB_RES%x*}" -i ":${DISPLAY_NUM}" \
  -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
  -g 30 -b:v 2M -maxrate 3M -bufsize 1M \
  -f mpegts -
