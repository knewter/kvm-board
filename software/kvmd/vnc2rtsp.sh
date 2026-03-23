#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via Xvfb + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
# Automatically detects VNC resolution and restarts on change.
set -euo pipefail

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
DISPLAY_NUM="${XVFB_DISPLAY:-99}"

XVFB_PID="" VNC_PID="" FFMPEG_PID=""

cleanup() {
  [ -n "$FFMPEG_PID" ] && kill "$FFMPEG_PID" 2>/dev/null
  [ -n "$VNC_PID" ] && kill "$VNC_PID" 2>/dev/null
  [ -n "$XVFB_PID" ] && kill "$XVFB_PID" 2>/dev/null
  exit
}
trap cleanup EXIT INT TERM

# Get VNC resolution via vncviewer's output
get_vnc_res() {
  # Connect briefly to get the desktop size
  timeout 3 vncviewer -ViewOnly -AlertOnFatalError=0 "${VNC_HOST}:$(( VNC_PORT - 5900 ))" 2>&1 | \
    grep -oP 'Desktop size is \K\d+x\d+' || echo "1024x768"
}

LAST_RES=""

while true; do
  RES=$(get_vnc_res)
  WIDTH="${RES%x*}"
  HEIGHT="${RES#*x}"

  if [ "$RES" = "$LAST_RES" ] && [ -n "$FFMPEG_PID" ] && kill -0 "$FFMPEG_PID" 2>/dev/null; then
    sleep 2
    continue
  fi

  echo "VNC resolution: ${RES} (was: ${LAST_RES:-none})" >&2

  # Kill old pipeline
  [ -n "$FFMPEG_PID" ] && kill "$FFMPEG_PID" 2>/dev/null; FFMPEG_PID=""
  [ -n "$VNC_PID" ] && kill "$VNC_PID" 2>/dev/null; VNC_PID=""
  [ -n "$XVFB_PID" ] && kill "$XVFB_PID" 2>/dev/null; XVFB_PID=""
  sleep 1

  # Start Xvfb at the detected resolution
  Xvfb ":${DISPLAY_NUM}" -screen 0 "${WIDTH}x${HEIGHT}x24" -nolisten tcp &
  XVFB_PID=$!
  sleep 1

  # Connect VNC viewer
  DISPLAY=":${DISPLAY_NUM}" vncviewer -FullScreen -ViewOnly \
    -AlertOnFatalError=0 -ReconnectOnError=0 \
    "${VNC_HOST}:$(( VNC_PORT - 5900 ))" &
  VNC_PID=$!
  sleep 2

  # Capture and encode
  ffmpeg -nostdin \
    -f x11grab -framerate 30 -video_size "${WIDTH}x${HEIGHT}" -i ":${DISPLAY_NUM}" \
    -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
    -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
    -f mpegts - &
  FFMPEG_PID=$!

  LAST_RES="$RES"

  # Poll for resolution changes
  while kill -0 "$FFMPEG_PID" 2>/dev/null; do
    sleep 3
    NEW_RES=$(get_vnc_res)
    if [ "$NEW_RES" != "$RES" ]; then
      echo "Resolution changed: ${RES} -> ${NEW_RES}, restarting pipeline" >&2
      break
    fi
  done
done
