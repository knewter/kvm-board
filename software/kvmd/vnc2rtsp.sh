#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via xvfb-run + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"

# Kill stale processes
pkill -f "Xvfb :99" 2>/dev/null
pkill -f "vncviewer.*ViewOnly" 2>/dev/null
sleep 0.5

# xvfb-run handles Xvfb lifecycle (SIGUSR1 signaling etc)
# It sets DISPLAY for child processes automatically
exec xvfb-run --server-num=99 \
  --server-args="-screen 0 1920x1080x24 -nolisten tcp" \
  bash -c '
    vncviewer -FullScreen -ViewOnly \
      -AlertOnFatalError=0 -ReconnectOnError=0 \
      "'"${VNC_HOST}"':'"$(( VNC_PORT - 5900 ))"'" 2>/dev/null &
    sleep 2
    ffmpeg -nostdin -loglevel error \
      -f x11grab -framerate 30 -video_size 1920x1080 -i "$DISPLAY" \
      -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
      -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
      -f mpegts pipe:1
  '
