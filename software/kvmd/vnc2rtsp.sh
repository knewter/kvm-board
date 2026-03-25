#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via xvfb-run + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
# Detects VNC resolution and sizes Xvfb to match — no wasted black space.

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
VNC_DISPLAY=$(( VNC_PORT - 5900 ))

# Kill stale processes
pkill -f "Xvfb :99" 2>/dev/null
pkill -f "vncviewer.*ViewOnly" 2>/dev/null
sleep 0.5

# Detect VNC resolution by briefly connecting
RES=$(timeout 3 vncviewer -ViewOnly -AlertOnFatalError=0 "${VNC_HOST}:${VNC_DISPLAY}" 2>&1 | grep -oP 'Desktop size is \K\d+x\d+' || echo "")
if [ -z "$RES" ]; then
    RES="1024x768"
    echo "Could not detect VNC resolution, defaulting to $RES" >&2
else
    echo "Detected VNC resolution: $RES" >&2
fi

WIDTH="${RES%x*}"
HEIGHT="${RES#*x}"

exec xvfb-run --server-num=99 \
  --server-args="-screen 0 ${WIDTH}x${HEIGHT}x24 -nolisten tcp" \
  bash -c '
    vncviewer -FullScreen -ViewOnly \
      -AlertOnFatalError=0 -ReconnectOnError=0 \
      "'"${VNC_HOST}"':'"${VNC_DISPLAY}"'" 2>/dev/null &
    sleep 2
    ffmpeg -nostdin -loglevel error \
      -f x11grab -framerate 30 -video_size '"${WIDTH}x${HEIGHT}"' -i "$DISPLAY" \
      -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
      -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
      -f mpegts pipe:1
  '
