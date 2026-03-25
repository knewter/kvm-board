#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via xvfb-run + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
# Uses a large Xvfb but crops FFmpeg capture to the VNC window size.

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
VNC_DISPLAY=$(( VNC_PORT - 5900 ))

# Kill stale processes
pkill -f "Xvfb :99" 2>/dev/null
pkill -f "vncviewer.*ViewOnly" 2>/dev/null
sleep 0.5

# Use a large Xvfb — vncviewer will size its window to match VNC content
exec xvfb-run --server-num=99 \
  --server-args="-screen 0 1920x1080x24 -nolisten tcp" \
  bash -c '
    # Start vncviewer WITHOUT -FullScreen — window matches VNC resolution
    vncviewer -ViewOnly -geometry +0+0 \
      -AlertOnFatalError=0 -ReconnectOnError=0 \
      "'"${VNC_HOST}"':'"${VNC_DISPLAY}"'" 2>/dev/null &
    VNC_PID=$!
    sleep 3

    # Detect the VNC viewer window size using xdotool
    WIN_ID=$(xdotool search --name "TigerVNC" 2>/dev/null | head -1)
    if [ -n "$WIN_ID" ]; then
      eval $(xdotool getwindowgeometry --shell "$WIN_ID" 2>/dev/null)
      W=${WIDTH:-1024}
      H=${HEIGHT:-768}
    else
      # Fallback: query VNC resolution from xrandr or use default
      W=1024
      H=768
    fi
    echo "Capturing ${W}x${H} from VNC viewer window" >&2

    ffmpeg -nostdin -loglevel error \
      -f x11grab -framerate 30 -video_size "${W}x${H}" -i "$DISPLAY+0,0" \
      -c:v libx264 -preset ultrafast -tune zerolatency -pix_fmt yuv420p \
      -g 30 -b:v 3M -maxrate 4M -bufsize 2M \
      -f mpegts pipe:1
  '
