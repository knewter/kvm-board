#!/usr/bin/env bash
# Pipe QEMU's VNC display into FFmpeg via xvfb-run + vncviewer + x11grab.
# Outputs H.264 MPEGTS to stdout for go2rtc exec source.
# Uses FullScreen vncviewer in a perfectly-sized Xvfb to avoid centering offset.

VNC_HOST="${VNC_HOST:-127.0.0.1}"
VNC_PORT="${VNC_PORT:-5900}"
VNC_DISPLAY=$(( VNC_PORT - 5900 ))

# Kill stale processes
pkill -f "Xvfb :99" 2>/dev/null
pkill -f "vncviewer.*ViewOnly" 2>/dev/null
sleep 1

# Detect VNC resolution via RFB protocol (no existing client blocking)
RES=$(python3 -c "
import socket, struct, time
try:
    s = socket.create_connection(('${VNC_HOST}', ${VNC_PORT}), timeout=5)
    s.settimeout(3)
    s.recv(12)
    s.sendall(b'RFB 003.008\n')
    time.sleep(0.1)
    n = s.recv(1)[0]
    s.recv(n)
    s.sendall(b'\x01')
    time.sleep(0.1)
    s.recv(4)
    s.sendall(b'\x01')
    time.sleep(1)
    init = s.recv(256)
    if len(init) >= 4:
        w, h = struct.unpack('>HH', init[:4])
        print(f'{w}x{h}')
    s.close()
except:
    pass
" 2>/dev/null)

if [ -z "$RES" ]; then
    RES="1024x768"
    echo "VNC resolution detection failed, using $RES" >&2
else
    echo "VNC resolution: $RES" >&2
fi

WIDTH="${RES%x*}"
HEIGHT="${RES#*x}"

# Xvfb matches VNC exactly — no centering offset, no black bars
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
