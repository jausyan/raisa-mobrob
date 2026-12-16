#!/bin/bash
# ROBOT: stream the camera as RTP/JPEG over UDP with GStreamer.        (view it with script/gst_host.sh)
#   ./start_gst.sh [--host IP] [--port 5600] [--source auto|vision|v4l2] [--fg] | --stop | --status
# --host   receiver address (default: the machine you SSHed in from, else required). A multicast address (239.x.x.x) also works.
# --source vision : re-use raisa-vision's MJPEG (http://127.0.0.1:8090/mjpeg). The C922 is owned by raisa-vision, so a second
#                   program cannot open /dev/video0 while that service runs; this is the default (auto) while it is up.
#          v4l2   : open the camera directly (only works when raisa-vision is stopped). 1280x720 MJPEG @30, no re-encode.
# Rate control: the robot has no H.264 encoder (no x264/vaapi, no sudo), and JPEG has no bitrate knob, so the rate is set
# by size / fps / quality. Without these options the camera JPEG is forwarded untouched (~4 Mbit/s at 960x540).
#   --profile P     lowlat (640x360 @15 q50) | balanced (800x450 @20 q60) | full (no re-encode, default)
#   --width W --height H --fps N --quality Q (1-100)   explicit values, override the profile
#   --mtu N         RTP payload size (default 1400, fits Ethernet/Wi-Fi without IP fragmentation)
source "$(dirname "$0")/env.sh"
PORT=5600; SRC=auto; FG=0; PROF=full; W=""; H=""; FPS=""; Q=""; MTU=1400; HOST="${SSH_CLIENT%% *}"
VISION_URL=${VISION_URL:-http://127.0.0.1:8090/mjpeg}
CAM=${CAM:-/dev/v4l/by-id/usb-046d_C922_Pro_Stream_Webcam_3BD7DCCF-video-index0}
while [ $# -gt 0 ]; do case $1 in
  --profile) PROF=$2; shift 2;; --width) W=$2; shift 2;; --height) H=$2; shift 2;; --fps) FPS=$2; shift 2;; --quality) Q=$2; shift 2;; --mtu) MTU=$2; shift 2;;
  --host) HOST=$2; shift 2;; --port) PORT=$2; shift 2;; --source) SRC=$2; shift 2;; --fg) FG=1; shift;;
  --stop) alive gst && kill "$(cat $RUN/gst.pid)" && echo "stream stopped"; rm -f "$RUN/gst.pid"; exit 0;;
  --status) alive gst && echo "streaming (pid $(cat $RUN/gst.pid)): $(cat $RUN/gst.info)" || echo "not streaming"; exit 0;;
  *) echo "unknown option $1"; exit 1;; esac; done
[ -n "$HOST" ] || { echo "need --host <receiver ip> (not started from SSH, so I can't guess it)"; exit 1; }
command -v gst-launch-1.0 >/dev/null || { echo "gst-launch-1.0 missing: sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good"; exit 1; }
alive gst && { echo "already streaming: $(cat $RUN/gst.info)  (use --stop first)"; exit 0; }

if [ "$SRC" = auto ]; then
  if curl -s -m 2 -o /dev/null "http://127.0.0.1:8090/health"; then SRC=vision
  elif ! fuser "$CAM" >/dev/null 2>&1; then SRC=v4l2
  else echo "camera is busy and the vision service is not answering"; exit 1; fi
fi
case $SRC in
  vision) PIPE="souphttpsrc location=$VISION_URL is-live=true do-timestamp=true ! multipartdemux ! image/jpeg" ;;
  v4l2)   fuser "$CAM" >/dev/null 2>&1 && { echo "$CAM is in use (raisa-vision?). Use --source vision."; exit 1; }
          PIPE="v4l2src device=$CAM ! image/jpeg,width=1280,height=720,framerate=30/1" ;;
  *) echo "bad --source $SRC"; exit 1 ;;
esac
case $PROF in
  lowlat)   : "${W:=640}" "${H:=360}" "${FPS:=15}" "${Q:=50}";;
  balanced) : "${W:=800}" "${H:=450}" "${FPS:=20}" "${Q:=60}";;
  full)     ;;
  *) echo "bad --profile $PROF (lowlat|balanced|full)"; exit 1;;
esac
# frames are dropped, never queued: a late frame is worth less than the next one
LQ="queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream"
if [ -n "$W$H$FPS$Q" ]; then
  CAPS="video/x-raw"; [ -n "$W" ] && CAPS="$CAPS,width=$W"; [ -n "$H" ] && CAPS="$CAPS,height=$H"; [ -n "$FPS" ] && CAPS="$CAPS,framerate=$FPS/1"
  ENC="jpegdec ! videorate ! videoscale ! $CAPS ! jpegenc quality=${Q:-60} ! jpegparse"
  DESC="re-encode ${W:-src}x${H:-src} @${FPS:-src} q${Q:-60}"
else ENC="jpegparse"; DESC="passthrough"; fi
FULL="gst-launch-1.0 -e $PIPE ! $LQ ! $ENC ! rtpjpegpay mtu=$MTU ! udpsink host=$HOST port=$PORT sync=false buffer-size=65536"
echo "source=$SRC  ->  udp://$HOST:$PORT   (RTP/JPEG, $DESC)"; echo "source=$SRC -> $HOST:$PORT ($DESC)" > "$RUN/gst.info"
[ $FG = 1 ] && exec $FULL
setsid nohup $FULL > "$RUN/gst.log" 2>&1 < /dev/null & echo $! > "$RUN/gst.pid"
sleep 2; alive gst && echo "started (pid $(cat $RUN/gst.pid)), log $RUN/gst.log" || { echo "FAILED:"; tail -5 "$RUN/gst.log"; rm -f "$RUN/gst.pid"; exit 1; }
