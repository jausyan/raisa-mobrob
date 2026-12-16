#!/bin/bash
# PC: receive and show the robot camera (RTP/JPEG over UDP).
#   ./gst_host.sh [--port 5600] [--codec jpeg|h264] [--vision] [--start] [--save out.mkv] [--profile lowlat|balanced|full | --fps N --width W --height H --quality Q]
# --profile/--fps/... are passed to start_gst.sh (needs --start); see start_gst.sh for the rate-control notes.
# --vision  watch the vision_face node: port 5000 (its stream_port), no --start. If the node found x264enc it sends H.264: add --codec h264
# --codec   jpeg (default, what start_gst.sh and a vision_face on the RAISA NUC send) or h264 (the robotX pipeline)
# --start  also start the stream on the robot over SSH (it sends to THIS machine) and stop it when you close the window.
# --save   additionally record the stream (re-muxed MJPEG, no re-encode).
ROBOT=${ROBOT:-raisa@192.168.200.52}; DEST=${DEST:-raisa-mobrob}
PORT=5600; START=0; SAVE=""; OPTS=""; CODEC=jpeg
while [ $# -gt 0 ]; do case $1 in --port) PORT=$2; shift 2;; --codec) CODEC=$2; shift 2;; --vision) PORT=5000; shift;; --start) START=1; shift;; --save) SAVE=$2; shift 2;; --profile|--fps|--width|--height|--quality|--mtu) OPTS="$OPTS $1 $2"; shift 2;; *) echo "unknown option $1"; exit 1;; esac; done
command -v gst-launch-1.0 >/dev/null || { echo "install: sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-good"; exit 1; }
SSH="ssh -o ControlMaster=auto -o ControlPath=/tmp/raisa-gst-%C -o ControlPersist=120"; [ -n "$SSHPASS" ] && SSH="sshpass -e $SSH"
if [ $START = 1 ]; then
  $SSH "$ROBOT" "~/$DEST/script/start_gst.sh --port $PORT$OPTS" || exit 1      # host = our IP (taken from SSH_CLIENT on the robot)
  trap '$SSH "$ROBOT" "~/$DEST/script/start_gst.sh --stop" >/dev/null 2>&1' EXIT
fi
if [ "$CODEC" = h264 ]; then
  CAPS="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96"
  DEPAY="rtph264depay ! h264parse"; DEC="avdec_h264"
else
  CAPS="application/x-rtp,media=video,clock-rate=90000,encoding-name=JPEG,payload=26"
  DEPAY="rtpjpegdepay"; DEC="jpegdec"
fi
ss -uln 2>/dev/null | grep -q ":$PORT " && { echo "udp port $PORT is already in use (another gst_host.sh running?)"; exit 1; }
echo "listening on udp/$PORT ($CODEC) ... (Ctrl-C or close the window to quit)"
if [ -n "$SAVE" ]; then
  gst-launch-1.0 -e udpsrc port=$PORT caps="$CAPS" ! rtpjitterbuffer latency=20 drop-on-latency=true ! $DEPAY ! tee name=t \
    t. ! queue ! $DEC ! videoconvert ! autovideosink sync=false \
    t. ! queue ! matroskamux ! filesink location="$SAVE"
else
  gst-launch-1.0 -e udpsrc port=$PORT caps="$CAPS" ! rtpjitterbuffer latency=20 drop-on-latency=true ! $DEPAY ! $DEC ! videoconvert ! autovideosink sync=false
fi
