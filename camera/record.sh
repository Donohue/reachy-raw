#!/usr/bin/env bash
# Record a clip on Reachy, copy it here, and turn it into an .mp4 QuickTime can play.
# Usage: ./record.sh [seconds]      (default 10)
source "$(dirname "$0")/common.sh"

SECS="${1:-10}"
FPS=30
NAME="clip-$STAMP"
free_camera

echo "==> Recording ${SECS}s at 1280x720"
rssh "rpicam-vid -n -t $((SECS * 1000)) --width 1280 --height 720 --framerate $FPS -o /tmp/$NAME.h264"

echo "==> Copying to $OUT_DIR"
rscp "$SSH_TARGET:/tmp/$NAME.h264" "$OUT_DIR/"
rssh "rm -f /tmp/$NAME.h264"

if command -v ffmpeg >/dev/null; then
  ffmpeg -loglevel error -y -framerate "$FPS" -i "$OUT_DIR/$NAME.h264" -c copy "$OUT_DIR/$NAME.mp4"
  rm "$OUT_DIR/$NAME.h264"
  echo "Saved $OUT_DIR/$NAME.mp4"
  if [[ "$(uname)" == Darwin ]]; then open "$OUT_DIR/$NAME.mp4"; fi
else
  echo "Saved $OUT_DIR/$NAME.h264 (brew install ffmpeg to get .mp4 automatically)"
fi
