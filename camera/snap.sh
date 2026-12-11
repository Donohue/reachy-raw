#!/usr/bin/env bash
# Take a photo on Reachy and copy it here (JPEG + raw DNG).
# Usage: ./snap.sh            (REACHY_HOST=192.168.1.102 ./snap.sh to pick the robot)
source "$(dirname "$0")/common.sh"

NAME="snap-$STAMP"
free_camera

echo "==> Taking photo"
rssh "rpicam-still -n -t 1000 -r -o /tmp/$NAME.jpg"

echo "==> Copying to $OUT_DIR"
rscp "$SSH_TARGET:/tmp/$NAME.jpg" "$SSH_TARGET:/tmp/$NAME.dng" "$OUT_DIR/"
rssh "rm -f /tmp/$NAME.jpg /tmp/$NAME.dng"

echo "Saved $OUT_DIR/$NAME.jpg (and .dng)"
if [[ "$(uname)" == Darwin ]]; then open "$OUT_DIR/$NAME.jpg"; fi
