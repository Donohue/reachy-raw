#!/usr/bin/env bash
# Record from Reachy's microphone and copy the .wav here (16 kHz, stereo, 16-bit).
# Usage: ./record.sh [seconds]      (default 10)
source "$(dirname "$0")/common.sh"

SECS="${1:-10}"
NAME="audio-$STAMP"
free_microphone

echo "==> Recording ${SECS}s (speak now)"
# hw:0,0 is the "Reachy Mini Audio" USB card; 16 kHz stereo S16_LE is the only format it offers.
rssh "arecord -q -D hw:0,0 -f S16_LE -r 16000 -c 2 -d $SECS /tmp/$NAME.wav"

echo "==> Copying to $OUT_DIR"
rscp "$SSH_TARGET:/tmp/$NAME.wav" "$OUT_DIR/"
rssh "rm -f /tmp/$NAME.wav"

echo "Saved $OUT_DIR/$NAME.wav"
if [[ "$(uname)" == Darwin ]]; then open "$OUT_DIR/$NAME.wav"; fi
