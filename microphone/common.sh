# Shared bits for record.sh. Sourced, not run.
set -euo pipefail

HOST="${REACHY_HOST:-reachy-mini.local}"
SSH_TARGET="pollen@$HOST"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${REACHY_CAPTURES:-$HERE/../output}"
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"
STAMP="$(date +%Y%m%d-%H%M%S)"

# Reuse one SSH connection for every command, so you type the password once.
CTL="/tmp/reachy-ssh-$$"
SSH_OPTS=(-o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=60)
rssh() { ssh "${SSH_OPTS[@]}" "$SSH_TARGET" "$@"; }
rscp() { scp "${SSH_OPTS[@]}" "$@"; }

RELEASED=0
cleanup() {
  if [[ $RELEASED == 1 ]]; then
    echo "==> Giving the microphone back to the daemon"
    rssh "curl -s -X POST http://localhost:8000/api/media/acquire >/dev/null" || true
  fi
  ssh "${SSH_OPTS[@]}" -O exit "$SSH_TARGET" 2>/dev/null || true
}
trap cleanup EXIT

# If the daemon is running it owns the microphone: borrow it, and return it on exit.
free_microphone() {
  if rssh "systemctl is-active --quiet reachy-mini-daemon"; then
    echo "==> Daemon is running, borrowing the microphone"
    rssh "curl -s -X POST http://localhost:8000/api/media/release >/dev/null"
    RELEASED=1
    sleep 1
  fi
}
