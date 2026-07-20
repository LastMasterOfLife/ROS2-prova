#!/bin/bash
# Avvia QGroundControl, a meno che non sia gia' in esecuzione.
echo "TASK_BEGIN_QGC"

if pgrep -f QGroundControl > /dev/null; then
  echo "QGC_READY (gia attivo)"
  exit 0
fi

cleanup() {
  echo "[QGC] Arresto QGroundControl..."
  pkill -f QGroundControl 2>/dev/null
}
trap cleanup EXIT INT TERM

/home/aconrado/QGroundControl-x86_64.AppImage &
qgc_pid=$!
echo "QGC_READY (avviato)"
wait "$qgc_pid"
