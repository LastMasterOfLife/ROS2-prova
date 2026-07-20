#!/bin/bash
# Avvia PX4 SITL + Gazebo (gz_x500), a meno che non sia gia' in esecuzione.
echo "TASK_BEGIN_PX4"

if pgrep -f 'build/px4_sitl_default/bin/px4' > /dev/null; then
  echo "[PX4] gia in esecuzione, non lo riavvio."
  exit 0
fi

cleanup() {
  echo "[PX4] Arresto PX4 SITL e Gazebo..."
  pkill -f 'build/px4_sitl_default/bin/px4' 2>/dev/null
  pkill -f 'gz sim' 2>/dev/null
}
trap cleanup EXIT INT TERM

cd /home/aconrado/PX4-Autopilot || exit 1
make px4_sitl gz_x500
