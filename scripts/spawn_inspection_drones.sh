#!/bin/bash
# Usage: ./spawn_inspection_drones.sh [N drones, default 5]
# Spawns /tmp/quadrotor_base_<i>.sdf as drone<i> on a ring of radius 10.5 m around the turbine axis,
# evenly spaced, starting behind the turbine (-x side). DRY_RUN=1 only prints the commands.
N="${1:-5}"
# Drone simulation workspace (Aerostack2 launcher and its env.sh); override with SIM_WS=/path
SIM_WS="${SIM_WS:-$HOME/project_gazebo}"
[ -f "$SIM_WS/env.sh" ] && source "$SIM_WS/env.sh"
pose() {
  python3 - "$1" "$2" <<'PY'
import sys, math
i, n = int(sys.argv[1]), int(sys.argv[2])
a = math.pi + 2 * math.pi * i / n
print(f"-x {10.5 * math.cos(a):.2f} -y {10.5 * math.sin(a):.2f}")
PY
}
missing=0
for i in $(seq 0 $((N-1))); do
  [ -f /tmp/quadrotor_base_$i.sdf ] || { echo "MISSING: /tmp/quadrotor_base_$i.sdf"; missing=1; }
done
if [ $missing -eq 1 ]; then echo "Nothing spawned. Start the drone simulation launcher first."; exit 1; fi
for i in $(seq 0 $((N-1))); do
  P=$(pose $i $N)
  echo "=== spawning drone$i at $P ==="
  if [ -n "$DRY_RUN" ]; then echo ros2 run ros_gz_sim create -world empty -file /tmp/quadrotor_base_$i.sdf $P -z 0.2
  else ros2 run ros_gz_sim create -world empty -file /tmp/quadrotor_base_$i.sdf $P -z 0.2; sleep 2; fi
done
echo "=== done ==="
[ -z "$DRY_RUN" ] && ign model --list
