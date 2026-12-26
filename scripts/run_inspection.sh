#!/bin/bash
# Usage: ./run_inspection.sh [N drones, default 5] [hover height in m, default 3.0]
#   INSPECT_SINGLE=1 ./run_inspection.sh 5     light mode: all drones in ONE process (log /tmp/inspect_all.log),
#                                              recommended on a machine that is short of CPU/memory
# Starts one inspect_swarm.py per drone (all identical) and the operator console.
cd "$(dirname "$(readlink -f "$0")")/../src" || exit 1
# Drone simulation workspace (Aerostack2 launcher and its env.sh); override with SIM_WS=/path
SIM_WS="${SIM_WS:-$HOME/project_gazebo}"
source /opt/ros/humble/setup.bash
[ -f "$HOME/aerostack2_ws/install/setup.bash" ] && source "$HOME/aerostack2_ws/install/setup.bash"
if [ -f "$SIM_WS/config/fastdds_udp_only.xml" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$SIM_WS/config/fastdds_udp_only.xml"
  export FASTDDS_DEFAULT_PROFILES_FILE="$SIM_WS/config/fastdds_udp_only.xml"
fi
export ROS2CLI_DISABLE_DAEMON=1
N="${1:-5}"
ZH="${2:-3.0}"
export INSPECT_WAIT="${INSPECT_WAIT:-$((60 + 30 * N))}"
if [ -n "$INSPECT_SINGLE" ]; then
  echo "light mode: $N drones in one process (log /tmp/inspect_all.log)"
  python3 inspect_swarm.py --all "$N" --zhome "$ZH" > /tmp/inspect_all.log 2>&1 &
else
  for i in $(seq 0 $((N-1))); do
    python3 inspect_swarm.py $i --zhome "$ZH" > /tmp/inspect$i.log 2>&1 &
    sleep 0.5
  done
fi
trap 'kill $(jobs -p) 2>/dev/null' EXIT
python3 inspect_cli.py "$N"
