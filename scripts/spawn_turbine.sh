#!/bin/bash
# Spawns the wind turbine into the running Gazebo world (the world is called "empty").
# Usage: ./spawn_turbine.sh        then (optional) ./spawn_turbine.sh view   to point the Gazebo camera at it
cd "$(dirname "$(readlink -f "$0")")/../src" || exit 1
# Drone simulation workspace (Aerostack2 launcher and its env.sh); override with SIM_WS=/path
SIM_WS="${SIM_WS:-$HOME/project_gazebo}"
[ -f "$SIM_WS/env.sh" ] && source "$SIM_WS/env.sh"
if [ "$1" = "view" ]; then
  ign service -s /gui/move_to --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean --timeout 3000 --req 'data: "wind_turbine"'
  exit 0
fi
python3 make_turbine_sdf.py /tmp/wind_turbine.sdf || exit 1
ros2 run ros_gz_sim create -world empty -file /tmp/wind_turbine.sdf -name wind_turbine -x 0 -y 0 -z 0
sleep 2
ign model --list | grep -E "wind_turbine|drone" || true
