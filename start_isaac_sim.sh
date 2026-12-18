#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
export DISPLAY="${DISPLAY:-:0}"
if [ -f /run/user/1000/gdm/Xauthority ]; then
  export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"
fi
# Use Isaac Sim's native Python 3.11 + append env_robotlab site-packages for numpy cleanly!
export PYTHONPATH="/home/hi/anaconda3/envs/env_robotlab/lib/python3.11/site-packages"
echo "🚀 Launching NVIDIA Isaac Sim 5.1.0 Native RTX 3D Multi-Robot Warehouse + 32-Ch 3D LiDAR..."
exec /home/hi/Isaac-Sim/python.sh /home/hi/agv-dispatch-system/isaac_sim/isaac_fleet_sim.py "$@"
