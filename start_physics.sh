#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
echo "🤖 Launching PyBullet 240Hz Multi-Robot 3D Physics Simulator..."
echo "   Options: pass --gui to open native PyBullet 3D OpenGL window"
exec /home/hi/anaconda3/envs/env_robotlab/bin/python -m physics_sim.multi_robot_sim "$@"
