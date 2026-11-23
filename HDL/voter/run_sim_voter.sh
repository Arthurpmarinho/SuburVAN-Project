#!/bin/sh
# Usage: sh run_sim_voter.sh      (the voter does not depend on the other files)
set -e
mkdir -p sim
ghdl -a --std=08 src/pose_voter.vhd tb/tb_pose_voter.vhd
ghdl -e --std=08 tb_pose_voter
ghdl -r --std=08 tb_pose_voter --wave=sim/wave_voter.ghw --stop-time=10us
echo "Open sim/wave_voter.ghw with: gtkwave sim/wave_voter.ghw"
