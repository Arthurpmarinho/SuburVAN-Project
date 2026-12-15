#!/bin/sh
# Usage: sh run_sim.sh      (needs GHDL; GTKWave is optional)
set -e
ghdl -a --std=08 src/serial_pkg.vhd src/baud_tick_gen.vhd src/uart_rx.vhd \
  src/frame_decoder.vhd src/link_watchdog.vhd src/serial_channel.vhd tb/tb_serial_channel.vhd
ghdl -e --std=08 tb_serial_channel
ghdl -r --std=08 tb_serial_channel --wave=sim/wave.ghw --stop-time=300ms
echo "Open sim/wave.ghw with: gtkwave sim/wave.ghw"
