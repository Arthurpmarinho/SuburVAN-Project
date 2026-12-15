# SuburVAN-Project
# TODO: code of the hardware

Checked on commit `08110db` (2026-12-01). `[x]` = done and tested in simulation. `[ ]` = to do.
Both existing testbenches were run with GHDL and pass.

## 1. Serial channel (`HDL/serial`)

### Done
- [x] `serial_pkg`: frame constants, `crc8_update` (poly 0x07), `valid_status`, parity helper
- [x] `baud_tick_gen`: 16x tick (50 MHz, 115 200 baud, divider 27)
- [x] `uart_rx`: 8N1 receiver, optional parity, framing and parity error flags
- [x] `frame_decoder`: SYNC, CRC-8, STATUS range, inter-byte timeout, SEQ stale and gap flags
- [x] `link_watchdog`: `alive` flag, starts dead after reset (100 ms timeout)
- [x] `serial_channel`: top level of one channel
- [x] `tb_serial_channel`: 10 self-checking tests (CRC, good frame, stale, gap, bad CRC, bad STATUS, framing error, truncated frame, recovery, watchdog)
- [x] `run_sim.sh` and GTKWave signal labels

### To do
- [ ] Frame 10 to **14 bytes** (`C_FRAME_LEN`, `byte_array_t`, SYNC to CRC layout)
- [ ] X and Y from `signed(15 downto 0)` to **`signed(31 downto 0)`** in `frame_decoder` and `serial_channel`
- [ ] CRC over bytes 1..12 (reference frame `AA 01 00 00 00 03 E8 FF FF F8 30 46 50 BA`, CRC `0xBA`)
- [ ] Link timeout 5 000 000 to **7 500 000 clk (150 ms)** in `link_watchdog` and `serial_channel`
- [ ] Update `tb_serial_channel`: 14-byte `send_frame`, CRC `0xBA` check, test with X = 200 000 000, Y = -123 456 789, YAW = -18 000
- [ ] Test the 16x oversampling against baud error (clock drift) and noise
- [ ] Check byte timeout (`BYTE_TIMEOUT_CLKS`) against the real inter-byte gap of the USB-serial adapter

## 2. Pose voter (`HDL/voter`)

### Done
- [x] `pose_voter` (16-bit): pair distance `|dx|+|dy|`, yaw wrap-around, 2-of-3 vote
- [x] States VALID / DEGRADED / INVALID, `sel`, `fault` bits, `agree_*` flags, `spread`
- [x] `tb_pose_voter`: 11 scenarios (all agree, each Proc odd one out, nobody agrees, dead Procs, wrap-around, tolerance edge)
- [x] `run_sim_voter.sh`

### To do
- [ ] Split the pair comparison into a separate **`pose_pair_compare`** entity (3 instances: A-B, A-C, B-C)
- [ ] Add `seq_a`, `seq_b`, `seq_c` inputs and compare only poses with the **same SEQ** (`MAX_SEQ_LAG = 2`: lag 1 to 2 keeps the previous result, more means disagree)
- [ ] Move to **32-bit X and Y**: overflow-safe absolute difference, pair distance on 33 bits, `spread` on 35 bits (no `to_integer` sums)
- [ ] Add **debounce** `BAD_CLKS` for `INVALID` by disagreement (default 10 000 000 clk = 0.2 s). No Proc alive stays immediate. Recovery stays immediate.
- [ ] Update `tb_pose_voter`: 32-bit signals, spread check `to_unsigned(40, 35)`, large-coordinate test, int32 extremes (expect state `01`, sel `00`, fault `010`)
- [ ] Add testbench cases for the debounce (short disagreement ignored, long one confirmed) and for SEQ lag
- [ ] Choose `TOL_XY`, `TOL_YAW`, `BAD_CLKS` from the detection budget (about 2 frames, hypotheses to confirm with SuburVAN) and re-run the tests

## 3. Supervisor top level (not started)

- [ ] `supervisor_top`: 3 x `serial_channel` + `pose_voter`, with reset
- [ ] Outputs: pose, state, sel, fault bits, alarm
- [ ] System testbench: three UART streams in, one fault injected on one Proc, check state and detection time in clock cycles
- [ ] Output interface to the vehicle (CAN or UART, undecided) and its format
- [ ] Pin constraints, clock and reset for the chosen board
- [ ] Synthesis, timing and resource report

## 4. Software inside each Proc (with the software team, not started)

- [ ] Pose acquisition with the scan index (SEQ)
- [ ] Health check (process alive, scans arriving, pose sane) giving STATUS
- [ ] Message builder (14-byte frame + CRC-8) and serial sender at 10 Hz
- [ ] Python or C model of the frame and CRC, shared as a test vector with the VHDL
- [ ] Ethernet block that gives the same LiDAR data to the three Procs

## 5. Validation (not started)

- [ ] Bench replay of recorded data through three Procs and the FPGA
- [ ] Fault-injection campaign: frozen Proc, wrong pose, broken link, corrupted frames, two Procs failing
- [ ] Measure detection time and false-alarm rate against the 2-frame target
- [ ] Confirm braking hypotheses (4 m/s², 0.15 s, 30 m) with SuburVAN