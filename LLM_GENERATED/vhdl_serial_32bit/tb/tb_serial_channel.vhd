-- tb_serial_channel.vhd : self-checking testbench (no need to read waveforms)
-- Frame: SYNC SEQ STATUS X(4) Y(4) YAW(2) CRC8 = 14 bytes
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;
use work.serial_pkg.all;

entity tb_serial_channel is
end entity;

architecture sim of tb_serial_channel is
  constant CLK_HZ       : positive := 50_000_000;
  constant BAUD         : positive := 115_200;
  constant CLK_T        : time := 1 sec / CLK_HZ;
  constant BIT_T        : time := 1 sec / BAUD;
  constant BYTE_TIMEOUT : positive := 100_000;     -- 2 ms
  constant LINK_TIMEOUT : positive := 2_500_000;   -- 50 ms

  type vec_t is array (0 to 11) of std_logic_vector(7 downto 0);
  -- seq=1 status=0 x=1000 y=-2000 yaw=18000 -> CRC must be 0xBA (computed independently in Python)
  constant GOLD : vec_t := (x"01", x"00", x"00", x"00", x"03", x"E8",
                            x"FF", x"FF", x"F8", x"30", x"46", x"50");

  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal rx  : std_logic := '1';
  signal frame_valid, alive, err_uart, err_crc, err_status, err_timeout : std_logic;
  signal seq_stale, seq_gap : std_logic;
  signal seq, status : std_logic_vector(7 downto 0);
  signal x, y : signed(31 downto 0);
  signal yaw  : signed(15 downto 0);
  signal n_frames, n_uart, n_crc, n_status, n_timeout, n_stale, n_gap : natural := 0;
begin
  clk <= not clk after CLK_T / 2;

  dut : entity work.serial_channel
    generic map (CLK_HZ => CLK_HZ, BAUD => BAUD, PARITY_EN => false,
                 BYTE_TIMEOUT_CLKS => BYTE_TIMEOUT, LINK_TIMEOUT_CLKS => LINK_TIMEOUT)
    port map (clk => clk, rst => rst, rx => rx, frame_valid => frame_valid,
              seq => seq, status => status, x => x, y => y, yaw => yaw, alive => alive,
              err_uart => err_uart, err_crc => err_crc, err_status => err_status,
              err_timeout => err_timeout, seq_stale => seq_stale, seq_gap => seq_gap);

  counters : process (clk)
  begin
    if rising_edge(clk) then
      if frame_valid = '1' then n_frames  <= n_frames  + 1; end if;
      if err_uart     = '1' then n_uart    <= n_uart    + 1; end if;
      if err_crc      = '1' then n_crc     <= n_crc     + 1; end if;
      if err_status   = '1' then n_status  <= n_status  + 1; end if;
      if err_timeout  = '1' then n_timeout <= n_timeout + 1; end if;
      if seq_stale    = '1' then n_stale   <= n_stale   + 1; end if;
      if seq_gap      = '1' then n_gap     <= n_gap     + 1; end if;
    end if;
  end process;

  stim : process
    variable failures : natural := 0;
    variable c : std_logic_vector(7 downto 0);

    procedure check (cond : boolean; msg : string) is
    begin
      if not cond then
        report "FAIL: " & msg severity error;
        failures := failures + 1;
      end if;
    end procedure;

    procedure send_byte (b : std_logic_vector(7 downto 0); stop : std_logic := '1') is
    begin
      rx <= '0'; wait for BIT_T;
      for i in 0 to 7 loop
        rx <= b(i); wait for BIT_T;
      end loop;
      rx <= stop; wait for BIT_T;
      rx <= '1';
    end procedure;

    procedure send_frame (s, st : natural; xv, yv, yw : integer; corrupt : boolean := false) is
      variable bytes : byte_array_t;
      variable v32   : std_logic_vector(31 downto 0);
      variable v16   : std_logic_vector(15 downto 0);
      variable crc_v : std_logic_vector(7 downto 0) := (others => '0');
    begin
      bytes(0) := C_SYNC;
      bytes(1) := std_logic_vector(to_unsigned(s, 8));
      bytes(2) := std_logic_vector(to_unsigned(st, 8));
      v32 := std_logic_vector(to_signed(xv, 32));
      bytes(3) := v32(31 downto 24); bytes(4) := v32(23 downto 16);
      bytes(5) := v32(15 downto 8);  bytes(6) := v32(7 downto 0);
      v32 := std_logic_vector(to_signed(yv, 32));
      bytes(7) := v32(31 downto 24); bytes(8) := v32(23 downto 16);
      bytes(9) := v32(15 downto 8);  bytes(10) := v32(7 downto 0);
      v16 := std_logic_vector(to_signed(yw, 16));
      bytes(11) := v16(15 downto 8); bytes(12) := v16(7 downto 0);
      for i in 1 to 12 loop
        crc_v := crc8_update(crc_v, bytes(i));
      end loop;
      if corrupt then crc_v := not crc_v; end if;
      bytes(13) := crc_v;
      for i in 0 to 13 loop
        send_byte(bytes(i));
      end loop;
    end procedure;
  begin
    wait for 10 * CLK_T; rst <= '0'; wait for 50 us;

    -- 0. CRC self-tests (standard check value and our own frame)
    c := (others => '0');
    for i in 0 to 8 loop
      c := crc8_update(c, std_logic_vector(to_unsigned(49 + i, 8)));   -- "123456789"
    end loop;
    check(c = x"F4", "CRC-8 of '123456789' must be 0xF4");
    c := (others => '0');
    for i in 0 to 11 loop c := crc8_update(c, GOLD(i)); end loop;
    check(c = x"BA", "CRC-8 of the reference frame must be 0xBA");

    -- 1. good frame
    send_frame(1, 0, 1000, -2000, 18000); wait for 300 us;
    check(n_frames = 1, "good frame accepted");
    check(x = to_signed(1000, 32) and y = to_signed(-2000, 32) and yaw = to_signed(18000, 16),
          "pose fields decoded");
    check(seq = x"01" and status = x"00", "seq/status decoded");
    check(alive = '1', "link alive after a good frame");

    -- 1b. positions beyond 16 bits (2000 km would not fit in an int16)
    send_frame(2, 0, 200000000, -123456789, -18000); wait for 300 us;
    check(n_frames = 2, "frame with large positions accepted");
    check(x = to_signed(200000000, 32) and y = to_signed(-123456789, 32) and yaw = to_signed(-18000, 16),
          "32-bit X and Y decoded");

    -- 2. same SEQ again -> frame valid but stale
    send_frame(2, 0, 1000, -2000, 18000); wait for 300 us;
    check(n_frames = 3 and n_stale = 1, "stale SEQ flagged");

    -- 3. SEQ jumps 2 -> 6
    send_frame(6, 0, 1010, -2010, 18010); wait for 300 us;
    check(n_frames = 4 and n_gap = 1, "SEQ gap flagged");

    -- 4. corrupted CRC -> rejected
    send_frame(7, 0, 1, 2, 3, true); wait for 300 us;
    check(n_crc = 1 and n_frames = 4, "bad CRC rejected");

    -- 5. invalid STATUS with correct CRC -> rejected
    send_frame(7, 7, 1, 2, 3); wait for 300 us;
    check(n_status = 1 and n_frames = 4, "invalid STATUS rejected");

    -- 6. framing error (stop bit low) on a lone byte
    send_byte(x"55", '0'); wait for 300 us;
    check(n_uart = 1, "framing error detected");

    -- 7. truncated frame -> inter-byte timeout
    send_byte(C_SYNC); send_byte(x"07"); wait for 3 ms;
    check(n_timeout = 1, "inter-byte timeout detected");

    -- 8. decoder recovers and accepts the next good frame
    send_frame(7, 1, 1020, -2020, 18020); wait for 300 us;
    check(n_frames = 5 and status = x"01", "recovery after errors");

    -- 9. link watchdog expires when frames stop
    wait for 60 ms;
    check(alive = '0', "link declared dead after silence");

    if failures = 0 then
      report "ALL TESTS PASSED" severity note;
    else
      report integer'image(failures) & " TEST(S) FAILED" severity error;
    end if;
    finish;
  end process;
end architecture;
