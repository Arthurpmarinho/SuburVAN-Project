-- serial_channel.vhd : one complete channel (instantiate once per Proc).
-- Each channel has its own baud generator, so one channel cannot disturb another.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity serial_channel is
  generic (
    CLK_HZ            : positive := 50_000_000;
    BAUD              : positive := 115_200;
    PARITY_EN         : boolean  := false;
    BYTE_TIMEOUT_CLKS : positive := 250_000;
    LINK_TIMEOUT_CLKS : positive := 7_500_000   -- 150 ms at 50 MHz (1.5 frame periods at 10 Hz)
  );
  port (
    clk         : in  std_logic;
    rst         : in  std_logic;
    rx          : in  std_logic;
    frame_valid : out std_logic;
    seq         : out std_logic_vector(7 downto 0);
    status      : out std_logic_vector(7 downto 0);
    x           : out signed(31 downto 0);
    y           : out signed(31 downto 0);
    yaw         : out signed(15 downto 0);
    alive       : out std_logic;
    err_uart    : out std_logic;
    err_crc     : out std_logic;
    err_status  : out std_logic;
    err_timeout : out std_logic;
    seq_stale   : out std_logic;
    seq_gap     : out std_logic
  );
end entity;

architecture rtl of serial_channel is
  signal tick_16x        : std_logic;
  signal byte_data       : std_logic_vector(7 downto 0);
  signal byte_valid      : std_logic;
  signal u_err_framing   : std_logic;
  signal u_err_parity    : std_logic;
  signal frame_valid_i   : std_logic;
begin
  u_baud : entity work.baud_tick_gen
    generic map (CLK_HZ => CLK_HZ, BAUD => BAUD)
    port map (clk => clk, rst => rst, tick_16x => tick_16x);

  u_rx : entity work.uart_rx
    generic map (PARITY_EN => PARITY_EN)
    port map (clk => clk, rst => rst, tick_16x => tick_16x, rx => rx,
              data => byte_data, data_valid => byte_valid,
              err_framing => u_err_framing, err_parity => u_err_parity);

  u_dec : entity work.frame_decoder
    generic map (BYTE_TIMEOUT_CLKS => BYTE_TIMEOUT_CLKS)
    port map (clk => clk, rst => rst,
              byte_valid => byte_valid, byte_data => byte_data,
              uart_err_framing => u_err_framing, uart_err_parity => u_err_parity,
              frame_valid => frame_valid_i, seq => seq, status => status,
              x => x, y => y, yaw => yaw,
              err_uart => err_uart, err_crc => err_crc, err_status => err_status,
              err_timeout => err_timeout, seq_stale => seq_stale, seq_gap => seq_gap);

  u_wd : entity work.link_watchdog
    generic map (TIMEOUT_CLKS => LINK_TIMEOUT_CLKS)
    port map (clk => clk, rst => rst, kick => frame_valid_i, alive => alive);

  frame_valid <= frame_valid_i;
end architecture;
