-- link_watchdog.vhd : "alive" while valid frames keep arriving
-- Starts dead after reset and becomes alive on the first valid frame.
library ieee;
use ieee.std_logic_1164.all;

entity link_watchdog is
  generic (
    TIMEOUT_CLKS : positive := 5_000_000   -- 100 ms at 50 MHz
  );
  port (
    clk   : in  std_logic;
    rst   : in  std_logic;
    kick  : in  std_logic;   -- connect to frame_valid (CRC-checked frame)
    alive : out std_logic
  );
end entity;

architecture rtl of link_watchdog is
  signal cnt : natural range 0 to TIMEOUT_CLKS := 0;
begin
  process (clk)
  begin
    if rising_edge(clk) then
      if rst = '1' then
        cnt <= 0; alive <= '0';
      elsif kick = '1' then
        cnt <= 0; alive <= '1';
      elsif cnt = TIMEOUT_CLKS - 1 then
        alive <= '0';
      else
        cnt <= cnt + 1;
      end if;
    end if;
  end process;
end architecture;
