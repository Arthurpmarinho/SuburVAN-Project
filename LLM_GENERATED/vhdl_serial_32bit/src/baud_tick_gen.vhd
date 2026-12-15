-- baud_tick_gen.vhd : one tick every 1/16 of a bit time
-- DIV = CLK_HZ / (BAUD * 16). Example: 50 MHz, 115200 -> 27 (baud error ~0.47 %)
library ieee;
use ieee.std_logic_1164.all;

entity baud_tick_gen is
  generic (
    CLK_HZ : positive := 50_000_000;
    BAUD   : positive := 115_200
  );
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;
    tick_16x : out std_logic
  );
end entity;

architecture rtl of baud_tick_gen is
  constant DIV : natural := CLK_HZ / (BAUD * 16);
  signal cnt : natural range 0 to DIV := 0;
begin
  assert DIV >= 1 report "Clock too slow for this baud rate" severity failure;

  process (clk)
  begin
    if rising_edge(clk) then
      if rst = '1' then
        cnt <= 0;
        tick_16x <= '0';
      elsif cnt = DIV - 1 then
        cnt <= 0;
        tick_16x <= '1';
      else
        cnt <= cnt + 1;
        tick_16x <= '0';
      end if;
    end if;
  end process;
end architecture;
