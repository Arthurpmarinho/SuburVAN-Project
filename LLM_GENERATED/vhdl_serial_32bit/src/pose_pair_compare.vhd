-- pose_pair_compare.vhd : compares the poses of TWO Procs, only when they are about the same frame.
--
-- Each pose comes with its SEQ number (= index of the LiDAR scan, the same in every Proc).
--   SEQ equal                            -> compare the poses and update "agree"
--   SEQ differs by 1..MAX_SEQ_LAG        -> one Proc is just a bit ahead: keep the previous "agree"
--   SEQ differs by more than MAX_SEQ_LAG -> one Proc is stuck or far behind: agree = '0'
--   a Proc is not alive                  -> agree = '0'
-- Why: at 50 km/h and 10 Hz the vehicle moves 1.39 m per frame, so comparing poses of
-- different frames would need a huge tolerance.
-- Units: x and y are int32 (e.g. cm), yaw is int16 in 0.01 degree (range -18000..+18000).
-- Width of "dist": |dx| + |dy| is at most 2 x (2^32 - 1), so it needs 33 bits.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity pose_pair_compare is
  generic (
    TOL_XY      : natural := 20;    -- max |dx|+|dy| for the pair to agree
    TOL_YAW     : natural := 200;   -- max heading difference (200 = 2.00 degrees)
    MAX_SEQ_LAG : natural := 2      -- max SEQ difference that is still "normal timing"
  );
  port (
    clk, rst         : in  std_logic;
    alive_1, alive_2 : in  std_logic;
    seq_1, seq_2     : in  std_logic_vector(7 downto 0);
    x1, y1           : in  signed(31 downto 0);
    yaw1             : in  signed(15 downto 0);
    x2, y2           : in  signed(31 downto 0);
    yaw2             : in  signed(15 downto 0);
    agree            : out std_logic;
    dist             : out unsigned(32 downto 0)   -- |dx|+|dy| of the last comparison
  );
end entity;

architecture rtl of pose_pair_compare is
  constant YAW_HALF : natural := 18000;   -- 180.00 degrees
  constant YAW_FULL : natural := 36000;   -- 360.00 degrees

  -- |a - b| for 32-bit positions. It is done in 33 bits, so it can never overflow.
  function absdiff (a, b : signed(31 downto 0)) return unsigned is
    variable d : signed(32 downto 0);
  begin
    d := resize(a, 33) - resize(b, 33);
    return unsigned(abs d);
  end function;

  -- angle difference: +179.99 and -179.99 are only 0.02 degrees apart, not 359.98
  function yawdiff (a, b : signed(15 downto 0)) return natural is
    variable d : natural;
  begin
    d := abs (to_integer(a) - to_integer(b));
    if d > YAW_FULL then
      d := YAW_HALF;                         -- yaw outside its valid range: treat as far apart
    elsif d > YAW_HALF then
      d := YAW_FULL - d;
    end if;
    return d;
  end function;

  -- distance between two SEQ numbers, with wrap-around (255 and 1 are 2 apart)
  function seqdist (a, b : std_logic_vector(7 downto 0)) return natural is
    variable d : natural;
  begin
    d := abs (to_integer(unsigned(a)) - to_integer(unsigned(b)));
    if d > 128 then
      d := 256 - d;
    end if;
    return d;
  end function;
begin
  process (clk)
    variable d  : unsigned(32 downto 0);
    variable h  : natural;
    variable sd : natural;
  begin
    if rising_edge(clk) then
      if rst = '1' then
        agree <= '0';
        dist  <= (others => '0');
      elsif alive_1 = '0' or alive_2 = '0' then
        agree <= '0';
      else
        sd := seqdist(seq_1, seq_2);
        if sd = 0 then                               -- same frame: compare
          d := absdiff(x1, x2) + absdiff(y1, y2);
          h := yawdiff(yaw1, yaw2);
          dist <= d;
          if d <= to_unsigned(TOL_XY, 33) and h <= TOL_YAW then
            agree <= '1';
          else
            agree <= '0';
          end if;
        elsif sd > MAX_SEQ_LAG then                  -- too far apart: one Proc is stuck
          agree <= '0';
        end if;                                      -- 1..MAX_SEQ_LAG: keep previous value
      end if;
    end if;
  end process;
end architecture;
