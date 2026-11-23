-- pose_voter.vhd : compares the poses of three Procs (A, B, C) and decides who to trust.
--
-- Step 1: distance between every pair of poses
--           position distance = |x1-x2| + |y1-y2|     (simple "sum of absolute differences")
--           heading distance  = |yaw1-yaw2|, corrected for the +-180 degree wrap-around
-- Step 2: a pair "agrees" if both Procs are alive and both distances are below the tolerances
-- Step 3: decide (2-out-of-3 voting):
--           3 alive, all agree          -> VALID,    use A
--           3 alive, one odd one out    -> DEGRADED, use a Proc of the agreeing pair, flag the odd one
--           2 alive, they agree         -> DEGRADED  (no third opinion)
--           1 alive                     -> DEGRADED  (no cross-check at all)
--           anything else               -> INVALID
--
-- Units: x and y in pose units (e.g. cm), yaw in 0.01 degree, range -18000..+18000.
-- "spread" (sum of the three pair distances) is only meaningful when all three Procs are alive.
-- state codes: 00 = VALID, 01 = DEGRADED, 11 = INVALID (same numbers as the STATUS byte 0, 1, 3).
-- sel codes:   00 = A, 01 = B, 10 = C, 11 = none.
-- fault bits:  (2)=C (1)=B (0)=A, '1' means "dead or the odd one out".
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity pose_voter is
  generic (
    TOL_XY  : natural := 20;    -- max position distance |dx|+|dy| for two Procs to agree
    TOL_YAW : natural := 200    -- max heading difference (200 = 2.00 degrees)
  );
  port (
    clk      : in  std_logic;
    rst      : in  std_logic;
    -- one "alive" flag per Proc (from link_watchdog)
    alive_a  : in  std_logic;
    alive_b  : in  std_logic;
    alive_c  : in  std_logic;
    -- last good pose of each Proc (from frame_decoder)
    xa, ya, yawa : in signed(15 downto 0);
    xb, yb, yawb : in signed(15 downto 0);
    xc, yc, yawc : in signed(15 downto 0);
    -- results
    agree_ab : out std_logic;
    agree_ac : out std_logic;
    agree_bc : out std_logic;
    spread   : out unsigned(19 downto 0);
    state    : out std_logic_vector(1 downto 0);
    sel      : out std_logic_vector(1 downto 0);
    fault    : out std_logic_vector(2 downto 0);
    out_x    : out signed(15 downto 0);
    out_y    : out signed(15 downto 0);
    out_yaw  : out signed(15 downto 0)
  );
end entity;

architecture rtl of pose_voter is
  constant ST_VALID    : std_logic_vector(1 downto 0) := "00";
  constant ST_DEGRADED : std_logic_vector(1 downto 0) := "01";
  constant ST_INVALID  : std_logic_vector(1 downto 0) := "11";
  constant SEL_A       : std_logic_vector(1 downto 0) := "00";
  constant SEL_B       : std_logic_vector(1 downto 0) := "01";
  constant SEL_C       : std_logic_vector(1 downto 0) := "10";
  constant SEL_NONE    : std_logic_vector(1 downto 0) := "11";
  constant YAW_HALF    : natural := 18000;   -- 180.00 degrees
  constant YAW_FULL    : natural := 36000;   -- 360.00 degrees

  -- |a - b|
  function absdiff (a, b : signed(15 downto 0)) return natural is
  begin
    return abs (to_integer(a) - to_integer(b));
  end function;

  -- angle difference: +179.99 and -179.99 are only 0.02 degrees apart, not 359.98
  function yawdiff (a, b : signed(15 downto 0)) return natural is
    variable d : natural;
  begin
    d := abs (to_integer(a) - to_integer(b));
    if d > YAW_FULL then
      d := YAW_HALF;                       -- yaw outside its valid range: treat as far apart
    elsif d > YAW_HALF then
      d := YAW_FULL - d;
    end if;
    return d;
  end function;
begin
  process (clk)
    variable d_ab, d_ac, d_bc : natural;                  -- position distances
    variable h_ab, h_ac, h_bc : natural;                  -- heading distances
    variable ag_ab, ag_ac, ag_bc : boolean;               -- pair agrees?
    variable odd_a, odd_b, odd_c : boolean;               -- disagrees with both others?
    variable n_alive : natural range 0 to 3;
    variable sel_v   : std_logic_vector(1 downto 0);
    variable fault_v : std_logic_vector(2 downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' then
        state <= ST_INVALID;  sel <= SEL_NONE;  fault <= "111";
        agree_ab <= '0';  agree_ac <= '0';  agree_bc <= '0';
        spread <= (others => '0');
        out_x <= (others => '0');  out_y <= (others => '0');  out_yaw <= (others => '0');
      else
        -- 1) distances between each pair
        d_ab := absdiff(xa, xb) + absdiff(ya, yb);
        d_ac := absdiff(xa, xc) + absdiff(ya, yc);
        d_bc := absdiff(xb, xc) + absdiff(yb, yc);
        h_ab := yawdiff(yawa, yawb);
        h_ac := yawdiff(yawa, yawc);
        h_bc := yawdiff(yawb, yawc);
        spread <= to_unsigned(d_ab + d_ac + d_bc, 20);

        -- 2) which pairs agree?
        ag_ab := alive_a = '1' and alive_b = '1' and d_ab <= TOL_XY and h_ab <= TOL_YAW;
        ag_ac := alive_a = '1' and alive_c = '1' and d_ac <= TOL_XY and h_ac <= TOL_YAW;
        ag_bc := alive_b = '1' and alive_c = '1' and d_bc <= TOL_XY and h_bc <= TOL_YAW;
        if ag_ab then agree_ab <= '1'; else agree_ab <= '0'; end if;
        if ag_ac then agree_ac <= '1'; else agree_ac <= '0'; end if;
        if ag_bc then agree_bc <= '1'; else agree_bc <= '0'; end if;

        -- 3) how many Procs are alive, and who is the odd one out?
        n_alive := 0;
        if alive_a = '1' then n_alive := n_alive + 1; end if;
        if alive_b = '1' then n_alive := n_alive + 1; end if;
        if alive_c = '1' then n_alive := n_alive + 1; end if;
        odd_a := (not ag_ab) and (not ag_ac);
        odd_b := (not ag_ab) and (not ag_bc);
        odd_c := (not ag_ac) and (not ag_bc);

        -- 4) decision (dead Procs are always flagged as faulty)
        sel_v   := SEL_NONE;
        fault_v := (not alive_c) & (not alive_b) & (not alive_a);

        case n_alive is
          when 3 =>
            if ag_ab and ag_ac and ag_bc then
              state <= ST_VALID;
              sel_v := SEL_A;
            elsif ag_ab or ag_ac or ag_bc then
              state <= ST_DEGRADED;
              if ag_ab or ag_ac then sel_v := SEL_A; else sel_v := SEL_B; end if;
              if odd_a then fault_v(0) := '1'; end if;
              if odd_b then fault_v(1) := '1'; end if;
              if odd_c then fault_v(2) := '1'; end if;
            else
              state <= ST_INVALID;              -- nobody agrees with anybody
              fault_v := "111";
            end if;
          when 2 =>
            if ag_ab or ag_ac then
              state <= ST_DEGRADED;  sel_v := SEL_A;
            elsif ag_bc then
              state <= ST_DEGRADED;  sel_v := SEL_B;
            else
              state <= ST_INVALID;              -- two alive Procs that disagree
              fault_v := "111";
            end if;
          when 1 =>
            state <= ST_DEGRADED;               -- one Proc alone: nothing to compare with
            if alive_a = '1' then
              sel_v := SEL_A;
            elsif alive_b = '1' then
              sel_v := SEL_B;
            else
              sel_v := SEL_C;
            end if;
          when others =>
            state <= ST_INVALID;                -- no Proc alive
        end case;

        sel   <= sel_v;
        fault <= fault_v;

        -- 5) output the pose of the chosen Proc
        if sel_v = SEL_A then
          out_x <= xa;  out_y <= ya;  out_yaw <= yawa;
        elsif sel_v = SEL_B then
          out_x <= xb;  out_y <= yb;  out_yaw <= yawb;
        elsif sel_v = SEL_C then
          out_x <= xc;  out_y <= yc;  out_yaw <= yawc;
        else
          out_x <= (others => '0');  out_y <= (others => '0');  out_yaw <= (others => '0');
        end if;
      end if;
    end if;
  end process;
end architecture;
