-- pose_voter.vhd : decides which of the three Procs (A, B, C) to trust.
--
-- Step 1: three pose_pair_compare blocks (A-B, A-C, B-C) say which pairs agree (same frame only).
-- Step 2: 2-out-of-3 voting:
--           3 alive, all agree          -> VALID,    use A
--           3 alive, one odd one out    -> DEGRADED, use a Proc of the agreeing pair, flag the odd one
--           2 alive, they agree         -> DEGRADED  (no third opinion)
--           1 alive                     -> DEGRADED  (no cross-check at all)
--           anything else               -> INVALID
-- Step 3: debounce. An INVALID caused by DISAGREEMENT (2 or 3 Procs alive) must last BAD_CLKS
--         clock cycles before it is confirmed. Meanwhile the previous outputs are kept.
--         An INVALID because no Proc is alive is immediate (the link watchdog already waited).
--         Coming back to VALID or DEGRADED is immediate.
--
-- BAD_CLKS = detection time x clock frequency   (0.2 s x 50 MHz = 10_000_000)
-- state codes: 00 = VALID, 01 = DEGRADED, 11 = INVALID (same numbers as the STATUS byte 0, 1, 3).
-- sel codes:   00 = A, 01 = B, 10 = C, 11 = none.
-- fault bits:  (2)=C (1)=B (0)=A, '1' means "dead or the odd one out".
-- Widths: x and y are int32, yaw is int16. Each pair distance needs 33 bits, and "spread"
-- (sum of the three pair distances) needs 35 bits. "spread" is only meaningful when all three
-- Procs are alive.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity pose_voter is
  generic (
    TOL_XY      : natural  := 20;
    TOL_YAW     : natural  := 200;
    MAX_SEQ_LAG : natural  := 2;
    BAD_CLKS    : positive := 10_000_000    -- 0.2 s at 50 MHz
  );
  port (
    clk, rst : in  std_logic;
    -- one "alive" flag, one SEQ and one pose per Proc (from serial_channel)
    alive_a, alive_b, alive_c : in std_logic;
    seq_a, seq_b, seq_c       : in std_logic_vector(7 downto 0);
    xa, ya : in signed(31 downto 0);   yawa : in signed(15 downto 0);
    xb, yb : in signed(31 downto 0);   yawb : in signed(15 downto 0);
    xc, yc : in signed(31 downto 0);   yawc : in signed(15 downto 0);
    -- results
    agree_ab, agree_ac, agree_bc : out std_logic;
    spread   : out unsigned(34 downto 0);
    disagree : out std_logic;                   -- '1' while the Procs disagree (before and after INVALID)
    state    : out std_logic_vector(1 downto 0);
    sel      : out std_logic_vector(1 downto 0);
    fault    : out std_logic_vector(2 downto 0);
    out_x, out_y : out signed(31 downto 0);
    out_yaw      : out signed(15 downto 0)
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

  signal ab_s, ac_s, bc_s : std_logic;
  signal d_ab, d_ac, d_bc : unsigned(32 downto 0);
  signal bad_cnt : natural range 0 to BAD_CLKS := 0;
begin
  u_ab : entity work.pose_pair_compare
    generic map (TOL_XY => TOL_XY, TOL_YAW => TOL_YAW, MAX_SEQ_LAG => MAX_SEQ_LAG)
    port map (clk => clk, rst => rst, alive_1 => alive_a, alive_2 => alive_b,
              seq_1 => seq_a, seq_2 => seq_b,
              x1 => xa, y1 => ya, yaw1 => yawa, x2 => xb, y2 => yb, yaw2 => yawb,
              agree => ab_s, dist => d_ab);

  u_ac : entity work.pose_pair_compare
    generic map (TOL_XY => TOL_XY, TOL_YAW => TOL_YAW, MAX_SEQ_LAG => MAX_SEQ_LAG)
    port map (clk => clk, rst => rst, alive_1 => alive_a, alive_2 => alive_c,
              seq_1 => seq_a, seq_2 => seq_c,
              x1 => xa, y1 => ya, yaw1 => yawa, x2 => xc, y2 => yc, yaw2 => yawc,
              agree => ac_s, dist => d_ac);

  u_bc : entity work.pose_pair_compare
    generic map (TOL_XY => TOL_XY, TOL_YAW => TOL_YAW, MAX_SEQ_LAG => MAX_SEQ_LAG)
    port map (clk => clk, rst => rst, alive_1 => alive_b, alive_2 => alive_c,
              seq_1 => seq_b, seq_2 => seq_c,
              x1 => xb, y1 => yb, yaw1 => yawb, x2 => xc, y2 => yc, yaw2 => yawc,
              agree => bc_s, dist => d_bc);

  agree_ab <= ab_s;
  agree_ac <= ac_s;
  agree_bc <= bc_s;
  spread   <= resize(d_ab, 35) + resize(d_ac, 35) + resize(d_bc, 35);

  process (clk)
    variable ab, ac, bc          : boolean;
    variable odd_a, odd_b, odd_c : boolean;
    variable n_alive   : natural range 0 to 3;
    variable raw_state : std_logic_vector(1 downto 0);
    variable sel_v     : std_logic_vector(1 downto 0);
    variable fault_v   : std_logic_vector(2 downto 0);
    variable ox, oy    : signed(31 downto 0);
    variable oyaw      : signed(15 downto 0);
  begin
    if rising_edge(clk) then
      if rst = '1' then
        state <= ST_INVALID;  sel <= SEL_NONE;  fault <= "111";
        disagree <= '0';      bad_cnt <= 0;
        out_x <= (others => '0');  out_y <= (others => '0');  out_yaw <= (others => '0');
      else
        ab := (ab_s = '1');
        ac := (ac_s = '1');
        bc := (bc_s = '1');

        -- how many Procs are alive, and who is the odd one out?
        n_alive := 0;
        if alive_a = '1' then n_alive := n_alive + 1; end if;
        if alive_b = '1' then n_alive := n_alive + 1; end if;
        if alive_c = '1' then n_alive := n_alive + 1; end if;
        odd_a := (not ab) and (not ac);
        odd_b := (not ab) and (not bc);
        odd_c := (not ac) and (not bc);

        -- raw decision (dead Procs are always flagged as faulty)
        raw_state := ST_INVALID;
        sel_v     := SEL_NONE;
        fault_v   := (not alive_c) & (not alive_b) & (not alive_a);

        case n_alive is
          when 3 =>
            if ab and ac and bc then
              raw_state := ST_VALID;
              sel_v := SEL_A;
            elsif ab or ac or bc then
              raw_state := ST_DEGRADED;
              if ab or ac then sel_v := SEL_A; else sel_v := SEL_B; end if;
              if odd_a then fault_v(0) := '1'; end if;
              if odd_b then fault_v(1) := '1'; end if;
              if odd_c then fault_v(2) := '1'; end if;
            else
              fault_v := "111";                 -- nobody agrees with anybody
            end if;
          when 2 =>
            if ab or ac then
              raw_state := ST_DEGRADED;  sel_v := SEL_A;
            elsif bc then
              raw_state := ST_DEGRADED;  sel_v := SEL_B;
            else
              fault_v := "111";                 -- two alive Procs that disagree
            end if;
          when 1 =>
            raw_state := ST_DEGRADED;           -- one Proc alone: nothing to compare with
            if alive_a = '1' then
              sel_v := SEL_A;
            elsif alive_b = '1' then
              sel_v := SEL_B;
            else
              sel_v := SEL_C;
            end if;
          when others =>
            null;                               -- no Proc alive: INVALID
        end case;

        -- pose of the chosen Proc
        if sel_v = SEL_A then
          ox := xa;  oy := ya;  oyaw := yawa;
        elsif sel_v = SEL_B then
          ox := xb;  oy := yb;  oyaw := yawb;
        elsif sel_v = SEL_C then
          ox := xc;  oy := yc;  oyaw := yawc;
        else
          ox := (others => '0');  oy := (others => '0');  oyaw := (others => '0');
        end if;

        -- debounce: INVALID by disagreement must last BAD_CLKS clocks
        if raw_state = ST_INVALID and n_alive >= 2 then
          disagree <= '1';
          if bad_cnt = BAD_CLKS - 1 then        -- confirmed
            state <= ST_INVALID;  sel <= SEL_NONE;  fault <= fault_v;
            out_x <= (others => '0');  out_y <= (others => '0');  out_yaw <= (others => '0');
          else
            bad_cnt <= bad_cnt + 1;             -- not confirmed yet: keep the previous outputs
          end if;
        else
          bad_cnt  <= 0;
          disagree <= '0';
          state <= raw_state;  sel <= sel_v;  fault <= fault_v;
          out_x <= ox;  out_y <= oy;  out_yaw <= oyaw;
        end if;
      end if;
    end if;
  end process;
end architecture;
