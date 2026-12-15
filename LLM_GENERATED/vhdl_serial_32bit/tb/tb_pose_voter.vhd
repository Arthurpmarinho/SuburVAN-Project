-- tb_pose_voter.vhd : self-checking testbench for pose_voter (with pose_pair_compare inside)
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_pose_voter is
end entity;

architecture sim of tb_pose_voter is
  constant CLK_T       : time := 10 ns;
  constant TOL_XY      : natural := 20;
  constant TOL_YAW     : natural := 200;
  constant MAX_SEQ_LAG : natural := 2;
  constant BAD_CLKS    : positive := 20;     -- small, to keep the simulation short

  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal alive_a, alive_b, alive_c : std_logic := '1';
  signal seq_a, seq_b, seq_c : std_logic_vector(7 downto 0) := x"0A";
  signal xa, ya : signed(31 downto 0) := (others => '0');
  signal xb, yb : signed(31 downto 0) := (others => '0');
  signal xc, yc : signed(31 downto 0) := (others => '0');
  signal yawa, yawb, yawc : signed(15 downto 0) := (others => '0');
  signal agree_ab, agree_ac, agree_bc, disagree : std_logic;
  signal spread  : unsigned(34 downto 0);
  signal state, sel : std_logic_vector(1 downto 0);
  signal fault   : std_logic_vector(2 downto 0);
  signal out_x, out_y : signed(31 downto 0);
  signal out_yaw : signed(15 downto 0);
begin
  clk <= not clk after CLK_T / 2;

  dut : entity work.pose_voter
    generic map (TOL_XY => TOL_XY, TOL_YAW => TOL_YAW, MAX_SEQ_LAG => MAX_SEQ_LAG, BAD_CLKS => BAD_CLKS)
    port map (clk => clk, rst => rst,
              alive_a => alive_a, alive_b => alive_b, alive_c => alive_c,
              seq_a => seq_a, seq_b => seq_b, seq_c => seq_c,
              xa => xa, ya => ya, yawa => yawa,
              xb => xb, yb => yb, yawb => yawb,
              xc => xc, yc => yc, yawc => yawc,
              agree_ab => agree_ab, agree_ac => agree_ac, agree_bc => agree_bc,
              spread => spread, disagree => disagree,
              state => state, sel => sel, fault => fault,
              out_x => out_x, out_y => out_y, out_yaw => out_yaw);

  stim : process
    variable failures : natural := 0;

    procedure check (cond : boolean; msg : string) is
    begin
      if not cond then
        report "FAIL: " & msg severity error;
        failures := failures + 1;
      end if;
    end procedure;

    procedure set_a (x, y, yaw : integer) is
    begin
      xa <= to_signed(x, 32);  ya <= to_signed(y, 32);  yawa <= to_signed(yaw, 16);
    end procedure;
    procedure set_b (x, y, yaw : integer) is
    begin
      xb <= to_signed(x, 32);  yb <= to_signed(y, 32);  yawb <= to_signed(yaw, 16);
    end procedure;
    procedure set_c (x, y, yaw : integer) is
    begin
      xc <= to_signed(x, 32);  yc <= to_signed(y, 32);  yawc <= to_signed(yaw, 16);
    end procedure;
    procedure set_seq (a, b, c : natural) is
    begin
      seq_a <= std_logic_vector(to_unsigned(a, 8));
      seq_b <= std_logic_vector(to_unsigned(b, 8));
      seq_c <= std_logic_vector(to_unsigned(c, 8));
    end procedure;

    procedure settle is
    begin
      wait for 5 * CLK_T;      -- two register stages: a few clocks are enough (shorter than BAD_CLKS)
    end procedure;
    procedure long_wait is
    begin
      wait for 40 * CLK_T;     -- longer than BAD_CLKS: the debounce has time to confirm
    end procedure;

    procedure expect (st : std_logic_vector(1 downto 0);
                      sl : std_logic_vector(1 downto 0);
                      fl : std_logic_vector(2 downto 0);
                      name : string) is
    begin
      check(state = st, name & ": state");
      check(sel   = sl, name & ": sel");
      check(fault = fl, name & ": fault");
    end procedure;
  begin
    wait for 5 * CLK_T;
    rst <= '0';

    -- 1. all three agree (same SEQ)
    set_a(1000, 2000, 9000);  set_b(1005, 1995, 9010);  set_c(1010, 2005, 8990);
    settle;
    expect("00", "00", "000", "all agree");
    check(agree_ab = '1' and agree_ac = '1' and agree_bc = '1', "all pairs agree");
    check(spread = to_unsigned(40, 35), "spread = 10 + 15 + 15");

    -- 2. C is the odd one out
    set_c(1500, 2000, 9000);
    settle;
    expect("01", "00", "100", "C outlier");

    -- 3. A is the odd one out: output must come from B
    set_a(0, 0, 0);  set_c(1010, 2005, 8990);
    settle;
    expect("01", "01", "001", "A outlier");
    check(out_x = to_signed(1005, 32), "output is the pose of B");

    -- 4. B is the odd one out
    set_a(1000, 2000, 9000);  set_b(5000, 5000, 0);
    settle;
    expect("01", "00", "010", "B outlier");

    -- 5. nobody agrees: first the previous state is kept, then INVALID is confirmed
    set_a(0, 0, 0);  set_b(500, 0, 0);  set_c(0, 500, 0);
    settle;
    expect("01", "00", "010", "none agree, still holding");
    check(disagree = '1', "disagreement is signalled");
    long_wait;
    expect("11", "11", "111", "none agree, confirmed");

    -- 6. recovery is immediate
    set_a(1000, 2000, 9000);  set_b(1005, 1995, 9010);  set_c(1010, 2005, 8990);
    settle;
    expect("00", "00", "000", "recovery");
    check(disagree = '0', "disagreement cleared");

    -- 7. C dead, A and B agree
    alive_c <= '0';
    settle;
    expect("01", "00", "100", "C dead, A and B agree");

    -- 8. C dead, A and B disagree: hold, then confirm
    set_b(3000, 2000, 9000);
    settle;
    expect("01", "00", "100", "C dead, disagree, still holding");
    long_wait;
    expect("11", "11", "111", "C dead, disagree, confirmed");

    -- 9. only B alive
    set_b(1005, 1995, 9010);
    alive_a <= '0';
    settle;
    expect("01", "01", "101", "only B alive");
    check(out_x = to_signed(1005, 32), "output is the pose of B (alone)");

    -- 10. nobody alive: immediate INVALID
    alive_b <= '0';
    settle;
    expect("11", "11", "111", "none alive");

    -- 11. heading wrap-around: +179.90, -179.90 and +179.95 are all within 0.2 degrees
    alive_a <= '1';  alive_b <= '1';  alive_c <= '1';
    set_a(0, 0, 17990);  set_b(0, 0, -17990);  set_c(0, 0, 17995);
    settle;
    expect("00", "00", "000", "yaw wrap-around");

    -- 12. tolerance edge: exactly TOL_XY agrees, TOL_XY + 1 does not
    set_a(0, 0, 0);  set_b(TOL_XY, 0, 0);  set_c(0, 0, 0);
    settle;
    expect("00", "00", "000", "distance = tolerance");
    set_b(TOL_XY + 1, 0, 0);
    settle;
    expect("01", "00", "010", "distance = tolerance + 1");

    -- 12b. positions far beyond 16 bits (2000 km): close poses must still agree
    set_a(200000000, -100000000, 0);
    set_b(200000005, -100000000, 0);
    set_c(200000010, -100000005, 0);
    settle;
    expect("00", "00", "000", "large coordinates agree");
    check(spread = to_unsigned(30, 35), "spread of large coordinates = 5 + 15 + 10");

    -- 12c. opposite extremes of int32: the difference (2^32 - 1) must not overflow
    set_a(integer'high, 0, 0);  set_b(integer'low, 0, 0);  set_c(integer'high, 0, 0);
    settle;
    expect("01", "00", "010", "int32 extremes: B is the odd one out");
    set_a(0, 0, 0);  set_b(0, 0, 0);  set_c(0, 0, 0);

    -- 13. SEQ alignment: A and C already moved to frame 11, B is still on frame 10
    set_b(0, 0, 0);  set_seq(10, 10, 10);
    settle;
    expect("00", "00", "000", "same frame");
    set_a(100, 0, 0);  set_c(100, 0, 0);  set_seq(11, 10, 11);
    settle;
    expect("00", "00", "000", "B one frame behind is tolerated");
    set_b(100, 0, 0);  set_seq(11, 11, 11);
    settle;
    expect("00", "00", "000", "B caught up");

    -- 14. B stuck on frame 11 while A and C reach frame 15
    set_a(500, 0, 0);  set_c(500, 0, 0);  set_seq(15, 11, 15);
    settle;
    expect("01", "00", "010", "B stuck, too far behind");

    if failures = 0 then
      report "ALL TESTS PASSED" severity note;
    else
      report integer'image(failures) & " TEST(S) FAILED" severity error;
    end if;
    finish;
  end process;
end architecture;
