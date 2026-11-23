-- tb_pose_voter.vhd : self-checking testbench for pose_voter
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_pose_voter is
end entity;

architecture sim of tb_pose_voter is
  constant CLK_T   : time := 10 ns;
  constant TOL_XY  : natural := 20;
  constant TOL_YAW : natural := 200;

  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal alive_a, alive_b, alive_c : std_logic := '1';
  signal xa, ya, yawa : signed(15 downto 0) := (others => '0');
  signal xb, yb, yawb : signed(15 downto 0) := (others => '0');
  signal xc, yc, yawc : signed(15 downto 0) := (others => '0');
  signal agree_ab, agree_ac, agree_bc : std_logic;
  signal spread  : unsigned(19 downto 0);
  signal state, sel : std_logic_vector(1 downto 0);
  signal fault   : std_logic_vector(2 downto 0);
  signal out_x, out_y, out_yaw : signed(15 downto 0);
begin
  clk <= not clk after CLK_T / 2;

  dut : entity work.pose_voter
    generic map (TOL_XY => TOL_XY, TOL_YAW => TOL_YAW)
    port map (clk => clk, rst => rst,
              alive_a => alive_a, alive_b => alive_b, alive_c => alive_c,
              xa => xa, ya => ya, yawa => yawa,
              xb => xb, yb => yb, yawb => yawb,
              xc => xc, yc => yc, yawc => yawc,
              agree_ab => agree_ab, agree_ac => agree_ac, agree_bc => agree_bc,
              spread => spread, state => state, sel => sel, fault => fault,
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
      xa <= to_signed(x, 16);  ya <= to_signed(y, 16);  yawa <= to_signed(yaw, 16);
    end procedure;
    procedure set_b (x, y, yaw : integer) is
    begin
      xb <= to_signed(x, 16);  yb <= to_signed(y, 16);  yawb <= to_signed(yaw, 16);
    end procedure;
    procedure set_c (x, y, yaw : integer) is
    begin
      xc <= to_signed(x, 16);  yc <= to_signed(y, 16);  yawc <= to_signed(yaw, 16);
    end procedure;

    procedure settle is
    begin
      wait for 3 * CLK_T;     -- outputs are registered: wait a few clocks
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

    -- 1. all three agree
    set_a(1000, 2000, 9000);  set_b(1005, 1995, 9010);  set_c(1010, 2005, 8990);
    settle;
    expect("00", "00", "000", "all agree");
    check(agree_ab = '1' and agree_ac = '1' and agree_bc = '1', "all pairs agree");
    check(spread = to_unsigned(40, 20), "spread = 10 + 15 + 15");
    check(out_x = to_signed(1000, 16), "output is the pose of A");

    -- 2. C is the odd one out
    set_c(1500, 2000, 9000);
    settle;
    expect("01", "00", "100", "C outlier");

    -- 3. A is the odd one out: output must come from B
    set_a(0, 0, 0);  set_c(1010, 2005, 8990);
    settle;
    expect("01", "01", "001", "A outlier");
    check(out_x = to_signed(1005, 16), "output is the pose of B");

    -- 4. B is the odd one out
    set_a(1000, 2000, 9000);  set_b(5000, 5000, 0);
    settle;
    expect("01", "00", "010", "B outlier");

    -- 5. nobody agrees
    set_a(0, 0, 0);  set_b(500, 0, 0);  set_c(0, 500, 0);
    settle;
    expect("11", "11", "111", "none agree");

    -- 6. C dead, A and B agree
    set_a(1000, 2000, 9000);  set_b(1005, 1995, 9010);
    alive_c <= '0';
    settle;
    expect("01", "00", "100", "C dead, A and B agree");

    -- 7. C dead, A and B disagree
    set_b(3000, 2000, 9000);
    settle;
    expect("11", "11", "111", "C dead, A and B disagree");

    -- 8. only B alive
    set_b(1005, 1995, 9010);
    alive_a <= '0';
    settle;
    expect("01", "01", "101", "only B alive");
    check(out_x = to_signed(1005, 16), "output is the pose of B (alone)");

    -- 9. nobody alive
    alive_b <= '0';
    settle;
    expect("11", "11", "111", "none alive");

    -- 10. heading wrap-around: +179.90, -179.90 and +179.95 are all within 0.2 degrees
    alive_a <= '1';  alive_b <= '1';  alive_c <= '1';
    set_a(0, 0, 17990);  set_b(0, 0, -17990);  set_c(0, 0, 17995);
    settle;
    expect("00", "00", "000", "yaw wrap-around");

    -- 11. tolerance edge: exactly TOL_XY agrees, TOL_XY + 1 does not
    set_a(0, 0, 0);  set_b(TOL_XY, 0, 0);  set_c(0, 0, 0);
    settle;
    expect("00", "00", "000", "distance = tolerance");
    set_b(TOL_XY + 1, 0, 0);
    settle;
    expect("01", "00", "010", "distance = tolerance + 1");

    if failures = 0 then
      report "ALL TESTS PASSED" severity note;
    else
      report integer'image(failures) & " TEST(S) FAILED" severity error;
    end if;
    finish;
  end process;
end architecture;
