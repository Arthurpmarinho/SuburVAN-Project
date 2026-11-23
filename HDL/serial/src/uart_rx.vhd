-- uart_rx.vhd : 8 data bits, LSB first, optional parity, 1 stop bit
-- Integrity checks: 2-FF synchronizer, start-bit validation (rejects glitches),
-- 3-sample majority vote at mid-bit, framing error (stop bit low),
-- optional parity error, break/stuck-low protection (re-arms only after line is high).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.serial_pkg.all;

entity uart_rx is
  generic (
    PARITY_EN   : boolean := false;
    PARITY_EVEN : boolean := true
  );
  port (
    clk         : in  std_logic;
    rst         : in  std_logic;
    tick_16x    : in  std_logic;
    rx          : in  std_logic;
    data        : out std_logic_vector(7 downto 0);
    data_valid  : out std_logic;  -- 1 clk pulse, byte is good
    err_framing : out std_logic;  -- 1 clk pulse, stop bit was low
    err_parity  : out std_logic   -- 1 clk pulse, parity mismatch
  );
end entity;

architecture rtl of uart_rx is
  type state_t is (S_IDLE, S_START, S_DATA, S_PARITY, S_STOP);
  signal state   : state_t := S_IDLE;
  signal rx_meta : std_logic := '1';
  signal rx_s    : std_logic := '1';
  signal armed   : std_logic := '0';
  signal ph      : unsigned(3 downto 0) := (others => '0');  -- phase inside a bit
  signal bit_idx : unsigned(2 downto 0) := (others => '0');
  signal sh      : std_logic_vector(7 downto 0) := (others => '0');
  signal s1, s2  : std_logic := '1';
  signal par_bad : std_logic := '0';
begin
  process (clk)
    variable maj     : std_logic;
    variable exp_par : std_logic;
  begin
    if rising_edge(clk) then
      data_valid  <= '0';
      err_framing <= '0';
      err_parity  <= '0';
      rx_meta <= rx;
      rx_s    <= rx_meta;

      if rst = '1' then
        state <= S_IDLE; armed <= '0'; ph <= (others => '0');
        bit_idx <= (others => '0'); par_bad <= '0';

      elsif state = S_IDLE then
        if rx_s = '1' then
          armed <= '1';
        elsif armed = '1' then          -- falling edge
          state <= S_START; ph <= (others => '0'); armed <= '0';
        end if;

      elsif tick_16x = '1' then
        ph <= ph + 1;                    -- wraps 15 -> 0, one wrap per bit
        if ph = 7 then s1 <= rx_s; end if;
        if ph = 8 then s2 <= rx_s; end if;
        if ph = 9 then                   -- decide on the middle of the bit
          maj := (s1 and s2) or (s1 and rx_s) or (s2 and rx_s);
          case state is
            when S_START =>
              if maj = '0' then
                state <= S_DATA; bit_idx <= (others => '0'); par_bad <= '0';
              else
                state <= S_IDLE;         -- glitch, not a real start bit
              end if;
            when S_DATA =>
              sh <= maj & sh(7 downto 1);
              if bit_idx = 7 then
                if PARITY_EN then state <= S_PARITY; else state <= S_STOP; end if;
              end if;
              bit_idx <= bit_idx + 1;
            when S_PARITY =>
              exp_par := parity_xor(sh);
              if not PARITY_EVEN then exp_par := not exp_par; end if;
              if maj /= exp_par then par_bad <= '1'; end if;
              state <= S_STOP;
            when S_STOP =>
              if maj = '0' then
                err_framing <= '1';
              elsif par_bad = '1' then
                err_parity <= '1';
              else
                data <= sh; data_valid <= '1';
              end if;
              state <= S_IDLE; armed <= '0';
            when others =>
              state <= S_IDLE;
          end case;
        end if;
      end if;
    end if;
  end process;
end architecture;
