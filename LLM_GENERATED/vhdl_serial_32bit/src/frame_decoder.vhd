-- frame_decoder.vhd : SYNC SEQ STATUS X(4) Y(4) YAW(2) CRC8   (14 bytes)
-- Integrity checks: UART errors abort the frame, inter-byte timeout (resync),
-- CRC-8, STATUS value range, SEQ continuity (stale = same SEQ, gap = skipped SEQ).
-- Outputs are updated only by a frame that passed every check.
-- Note: choose BYTE_TIMEOUT_CLKS > normal gap between bytes and < gap between frames.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.serial_pkg.all;

entity frame_decoder is
  generic (
    BYTE_TIMEOUT_CLKS : positive := 250_000   -- 5 ms at 50 MHz
  );
  port (
    clk              : in  std_logic;
    rst              : in  std_logic;
    byte_valid       : in  std_logic;
    byte_data        : in  std_logic_vector(7 downto 0);
    uart_err_framing : in  std_logic;
    uart_err_parity  : in  std_logic;
    frame_valid      : out std_logic;                    -- 1 clk pulse
    seq              : out std_logic_vector(7 downto 0);
    status           : out std_logic_vector(7 downto 0);
    x                : out signed(31 downto 0);
    y                : out signed(31 downto 0);
    yaw              : out signed(15 downto 0);
    err_uart         : out std_logic;                    -- pulses below
    err_crc          : out std_logic;
    err_status       : out std_logic;
    err_timeout      : out std_logic;
    seq_stale        : out std_logic;                    -- valid frame, SEQ did not advance
    seq_gap          : out std_logic                     -- valid frame, SEQ skipped values
  );
end entity;

architecture rtl of frame_decoder is
  type state_t is (S_WAIT_SYNC, S_RECV);
  signal state     : state_t := S_WAIT_SYNC;
  signal idx       : natural range 0 to C_FRAME_LEN - 1 := 0;
  signal buf       : byte_array_t := (others => (others => '0'));
  signal crc       : std_logic_vector(7 downto 0) := (others => '0');
  signal timer     : natural range 0 to BYTE_TIMEOUT_CLKS := 0;
  signal last_seq  : std_logic_vector(7 downto 0) := (others => '0');
  signal have_prev : std_logic := '0';
begin
  process (clk)
    variable delta : unsigned(7 downto 0);
  begin
    if rising_edge(clk) then
      frame_valid <= '0'; err_uart <= '0'; err_crc <= '0'; err_status <= '0';
      err_timeout <= '0'; seq_stale <= '0'; seq_gap <= '0';

      if rst = '1' then
        state <= S_WAIT_SYNC; idx <= 0; timer <= 0; have_prev <= '0';

      elsif uart_err_framing = '1' or uart_err_parity = '1' then
        err_uart <= '1'; state <= S_WAIT_SYNC; timer <= 0;

      elsif byte_valid = '1' then
        timer <= 0;
        case state is
          when S_WAIT_SYNC =>
            if byte_data = C_SYNC then
              state <= S_RECV; idx <= 1; crc <= (others => '0');
            end if;

          when S_RECV =>
            buf(idx) <= byte_data;
            if idx < C_FRAME_LEN - 1 then
              crc <= crc8_update(crc, byte_data);      -- bytes 1..12
              idx <= idx + 1;
            else                                       -- byte 13 = received CRC
              state <= S_WAIT_SYNC;
              if byte_data /= crc then
                err_crc <= '1';
              elsif not valid_status(buf(2)) then
                err_status <= '1';
              else
                delta := unsigned(buf(1)) - unsigned(last_seq);
                if have_prev = '1' then
                  if delta = 0 then
                    seq_stale <= '1';
                  elsif delta > 1 then
                    seq_gap <= '1';
                  end if;
                end if;
                last_seq  <= buf(1); have_prev <= '1';
                seq       <= buf(1);
                status    <= buf(2);
                x         <= signed(std_logic_vector'(buf(3) & buf(4) & buf(5) & buf(6)));
                y         <= signed(std_logic_vector'(buf(7) & buf(8) & buf(9) & buf(10)));
                yaw       <= signed(std_logic_vector'(buf(11) & buf(12)));
                frame_valid <= '1';
              end if;
            end if;
        end case;

      elsif state = S_RECV then
        if timer = BYTE_TIMEOUT_CLKS - 1 then
          err_timeout <= '1'; state <= S_WAIT_SYNC; timer <= 0;
        else
          timer <= timer + 1;
        end if;
      end if;
    end if;
  end process;
end architecture;
