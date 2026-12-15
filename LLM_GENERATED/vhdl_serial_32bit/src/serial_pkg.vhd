-- serial_pkg.vhd : frame constants and classic integrity helpers
-- Frame (14 bytes): SYNC SEQ STATUS X(4 bytes) Y(4 bytes) YAW(2 bytes) CRC8
-- X and Y: int32, YAW: int16, big-endian (high byte first), two's complement
-- CRC-8: poly 0x07, init 0x00, MSB first, over bytes 1..12 (SEQ..YAW low byte)
library ieee;
use ieee.std_logic_1164.all;

package serial_pkg is
  constant C_SYNC            : std_logic_vector(7 downto 0) := x"AA";
  constant C_FRAME_LEN       : natural := 14;
  constant C_STATUS_OK       : std_logic_vector(7 downto 0) := x"00";
  constant C_STATUS_DEGRADED : std_logic_vector(7 downto 0) := x"01";
  constant C_STATUS_FAIL     : std_logic_vector(7 downto 0) := x"03";

  type byte_array_t is array (0 to C_FRAME_LEN - 1) of std_logic_vector(7 downto 0);

  function crc8_update(crc : std_logic_vector(7 downto 0);
                       data : std_logic_vector(7 downto 0)) return std_logic_vector;
  function parity_xor(data : std_logic_vector) return std_logic;
  function valid_status(s : std_logic_vector(7 downto 0)) return boolean;
end package;

package body serial_pkg is
  function crc8_update(crc : std_logic_vector(7 downto 0);
                       data : std_logic_vector(7 downto 0)) return std_logic_vector is
    variable c : std_logic_vector(7 downto 0) := crc xor data;
  begin
    for i in 0 to 7 loop
      if c(7) = '1' then
        c := (c(6 downto 0) & '0') xor x"07";
      else
        c := c(6 downto 0) & '0';
      end if;
    end loop;
    return c;
  end function;

  -- '1' when the number of ones is odd (this is the even-parity bit value)
  function parity_xor(data : std_logic_vector) return std_logic is
    variable p : std_logic := '0';
  begin
    for i in data'range loop
      p := p xor data(i);
    end loop;
    return p;
  end function;

  function valid_status(s : std_logic_vector(7 downto 0)) return boolean is
  begin
    return s = C_STATUS_OK or s = C_STATUS_DEGRADED or s = C_STATUS_FAIL;
  end function;
end package body;
