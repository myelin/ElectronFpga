-- Stands in for the Altera PLL: see sim_pll in board_top.v.

library ieee;
use ieee.std_logic_1164.all;

entity max10_pll1 is
    port (
        areset : in  std_logic := '0';
        inclk0 : in  std_logic := '0';
        c0     : out std_logic;
        c1     : out std_logic;
        c2     : out std_logic;
        c3     : out std_logic;
        c4     : out std_logic;
        locked : out std_logic
    );
end;

architecture sim of max10_pll1 is
    component sim_pll is
        port (
            clk_16 : out std_logic;
            clk_96 : out std_logic
        );
    end component;
begin
    pll : component sim_pll port map (clk_16 => c0, clk_96 => c2);
    c1     <= '0';  -- SDRAM chip's clock; sdram_chip.h accounts for its phase
    c3     <= '0';  -- 40MHz and 33MHz are only for VGA
    c4     <= '0';
    locked <= '1';
end;
