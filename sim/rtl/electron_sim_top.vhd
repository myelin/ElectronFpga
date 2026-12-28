-- Simulation top level: internal 6502 + ULA, configured as in
-- src/altera/ElectronULA_max10.vhd, with the board's flash, SDRAM and level
-- shifters replaced by a simple byte-wide bus that is serviced from C++.
--
-- Differences from the real board: no Mode 7 (it needs the 96MHz teletext
-- clock), no Mega Games Cartridge / Plus 1 / USB serial logic.

library ieee;
use ieee.std_logic_1164.all;

entity electron_sim_top is
    generic (
        -- The 6522 at FCB0 that drives the SD card
        IncludeMMC  : boolean := false
    );
    port (
        clk_16M00   : in  std_logic;
        -- The same clock, but only pulsed when bus_clken is set.  All of T65's
        -- registers are gated by its Enable input, so this behaves identically
        -- and saves Verilator evaluating the CPU on every 16MHz cycle.
        clk_cpu     : in  std_logic;
        rst_n       : in  std_logic;

        -- CPU bus.  bus_din must be valid at the rising edge when bus_clken is
        -- set.  It is ignored when the ULA is supplying the data.
        bus_addr    : out std_logic_vector(15 downto 0);
        bus_din     : in  std_logic_vector(7 downto 0);
        bus_dout    : out std_logic_vector(7 downto 0);
        bus_rdata   : out std_logic_vector(7 downto 0);  -- what the CPU reads
        bus_rnw     : out std_logic;
        bus_sync    : out std_logic;
        bus_clken   : out std_logic;  -- the CPU cycle ends at the next rising edge
        rom_latch   : out std_logic_vector(3 downto 0);

        ext_irq_n   : in  std_logic;
        ext_nmi_n   : in  std_logic;

        -- Active low key columns for the rows selected by bus_addr(13 downto 0)
        kbd         : in  std_logic_vector(3 downto 0);

        red         : out std_logic;
        green       : out std_logic;
        blue        : out std_logic;
        csync       : out std_logic;
        sound       : out std_logic;
        caps        : out std_logic;
        motor       : out std_logic;
        cas_in      : in  std_logic;
        cas_out     : out std_logic;

        sd_miso     : in  std_logic;
        sd_ss       : out std_logic;
        sd_clk      : out std_logic;
        sd_mosi     : out std_logic
    );
end;

architecture rtl of electron_sim_top is
    signal cpu_a       : std_logic_vector(23 downto 0);
    signal cpu_din     : std_logic_vector(7 downto 0);
    signal cpu_dout    : std_logic_vector(7 downto 0);
    signal cpu_rnw     : std_logic;
    signal irq_n       : std_logic;
    signal cpu_irq_n   : std_logic;
    signal ula_dout    : std_logic_vector(7 downto 0);
    signal ula_en      : std_logic;
    signal ula_clken   : std_logic;
    signal cpu_clken   : std_logic := '0';
    signal turbo       : std_logic_vector(1 downto 0);
    signal r, g, b     : std_logic_vector(3 downto 0);
begin
    -- As on the board with AdvanceExternalClock: the CPU moves on one 16MHz
    -- cycle after the ULA has sampled the bus.
    process (clk_16M00)
    begin
        if rising_edge(clk_16M00) then
            cpu_clken <= ula_clken;
        end if;
    end process;

    cpu_irq_n <= irq_n and ext_irq_n;
    cpu_din <= ula_dout when ula_en = '1' else bus_din;

    cpu_core : entity work.T65
    port map (
        Mode    => "00",
        Abort_n => '1',
        SO_n    => '1',
        Res_n   => rst_n,
        Enable  => cpu_clken,
        Clk     => clk_cpu,
        Rdy     => '1',
        IRQ_n   => cpu_irq_n,
        NMI_n   => ext_nmi_n,
        R_W_n   => cpu_rnw,
        Sync    => bus_sync,
        A       => cpu_a,
        DI      => cpu_din,
        DO      => cpu_dout
    );

    ula : entity work.ElectronULA
    generic map (
        IncludeMMC       => IncludeMMC,
        Include32KRAM    => true,
        IncludeVGA       => false,
        IncludeJafaMode7 => false,
        UseClockMux      => true
    )
    port map (
        clk_16M00 => clk_16M00,
        clk_32M00 => '0',
        clk_33M33 => '0',
        clk_40M00 => '0',
        addr      => cpu_a(15 downto 0),
        data_in   => cpu_dout,
        data_out  => ula_dout,
        data_en   => ula_en,
        R_W_n     => cpu_rnw,
        RST_n     => rst_n,
        IRQ_n     => irq_n,
        NMI_n     => ext_nmi_n,
        ROM_n     => open,
        red       => r,
        green     => g,
        blue      => b,
        vsync     => open,
        hsync     => csync,
        sound     => sound,
        kbd       => kbd,
        SDMISO    => sd_miso,
        SDSS      => sd_ss,
        SDCLK     => sd_clk,
        SDMOSI    => sd_mosi,
        casIn     => cas_in,
        casOut    => cas_out,
        caps      => caps,
        motor     => motor,
        rom_latch => rom_latch,
        mode_init => "00",
        cpu_clken_out => ula_clken,
        cpu_clk_out   => open,
        turbo     => turbo,
        turbo_out => turbo
    );

    bus_addr  <= cpu_a(15 downto 0);
    bus_dout  <= cpu_dout;
    bus_rdata <= cpu_din;
    bus_rnw   <= cpu_rnw;
    bus_clken <= cpu_clken;
    red       <= r(3);
    green     <= g(3);
    blue      <= b(3);
end;
