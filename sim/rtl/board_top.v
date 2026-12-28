// Simulation top level for the whole board: ElectronULA_max10.vhd, with the pins of
// its flash, SDRAM, SD card and microcontroller brought out for C++ to connect to
// models of them.  The names in common with electron_sim_top.vhd mean the same.
//
// There is one clock input for each part of the design, so that C++ only needs to
// clock what could change.  split_clocks.py connects them.  A part's clock edge can be
// left out if all of its registers would have kept their values, so:
//
//   clk_16M00     every 16MHz clock
//   clk_cpu       when bus_clken is set
//   clk_via       when via_clken is set
//   clk_crtc      when crtc_clken is set
//   clk_96M00     see quiet96
//   clk_ttxt      every eighth 96MHz clock, when the RTL's clken_ttxt would be set
//   clk_ttxt_rom  the 96MHz clock before each of those, as the character ROM's address
//                 has settled by then, and also while it is being loaded
//
// If all_clocks is set, every clock must run all of the time, as on the board.

module electron_sim_top(
    input         clk_16M00,
    input         clk_cpu,
    input         clk_via,
    input         clk_crtc,
    input         clk_96M00,
    input         clk_ttxt,
    input         clk_ttxt_rom,
    input         all_clocks,
    output        via_clken,
    output        crtc_clken,

    // The number of 96MHz clocks, from now on, that would do nothing but count, or 31
    // if there's no limit.  They can be replaced by one clock with elapsed96 set to how
    // many it stands for, which also applies to the clock after them if a change of
    // inputs makes that one necessary.
    output [4:0]  quiet96,
    input  [4:0]  elapsed96,

    input         rst_n,        // the reset line, apart from the board's own reset
    output        rst_out_n,
    output        memory_ready, // SDRAM controller initialised, and character ROM loaded

    // CPU bus.  bus_din is what the Electron's motherboard supplies.
    output [15:0] bus_addr,
    input  [7:0]  bus_din,
    output [7:0]  bus_dout,
    output [7:0]  bus_rdata,
    output        bus_rnw,
    output        bus_sync,
    output        bus_clken,
    output        bus_external, // reading, and nothing on the board is supplying the data
    output [3:0]  rom_latch,
    input         ext_irq_n,
    input         ext_nmi_n,

    input  [3:0]  kbd,
    output        red,
    output        green,
    output        blue,
    output        csync,
    output        mode7,
    output        sound,
    output        caps,
    output        motor,
    input         cas_in,
    output        cas_out,

    input         sd_miso,
    output        sd_ss,
    output        sd_clk,
    output        sd_mosi,

    // The flash's clock comes from a DDR output, so has a level for each half of a
    // 96MHz clock.
    output        flash_nce,
    output        flash_sck_first,
    output        flash_sck_second,
    output [3:0]  flash_io,
    input  [3:0]  flash_out,
    input  [3:0]  flash_oe,

    output        sdram_cke,
    output [3:0]  sdram_cmd,    // CS, RAS, CAS, WE
    output [1:0]  sdram_ba,
    output [12:0] sdram_a,
    output [1:0]  sdram_dqm,
    output [15:0] sdram_dq,
    input  [15:0] sdram_out,
    input         sdram_oe,

    input         mcu_ss,
    input         mcu_sck,
    input         mcu_mosi,
    output        mcu_miso
);
    wire [15:0] addr;
    wire [7:0]  data;
    tri1 [3:0]  io;             // pulled up by the flash chip or the board
    wire [15:0] dq;
    wire        d_dir, d_noe, irq_out_n, caps_n;

    // The level shifter between the motherboard's data bus and the FPGA
    assign bus_external = d_dir & ~d_noe & bus_rnw;
    assign data = bus_external ? bus_din : 8'bz;

    assign io[0] = flash_oe[0] ? flash_out[0] : 1'bz;
    assign io[1] = flash_oe[1] ? flash_out[1] : 1'bz;
    assign io[2] = flash_oe[2] ? flash_out[2] : 1'bz;
    assign io[3] = flash_oe[3] ? flash_out[3] : 1'bz;
    assign dq = sdram_oe ? sdram_out : 16'bz;
    assign flash_io = io;
    assign sdram_dq = dq;

    assign bus_addr = addr;
    assign bus_rdata = data;
    assign bus_dout = board.cpu_data_out;
    assign bus_clken = board.cpu_clken;
    assign bus_sync = board.gencpu_t65core.sync;
    assign rom_latch = board.rom_latch;
    assign via_clken = board.ula.via4_clken;
    assign crtc_clken = board.ula.crtc_clken | board.ula.crtc_enable;
    assign mode7 = board.ula.mode7_enable;
    assign sound = board.sound_bit;
    assign caps = ~caps_n;      // drives the low side of the LED
    assign flash_sck_first = board.flash_controller.sck_ddr_buf.first;
    assign flash_sck_second = board.flash_controller.sck_ddr_buf.second;
    assign memory_ready = board.sdram_controller.ready_r & board.char_rom_loaded;

    ElectronULA_max10 board(
        .clk_in(clk_16M00), .clk_osc(clk_16M00),
        .flash_nCE(flash_nce), .flash_SCK(),
        .flash_IO0(io[0]), .flash_IO1(io[1]), .flash_IO2(io[2]), .flash_IO3(io[3]),
        .sdram_DQ(dq), .sdram_A(sdram_a), .sdram_BA(sdram_ba),
        .sdram_nCS(sdram_cmd[3]), .sdram_nRAS(sdram_cmd[2]),
        .sdram_nCAS(sdram_cmd[1]), .sdram_nWE(sdram_cmd[0]),
        .sdram_CLK(), .sdram_CKE(sdram_cke),
        .sdram_UDQM(sdram_dqm[1]), .sdram_LDQM(sdram_dqm[0]),
        .addr(addr), .data(data), .D_buf_nOE(d_noe), .D_buf_DIR(d_dir),
        .RnW_in(1'b1), .RnW_out(bus_rnw),
        // Reset and IRQ are open collector lines on the motherboard.
        .RST_n_out(rst_out_n), .RST_n_in(rst_out_n & rst_n),
        .IRQ_n_out(irq_out_n), .IRQ_n_in(irq_out_n & ext_irq_n),
        .NMI_n_in(ext_nmi_n),
        .red(red), .green(green), .blue(blue), .csync(csync),
        .kbd(kbd), .caps(caps_n), .casIn(cas_in), .casOut(cas_out), .casMO(motor),
        .sd_CLK_SCK(sd_clk), .sd_CMD_MOSI(sd_mosi), .sd_DAT0_MISO(sd_miso), .sd_DAT3_nCS(sd_ss),
        .mcu_debug_RXD(1'b1), .mcu_debug_TXD(1'b0),
        .mcu_MOSI(mcu_mosi), .mcu_MISO(mcu_miso), .mcu_SCK(mcu_sck), .mcu_SS(mcu_ss)
    );

    // Work out quiet96.
    wire [4:0]  refresh = board.sdram_refresh_counter;  // starts a refresh at 24, stops at 31
    wire [31:0] timer = board.sdram_controller.timer_r;
    wire busy =
        // Starting up
        board.memory_reset_96 | ~board.char_rom_loaded
        // Finding out that a CPU cycle has finished, and acting on it
        | board.cpu_clken_96_sync != {3{board.cpu_clken_16_sync}}
        | board.start_read_96 | board.start_write_96
        | board.sdram_access | board.sdram_refreshing
        | (timer == 0 & board.sdram_controller.state_r != 5)            // not ST_IDLE
        | board.flash_controller.reset_state != 10                      // not RESET_DONE
        | board.flash_controller.reading | board.flash_passthrough
        // Talking to the microcontroller, or hasn't seen the end of that
        | ~mcu_ss | board.mcu_ss_sync != 3'b111;
    wire [4:0] quiet_refresh = refresh < 24 ? 24 - refresh : refresh == 24 ? 5'd0 :
                               refresh == 31 ? 5'd31 : 31 - refresh;
    wire [4:0] quiet_timer = timer == 0 ? 5'd31 : timer > 30 ? 5'd30 : timer[4:0];
    assign quiet96 = busy ? 5'd0 : quiet_refresh < quiet_timer ? quiet_refresh : quiet_timer;
endmodule

module sim_pll(output clk_16, output clk_96);
    assign clk_16 = electron_sim_top.clk_16M00;
    assign clk_96 = electron_sim_top.clk_96M00;
endmodule

// Altera's DDR output, with its two levels kept separate, as only C++ looks at them
module altddio_out(input datain_h, input datain_l, input outclock, output dataout);
    parameter width = 1;
    reg first = 0;
    reg second = 0;
    always @(posedge outclock) begin
        first <= datain_h;
        second <= datain_l;
    end
    assign dataout = second;
endmodule
