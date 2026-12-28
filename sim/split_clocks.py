"""Adjust the board's Verilog so that its simulation can leave out unnecessary clocks.

Usage: split_clocks.py <Verilog from GHDL> <qpi_flash.v> <sdram_simple.v> <output>

See board_top.v for how the clocks are used.  Every change must match exactly as many
times as expected, so that a change to the RTL can't make one silently go missing.
"""
import re, sys

board, flash, sdram = [open(f).read() for f in sys.argv[1:4]]
TOP = "electron_sim_top."


def sub(text, what, pattern, repl, count=1, flags=re.M):
    text, n = re.subn(pattern, repl, text, flags=flags)
    if n != count if count else not n:
        sys.exit("split_clocks.py: %s: expected %s matches, found %d" % (what, count or "some", n))
    return text


def in_module(text, name, what, pattern, repl, count=1):
    m = re.search(r"^module %s\b.*?^endmodule" % name, text, re.M | re.S)
    if not m:
        sys.exit("split_clocks.py: can't find module %s" % name)
    return text[:m.start()] + sub(m.group(0), what, pattern, repl, count) + text[m.end():]


for module, port, clock in (
        (r"t65_Brtl", "clk", "clk_cpu"),
        (r"m6522_Brtl", "clk", "clk_via"),
        (r"mc6845_Brtl", "clock", "clk_crtc"),
        (r"saa5050_Brtl\w*", "clock", "clk_ttxt"),
        (r"saa5050_rom_dual_port_uninitialized\w*", "clock", "clk_ttxt_rom")):
    board = in_module(board, module, clock, r"posedge %s\b" % port, "posedge " + TOP + clock, 0)

# clk_ttxt only runs when this would have been set.
board = sub(board, "clken_ttxt", r"^  assign ttxt_clken = clken_ttxt_12m;",
            "  assign ttxt_clken = clken_ttxt_12m | ~%sall_clocks;" % TOP)
# Counters that can count several clocks at once
board = sub(board, "refresh counter", r"(= sdram_refresh_counter \+ .*)5'b00001;", r"\1%selapsed96;" % TOP)
sdram = sub(sdram, "SDRAM timer", r"timer_r - 1;", "timer_r - %selapsed96;" % TOP)
# The sensitivity list isn't complete.  Synthesis ignores that but simulation doesn't.
sdram = sub(sdram, "SDRAM sensitivity list", r"^always @\(state_r, .*\) begin", "always @* begin")
# Progress messages for its own testbench
flash = sub(flash, "flash messages", r"^ *\$display\(.*\);$", "", 0)

open(sys.argv[4], "w").write(board + flash + sdram)
