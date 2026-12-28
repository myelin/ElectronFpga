# Compile the Electron RTL to C++: VHDL --(GHDL)--> Verilog --(Verilator)--> C++
#
#   make        build build/libelectron_sim.a, the tests and the script runner
#   make test   run the tests
#   make elkulator   build Elkulator with an -rtl option; see README.md
#
# Needs ghdl, verilator, g++, zlib and python3:
#   apt install ghdl verilator g++ python3 zlib1g-dev

B := build
SRC := ../src/common
TOP := electron_sim_top

# In dependency order.
VHDL := \
	$(addprefix $(SRC)/T6502/,T65_Pack.vhd T65_ALU.vhd T65_MCode.vhd) \
	$(B)/T65.vhd \
	$(SRC)/RAM/RAM_20K_DualPort.vhd $(SRC)/RAM/RAM_32K_DualPort.vhd \
	$(SRC)/MC6522/m6522.vhd \
	$(addprefix $(SRC)/mode7/,mc6845.vhd saa5050_rom_dual_port.vhd \
		saa5050_rom_dual_port_uninitialized.vhd saa5050.vhd) \
	$(SRC)/mist_scandoubler.vhd \
	$(SRC)/ElectronULA.vhd \
	rtl/$(TOP).vhd

GHDLFLAGS := --std=93c -fsynopsys -fexplicit --workdir=$(B)/ghdl
CXXFLAGS := -O2 -std=c++17 -Wall
VROOT := $(shell verilator --getenv VERILATOR_ROOT)
VLIB := $(B)/obj/V$(TOP)__ALL.a $(B)/obj/libverilated.a
LIB := $(B)/libelectron_sim.a
ROMS := $(B)/roms/os.rom $(B)/roms/basic.rom

all: $(LIB) $(B)/test_electron $(B)/run_script $(ROMS)

# Each test boots its own machine, so "make -j4 test" runs them in parallel.
TESTS := boot basic modes mode_register frame_rate
test: $(TESTS:%=test-%) test-tape
$(TESTS:%=test-%): test-%: all
	@$(B)/test_electron $(B)/roms $*

# GHDL names instance outputs <label>_<port>, so the output Q of T65's instance
# "alu" collides with its signal ALU_Q.  Relabel the instance in a copy.
$(B)/T65.vhd: $(SRC)/T6502/T65.vhd
	mkdir -p $(B)
	sed 's/^\( *\)alu *: /\1alu_inst : /' $< > $@
	! cmp -s $< $@

test-tape: all $(B)/test.uef
	@$(B)/run_script $(B)/roms tests/tape.script
$(B)/test.uef: tests/make_test_uef.py
	python3 $< $@

$(B)/$(TOP).v: $(VHDL) Makefile
	rm -rf $(B)/ghdl && mkdir -p $(B)/ghdl
	ghdl -a $(GHDLFLAGS) -Wno-hide $(VHDL)
	ghdl --synth $(GHDLFLAGS) -Wno-nowrite --out=verilog $(TOP) > $@.tmp
	mv $@.tmp $@

# Signals called "do" and "break" are only legal in plain Verilog, hence the
# language option.
$(B)/obj/V$(TOP)__ALL.a: $(B)/$(TOP).v rtl/public.vlt
	verilator --cc --build -j 0 -O3 --x-assign fast --x-initial fast \
		--default-language 1364-2005 -Wno-fatal -Wno-lint -Wno-style \
		-CFLAGS "-O3" --top-module $(TOP) --Mdir $(B)/obj rtl/public.vlt $<

$(B)/obj/libverilated.a: $(B)/obj/V$(TOP)__ALL.a ;

$(B)/electron_sim.o: electron_sim.cpp electron_sim.h $(B)/obj/V$(TOP)__ALL.a
	$(CXX) $(CXXFLAGS) -c -o $@ $< -I. -I$(B)/obj -isystem $(VROOT)/include -isystem $(VROOT)/include/vltstd

$(B)/uef_tape.o: uef_tape.cpp uef_tape.h electron_sim.h
	$(CXX) $(CXXFLAGS) -c -o $@ $<

# One self-contained archive to link into an emulator (also needs -lz -pthread).
$(LIB): $(B)/electron_sim.o $(B)/uef_tape.o $(VLIB)
	rm -f $@
	printf 'create $@\naddmod $<\naddmod $(B)/uef_tape.o\n$(foreach l,$(VLIB),addlib $l\n)save\nend\n' | $(AR) -M

$(B)/%: tests/%.cpp electron_sim.h uef_tape.h $(LIB)
	$(CXX) $(CXXFLAGS) -I. -o $@ $< $(LIB) -lz -pthread

$(B)/roms/os.rom: $(SRC)/ROM/RomOS100.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@
$(B)/roms/basic.rom: $(SRC)/ROM/RomBasic2.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@

elkulator: $(LIB)
	elkulator/build.sh

clean:
	rm -rf $(B)

.PHONY: all test elkulator clean test-tape $(TESTS:%=test-%)
