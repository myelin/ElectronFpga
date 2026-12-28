# Compile the Electron RTL to C++: VHDL --(GHDL)--> Verilog --(Verilator)--> C++
#
#   make        build build/libelectron_sim.a, the tests and the script runner
#   make test   run the tests
#   make elkulator   build Elkulator with an -rtl option; see README.md
#
# Add PGO=1 to any of these for a slower build of a faster simulator; see README.md.
#
# Needs ghdl, verilator, a C++17 compiler, zlib and python3; see README.md.

# Generated files that are the same however the C++ is compiled go in G, and
# everything else in B.
G := build
ifeq ($(PGO),)
B := build
else ifeq ($(PGO),1)
# Optimize across source files, using the profile that PGO=train records.
B := build/pgo
PROFILE := $(B)/electron_sim.profdata
OPTFLAGS := -flto -fprofile-instr-use=$(abspath $(PROFILE))
else ifeq ($(PGO),train)
B := build/pgo-train
OPTFLAGS := -fprofile-instr-generate
else
$(error PGO must be 1 or unset)
endif

SRC := ../src/common
TOP := electron_sim_top

# In dependency order.
VHDL := \
	$(addprefix $(SRC)/T6502/,T65_Pack.vhd T65_ALU.vhd T65_MCode.vhd) \
	$(G)/T65.vhd \
	$(SRC)/RAM/RAM_20K_DualPort.vhd $(SRC)/RAM/RAM_32K_DualPort.vhd \
	$(SRC)/MC6522/m6522.vhd \
	$(addprefix $(SRC)/mode7/,mc6845.vhd saa5050_rom_dual_port.vhd \
		saa5050_rom_dual_port_uninitialized.vhd saa5050.vhd) \
	$(SRC)/mist_scandoubler.vhd \
	$(SRC)/ElectronULA.vhd \
	rtl/$(TOP).vhd

GHDL ?= ghdl
GHDLFLAGS := --std=93c -fsynopsys -fexplicit --workdir=$(G)/ghdl
CXXFLAGS := -O2 -std=c++17 -Wall $(OPTFLAGS)
VROOT := $(shell verilator --getenv VERILATOR_ROOT)
LIB := $(B)/libelectron_sim.a
ROMS := $(G)/roms/os.rom $(G)/roms/basic.rom

all: $(LIB) $(B)/test_electron $(B)/run_script $(ROMS)

# Each test boots its own machine, so "make -j4 test" runs them in parallel.
TESTS := boot basic modes mode_register frame_rate
test: $(TESTS:%=test-%) test-tape
$(TESTS:%=test-%): test-%: all
	@$(B)/test_electron $(G)/roms $*

# GHDL names instance outputs <label>_<port>, so the output Q of T65's instance
# "alu" collides with its signal ALU_Q.  Relabel the instance in a copy.
$(G)/T65.vhd: $(SRC)/T6502/T65.vhd
	mkdir -p $(G)
	sed 's/^\( *\)alu *: /\1alu_inst : /' $< > $@
	! cmp -s $< $@

test-tape: all $(G)/test.uef
	@$(B)/run_script $(G)/roms tests/tape.script
$(G)/test.uef: tests/make_test_uef.py
	python3 $< $@

$(G)/$(TOP).v: $(VHDL) Makefile
	rm -rf $(G)/ghdl && mkdir -p $(G)/ghdl
	$(GHDL) -a $(GHDLFLAGS) -Wno-hide $(VHDL)
	$(GHDL) --synth $(GHDLFLAGS) -Wno-nowrite --out=verilog $(TOP) > $@.tmp
	mv $@.tmp $@

# Signals called "do" and "break" are only legal in plain Verilog, hence the
# language option.
$(B)/obj/V$(TOP)__ALL.a: $(G)/$(TOP).v rtl/public.vlt $(PROFILE)
	mkdir -p $(B)
	verilator --cc --build -j 0 -O3 --x-assign fast --x-initial fast \
		--default-language 1364-2005 -Wno-fatal -Wno-lint -Wno-style \
		-CFLAGS "-O3 $(OPTFLAGS)" --top-module $(TOP) --Mdir $(B)/obj rtl/public.vlt $<

$(B)/electron_sim.o: electron_sim.cpp electron_sim.h $(B)/obj/V$(TOP)__ALL.a
	$(CXX) $(CXXFLAGS) -c -o $@ $< -I. -I$(B)/obj -isystem $(VROOT)/include -isystem $(VROOT)/include/vltstd

$(B)/uef_tape.o: uef_tape.cpp uef_tape.h electron_sim.h $(PROFILE)
	mkdir -p $(B)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

ifeq ($(PGO),1)
# Record which code runs often while the tape test loads and runs a program.
LLVM_PROFDATA ?= $(if $(filter Darwin,$(shell uname)),xcrun )llvm-profdata
$(PROFILE): $(G)/$(TOP).v rtl/public.vlt electron_sim.cpp uef_tape.cpp electron_sim.h uef_tape.h \
		tests/run_script.cpp tests/tape.script $(ROMS) $(G)/test.uef
	rm -rf $(B)/obj && mkdir -p $(B)
	$(MAKE) PGO=train build/pgo-train/run_script
	LLVM_PROFILE_FILE=$(B)/train.profraw build/pgo-train/run_script $(G)/roms tests/tape.script
	$(LLVM_PROFDATA) merge -o $@ $(B)/train.profraw
endif

# One self-contained archive to link into an emulator (also needs -lz -pthread).
$(LIB): $(B)/electron_sim.o $(B)/uef_tape.o $(B)/obj/V$(TOP)__ALL.a
	rm -f $@
	$(AR) rcs $@ $(B)/electron_sim.o $(B)/uef_tape.o $(B)/obj/*.o

$(B)/%: tests/%.cpp electron_sim.h uef_tape.h $(LIB)
	$(CXX) $(CXXFLAGS) -I. -o $@ $< $(LIB) -lz -pthread

$(G)/roms/os.rom: $(SRC)/ROM/RomOS100.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@
$(G)/roms/basic.rom: $(SRC)/ROM/RomBasic2.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@

elkulator: $(LIB) $(G)/roms/os.rom $(G)/roms/basic.rom
	elkulator/build.sh $(abspath $(LIB))

clean:
	rm -rf $(B)

.PHONY: all test elkulator clean test-tape $(TESTS:%=test-%)
