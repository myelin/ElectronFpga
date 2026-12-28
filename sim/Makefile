# Compile the Electron RTL to C++: VHDL --(GHDL)--> Verilog --(Verilator)--> C++
#
#   make        build build/libelectron_sim.a, the tests and the script runner
#   make test   run the tests
#   make elkulator   build Elkulator with an -rtl option; see README.md
#
# Options, for any of these; see README.md:
#   PGO=1            slower build of a faster simulator
#   BOARD=1          the whole upgrade board, which is much slower
#   MMC=1            include the SD card interface, which is slower; BOARD=1 has it anyway
#   STEP=verilator   use Verilator's own scheduler, which is much slower
#
# Needs ghdl, verilator, a C++17 compiler, zlib and python3; see README.md.

# Each combination of options is built in its own directory, B.  Files that don't
# depend on the options go in G.
G := build
ifneq ($(filter-out 1,$(MMC)),)
$(error MMC must be 1 or unset)
endif
ifneq ($(filter-out 1,$(BOARD))$(and $(BOARD),$(MMC)),)
$(error BOARD must be 1 or unset, and isn't for use with MMC)
endif
ifneq ($(filter-out verilator,$(STEP)),)
$(error STEP must be verilator or unset)
endif
ifneq ($(filter-out 1 train,$(PGO)),)
$(error PGO must be 1 or unset)
endif
VARIANT := $(if $(BOARD),-board)$(if $(MMC),-mmc)$(if $(STEP),-verilator)
B := $(patsubst build/-%,build/%,build/$(VARIANT)$(if $(PGO),-pgo)$(if $(filter train,$(PGO)),-train))
B := $(patsubst %/,%,$(B))
ifeq ($(PGO),1)
# Optimize across source files, using the profile that PGO=train records.
PROFILE := $(B)/electron_sim.profdata
OPTFLAGS := -flto -fprofile-instr-use=$(abspath $(PROFILE))
else ifeq ($(PGO),train)
OPTFLAGS := -fprofile-instr-generate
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
	$(if $(BOARD),rtl/board_pll.vhd ../src/altera/ElectronULA_max10.vhd,rtl/$(TOP).vhd)

GHDL ?= ghdl
# The Verilog only depends on BOARD and MMC.
V := $(G)$(if $(BOARD),/board)$(if $(MMC),/mmc)
VERILOG := $(if $(BOARD),rtl/board_top.v )$(V)/$(TOP).v
GHDLFLAGS := --std=93c -fsynopsys -fexplicit --workdir=$(V)/ghdl
CXXFLAGS := -O2 -std=c++17 -Wall $(OPTFLAGS) $(if $(STEP),-DVERILATOR_STEP) $(if $(BOARD),-DELECTRON_BOARD)
VROOT := $(shell verilator --getenv VERILATOR_ROOT)
LIB := $(B)/libelectron_sim.a
ROMS := $(G)/roms/os.rom $(G)/roms/basic.rom $(G)/roms/mode7font.rom
HEADERS := electron_sim.h uef_tape.h board.h flash_chip.h sdram_chip.h sd_card.h microcontroller.h tcp_serial.h
OBJECTS := $(addprefix $(B)/,uef_tape.o flash_chip.o sdram_chip.o sd_card.o microcontroller.o tcp_serial.o)

all: $(LIB) $(B)/test_electron $(B)/run_script $(if $(BOARD),$(B)/test_board) $(ROMS)

# Each test boots its own machine, so "make -j4 test" runs them in parallel.
TESTS := boot basic modes mode_register frame_rate stepping
BOARD_TESTS := $(if $(BOARD),flash_roms mega_games_cartridge sideways_ram plus1 mode7 sd_card \
	sdhc_card serial tcp flash_programming board_stepping)
test: $(TESTS:%=test-%) $(BOARD_TESTS:%=test-%) test-tape
$(TESTS:%=test-%): test-%: all
	@$(B)/test_electron $(G)/roms $*

$(BOARD_TESTS:%=test-%): test-%: all $(G)/roms/sd.img
	@$(B)/test_board $(G)/roms $*
$(G)/roms/sd.img: make_sd_image.py tests/make_test_ssd.py
	mkdir -p $(@D)
	python3 tests/make_test_ssd.py $(G)/test.ssd
	python3 make_sd_image.py $@ $(G)/test.ssd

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

ifdef BOARD
$(V)/$(TOP).v: split_clocks.py ../src/altera/qpi_flash.v ../src/altera/sdram_simple.v
endif
$(V)/$(TOP).v: $(VHDL) Makefile
	rm -rf $(V)/ghdl && mkdir -p $(V)/ghdl
	$(GHDL) -a $(GHDLFLAGS) -Wno-hide $(VHDL)
ifdef BOARD
	$(GHDL) --synth $(GHDLFLAGS) -Wno-nowrite --out=verilog ElectronULA_max10 > $(V)/ghdl.v
	python3 split_clocks.py $(V)/ghdl.v ../src/altera/qpi_flash.v ../src/altera/sdram_simple.v $@
else
	$(GHDL) --synth $(GHDLFLAGS) -Wno-nowrite --out=verilog $(if $(MMC),-gIncludeMMC=true) $(TOP) > $@.tmp
	mv $@.tmp $@
endif

# Signals called "do" and "break" are only legal in plain Verilog, hence the
# language option.
$(B)/obj/V$(TOP)__ALL.a: $(VERILOG) rtl/public.vlt $(PROFILE)
	mkdir -p $(B) && rm -rf $(B)/obj
	verilator --cc --build -j 0 -O3 --x-assign fast --x-initial fast \
		--default-language 1364-2005 -Wno-fatal -Wno-lint -Wno-style \
		-CFLAGS "-O3 $(OPTFLAGS)" --top-module $(TOP) --Mdir $(B)/obj rtl/public.vlt $(VERILOG)

$(B)/step.h: gen_step.py $(B)/obj/V$(TOP)__ALL.a
	python3 $< $(B)/obj $@

$(B)/electron_sim.o: electron_sim.cpp $(HEADERS) $(B)/obj/V$(TOP)__ALL.a $(if $(STEP),,$(B)/step.h)
	$(CXX) $(CXXFLAGS) -c -o $@ $< -I. -I$(B) -I$(B)/obj -isystem $(VROOT)/include -isystem $(VROOT)/include/vltstd

$(OBJECTS): $(B)/%.o: %.cpp $(HEADERS) $(PROFILE)
	mkdir -p $(B)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

ifeq ($(PGO),1)
# Record which code runs often while the tape test loads and runs a program.
LLVM_PROFDATA ?= $(if $(filter Darwin,$(shell uname)),xcrun )llvm-profdata
$(PROFILE): $(VERILOG) rtl/public.vlt electron_sim.cpp $(OBJECTS:$(B)/%.o=%.cpp) $(HEADERS) \
		tests/run_script.cpp tests/tape.script $(ROMS) $(G)/test.uef
	rm -rf $(B)/obj && mkdir -p $(B)
	$(MAKE) PGO=train $(B)-train/run_script
	LLVM_PROFILE_FILE=$(B)/train.profraw $(B)-train/run_script $(G)/roms tests/tape.script
	$(LLVM_PROFDATA) merge -o $@ $(B)/train.profraw
endif

# One self-contained archive to link into an emulator (also needs -lz -pthread).
$(LIB): $(B)/electron_sim.o $(OBJECTS) $(B)/obj/V$(TOP)__ALL.a
	rm -f $@
	$(AR) rcs $@ $(B)/electron_sim.o $(OBJECTS) $(B)/obj/*.o

$(B)/test_%: tests/testing.h
$(B)/%: tests/%.cpp $(HEADERS) $(LIB)
	$(CXX) $(CXXFLAGS) -I. -o $@ $< $(LIB) -lz -pthread

$(G)/roms/os.rom: $(SRC)/ROM/RomOS100.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@
$(G)/roms/basic.rom: $(SRC)/ROM/RomBasic2.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@

$(G)/roms/mode7font.rom: $(SRC)/mode7/saa5050_rom_dual_port.vhd extract_rom.py
	mkdir -p $(@D) && python3 extract_rom.py $< $@

elkulator: $(LIB) $(ROMS)
	elkulator/build.sh $(abspath $(LIB))

clean:
	rm -rf $(B)

.PHONY: all test elkulator clean test-tape $(TESTS:%=test-%) $(BOARD_TESTS:%=test-%)
