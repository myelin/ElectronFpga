/* Runs the Electron RTL in place of Elkulator's own 6502, ULA and main RAM.
 *
 * The RTL (see electron_sim.h) handles everything below 8000, the keyboard
 * matrix and FExx.  Elkulator still provides paged ROMs, cartridges, the OS ROM,
 * expansion hardware at FC00-FDFF, the window, the keyboard and the sound output.
 *
 * If it was built with BOARD=1, the board has its own ROMs, sideways RAM and expansion
 * hardware too, and Elkulator only provides what the board doesn't.
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "board.h"
#include "electron_sim.h"
#include "tcp_serial.h"
#include "uef_tape.h"

#include <allegro.h> /* before elk.h, which would wrap it in extern "C" */
#include "elk.h"
#include "rtl.h"
#undef printf

extern "C" {
extern BITMAP *b, *b16;
extern int serial_irq, wantsavescrshot;
extern PALETTE elkpal;
uint8_t readkeys(uint16_t addr);
void addsnd(uint8_t dat);
void logvols();
void dosavescrshot();
void pollserial(int cycles);
}

int rtlmode = 0;

static std::unique_ptr<ElectronSim> sim;
static UefTape tape;
static std::string tape_file;
static std::string flash_file, sd_file, serial_port;
static TcpSerial serial;
static int nmi_cycles; // CPU cycles left with NMI asserted
static int sound_high; // clocks for which the sound output was high

// Elkulator keeps track of the paged ROM in its own ULA, which isn't running.
static void select_rom(uint8_t latch)
{
        extrom = (latch & 0xC) != 8;
        if (extrom) rombank = latch;
        else        intrombank = latch;
}

static void poll_hardware(int cycles2mhz)
{
        static int other;
        if (motoron)
        {
                if (fdctime) { fdctime -= cycles2mhz; if (fdctime <= 0) fdccallback(); }
                disctime -= cycles2mhz;
                if (disctime <= 0) { disctime += discspd; disc_poll(); }
        }
        if ((other += cycles2mhz) >= 128)
        {
                other -= 128;
                if (motorspin && !--motorspin) fdcspindown();
                if (plus1 && adctime && (adctime -= 128) <= 0)
                {
                        adctime = 0;
                        plus1stat &= ~0x40;
                }
                if (plus1) pollserial(128);
        }
        sim->set_irq(plus1 && serial_irq);
        if (nmi)
        {
                nmi = 0;
                nmi_cycles = 2;
                sim->set_nmi(true);
        }
}

static void on_clock()
{
        tape.tick(*sim);
        sound_high += sim->sound();
        const uint64_t t = sim->clocks();
        if (!(t & 63)) poll_hardware(8);
        if (!(t & 16383) && !serial_port.empty()) serial.poll(sim->board()->mcu);
        if (!(t & 511)) // 31250Hz, two samples per line as in yield()
        {
                addsnd(sound_high * 0x7F / 512);
                sound_high = 0;
                if (!(t & 1023)) logvols();
        }
}

int rtl_option(const char *name, const char *value)
{
        if (!strcmp(name, "-board-flash"))       flash_file = value;
        else if (!strcmp(name, "-board-sd"))     sd_file = value;
        else if (!strcmp(name, "-board-serial")) serial_port = value;
        else return 0;
        return 1;
}

static void set_up_board()
{
        static bool listening;
        Board *const board = sim->board();
        if (!board)
        {
                if (flash_file.empty() && sd_file.empty() && serial_port.empty()) return;
                throw std::runtime_error("the -board options need this to be built with BOARD=1");
        }
        if (!flash_file.empty()) board->flash.load(flash_file);
        if (!sd_file.empty()) board->sd.insert(sd_file);
        if (!serial_port.empty() && !listening)
        {
                const int port = serial.listen(atoi(serial_port.c_str()));
                fprintf(stderr, "Serial port is on 127.0.0.1 port %d\n", port);
                listening = true;
        }
}

void rtl_reset(int power_on)
{
        if (power_on || !sim)
        {
                sim.reset(new ElectronSim);
                try
                {
                        set_up_board();
                }
                catch (std::exception &e)
                {
                        fprintf(stderr, "RTL: %s\n", e.what());
                        exit(1);
                }
                sim->on_clock = on_clock;
                sim->on_read = [](uint8_t latch, uint16_t addr) {
                        select_rom(latch);
                        return readmem(addr);
                };
                sim->on_write = [](uint8_t latch, uint16_t addr, uint8_t val) {
                        select_rom(latch);
                        writemem(addr, val);
                };
                sim->on_bus_cycle = [](const ElectronSim::BusCycle &) {
                        if (nmi_cycles && !--nmi_cycles) sim->set_nmi(false);
                };
        }
        resetmem();
        sim->reset();
}

static void update_tape()
{
        if (tape_file == tapename) return;
        tape_file = tapename;
        tape = UefTape();
        if (tape_file.empty()) return;
        try
        {
                tape.load(tape_file);
        }
        catch (std::exception &e)
        {
                fprintf(stderr, "RTL tape: %s\n", e.what());
        }
}

static void draw()
{
        const uint8_t *src = sim->frame().data();
        for (int y = 0; y < ElectronSim::kHeight; y++)
                memcpy(b->line[y], src + y * ElectronSim::kWidth, ElectronSim::kWidth);
        for (int y = 0; y < 512; y++) blit(b, b16, 0, y >> 1, 0, y, 640, 1);
        blit(b16, screen, 0, 0, (winsizex - 640) / 2, (winsizey - 512) / 2, 640, 512);
        if (wantsavescrshot) dosavescrshot();
}

void rtl_run_frame()
{
        if (!sim) rtl_reset(1);
        update_tape();
        for (int row = 0; row < 14; row++)
        {
                const int down = readkeys(~(1 << row));
                for (int col = 0; col < 4; col++) sim->set_key(row, col, down >> col & 1);
        }
        sim->run_frames(1);
        draw();
}
