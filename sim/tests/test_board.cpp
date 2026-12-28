// Tests for the parts of the upgrade board outside the ULA.
// Usage: test_board <directory containing the ROMs and sd.img> [test name]
// Set UPDATE=1 to save new reference pictures for Mode 7, after changing it.
#include <arpa/inet.h>
#include <fcntl.h>
#include <fstream>
#include <iterator>
#include <sys/socket.h>
#include <unistd.h>

#include "tcp_serial.h"
#include "testing.h"

static std::vector<uint8_t> read_file(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    const std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), {});
    check(!d.empty(), "can't read " + path);
    return d;
}

static void check_chips(ElectronSim &e) {
    check(!e.board()->flash.errors(), "the flash got a command that it can't do");
    check(!e.board()->sdram.errors(), "the SDRAM got a command that isn't allowed");
}

// Machine code, run with interrupts off so that it can page ROMs
struct Code {
    std::vector<uint8_t> bytes{0x78};
    Code &add(std::initializer_list<int> b) {
        bytes.insert(bytes.end(), b.begin(), b.end());
        return *this;
    }
    Code &store(int value, int addr) { return add({0xa9, value, 0x8d, addr & 0xff, addr >> 8}); }
    Code &select(int slot) { return store(0x0c, 0xfe05).store(slot, 0xfe05); }
    Code &copy_page(int from, int to) { // LDX #0: LDA from,X: STA to,X: INX: BNE
        return add({0xa2, 0, 0xbd, from & 0xff, from >> 8, 0x9d, to & 0xff, to >> 8, 0xe8, 0xd0, 0xf7});
    }
    void run(ElectronSim &e) {
        select(10).store(0x5a, 0x1fff).add({0x58, 0x60});
        for (size_t i = 0; i < bytes.size(); i++) e.poke(0x2000 + i, bytes[i]);
        e.poke(0x1fff, 0);
        e.type("CALL&2000\n");
        for (int i = 0; e.peek(0x1fff) != 0x5a; i++) {
            check(i < 50, "the test's code didn't finish");
            e.run_frames(1);
        }
    }
};

static uint8_t pattern(uint32_t a) { return (a * 2654435761u) >> 24; }

static void check_page(ElectronSim &e, int page, uint32_t seed, const std::string &what) {
    for (int i = 0; i < 256; i++)
        check(e.peek(page + i) == pattern(seed + i), what + " read wrongly");
}

static void test_flash_roms() {
    ElectronSim e;
    boot(e);
    static const int slots[] = {0, 1, 12, 13, 14, 15};
    // Fill them after booting, so that the OS doesn't take any notice.
    for (int a = 0; a < 0x40000; a++) e.board()->flash.poke(a, pattern(a));
    Code c;
    int to = 0x3000;
    for (int s : slots) {
        c.select(s).copy_page(0x8000, to).copy_page(0xbf00, to + 0x100);
        to += 0x200;
    }
    c.run(e);
    to = 0x3000;
    for (int s : slots) {
        check_page(e, to, s << 14, "ROM " + std::to_string(s));
        check_page(e, to + 0x100, (s << 14) + 0x3f00, "ROM " + std::to_string(s));
        to += 0x200;
    }
    check_chips(e);
}

static void test_mega_games_cartridge() {
    ElectronSim e;
    boot(e);
    for (uint32_t a = 0x400000; a < 0x800000; a++) e.board()->flash.poke(a, pattern(a));
    static const struct { int slot, bank, control; uint32_t addr; } cases[] = {
        {2, 0, 0, Board::mgc_address(0, 2)},
        {3, 0, 0, Board::mgc_address(0, 3)},
        {2, 5, 0, Board::mgc_address(5, 2)},
        {3, 127, 0, Board::mgc_address(127, 3)},
        // With bit 2 set, bit 1 says which half of the ROMs both slots are from.
        {2, 6, 4, Board::mgc_address(6, 3)},
        {3, 6, 4, Board::mgc_address(6, 3)},
        {2, 7, 6, Board::mgc_address(7, 2)},
        {3, 7, 6, Board::mgc_address(7, 2)},
    };
    Code c;
    int to = 0x3000;
    for (const auto &x : cases) {
        c.store(x.bank, 0xfc00).store(x.control, 0xfc08).select(x.slot).copy_page(0xa100, to);
        to += 0x100;
    }
    c.store(0, 0xfc00).store(0, 0xfc08).run(e);
    to = 0x3000;
    for (const auto &x : cases) {
        check_page(e, to, x.addr + 0x2100,
                   "ROM " + std::to_string(x.slot) + " bank " + std::to_string(x.bank));
        to += 0x100;
    }
    check_chips(e);
}

static void test_sideways_ram() {
    ElectronSim e;
    boot(e);
    Code c;
    for (int i = 0; i < 256; i++) {
        for (int s = 4; s < 8; s++) {
            e.poke(0x3000 + (s - 4) * 0x100 + i, pattern(s * 1000 + i));
            e.board()->poke_sideways(s, 0x3f00 + i, pattern(s * 2000 + i));
            e.board()->poke_sideways(s, 0x1300 + i, 0xee);
        }
    }
    // Write to all four before reading any of them.
    for (int s = 4; s < 8; s++) c.select(s).copy_page(0x3000 + (s - 4) * 0x100, 0x9200);
    for (int s = 4; s < 8; s++)
        c.select(s).copy_page(0x9200, 0x4000 + s * 0x100).copy_page(0xbf00, 0x5000 + s * 0x100);
    c.run(e);
    for (int s = 4; s < 8; s++) {
        const std::string what = "RAM " + std::to_string(s);
        check_page(e, 0x4000 + s * 0x100, s * 1000, what);
        check_page(e, 0x5000 + s * 0x100, s * 2000, what + " (filled by C++)");
        for (int i = 0; i < 256; i++) {
            check(e.board()->peek_sideways(s, 0x1200 + i) == pattern(s * 1000 + i), what + " written wrongly");
            check(e.board()->peek_sideways(s, 0x1300 + i) == 0xee, what + " was written in the wrong place");
        }
    }
    check_chips(e);
}

static void test_plus1() {
    ElectronSim e;
    boot(e);
    // Nothing is plugged in to the ports, so the status register's bits are all high.
    // The motherboard doesn't have one.
    const auto os = read_file(rom_dir + "/os.rom"), basic = read_file(rom_dir + "/basic.rom");
    e.on_read = [&](uint8_t, uint16_t a) -> uint8_t {
        return a >> 8 == 0xfc ? 0 : a >= 0xc000 ? os[a & 0x3fff] : basic[a & 0x3fff];
    };
    e.type("P.?&FC71,?&FC72\n");
    e.run_frames(5);
    check_text(e, 40, 10, "\n         0       255\n");
}

static const char kMode7Page[7][41] = {
    "\x81" "Red \x82Green \x83Yellow \x84" "Blue \x85Magenta \x86" "Cyan",
    "\x8d\x86" "Double height",
    "\x8d\x86" "Double height",
    "\x91\xa1\xa2\xa4\xa8\xb0\xe0\xff\x9a\xff\xff\xb7\x94\x9e\xff\xac graphics",
    "\x84\x9d\x87White on blue  \x9c \x88" "flashing",
    "abcdefghijklmnopqrstuvwxyz 0123456789 #",
    "\x98" "concealed 0123456789012345678901234567"};

static void mode7_on(ElectronSim &e) {
    e.type("*MODE7ON\n");
    e.run_frames(5);
    e.reset();
}

static void show_mode7_page(ElectronSim &e) {
    for (int row = 0; row < 7; row++)
        for (int i = 0; kMode7Page[row][i]; i++) e.poke(0x7c00 + (18 + row) * 40 + i, kMode7Page[row][i]);
}

// The reference pictures have every character one line too low, and a white block to the
// left of the double height text.  That's what the RTL does: load_mode7_char_rom in
// ElectronULA_max10.vhd puts each byte of the font at the address after the right one.
static void test_mode7() {
    ElectronSim e;
    e.load_rom(15, "../roms/M7_191.rom");
    boot(e);
    mode7_on(e);
    e.run_frames(100);
    show_mode7_page(e);
    // Both fields, as the character rounding is different
    e.run_frames(3);
    for (const std::string field : {"1", "2"}) {
        e.run_frames(1);
        const std::string ref = "tests/mode7-" + field + ".png";
        if (getenv("UPDATE")) e.write_png(ref);
        else if (!e.matches_png(ref)) {
            e.write_png(ref + ".actual.png");
            check(false, "screen differs: compare " + ref + ".actual.png");
        }
    }
    check_chips(e);
}

// Load and save on an SD card with MMFS, in sideways RAM.
static void use_card(const std::function<void(SdCard &)> &insert) {
    ElectronSim e;
    e.load_rom(5, "../roms/mmfs_swram.rom");
    insert(e.board()->sd);
    boot(e);
    e.type("CH.\"HELLO\"\n");
    e.run_frames(50);
    check_text(e, 40, 10, "\nSD CARD OK\n");
    e.type("10REM SAVED\nSA.\"NEW\"\nNEW\nLO.\"NEW\"\nL.\n");
    e.run_frames(30);
    check_text(e, 40, 10, "\n   10REM SAVED\n");
    // Look for the new file's catalogue entry in the image.
    bool found = false;
    for (int i = 0; i < 1000 && !found; i++) {
        const auto b = e.board()->sd.read_block(i);
        found = !memcmp(&b[8], "NEW    $HELLO  $", 16);
    }
    check(found, "the file isn't on the card");
    check_chips(e);
}

static void test_sd_card() {
    use_card([](SdCard &sd) { sd.insert(read_file(rom_dir + "/sd.img")); });
}

static void test_sdhc_card() {
    // Make it just over 2GB, but don't use up the space.
    const std::string path = rom_dir + "/sdhc-" + std::to_string(getpid()) + ".img";
    const auto image = read_file(rom_dir + "/sd.img");
    {
        std::ofstream f(path, std::ios::binary);
        f.write(reinterpret_cast<const char *>(image.data()), image.size());
        check(bool(f.flush()), "can't write " + path);
    }
    check(!truncate(path.c_str(), 2049LL << 20), "can't extend " + path);
    try {
        use_card([&](SdCard &sd) { sd.insert(path); });
    } catch (...) {
        unlink(path.c_str());
        throw;
    }
    unlink(path.c_str());
}

static const char kReceive[] = "F.I=1TO5:REP.U.(?&FCA1)A.1:V.?&FCA0:N.\n";
static const char kSend[] = "F.I=65TO90:REP.U.(?&FCA1)A.2:?&FCA0=I:N.\n";
static const std::string kAlphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";

// The FPGA powers up saying that it has already received a byte, so read that first.
static void boot_serial(ElectronSim &e) {
    boot(e);
    e.type("P.?&FCA0\n");
}

static void test_serial() {
    ElectronSim e;
    boot_serial(e);
    auto &mcu = e.board()->mcu;
    mcu.connected = true;
    e.type(kSend);
    e.run_frames(20);
    check(std::string(mcu.from_electron.begin(), mcu.from_electron.end()) == kAlphabet,
          "wrong bytes from the Electron");
    for (char c : std::string("abcde")) mcu.to_electron.push_back(c);
    e.type(kReceive);
    e.run_frames(10);
    check_text(e, 40, 10, "\nabcde>");
}

static void test_tcp() {
    ElectronSim e;
    boot_serial(e);
    TcpSerial tcp;
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons(tcp.listen(0));
    e.on_clock = [&] {
        if (!(e.clocks() & 16383)) tcp.poll(e.board()->mcu);
    };
    for (int i = 0; i < 2; i++) { // the second time to check that it can reconnect
        const int s = socket(AF_INET, SOCK_STREAM, 0);
        check(!connect(s, reinterpret_cast<sockaddr *>(&a), sizeof a), "can't connect");
        fcntl(s, F_SETFL, O_NONBLOCK);
        check(send(s, "abcde", 5, 0) == 5, "can't send");
        e.type("CLS\n");
        e.type(kReceive);
        e.type(kSend);
        e.run_frames(20);
        char buf[100];
        const ssize_t n = recv(s, buf, sizeof buf, 0);
        close(s);
        check_text(e, 40, 10, "\nabcde>");
        check(n > 0 && std::string(buf, n) == kAlphabet, "wrong bytes from the Electron");
        e.run_frames(2);
        check(!e.board()->mcu.connected, "didn't notice the disconnection");
    }
}

// Program the flash as the microcontroller's firmware does.
static void test_flash_programming() {
    ElectronSim e;
    boot(e);
    const auto flash = [&](std::vector<uint8_t> tx) {
        tx.insert(tx.begin(), 2);
        auto rx = e.mcu_transfer(tx);
        rx.erase(rx.begin(), rx.begin() + 2);
        return rx;
    };
    const auto wait = [&] {
        int polls = 0;
        while (flash({0x05, 0})[0] & 1) check(++polls < 100, "flash is always busy");
        check(polls, "flash wasn't busy");
    };
    for (int i = 0; i < 0x4000; i++) e.board()->flash.poke(0x30000 + i, 0);

    e.mcu_transfer({1, 1}); // take over the flash
    const auto id = flash({0x90, 0, 0, 0, 0, 0});
    check(id[3] == 0xef && id[4] == 0x17, "wrong manufacturer or device ID");
    check(flash({0x9f, 0, 0, 0}) == std::vector<uint8_t>({0xef, 0x40, 0x18}), "wrong JEDEC ID");
    check(flash({0x35, 0})[0] & 2, "quad enable isn't set");
    flash({0x06});
    flash({0x20, 3, 0, 0});
    wait();
    check(e.board()->flash.peek(0x30fff) == 0xff && !e.board()->flash.peek(0x31000), "erased the wrong area");
    std::vector<uint8_t> page = {0x02, 3, 0, 0};
    for (int i = 0; i < 256; i++) page.push_back(pattern(i));
    flash({0x06});
    flash(page);
    wait();
    std::vector<uint8_t> read = {0x03, 3, 0, 0};
    read.resize(4 + 256);
    const auto got = flash(read);
    for (int i = 0; i < 256; i++) check(got[3 + i] == pattern(i), "read back wrongly");
    e.mcu_transfer({1, 0}); // give it back

    Code().select(12).copy_page(0x8000, 0x3000).run(e);
    check_page(e, 0x3000, 0, "the programmed ROM");
    check_chips(e);
}

// Leaving out clocks that shouldn't matter mustn't change anything.  test_electron has
// a test like this too, but it doesn't use what's on the board.
static void test_board_stepping() {
    Comparison c;
    const auto image = read_file(rom_dir + "/sd.img");
    for (auto &x : c.m) {
        x.e.load_os(rom_dir + "/os.rom");
        x.e.load_rom(10, rom_dir + "/basic.rom");
        x.e.load_rom(5, "../roms/mmfs_swram.rom");
        x.e.load_rom(15, "../roms/M7_191.rom");
        x.e.board()->flash.load(rom_dir + "/mode7font.rom", Board::kMode7Font);
        x.e.board()->sd.insert(image);
    }
    c.step("booting", [](ElectronSim &e) { e.reset(); e.run_frames(60); });
    c.step("using the SD card", [](ElectronSim &e) { e.type("*CAT\n"); e.run_frames(15); });
    c.step("flash passthrough", [](ElectronSim &e) {
        e.mcu_transfer({1, 1});
        check(e.mcu_transfer({2, 0x9f, 0, 0, 0})[2] == 0xef, "wrong flash ID");
        e.mcu_transfer({1, 0});
        e.run_frames(1);
    });
    c.step("switching to Mode 7", [](ElectronSim &e) { mode7_on(e); e.run_frames(60); });
    c.step("displaying Mode 7", [](ElectronSim &e) { show_mode7_page(e); e.run_frames(3); });
    c.step("using the serial port", [](ElectronSim &e) {
        // Copy everything that arrives.  SEI: LDA &FCA0: STA &FCA0: STA &7C00,X: INX: JMP
        static const uint8_t code[] = {0x78, 0xad, 0xa0, 0xfc, 0x8d, 0xa0, 0xfc,
                                       0x9d, 0x00, 0x7c, 0xe8, 0x4c, 0x01, 0x20};
        for (size_t i = 0; i < sizeof code; i++) e.poke(0x2000 + i, code[i]);
        e.board()->mcu.connected = true;
        for (int i = 0; i < 200; i++) e.board()->mcu.to_electron.push_back(pattern(i));
        e.type("CALL&2000\n");
        e.run_frames(3);
        check(!e.board()->mcu.from_electron.empty(), "nothing was sent");
    });
    check(c.m[0].e.board()->mcu.from_electron == c.m[1].e.board()->mcu.from_electron, "serial output differs");
    for (auto &x : c.m) check_chips(x.e);
}

int main(int argc, char **argv) {
    return run_tests(argc, argv, {
        {"flash_roms", test_flash_roms},
        {"mega_games_cartridge", test_mega_games_cartridge},
        {"sideways_ram", test_sideways_ram},
        {"plus1", test_plus1},
        {"mode7", test_mode7},
        {"sd_card", test_sd_card},
        {"sdhc_card", test_sdhc_card},
        {"serial", test_serial},
        {"tcp", test_tcp},
        {"flash_programming", test_flash_programming},
        {"board_stepping", test_board_stepping},
    });
}
