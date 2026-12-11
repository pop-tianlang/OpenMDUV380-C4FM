/* Host test only. Links an independently fetched MMDVMHost, never the radio. */
#include "YSFFICH.h"
#include "YSFPayload.h"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>

// This test uses no networking or logging services.
void Log(unsigned int, const char*, ...) {}

using Frame = std::array<unsigned char, 120>;
static constexpr unsigned char sync[] = {0xd4, 0x71, 0xc9, 0x63, 0x4d};
static constexpr char source[] = "K1ABC     ";
static constexpr char destination[] = "*****00010";

static void check(bool condition, const char* message, unsigned frame)
{
    if (!condition) {
        std::cerr << "MMDVMHost frame " << frame << ": " << message << '\n';
        std::exit(1);
    }
}

static bool callsign(const unsigned char* actual, const char* wanted)
{
    return actual && std::memcmp(actual, wanted, 10) == 0;
}

int main(int argc, char** argv)
{
    if (argc != 3) return 2;
    const unsigned count = static_cast<unsigned>(std::strtoul(argv[2], nullptr, 10));
    if (count < 2 || count > 100) return 2;
    std::ifstream input(argv[1], std::ios::binary);
    Frame data{};
    auto read = [&] {
        return bool(input.read(reinterpret_cast<char*>(data.data()), data.size()));
    };
    check(read() && std::all_of(data.begin(), data.end(), [](auto x) { return x == 0x77U; }),
          "missing preamble", 0);
    for (unsigned i = 0; i < count + 2; ++i) {
        check(read() && std::equal(std::begin(sync), std::end(sync), data.begin()), "sync", i);
        CYSFFICH fich;
        check(fich.decode(data.data()), "FICH CRC", i);
        const unsigned fi = i == 0 ? 0U : i == count + 1 ? 2U : 1U;
        const unsigned fn = fi == 1 ? (i - 1) % 7 : 0U;
        check(fich.getFI() == fi && fich.getFN() == fn && fich.getFT() == 6 &&
              fich.getCM() == 1 && fich.getDT() == 2 && fich.getMR() == 0 && fich.getDGId() == 71,
              "FI/FN/FT/CM/DT/MR/DG-ID", i);
        CYSFPayload payload;
        if (fi != 1) {
            check(payload.processHeaderData(data.data()), "CSD1 CRC", i);
            check(callsign(payload.getSource(), source) && callsign(payload.getDest(), destination),
                  "header/terminator callsign", i);
        } else {
            auto dch = data;
            // This API returns false on FN>1 even for good CRC. A separate
            // decode as FN0 reports CRC for all slots; the actual FN below
            // is used only for its defined source/destination fields.
            CYSFPayload crcOnly;
            check(crcOnly.processVDMode2Data(dch.data(), 0, true), "DCH CRC", i);
            if (fn <= 1) {
                check(payload.processVDMode2Data(data.data(), static_cast<unsigned char>(fn), true),
                      "metadata DCH CRC", i);
                check(fn == 0 ? callsign(payload.getDest(), destination) : callsign(payload.getSource(), source),
                      "late-entry callsign", i);
            }
            check(payload.processVDMode2Audio(data.data()) == 0, "VCH triplicate errors", i);
        }
    }
    for (char byte; input.get(byte); ) check(byte == '\x77', "unexpected extra TX payload", count + 2);
    std::cout << "MMDVMHost: header + " << count << " DN frames + EOT; source K1ABC, DG-ID 71; "
              << count << " valid DCHs, zero VCH triplicate repairs\n";
}
