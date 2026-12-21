#include <cstring>
#include <fstream>
#include <iostream>
#include "communication.h"

int main(int argc, char **argv)
{
    if (argc != 2) {
        std::cerr << "usage: check_frames <path-to-binary>\n";
        return 2;
    }
    std::ifstream input(argv[1], std::ios::binary);
    size_t total = 0, active = 0;
    auto fail = [&](const char *reason) {
        std::cerr << "check_frames after " << total << " records: " << reason << '\n';
        return 1;
    };
    if (!input) return fail("cannot open input");
    uint8_t frame[29];
    _SuperPower cmd{};
    while (input.read(reinterpret_cast<char *>(frame), sizeof frame)) {
        if (frame[0] != 0x66 || frame[28] != 0x11) return fail("unexpected header or tail");
        if (!GetReceive_SP(frame, sizeof frame, &cmd)) return fail("bad CRC or invalid control");
        if (cmd.mode != frame[1]) return fail("mode mismatch");
        // The firmware deliberately ignores all six floats for stop records.
        if (cmd.mode != 0) {
            const float decoded[] = {cmd.yaw.f, cmd.yaw_vel.f, cmd.yaw_acc.f,
                                     cmd.pitch.f, cmd.pitch_vel.f, cmd.pitch_acc.f};
            if (std::memcmp(decoded, frame + 2, sizeof decoded)) return fail("payload mismatch");
            ++active;
        }
        ++total;
    }
    if (input.bad() || !input.eof()) return fail("read error");
    if (input.gcount()) return fail("truncated record");
    if (!total) return fail("empty input");
    if (cmd.mode != 0) return fail("missing final mode 0 stop");
    std::cout << "FRAMES total=" << total << " active=" << active << '\n';
}
