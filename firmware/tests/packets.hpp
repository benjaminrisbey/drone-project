// Reads the settings link's example packets (firmware/tests/settings_link/packets.txt), the file
// the settings page's tests read too, so both sides are checked against the same bytes.
#pragma once

#include <cstdint>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace test {

inline std::map<std::string, std::vector<std::uint8_t>> load_packets() {
    std::ifstream file{DRONE_SETTINGS_PACKETS};
    if (!file) {
        throw std::runtime_error("can't open " DRONE_SETTINGS_PACKETS);
    }
    std::map<std::string, std::vector<std::uint8_t>> packets;
    std::string line;
    while (std::getline(file, line)) {
        const auto colon = line.find(':');
        if (line.empty() || line[0] == '#' || colon == std::string::npos) {
            continue;
        }
        std::istringstream hex{line.substr(colon + 1)};
        std::vector<std::uint8_t> bytes;
        std::string byte;
        while (hex >> byte) {
            bytes.push_back(static_cast<std::uint8_t>(std::stoul(byte, nullptr, 16)));
        }
        packets[line.substr(0, colon)] = bytes;
    }
    return packets;
}

inline const std::vector<std::uint8_t>& packet(const std::string& name) {
    static const auto kPackets = load_packets();
    const auto it = kPackets.find(name);
    if (it == kPackets.end()) {
        throw std::runtime_error("no packet called " + name);
    }
    return it->second;
}

} // namespace test
