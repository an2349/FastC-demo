#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace fastc {

using MacAddress = std::array<uint8_t, 6>;

inline int mac_hex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

inline bool parse_mac(const std::string& text, MacAddress* out) {
    if (out == nullptr || text.size() != 17) return false;
    MacAddress value{};
    for (size_t i = 0; i < value.size(); ++i) {
        const size_t p = i * 3;
        const int hi = mac_hex(text[p]);
        const int lo = mac_hex(text[p + 1]);
        if (hi < 0 || lo < 0 || (i + 1 < value.size() && text[p + 2] != ':'))
            return false;
        value[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    *out = value;
    return true;
}

inline MacAddress mac_from_bytes(const uint8_t bytes[6]) {
    MacAddress out{};
    for (size_t i = 0; i < out.size(); ++i) out[i] = bytes[i];
    return out;
}

inline bool mac_is_zero(const MacAddress& mac) {
    for (uint8_t b : mac) if (b != 0) return false;
    return true;
}

}  // namespace fastc
