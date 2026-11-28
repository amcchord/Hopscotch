#pragma once
// BLE device addresses in display order ("aa:bb:cc:dd:ee:ff" -> b[0] = 0xaa).
// NimBLE stores addresses little-endian; ble_central.cpp converts at the edge.
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace bridge {

constexpr size_t ADDR_TEXT = 18;  // "aa:bb:cc:dd:ee:ff" + NUL

struct BleAddr {
    uint8_t b[6] = {};
    uint8_t type = 0;   // BLE_ADDR_PUBLIC (0) / RANDOM (1); learned from advertisements
    bool valid = false;
};

inline bool sameAddr(const BleAddr& a, const BleAddr& b) {
    if (!a.valid || !b.valid) return false;
    for (int i = 0; i < 6; ++i) if (a.b[i] != b.b[i]) return false;
    return true;
}

inline int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Accepts exactly six hex pairs separated by ':' or '-' (case-insensitive).
// The address type is not part of the text; it stays 0 until a scan sees it.
inline bool parseAddr(const char* text, BleAddr& out) {
    if (!text) return false;
    BleAddr a;
    for (int i = 0; i < 6; ++i) {
        const int hi = hexNibble(text[i * 3]);
        const int lo = hi < 0 ? -1 : hexNibble(text[i * 3 + 1]);
        if (hi < 0 || lo < 0) return false;
        a.b[i] = static_cast<uint8_t>(hi << 4 | lo);
        const char sep = text[i * 3 + 2];
        if (i < 5 ? (sep != ':' && sep != '-') : sep != '\0') return false;
    }
    a.valid = true;
    out = a;
    return true;
}

inline void formatAddr(const BleAddr& a, char (&out)[ADDR_TEXT]) {
    if (!a.valid) { out[0] = '\0'; return; }
    snprintf(out, sizeof out, "%02x:%02x:%02x:%02x:%02x:%02x", a.b[0], a.b[1], a.b[2], a.b[3], a.b[4], a.b[5]);
}

}  // namespace bridge
