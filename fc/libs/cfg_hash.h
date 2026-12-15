// cfg_hash.h: one number that stands for the CONTENT of a config file.
// Same keys and values = same number, whatever the comments, blank lines, spaces or the order of the lines.
// Any changed value (or added/removed key) = a different number. The generator writes it into vehicle_gen.h, the
// simulator and tests can compute it from the file: if the two differ, the program was built from OLD numbers.
#pragma once
#include <cstdint>
#include <string>
#include "cfg.h"

inline uint64_t config_hash(const Cfg& c) {                    // FNV-1a, 64 bit, over "key=value\n" lines in key order
    uint64_t h = 1469598103934665603ULL;
    auto eat = [&](const std::string& s) { for (unsigned char ch : s) { h ^= ch; h *= 1099511628211ULL; } };
    for (const auto& kv : c.entries()) { eat(kv.first); eat("="); eat(kv.second); eat("\n"); }
    return h;
}
