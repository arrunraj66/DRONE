// fuzzy.h: the matching behind the command palette. Typing "tko" finds "Take off", "pid" finds "Go to PID".
// Pure text code, no screen, so it is tested on its own.
#pragma once
#include <cctype>
#include <string>

namespace fuzzy {

// -1 = no match, otherwise higher is better. Every word of the query must appear (in order, letters need not touch).
// Bonuses: a match at the start of a word, letters that follow each other, a short name.
inline int score(const std::string& query, const std::string& name) {
    auto low = [](char c) { return (char)std::tolower((unsigned char)c); };
    int total = 0;
    size_t qi = 0;
    while (qi < query.size()) {
        while (qi < query.size() && query[qi] == ' ') ++qi;
        if (qi >= query.size()) break;
        size_t qe = qi;
        while (qe < query.size() && query[qe] != ' ') ++qe;
        // one word of the query against the whole name
        size_t ni = 0;
        int s = 0, run = 0;
        bool ok = true;
        for (size_t i = qi; i < qe; ++i) {
            bool hit = false;
            while (ni < name.size()) {
                if (low(name[ni]) == low(query[i])) {
                    const bool start = ni == 0 || name[ni - 1] == ' ' || name[ni - 1] == '-' || name[ni - 1] == ':';
                    s += 10 + (start ? 15 : 0) + run * 6;
                    ++run;  ++ni;  hit = true;  break;
                }
                run = 0;  ++ni;
            }
            if (!hit) { ok = false;  break; }
        }
        if (!ok) return -1;
        total += s;
        qi = qe;
    }
    if (query.find_first_not_of(' ') == std::string::npos) return 0;     // nothing typed: everything matches, equally
    return total * 4 - (int)name.size() / 4;           // among equals, the shorter name wins
}

}  // namespace fuzzy
