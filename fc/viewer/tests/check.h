// Tiny test helper: CHECK(condition, "what we expect") prints PASS/FAIL and counts failures.
#pragma once
#include <cstdio>
inline int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg) do { if (cond) { ++g_pass; std::printf("  PASS  %s\n", msg); } \
                              else { ++g_fail; std::printf("  FAIL  %s   (line %d)\n", msg, __LINE__); } } while (0)
