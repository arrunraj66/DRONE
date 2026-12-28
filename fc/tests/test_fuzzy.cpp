// test_fuzzy: the command palette's matching.
#include <cstdio>
#include "fuzzy.h"
#include "check.h"

int main() {
    CHECK(fuzzy::score("pid", "Go to PID") > 0, "a word inside the name");
    CHECK(fuzzy::score("PID", "go to pid") > 0, "case does not matter");
    CHECK(fuzzy::score("tko", "Take off") > 0, "letters in order, not touching");
    CHECK(fuzzy::score("xyz", "Take off") < 0, "no match");
    CHECK(fuzzy::score("off take", "Take off") > 0, "words in any order");
    CHECK(fuzzy::score("take zzz", "Take off") < 0, "every word must match");
    CHECK(fuzzy::score("", "Take off") == 0 && fuzzy::score("", "") == 0, "nothing typed: everything matches, equally");
    CHECK(fuzzy::score("go", "Go to PID") > fuzzy::score("go", "Toggle gizmo overlay"), "a word start beats a scattered match");
    CHECK(fuzzy::score("land", "Land") > fuzzy::score("land", "Land the drone and disarm now"), "the shorter name wins");
    CHECK(fuzzy::score("arm", "Disarm") > 0, "inside a word too");
    CHECK(fuzzy::score("   ", "Take off") == 0, "spaces only count as nothing typed");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
