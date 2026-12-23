// test_param_info: the descriptions, the search, and the .param files (piece M5). No screen, no drone running.
#include <cstdio>
#include <string>
#include "check.h"
#include "param_file.h"
#include "param_table.h"

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
    std::printf("-- descriptions match the drone's own table\n");
    int n;  const ParamDef* pd = param_table(n);
    int missing = 0, range_bad = 0;
    for (int i = 0; i < n; ++i) {
        const parinfo::Info* in = parinfo::find(pd[i].name);
        if (!in) { ++missing;  std::printf("   no description for %s\n", pd[i].name);  continue; }
        if (in->lo != pd[i].lo || in->hi != pd[i].hi) { ++range_bad;  std::printf("   range differs for %s\n", pd[i].name); }
    }
    int m;  parinfo::table(m);
    CHECK(missing == 0, "every parameter of the drone has a description");
    CHECK(range_bad == 0, "every description repeats the drone's range exactly");
    CHECK(m == n, "there are no descriptions for numbers the drone does not have");
    std::printf("-- search\n");
    CHECK(parinfo::matches("", "ATT_RLL_P") && parinfo::matches("  ", "ATT_RLL_P"), "an empty search matches everything");
    CHECK(parinfo::matches("rll", "ATT_RLL_P") && parinfo::matches("RLL", "ATT_RLL_P"), "a part of the name matches, capitals do not matter");
    CHECK(parinfo::matches("rate roll", "RATE_RLL_P") && !parinfo::matches("rate roll", "HGT_P"), "two words: both must appear (name or description)");
    CHECK(parinfo::matches("wind", "VEL_I") && !parinfo::matches("wind", "HGT_P"), "words in the description are found too (wind -> the speed loop I part only)");
    CHECK(parinfo::matches("safety", "FENCE_ALT") && !parinfo::matches("safety", "HGT_P"), "the group name is searched");
    CHECK(!parinfo::matches("zzz", "HGT_P"), "no match is no match");
    CHECK(parinfo::matches("foo", "FOO_BAR") && !parinfo::matches("bar baz", "FOO_BAR"), "a name the drone has no description for is still found by its name");
    std::printf("-- reading .param files\n");
    const parfile::Parsed a = parfile::parse("# saved\nATT_RLL_P,6.5\nrate_rll_p 0.15\nHGT_P = 1.2   # comment\n\nbroken line\nNAME_WAY_TOO_LONG_X,1\nHGT_P,1.5\nBAD,notanumber\n");
    CHECK(a.items.size() == 3 && a.items[0].name == "ATT_RLL_P" && near(a.items[0].value, 6.5, 1e-12), "comma format is read");
    CHECK(a.items[1].name == "RATE_RLL_P" && near(a.items[1].value, 0.15, 1e-12), "space format is read and names are made capital");
    CHECK(a.items[2].name == "HGT_P" && near(a.items[2].value, 1.5, 1e-12) && a.repeated == 1, "= format is read; a repeated name keeps the LAST value and is counted");
    CHECK(a.bad_lines == 3, "three bad lines (no number, name too long, not a number) are counted, not applied");
    CHECK(parfile::parse("").items.empty() && parfile::parse("\n\n# only comments\n").bad_lines == 0, "an empty file or one with only comments is fine");
    CHECK(parfile::parse("X,1e400\n").bad_lines == 1, "a number too large to hold is a bad line");
    CHECK(parfile::parse("A,1\r\nB,2\r\n").items.size() == 2, "Windows line ends are fine");
    std::printf("-- writing and comparing\n");
    const std::string txt = parfile::write({{"ATT_RLL_P", 6.5}, {"HGT_P", 0.123456789012}}, "test");
    const parfile::Parsed back = parfile::parse(txt);
    CHECK(back.items.size() == 2 && near(back.items[1].value, 0.123456789, 1e-9) && txt.rfind("# test\n", 0) == 0, "what is written can be read back (9 digits)");
    const std::vector<parfile::Item> now = {{"ATT_RLL_P", 6.0}, {"HGT_P", 1.0}, {"FENCE_ALT", 100}, {"FENCE_RADIUS", 500}};
    const std::vector<parfile::Item> file = {{"ATT_RLL_P", 6.5}, {"HGT_P", 1.0}, {"FENCE_ALT", 9999}, {"ZZZ_NEW", 3}, {"FENCE_RADIUS", 500}};
    const std::vector<parfile::Change> c = parfile::compare(file, now);
    CHECK(c.size() == 5 && c[0].status == parfile::Status::Changed && near(c[0].now, 6.0, 1e-12) && near(c[0].file, 6.5, 1e-12), "a different number is Changed and shows both values");
    CHECK(c[1].status == parfile::Status::Same && c[4].status == parfile::Status::Same, "an equal number is Same");
    CHECK(c[2].status == parfile::Status::OutOfRange, "a number outside the range is flagged OutOfRange (the drone would refuse it)");
    CHECK(c[3].status == parfile::Status::NotOnDrone, "a name the drone does not report is NotOnDrone");
    CHECK(parfile::count(c, parfile::Status::Changed) == 1 && parfile::count(c, parfile::Status::NotOnDrone) == 1, "the counts add up");
    CHECK(parfile::compare({{"HGT_P", 0.3000000001}}, {{"HGT_P", (double)0.3f}})[0].status == parfile::Status::Same, "a difference smaller than the 32-bit rounding of the link is Same");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
