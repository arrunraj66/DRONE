// test_preflight: the "before you fly" checklist and the failsafe sentences (piece M7). No window, no link.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "preflight.h"

using namespace preflight;
static const Line* find(const std::vector<Line>& v, const char* what) { for (const Line& l : v) if (l.what == what) return &l;  return nullptr; }
static Input good() {
    Input i;  i.seen = i.link_ok = i.gps_ok = i.baro_ok = i.prearm_ok = i.have_home = true;  i.volts = 15.2f;  i.remaining_pct = 80;  return i;
}

int main() {
    std::printf("-- the checklist\n");
    auto v = checklist(good(), 20, 10);
    CHECK(v.size() == 6 && ready(v) && count(v, Level::Ok) == 6, "everything fine: six green lines and ready");
    Input i = good();  i.seen = false;  i.link_ok = false;
    v = checklist(i, 20, 10);
    CHECK(find(v, "Link")->level == Level::Bad && !ready(v) && find(v, "Link")->text.find("no heartbeat yet") != std::string::npos, "never heard from the drone: Link is red, not ready");
    i = good();  i.link_ok = false;
    CHECK(find(checklist(i, 20, 10), "Link")->text.find("lost") != std::string::npos, "heard before but silent now: the text says the link is lost");
    i = good();  i.gps_ok = false;  i.have_home = false;
    v = checklist(i, 20, 10);
    CHECK(find(v, "GPS")->level == Level::Warn && find(v, "Home point")->level == Level::Warn && ready(v), "no GPS is amber, not red: you may still be ready for a height-only hop");
    i = good();  i.baro_ok = false;
    CHECK(find(checklist(i, 20, 10), "Barometer")->level == Level::Bad && !ready(checklist(i, 20, 10)), "no barometer is red");
    i = good();  i.prearm_ok = false;  i.reason = "waiting for a GPS fix";
    v = checklist(i, 20, 10);
    CHECK(find(v, "Arming")->level == Level::Bad && find(v, "Arming")->text == "not ready: waiting for a GPS fix", "not ready to arm: red, with the drone's own reason");
    i = good();  i.prearm_ok = false;
    CHECK(find(checklist(i, 20, 10), "Arming")->text.find("not ready to arm") != std::string::npos, "no reason given: a plain sentence instead");
    i = good();  i.armed = true;
    CHECK(find(checklist(i, 20, 10), "Arming")->level == Level::Warn, "already armed is amber");
    std::printf("-- the battery\n");
    i = good();  i.remaining_pct = -1;
    CHECK(find(checklist(i, 20, 10), "Battery")->level == Level::Warn, "no battery reported is amber and says the failsafes cannot act");
    i = good();  i.remaining_pct = 15;
    CHECK(find(checklist(i, 20, 10), "Battery")->level == Level::Warn, "15 % with low = 20 is amber");
    i = good();  i.remaining_pct = 5;
    v = checklist(i, 20, 10);
    CHECK(find(v, "Battery")->level == Level::Bad && !ready(v), "5 % with critical = 10 is red and blocks ready");
    i = good();  i.remaining_pct = 5;
    CHECK(find(checklist(i, 0, 0), "Battery")->level == Level::Ok, "with both levels switched off (0) a low battery is only shown, not judged");
    std::printf("-- the failsafe words\n");
    CHECK(failsafe_words("GPS_FS_S", 15).find("15 s") != std::string::npos && failsafe_words("GPS_FS_S", 15).find("lands where it is") != std::string::npos, "GPS: says the number and the action");
    CHECK(failsafe_words("LINK_FS_S", 5).find("flies back to the launch point") != std::string::npos, "link: says it flies home");
    CHECK(failsafe_words("BATT_CRIT_PCT", 10).find("lands immediately") != std::string::npos && failsafe_words("BATT_LOW_PCT", 20).find("warning") != std::string::npos, "battery: critical lands, low only warns");
    CHECK(failsafe_words("FENCE_RADIUS", 100).find("100 m") != std::string::npos && failsafe_words("FENCE_ALT", 50).find("50 m") != std::string::npos, "fence: both numbers appear");
    const char* names[] = {"GPS_FS_S", "LINK_FS_S", "BATT_CRIT_PCT", "BATT_LOW_PCT", "FENCE_RADIUS", "FENCE_ALT"};
    bool all_off = true, all_on = true;
    for (const char* n : names) { all_off = all_off && failsafe_words(n, 0).rfind("OFF:", 0) == 0;  all_on = all_on && !failsafe_words(n, 5).empty() && failsafe_words(n, 5).rfind("OFF:", 0) != 0; }
    CHECK(all_off, "every failsafe says OFF when its number is 0");
    CHECK(all_on, "every failsafe has a sentence when it is on");
    CHECK(failsafe_words("HGT_P", 1).empty(), "a number that is not a failsafe gets no sentence");
    std::printf("-- the sit-still test\n");
    StillTest st;
    CHECK(!st.active() && !st.done() && !st.passed() && st.verdict() == "not run yet", "before it starts: nothing running, nothing passed");
    st.start(100.0, 10.0);
    CHECK(st.active() && st.progress(105.0) > 0.49 && st.progress(105.0) < 0.51, "half way after 5 s of 10");
    for (int k = 0; k < 100; ++k) st.add(100.0 + k * 0.1 + 0.1, 0.2 * std::sin(k), -0.1 * std::cos(k), 0.4);
    CHECK(st.done() && !st.active() && st.passed() && st.roll_wander() < 0.5, "a steady drone passes after the time is up");
    CHECK(st.verdict().find("STEADY") != std::string::npos && st.verdict().find("NOT") == std::string::npos, "the verdict says STEADY");
    st.start(200.0, 5.0);
    for (int k = 0; k < 50; ++k) st.add(200.0 + k * 0.1 + 0.1, k < 25 ? -4.4 : 1.5, 0.0, 0.5);       // the drift I saw in my own runs: -4.4 to +1.5 degrees
    CHECK(st.done() && !st.passed() && st.roll_wander() > 5.0 && st.verdict().find("NOT steady") != std::string::npos, "an estimate that wanders 5.9 degrees fails");
    st.start(300.0, 5.0);
    for (int k = 0; k < 50; ++k) st.add(300.0 + k * 0.1 + 0.1, 0.0, 0.0, k == 20 ? 12.0 : 0.1);
    CHECK(st.done() && !st.passed() && st.max_rate() >= 12.0, "one quick twist (12 deg/s) fails it");
    st.start(400.0, 5.0);  st.add(401.0, 0, 0, 0);  st.add(406.0, 0, 0, 0);
    CHECK(st.done() && !st.passed() && st.verdict().find("too few") != std::string::npos, "two readings are not enough to pass");
    st.start(500.0, 5.0);  st.abort();
    CHECK(!st.active() && !st.done(), "abort stops it and gives no verdict");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
