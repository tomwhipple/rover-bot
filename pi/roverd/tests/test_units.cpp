// Unit tests of roverd's pure parts: framing, parsing, the mixer, the wheel trim and the clock map.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "clock_map.hpp"
#include "protocol.hpp"

using namespace roverd;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                             \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(cond)) {                                                          \
            ++g_failures;                                                       \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                       \
    } while (0)

static void test_framing() {
    CHECK(checksum("") == 0);
    CHECK(checksum("S") == 'S');
    CHECK(frame("S") == "$S*53\n");
    CHECK(cmd_stop() == "$S*53\n");
    CHECK(cmd_hello() == "$?*3F\n");
    CHECK(cmd_drive(-150, 75, 7) == frame("V -150 75 7"));
    CHECK(cmd_pan(90) == frame("P 90"));
    CHECK(unframe("$S*53") == std::optional<std::string>("S"));
    CHECK(unframe("$S*53\r") == std::optional<std::string>("S"));
    CHECK(unframe("$S*53 ") == std::nullopt);
    CHECK(unframe("$S*54") == std::nullopt);
    CHECK(unframe("$S*5") == std::nullopt);
    CHECK(unframe("S*53") == std::nullopt);
    CHECK(unframe("$S") == std::nullopt);
    CHECK(unframe("$S*5G") == std::nullopt);
    CHECK(unframe("\x01garbage$S*53") == std::optional<std::string>("S"));
    CHECK(unframe("$S*53$") == std::nullopt);
    const std::string t = "T 1 2 3 4 5 6 7 8 9";
    CHECK(unframe(frame(t).substr(0, frame(t).size() - 1)) == std::optional<std::string>(t));
}

static void test_line_assembler() {
    LineAssembler a(16);
    std::vector<std::string> lines;
    auto sink = [&](std::string_view l) { lines.emplace_back(l); };
    a.feed("ab", 2, sink);
    CHECK(lines.empty());
    a.feed("c\nde\n\nf", 7, sink);
    CHECK(lines.size() == 2 && lines[0] == "abc" && lines[1] == "de");
    a.feed("\n0123456789abcdefXYZ\nok\n", 24, sink);
    CHECK(lines.size() == 4 && lines[2] == "f" && lines[3] == "ok");
    CHECK(a.overlong() == 1);
}

static void test_parse_hello() {
    auto h = parse_hello("H rover 2.0.1 pwm_max=120 slow_cm=80 creep_cm=10 creep_pwm=60 min_mv=10500 timeout_ms=250");
    CHECK(h.has_value());
    if (!h) return;  // CHECK does not stop the test
    CHECK(h->name == "rover");
    CHECK(h->version == "2.0.1");
    CHECK(h->pwm_max == 120);
    CHECK(h->timeout_ms == 250);
    CHECK(h->limits.size() == 6);
    CHECK(h->limits.at("slow_cm") == "80");
    CHECK(h->limits.at("creep_cm") == "10");
    CHECK(h->limits.at("creep_pwm") == "60");
    auto d = parse_hello("H rover 2 pwm_max=abc");
    CHECK(d && d->pwm_max == DEFAULT_PWM_MAX);
    CHECK(h->rail_calibrated);  // no rail_cal key (firmware before 2.2.0): nothing is said against it
    auto c0 = parse_hello("H rover 2.2.0 pwm_max=150 rail_min=4750 rail_max=5250 rail_cal=0");
    CHECK(c0 && !c0->rail_calibrated && c0->limits.at("rail_cal") == "0");
    auto c1 = parse_hello("H rover 2.2.0 pwm_max=150 rail_min=4750 rail_max=5250 rail_cal=1");
    CHECK(c1 && c1->rail_calibrated && c1->limits.at("rail_cal") == "1");
    CHECK(!parse_hello("H rover"));
    CHECK(!parse_hello("T rover 1"));
    // Firmware 2.3.0: why the chip started. Not part of the limits.
    CHECK(h->reset.empty() && describe_reset(*h) == "unknown (this firmware does not say)");
    auto r = parse_hello("H rover 2.3.0 pwm_max=150 rail_cal=1 reset=EXT mcusr=00 r2=02");
    CHECK(r && r->reset == "EXT" && r->mcusr == "00" && r->r2 == "02");
    CHECK(r && r->limits.count("reset") == 0 && r->limits.count("mcusr") == 0 && r->limits.count("r2") == 0);
    CHECK(r && r->limits.size() == 2 && describe_reset(*r) == "external reset");
    auto both = parse_hello("H rover 2.3.0 reset=PWR+EXT mcusr=03 r2=00");
    CHECK(both && describe_reset(*both) == "power-on + external reset");
    auto all = parse_hello("H rover 2.3.0 reset=PWR+EXT+BOR+WDT mcusr=0F r2=00");
    CHECK(all && describe_reset(*all) == "power-on + external reset + brown-out + watchdog");
    auto none = parse_hello("H rover 2.3.0 reset=none mcusr=00 r2=A5");
    CHECK(none && describe_reset(*none).find("unknown") == 0 && describe_reset(*none).find("A5") != std::string::npos);
}

static void test_parse_telemetry() {
    auto t = parse_telemetry("T 4294967295 11100 999 -150 150 90 6 1234 65535");
    CHECK(t.has_value());
    if (!t) return;
    CHECK(t->ms == 4294967295u);
    CHECK(t->mv == 11100);
    CHECK(t->cm == 999);
    CHECK(t->left == -150 && t->right == 150);
    CHECK(t->pan == 90);
    CHECK(t->flags == 6);
    CHECK(t->loop_us == 1234);
    CHECK(t->seq == 65535);
    CHECK(!parse_telemetry("T 1 2 3 4 5 6 7 8"));
    CHECK(!parse_telemetry("T 1 2 3 4 5 6 7 8 x"));
    CHECK(!parse_telemetry("T -1 2 3 4 5 6 7 8 9"));
    CHECK(!parse_telemetry("T 4294967296 2 3 4 5 6 7 8 9"));
    CHECK(!parse_telemetry("T 1 2 3 4 5 6 7 8 99999999999999999999999"));
    // Firmware 2.2.0: an eleventh field, the 5 V rail in mV. Ten fields still parse, the rail unknown.
    CHECK(!t->rail_mv.has_value());
    auto r = parse_telemetry("T 4294967295 11100 999 -150 150 90 64 1234 65535 4980");
    CHECK(r.has_value());
    if (!r) return;
    CHECK(r->rail_mv == std::optional<int64_t>(4980));
    CHECK(r->ms == 4294967295u && r->mv == 11100 && r->cm == 999);
    CHECK(r->left == -150 && r->right == 150 && r->pan == 90 && r->flags == 64);
    CHECK(r->loop_us == 1234 && r->seq == 65535);
    auto z = parse_telemetry("T 1 2 3 4 5 6 7 8 9 0");
    CHECK(z && z->rail_mv == std::optional<int64_t>(0));  // the firmware has not measured it yet
    CHECK(parse_telemetry("T 1 2 3 4 5 6 7 8 9 65535"));
    // A malformed rail field makes the line bad, like any other field; a twelfth field is not ours.
    CHECK(!parse_telemetry("T 1 2 3 4 5 6 7 8 9 x"));
    CHECK(!parse_telemetry("T 1 2 3 4 5 6 7 8 9 -1"));
    CHECK(!parse_telemetry("T 1 2 3 4 5 6 7 8 9 65536"));
    auto m = parse_telemetry("T 1 2 3 4 5 6 7 8 9 4980 77");
    CHECK(m && m->rail_mv == std::optional<int64_t>(4980));
}

static void test_trim() {
    const Wheels fwd{100, 100};
    auto w = trim(fwd, 0);
    CHECK(w.left == 100 && w.right == 100);
    w = trim(fwd, 100);  // positive slows the left wheel only
    CHECK(w.left == 90 && w.right == 100);
    w = trim(fwd, -100);  // negative slows the right wheel only
    CHECK(w.left == 100 && w.right == 90);
    w = trim({-100, -100}, 100);  // reverse: the same wheel, toward zero
    CHECK(w.left == -90 && w.right == -100);
    w = trim({-100, -100}, -250);
    CHECK(w.left == -100 && w.right == -75);
    w = trim({150, 150}, 300);
    CHECK(w.left == 105 && w.right == 150);
    w = trim({150, 150}, -300);
    CHECK(w.left == 150 && w.right == 105);
    w = trim({150, 150}, 301);  // clamped to the range
    CHECK(w.left == 105);
    w = trim({150, 150}, -1000);
    CHECK(w.right == 105);
    w = trim({25, 0}, 10);  // 24.75 -> 25
    CHECK(w.left == 25);
    w = trim({25, 0}, 20);  // 24.5 rounds away from zero
    CHECK(w.left == 25);
    w = trim({-25, 0}, 30);  // 24.25 -> 24
    CHECK(w.left == -24);
    w = trim({1, -1}, 300);  // 0.7 stays nonzero
    CHECK(w.left == 1 && w.right == -1);
    w = trim({1, -1}, -300);
    CHECK(w.left == 1 && w.right == -1);
    w = trim({0, 0}, 300);  // zero stays zero
    CHECK(w.left == 0 && w.right == 0);
    w = trim({-150, 150}, 300);  // spin left: the left wheel reverses, slowed
    CHECK(w.left == -105 && w.right == 150);
    w = trim({-150, 150}, -300);
    CHECK(w.left == -150 && w.right == 105);
    w = trim({150, -150}, 300);  // spin right
    CHECK(w.left == 105 && w.right == -150);
    // Never above the cap, and never above the untrimmed value, over every wheel value and trim.
    for (int t = -300; t <= 300; ++t) {
        for (int v = -150; v <= 150; ++v) {
            const Wheels o = trim({v, v}, t);
            CHECK(std::abs(o.left) <= std::abs(v) && std::abs(o.right) <= std::abs(v));
            CHECK(std::abs(o.left) <= 150 && std::abs(o.right) <= 150);
            CHECK((v == 0) == (o.left == 0) && (v == 0) == (o.right == 0));
            CHECK((o.left > 0) == (v > 0) && (o.right > 0) == (v > 0));
        }
    }
}

// rover-bot#29: the two trims never stack. An Intent with own_trim over 0.5 (the explorer's, which trims the wheels
// itself) gets the bare mix whatever drive_trim is; any other (no channel, 0, NaN) gets drive_trim.
static void test_intent_wheels() {
    const double nan = std::nan("");
    for (int t : {-300, -150, 0, 150, 300}) {
        for (double lin : {-1.0, -0.6, 0.0, 0.3, 0.6, 1.0}) {
            for (double ang : {-0.5, 0.0, 0.08, 0.5}) {
                const Wheels bare = mix(lin, ang, 150);
                const Wheels own = intent_wheels(lin, ang, 1.0, 150, t);
                CHECK(own.left == bare.left && own.right == bare.right);
                for (double o : {0.0, 0.5, -1.0, nan}) {
                    const Wheels w = intent_wheels(lin, ang, o, 150, t);
                    const Wheels want = trim(bare, t);
                    CHECK(w.left == want.left && w.right == want.right);
                }
            }
        }
    }
    // The cruise level straight (0.6): 150 slows the left wheel by 15 %, own_trim leaves it alone.
    Wheels w = intent_wheels(0.6, 0, 0, 150, ROVER_DRIVE_TRIM);
    CHECK(w.left == 77 && w.right == 90);
    w = intent_wheels(0.6, 0, 1, 150, ROVER_DRIVE_TRIM);
    CHECK(w.left == 90 && w.right == 90);
}

static void test_resolve_drive_trim() {
    std::string why;
    CHECK(resolve_drive_trim("auto", false, &why) == ROVER_DRIVE_TRIM && why.find("real rover") != std::string::npos);
    CHECK(resolve_drive_trim("auto", true, &why) == 0 && why.find("--simulated") != std::string::npos);
    CHECK(resolve_drive_trim("", false, nullptr) == ROVER_DRIVE_TRIM);
    for (bool sim : {false, true}) {  // a number in the settings always wins
        CHECK(resolve_drive_trim("0", sim, &why) == 0 && why == "drive_trim in the settings");
        CHECK(resolve_drive_trim("-25", sim, nullptr) == -25);
        CHECK(resolve_drive_trim("300", sim, nullptr) == 300);
    }
    CHECK(ROVER_DRIVE_TRIM > 0 && ROVER_DRIVE_TRIM <= MAX_DRIVE_TRIM);  // positive: slows the left wheel, the strong one
}

static void test_parse_error() {
    auto e = parse_error("E 3 bad drive  args");
    CHECK(e && e->code == 3 && e->text == "bad drive  args");
    auto f = parse_error("E E");
    CHECK(f && f->code == 0 && f->text.empty());
    CHECK(!parse_error("E"));
}

static void test_mix() {
    auto w = mix(1, 0, 150);
    CHECK(w.left == 150 && w.right == 150);
    w = mix(0, 1, 150);  // positive angular turns left: right wheel forward
    CHECK(w.left == -150 && w.right == 150);
    w = mix(0.5, 0.25, 150);
    CHECK(w.left == 38 && w.right == 113);  // 37.5 rounds away from zero
    w = mix(1, 1, 150);  // (0, 300) scaled to (0, 150)
    CHECK(w.left == 0 && w.right == 150);
    w = mix(0.8, -0.6, 100);  // (140, 20) scaled by 100/140
    CHECK(w.left == 100 && w.right == 14);
    w = mix(-1, -1, 150);
    CHECK(w.left == 0 && w.right == -150);
    w = mix(5, 0, 150);  // clamped input
    CHECK(w.left == 150 && w.right == 150);
    w = mix(std::nan(""), 0.5, 150);
    CHECK(w.left == -75 && w.right == 75);
    CHECK(pan_degrees(-5) == std::optional<int>(-5));
    CHECK(pan_degrees(-200) == std::optional<int>(-90));
    CHECK(pan_degrees(200) == std::optional<int>(90));
    CHECK(pan_degrees(44.6) == std::optional<int>(45));
    CHECK(!pan_degrees(std::nan("")));
}

static void test_flag_names() {
    CHECK(flag_name(FLAG_MOVING) == "MOVING");
    CHECK(flag_name(FLAG_BAD_LINE) == "BAD_LINE");
    CHECK(flag_name(FLAG_SLOWED) == "SLOWED");
    CHECK(flag_name(FLAG_RAIL) == "RAIL");
    CHECK(flag_name(2) == "FLAG_2");
    CHECK(flag_name(FLAG_BOOT) == "BOOT" && FLAG_BOOT == 128);
    CHECK(flag_name(256) == "FLAG_256");
}

static constexpr int64_t MS = 1'000'000;

static void test_clock_basic() {
    ClockMap c;
    const int64_t base = INT64_C(1'700'000'000'000) * MS;
    // Firmware at 1000 ms; first line seen 5 ms late, later lines 1 ms late.
    CHECK(c.map(1000, base + 5 * MS) == base + 5 * MS);
    CHECK(c.map(1050, base + 51 * MS) == base + 51 * MS);  // offset improved by 4 ms
    CHECK(c.map(1100, base + 109 * MS) == base + 101 * MS);  // a late line maps onto the minimum
    CHECK(c.firmware_ns() == 1100 * MS);
    CHECK(c.restarts() == 0);
}

static void test_clock_window() {
    ClockMap c(1000 * MS);
    const int64_t base = 1'000'000 * MS;
    c.map(0, base + 1 * MS);  // offset base + 1ms
    for (int i = 1; i <= 20; ++i) c.map(static_cast<uint32_t>(i * 50), base + (i * 50 + 3) * MS);
    // The 1 ms sample left the 1 s window: the minimum is now 3 ms.
    CHECK(c.map(1050, base + 1053 * MS) == base + 1053 * MS);
}

static void test_clock_wrap() {
    ClockMap c;
    const int64_t base = 5'000'000 * MS;
    const uint32_t near = 0xFFFFFFFFu - 20;
    CHECK(c.map(near, base) == base);
    CHECK(c.map(near + 50u, base + 50 * MS) == base + 50 * MS);  // wrapped past 2^32
    CHECK(c.restarts() == 0);
    CHECK(c.firmware_ns() == (int64_t{near} + 50) * MS);
}

static void test_clock_restart() {
    ClockMap c;
    const int64_t base = 9'000'000 * MS;
    c.map(500000, base);
    c.map(500050, base + 50 * MS);
    // Firmware reboots: millis goes back to a small number.
    CHECK(c.map(30, base + 2000 * MS) == base + 2000 * MS);
    CHECK(c.restarts() == 1);
    CHECK(c.map(80, base + 2051 * MS) == base + 2050 * MS);
    // Reboot after a long uptime: a small millis looks like a forward wrap, but the host clock
    // has not moved that far.
    ClockMap d;
    d.map(3'000'000'000u, base);
    CHECK(d.map(100, base + 3000 * MS) == base + 3000 * MS);
    CHECK(d.restarts() == 1);
    // A long silence with the firmware still running is not a restart.
    ClockMap e;
    e.map(1000, base);
    CHECK(e.map(61000, base + 60000 * MS) == base + 60000 * MS);
    CHECK(e.restarts() == 0);
}

int main() {
    test_framing();
    test_line_assembler();
    test_parse_hello();
    test_parse_telemetry();
    test_parse_error();
    test_mix();
    test_trim();
    test_intent_wheels();
    test_resolve_drive_trim();
    test_flag_names();
    test_clock_basic();
    test_clock_window();
    test_clock_wrap();
    test_clock_restart();
    std::printf("roverd_units: %d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
