// Rover firmware serial protocol v2 (robo-control docs/interfaces.md section 4): framing,
// parsing of firmware lines, command formatting, and the drive mixer (section 5).
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace roverd {

constexpr int DEFAULT_PWM_MAX = 150;
constexpr int DEFAULT_TIMEOUT_MS = 300;

enum Flag : uint32_t {
    FLAG_MOVING = 1,
    // 2 is unused: the bit of a flag the firmware no longer sets.
    FLAG_LOW_PACK = 4,
    FLAG_CMD_TIMEOUT = 8,
    FLAG_BAD_LINE = 16,
    FLAG_SLOWED = 32,
    // Firmware 2.2.0: the board's 5 V rail has read outside rail_min..rail_max (the hello) for 200 ms.
    // A report: the firmware drives on.
    FLAG_RAIL = 64,
    // Firmware 2.3.0: the controller restarted less than 2 s ago. Not a fault of its own and not an
    // event of its own: the restart is announced once, as FIRMWARE_RESTART.
    FLAG_BOOT = 128,
};

// Name of a single flag bit; "FLAG_<bit>" for bits the protocol does not define.
std::string flag_name(uint32_t bit);

uint8_t checksum(std::string_view payload);
// "$<payload>*HH\n"
std::string frame(std::string_view payload);
// The payload of "$<payload>*HH" (a trailing '\r' is tolerated); nullopt when the frame or its
// checksum is wrong. Bytes before the last '$' are line noise and ignored.
std::optional<std::string> unframe(std::string_view line);

// Splits a byte stream into lines. Partial reads are joined; a line longer than max_len is
// discarded up to its newline and counted as overlong.
class LineAssembler {
public:
    explicit LineAssembler(size_t max_len = 256) : max_len_(max_len) {}

    template <class F>
    void feed(const char* data, size_t n, F&& on_line) {
        for (size_t i = 0; i < n; ++i) {
            const char c = data[i];
            if (c == '\n') {
                if (overflow_) {
                    overflow_ = false;
                } else if (!buf_.empty()) {
                    on_line(std::string_view(buf_));
                }
                buf_.clear();
            } else if (!overflow_) {
                if (buf_.size() >= max_len_) {
                    overflow_ = true;
                    ++overlong_;
                    buf_.clear();
                } else {
                    buf_.push_back(c);
                }
            }
        }
    }
    void reset() {
        buf_.clear();
        overflow_ = false;
    }
    uint64_t overlong() const { return overlong_; }

private:
    size_t max_len_;
    std::string buf_;
    bool overflow_ = false;
    uint64_t overlong_ = 0;
};

struct Hello {
    std::string name;
    std::string version;
    std::map<std::string, std::string> limits;  // key=value tokens
    int pwm_max = DEFAULT_PWM_MAX;
    int timeout_ms = DEFAULT_TIMEOUT_MS;
    // Firmware 2.2.0's rail_cal: false only when the hello says rail_cal=0, a board whose rail constant
    // (BANDGAP_MV) is not yet set, so that the rail it reports is not to be believed. A hello without
    // the key (older firmware, which reports no rail) leaves it true.
    bool rail_calibrated = true;
    // Firmware 2.3.0: why the chip started (the MCUSR reset flags). `reset` is the firmware's own names
    // joined by '+' (PWR, EXT, BOR, WDT) or "none" (the bootloader cleared MCUSR and passed nothing on);
    // empty when the hello has no such field (older firmware). mcusr and r2 are its two raw hex bytes.
    // The three are not in `limits`: they describe one boot, not the firmware.
    std::string reset;
    std::string mcusr;
    std::string r2;
};

// The cause of a restart in words, from a hello's reset field: "external reset", "power-on",
// "brown-out", "watchdog", several joined by " + ", or why it is not known.
std::string describe_reset(const Hello& h);

struct Telemetry {
    uint32_t ms = 0;
    int64_t mv = 0;
    int64_t cm = 0;
    int64_t left = 0;
    int64_t right = 0;
    int64_t pan = 0;
    uint32_t flags = 0;
    int64_t loop_us = 0;
    int64_t seq = 0;
    // Firmware 2.2.0: the board's 5 V rail in mV, the eleventh field (0 = the firmware has not
    // measured it yet). Nullopt on a line of ten fields (firmware 2.1.0 and earlier).
    std::optional<int64_t> rail_mv;
};

struct FirmwareError {
    int64_t code = 0;
    std::string text;
};

std::optional<Hello> parse_hello(std::string_view payload);
std::optional<Telemetry> parse_telemetry(std::string_view payload);
std::optional<FirmwareError> parse_error(std::string_view payload);

std::string cmd_drive(int left, int right, unsigned seq);
std::string cmd_pan(int deg);
std::string cmd_stop();
std::string cmd_hello();

struct Wheels {
    int left = 0;
    int right = 0;
};

// left = (linear - angular) * pwm_max, right = (linear + angular) * pwm_max, both scaled down
// together when either exceeds pwm_max. Inputs are clamped to [-1, 1]; NaN counts as 0.
Wheels mix(double linear, double angular, int pwm_max);
constexpr int MAX_DRIVE_TRIM = 300;

// The static wheel trim, in tenths of a percent (clamped to +-MAX_DRIVE_TRIM): positive slows the
// left wheel, negative the right, by |drive_trim| / 1000; the other wheel is untouched. Rounds to
// nearest, and a nonzero wheel stays nonzero.
Wheels trim(Wheels w, int drive_trim);

// Who corrects the unequal wheels (rover-bot#29): roverd's drive_trim, for every controller that drives
// open loop (the console, the agent interface, scripted drives), or the controller itself. An Intent whose
// channel OWN_TRIM_CHANNEL is over 0.5 says the sender trims the wheels itself (roverslam's explorer, with
// its learned steer trim): roverd then relays the mix untrimmed, so the two trims never stack. The channel
// is the adapter's, not the robot description's: the console never shows or sends it.
inline constexpr const char* OWN_TRIM_CHANNEL = "own_trim";
// The mix of one Intent with the trim that applies to it: drive_trim, or none when own_trim is over 0.5
// (NaN is not).
Wheels intent_wheels(double linear, double angular, double own_trim, int pwm_max, int drive_trim);

// drive_trim when /etc/rover.conf leaves it out (or says "auto"): on the real rover this value, the
// carpet's (rover-bot#29, docs/2026-12-09-drive-trim.md); under --simulated 0, as the twin's default
// wheels are equal. A whole number in the setting always wins.
constexpr int ROVER_DRIVE_TRIM = 150;
// The setting ("auto" or a whole number, as rover_conf checked it) -> the trim, and in *why what decided.
int resolve_drive_trim(const std::string& setting, bool simulated, std::string* why);
// Clamp to [0, 180] and round; NaN gives nullopt.
std::optional<int> pan_degrees(double value);

}  // namespace roverd
