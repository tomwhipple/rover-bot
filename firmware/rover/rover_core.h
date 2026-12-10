// Rover firmware logic: protocol parsing, limits, state reporting.
// No Arduino dependency, no heap. See docs/serial-protocol.md.
#ifndef ROVER_CORE_H
#define ROVER_CORE_H

#include <stddef.h>
#include <stdint.h>

namespace rover {

constexpr int PWM_MAX = 150;
// Forward speed depends on the range ahead (provisional; to be replaced by measured values). The
// cap on the larger wheel is PWM_MAX from SLOW_CM out, falls linearly to CREEP_PWM at CREEP_CM, and
// stays CREEP_PWM below it, a range of 0 (a blinded sensor) included. The range never stops the
// rover: whatever drives it decides when to stop. Reverse and pivots are not capped.
constexpr int SLOW_CM = 80;
constexpr int CREEP_CM = 10;
constexpr int CREEP_PWM = 60;
static_assert(CREEP_CM >= 0 && CREEP_CM < SLOW_CM, "CREEP_CM must be below SLOW_CM");
static_assert(CREEP_PWM > 0 && CREEP_PWM <= PWM_MAX, "CREEP_PWM must be in 1..PWM_MAX");
constexpr int MIN_PACK_MV = 10500;
// The 5 V rail the board runs on (AVcc, the ADC's reference). A measured rail that has read outside
// RAIL_MIN_MV to RAIL_MAX_MV for RAIL_HOLD_MS sets F_RAIL, and one back inside for as long clears
// it. The hold is on what arrives in Inputs: a change shorter than it is filtered out, and a longer
// one only has its edges delayed.
constexpr int RAIL_MIN_MV = 4750;
constexpr int RAIL_MAX_MV = 5250;
constexpr int RAIL_HOLD_MS = 200;
constexpr int CMD_TIMEOUT_MS = 300;
constexpr int T_PERIOD_MS = 50;
constexpr int NO_ECHO_CM = 999;
// Pan is in degrees, 0 straight ahead, + to the left. A P command names -90..90; the pan stops at
// the edges below. Beyond them the camera's ribbon cable is strained, and they are inside the
// servo's travel (685..2215 us with the sketch's calibration).
constexpr int PAN_EDGE_LEFT = 75;
constexpr int PAN_EDGE_RIGHT = -75;
constexpr int PAN_DEFAULT = 0;
constexpr int PAN_MS_PER_DEG = 16;  // the pan moves to a commanded angle at 62.5 deg/s
#define ROVER_VERSION "2.3.0"

// Why the chip last restarted: the bits of the AVR's MCUSR (datasheet "Reset flags"). A bootloader
// that clears MCUSR before the application runs (Optiboot 4.x does) leaves nothing to read there;
// later Optiboot versions pass the value in r2 instead. The sketch saves both raw (rover.ino).
constexpr uint8_t RST_PORF = 1;   // power-on
constexpr uint8_t RST_EXTRF = 2;  // external reset (the reset pin: the bootloader's entry, flashing)
constexpr uint8_t RST_BORF = 4;   // brown-out
constexpr uint8_t RST_WDRF = 8;   // watchdog
// F_BOOT stays up in T for this long after the core starts: a host that missed the hello still sees
// that the controller has just restarted.
constexpr int BOOT_FLAG_MS = 2000;

struct ResetInfo {
  uint8_t mcusr;  // MCUSR as the application found it (0 when the bootloader cleared it)
  uint8_t r2;     // r2 at the application's first instruction (Optiboot 5+ passes MCUSR there)
};
// The reset flags to believe: mcusr when it has any, else r2 when it holds only flag bits (a
// bootloader that does not pass MCUSR leaves whatever it used r2 for), else 0.
uint8_t reset_flags(const ResetInfo &r);

enum Flag : uint8_t {
  F_MOVING = 1,
  // 2 is unused: the bit of a flag the protocol no longer sets.
  F_LOW_PACK = 4,
  F_CMD_TIMEOUT = 8,
  F_BAD_LINE = 16,
  F_SLOWED = 32,
  // The 5 V rail has read outside RAIL_MIN_MV..RAIL_MAX_MV for RAIL_HOLD_MS. It only reports: it
  // stops no motor and changes no output. The pack's low-voltage rule stays the only one that
  // refuses to drive.
  F_RAIL = 64,
  // The controller restarted less than BOOT_FLAG_MS ago. Only a core given a ResetInfo (the sketch)
  // sets it. The hello that goes out at boot says why (reset=, mcusr=, r2=).
  F_BOOT = 128,
};

enum ErrCode : uint8_t {
  E_UNKNOWN = 1,
  E_ARGUMENT = 2,
  // 3 is unused: the code of an error the protocol no longer sends.
  E_LOW_PACK = 4,
};

struct Inputs {
  uint32_t now_ms;
  uint16_t pack_mv;
  uint16_t rail_mv;   // the 5 V rail as the sketch measured it; 0 = not measured
  // Whether the rail's level is to be judged: the sketch sets it from its BANDGAP_CALIBRATED. While it
  // is false the measured rail is reported but nothing is raised on it (F_RAIL can only be raised on a
  // trusted rail), because BANDGAP_MV is unset and the reading is off by the chip's share of the
  // 1.0 to 1.2 V bandgap spread.
  bool rail_trusted;
  uint16_t range_cm;  // NO_ECHO_CM (or more) = nothing in range
  uint32_t loop_us;   // duration of the previous loop iteration
};

struct Outputs {
  int16_t left;
  int16_t right;
  int8_t pan;
};

class Core {
 public:
  static constexpr uint8_t RX_MAX = 40;    // payload + "*HH"
  static constexpr uint8_t TX_SIZE = 224;

  // rail_calibrated is the sketch's BANDGAP_CALIBRATED, and it must arrive here: the hello is queued
  // by this constructor, at global construction, before setup() runs, so a setter called later would
  // be too late for the hello that is already in the queue. It only picks the hello's rail_cal digit;
  // what the rail is trusted for on each tick is Inputs::rail_trusted.
  // reset is what the sketch saved at start-up (null on the host: no reset fields in the hello, no F_BOOT).
  // It is an argument for the same reason: the hello is queued here.
  explicit Core(bool rail_calibrated = false, const ResetInfo *reset = nullptr);
  void rx(uint8_t byte);
  Outputs tick(const Inputs &in);

  // Bytes for the host, oldest first. Lines are queued whole or not at all.
  int tx_pop();  // -1 when empty
  size_t tx_read(uint8_t *buf, size_t cap);
  size_t tx_pending() const { return tx_n_; }

  uint16_t bad_lines() const { return bad_count_; }
  uint16_t tx_dropped() const { return tx_dropped_; }

 private:
  void process_line();
  void command(const char *p);
  void send_hello();
  void send_error(uint8_t code, const char *text);
  void send_state(const Inputs &in, bool moving, bool low, bool slowed, bool rail);
  void queue(const char *line, uint8_t n);

  char rxbuf_[RX_MAX + 1];
  uint8_t rx_n_;
  bool in_line_, overflow_, garbage_;

  uint8_t tx_[TX_SIZE];
  uint8_t tx_head_, tx_n_;
  uint16_t tx_dropped_, bad_count_;

  int16_t cmd_l_, cmd_r_;
  uint32_t seq_, last_v_ms_, next_t_ms_, loop_max_us_;
  bool have_cmd_, v_pending_, timed_out_, bad_seen_, t_started_;
  bool rail_calibrated_;  // the sketch's BANDGAP_CALIBRATED, for the hello's rail_cal digit
  bool reset_known_;      // the sketch gave a ResetInfo
  ResetInfo reset_;
  bool boot_started_;
  uint32_t boot_ms_;      // now_ms of the first tick: F_BOOT runs BOOT_FLAG_MS from it
  int8_t pan_, pan_target_;
  uint8_t refusing_;
  bool pan_moving_;
  uint32_t pan_ms_;
  int16_t applied_l_, applied_r_;
  // F_RAIL, and since when the rail has read the other way (so a change waits RAIL_HOLD_MS).
  bool rail_bad_, rail_seen_;
  uint32_t rail_since_ms_;
};

}  // namespace rover

#endif
