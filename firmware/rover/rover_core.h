// Rover firmware logic: protocol parsing, limits, state reporting.
// No Arduino dependency, no heap. See docs/serial-protocol.md.
#ifndef ROVER_CORE_H
#define ROVER_CORE_H

#include <stddef.h>
#include <stdint.h>

namespace rover {

constexpr int PWM_MAX = 150;
// Forward speed depends on the range ahead (provisional; to be replaced by measured values). Closer
// than STOP_CM nothing drives forward, unless the drive command asserts the override: then the cap
// stays at CREEP_PWM. From STOP_CM the cap on the larger wheel is CREEP_PWM, rising
// linearly to PWM_MAX at SLOW_CM; from SLOW_CM out there is no cap. Reverse and pivots are not capped.
constexpr int STOP_CM = 20;
constexpr int SLOW_CM = 80;
constexpr int CREEP_PWM = 60;
static_assert(STOP_CM >= 0 && STOP_CM < SLOW_CM, "STOP_CM must be below SLOW_CM");
static_assert(CREEP_PWM > 0 && CREEP_PWM <= PWM_MAX, "CREEP_PWM must be in 1..PWM_MAX");
constexpr int MIN_PACK_MV = 10500;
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
#define ROVER_VERSION "2.1.0"

enum Flag : uint8_t {
  F_MOVING = 1,
  F_BLOCKED = 2,
  F_LOW_PACK = 4,
  F_CMD_TIMEOUT = 8,
  F_BAD_LINE = 16,
  F_SLOWED = 32,
  F_OVERRIDE = 64,
};

enum ErrCode : uint8_t {
  E_UNKNOWN = 1,
  E_ARGUMENT = 2,
  E_BLOCKED = 3,
  E_LOW_PACK = 4,
};

struct Inputs {
  uint32_t now_ms;
  uint16_t pack_mv;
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
  static constexpr uint8_t TX_SIZE = 160;

  Core();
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
  void send_state(const Inputs &in, bool moving, bool blocked, bool low, bool slowed,
                  bool override_active);
  void queue(const char *line, uint8_t n);

  char rxbuf_[RX_MAX + 1];
  uint8_t rx_n_;
  bool in_line_, overflow_, garbage_;

  uint8_t tx_[TX_SIZE];
  uint8_t tx_head_, tx_n_;
  uint16_t tx_dropped_, bad_count_;

  int16_t cmd_l_, cmd_r_;
  uint32_t seq_, last_v_ms_, next_t_ms_, loop_max_us_;
  bool cmd_o_;
  bool have_cmd_, v_pending_, timed_out_, bad_seen_, blocked_seen_, t_started_;
  int8_t pan_, pan_target_;
  uint8_t refusing_;
  bool pan_moving_;
  uint32_t pan_ms_;
  int16_t applied_l_, applied_r_;
};

}  // namespace rover

#endif
