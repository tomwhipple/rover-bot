#include "rover_core.h"

namespace rover {

namespace {

struct LineBuf {
  // 192 holds the longest line, the hello (at most 171 bytes framed with the rail limits, rail_cal
  // and the reset fields), with room for a longer version number. c() drops what does not fit, which
  // would cut a line without a sign of it, so the host test compares every hello with its whole text.
  char b[192];
  uint8_t n = 1;  // b[0] is reserved for '$'

  void c(char ch) {
    if (n + 5u >= sizeof(b)) return;
    b[n++] = ch;
  }
  void str(const char *s) { while (*s) c(*s++); }
  void u(uint32_t v) {
    char t[10];
    uint8_t k = 0;
    do { t[k++] = static_cast<char>('0' + v % 10); v /= 10; } while (v);
    while (k) c(t[--k]);
  }
  void hex2(uint8_t v) {
    c("0123456789ABCDEF"[v >> 4]);
    c("0123456789ABCDEF"[v & 15]);
  }
  void s(int32_t v) {
    if (v < 0) { c('-'); u((uint32_t)(-(v + 1)) + 1u); }
    else u((uint32_t)v);
  }
  // Wraps the payload built so far as "$payload*HH\n".
  void finish() {
    uint8_t x = 0;
    for (uint8_t i = 1; i < n; i++) x ^= (uint8_t)b[i];
    b[0] = '$';
    b[n++] = '*';
    b[n++] = "0123456789ABCDEF"[x >> 4];
    b[n++] = "0123456789ABCDEF"[x & 15];
    b[n++] = '\n';
  }
};

// Parses " [-]digits" at p. Magnitude only; the caller range-checks.
bool num(const char *&p, bool &neg, uint32_t &mag) {
  if (*p != ' ') return false;
  p++;
  neg = false;
  if (*p == '-') { neg = true; p++; }
  if (*p < '0' || *p > '9') return false;
  mag = 0;
  while (*p >= '0' && *p <= '9') {
    uint32_t d = *p - '0';
    if (mag > (0xFFFFFFFFu - d) / 10) return false;
    mag = mag * 10 + d;
    p++;
  }
  return true;
}

int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

int16_t clamp_pwm(int v) {
  return static_cast<int16_t>(v > PWM_MAX ? PWM_MAX : v < -PWM_MAX ? -PWM_MAX : v);
}

}  // namespace

uint8_t reset_flags(const ResetInfo &r) {
  const uint8_t all = RST_PORF | RST_EXTRF | RST_BORF | RST_WDRF;
  const uint8_t from_mcusr = (uint8_t)(r.mcusr & all);
  if (from_mcusr != 0) return from_mcusr;
  if ((r.r2 & all) && !(r.r2 & ~all)) return r.r2;
  return 0;
}

Core::Core(bool rail_calibrated, const ResetInfo *reset)
    : rx_n_(0), in_line_(false), overflow_(false), garbage_(false),
      tx_head_(0), tx_n_(0), tx_dropped_(0), bad_count_(0),
      cmd_l_(0), cmd_r_(0), seq_(0), last_v_ms_(0), next_t_ms_(0),
      loop_max_us_(0), have_cmd_(false), v_pending_(false), timed_out_(false),
      bad_seen_(false), t_started_(false), rail_calibrated_(rail_calibrated),
      reset_known_(reset != nullptr), reset_{reset ? reset->mcusr : uint8_t(0), reset ? reset->r2 : uint8_t(0)},
      boot_started_(false), boot_ms_(0),
      pan_(PAN_DEFAULT), pan_target_(PAN_DEFAULT), refusing_(0), pan_moving_(false), pan_ms_(0),
      applied_l_(0), applied_r_(0), rail_bad_(false), rail_seen_(false), rail_since_ms_(0) {
  rxbuf_[0] = 0;
  send_hello();
}

void Core::queue(const char *line, uint8_t n) {
  if (TX_SIZE - tx_n_ < n) { tx_dropped_++; return; }
  for (uint8_t i = 0; i < n; i++) {
    uint16_t at = tx_head_ + tx_n_;
    tx_[at >= TX_SIZE ? at - TX_SIZE : at] = (uint8_t)line[i];
    tx_n_++;
  }
}

int Core::tx_pop() {
  if (!tx_n_) return -1;
  uint8_t b = tx_[tx_head_];
  tx_head_ = tx_head_ + 1 == TX_SIZE ? 0 : tx_head_ + 1;
  tx_n_--;
  return b;
}

size_t Core::tx_read(uint8_t *buf, size_t cap) {
  size_t k = 0;
  while (k < cap && tx_n_) buf[k++] = (uint8_t)tx_pop();
  return k;
}

void Core::send_hello() {
  LineBuf l;
  l.str("H rover " ROVER_VERSION " pwm_max=");
  l.u(PWM_MAX);
  l.str(" slow_cm=");
  l.u(SLOW_CM);
  l.str(" creep_cm=");
  l.u(CREEP_CM);
  l.str(" creep_pwm=");
  l.u(CREEP_PWM);
  l.str(" min_mv=");
  l.u(MIN_PACK_MV);
  l.str(" timeout_ms=");
  l.u(CMD_TIMEOUT_MS);
  l.str(" rail_min=");
  l.u(RAIL_MIN_MV);
  l.str(" rail_max=");
  l.u(RAIL_MAX_MV);
  l.str(" rail_cal=");
  l.c(rail_calibrated_ ? '1' : '0');
  if (reset_known_) {
    // Why the chip restarted, from MCUSR: names of every flag set joined by '+', "none" when there is
    // nothing to read (a bootloader that clears MCUSR without passing it on), and the two raw bytes.
    const uint8_t f = reset_flags(reset_);
    l.str(" reset=");
    if (!f) l.str("none");
    static const struct { uint8_t bit; const char *name; } names[] = {
        {RST_PORF, "PWR"}, {RST_EXTRF, "EXT"}, {RST_BORF, "BOR"}, {RST_WDRF, "WDT"}};
    bool first = true;
    for (const auto &n : names) {
      if (!(f & n.bit)) continue;
      if (!first) l.c('+');
      l.str(n.name);
      first = false;
    }
    l.str(" mcusr=");
    l.hex2(reset_.mcusr);
    l.str(" r2=");
    l.hex2(reset_.r2);
  }
  l.finish();
  queue(l.b, l.n);
}

void Core::send_error(uint8_t code, const char *text) {
  LineBuf l;
  l.str("E ");
  l.u(code);
  l.c(' ');
  l.str(text);
  l.finish();
  queue(l.b, l.n);
}

void Core::send_state(const Inputs &in, bool moving, bool low, bool slowed, bool rail) {
  const bool booting = reset_known_ && (uint32_t)(in.now_ms - boot_ms_) < (uint32_t)BOOT_FLAG_MS;
  uint8_t flags = (moving ? F_MOVING : 0) | (slowed ? F_SLOWED : 0) | (booting ? F_BOOT : 0) |
                  (low ? F_LOW_PACK : 0) | (timed_out_ ? F_CMD_TIMEOUT : 0) |
                  (bad_seen_ ? F_BAD_LINE : 0) | (rail ? F_RAIL : 0);
  LineBuf l;
  l.str("T ");
  l.u(in.now_ms);
  l.c(' ');
  l.u(in.pack_mv);
  l.c(' ');
  l.u(in.range_cm > NO_ECHO_CM ? NO_ECHO_CM : in.range_cm);
  l.c(' ');
  l.s(applied_l_);
  l.c(' ');
  l.s(applied_r_);
  l.c(' ');
  l.s(pan_);
  l.c(' ');
  l.u(flags);
  l.c(' ');
  l.u(loop_max_us_);
  l.c(' ');
  l.u(seq_);
  l.c(' ');
  l.u(in.rail_mv);  // eleventh field, firmware 2.2.0: the rail in mV, 0 when not measured
  l.finish();
  queue(l.b, l.n);
  bad_seen_ = false;
  loop_max_us_ = 0;
}

void Core::rx(uint8_t c) {
  if (c == '\r') return;
  if (c == '$') {
    if (in_line_) { bad_seen_ = true; bad_count_++; }
    in_line_ = true;
    overflow_ = false;
    garbage_ = false;
    rx_n_ = 0;
    return;
  }
  if (c == '\n') {
    if (in_line_) process_line();
    else if (garbage_) { bad_seen_ = true; bad_count_++; }
    in_line_ = false;
    garbage_ = false;
    rx_n_ = 0;
    return;
  }
  if (!in_line_) { garbage_ = true; return; }
  if (rx_n_ < RX_MAX) rxbuf_[rx_n_++] = (char)c;
  else overflow_ = true;
}

void Core::process_line() {
  if (overflow_ || rx_n_ < 3 || rxbuf_[rx_n_ - 3] != '*') {
    bad_seen_ = true;
    bad_count_++;
    return;
  }
  uint8_t p = rx_n_ - 3;
  int hi = hexval(rxbuf_[p + 1]), lo = hexval(rxbuf_[p + 2]);
  uint8_t x = 0;
  for (uint8_t i = 0; i < p; i++) x ^= (uint8_t)rxbuf_[i];
  if (hi < 0 || lo < 0 || x != (uint8_t)(hi << 4 | lo)) {
    bad_seen_ = true;
    bad_count_++;
    return;
  }
  rxbuf_[p] = 0;
  command(rxbuf_);
}

void Core::command(const char *p) {
  const char c = p[0];
  bool neg;
  uint32_t a, b, s;
  const char *q = p + 1;
  if (c == 'V') {
    bool na, nb, ns;
    q = p + 1;
    if (!num(q, na, a) || !num(q, nb, b) || !num(q, ns, s) || *q || ns ||
        a > 255 || b > 255) {
      send_error(E_ARGUMENT, "bad V arguments");
      return;
    }
    cmd_l_ = clamp_pwm(na ? -(int)a : (int)a);
    cmd_r_ = clamp_pwm(nb ? -(int)b : (int)b);
    seq_ = s;
    v_pending_ = true;
    timed_out_ = false;
  } else if (c == 'P') {
    if (!num(q, neg, a) || *q) {
      send_error(E_ARGUMENT, "bad P arguments");
      return;
    }
    const int deg = a > 90 ? (neg ? -90 : 90) : (neg ? -(int)a : (int)a);
    pan_target_ = (int8_t)(deg > PAN_EDGE_LEFT ? PAN_EDGE_LEFT : deg < PAN_EDGE_RIGHT ? PAN_EDGE_RIGHT : deg);
  } else if (c == 'S' && !p[1]) {
    have_cmd_ = false;
    v_pending_ = false;
    timed_out_ = false;
    cmd_l_ = cmd_r_ = 0;
    pan_target_ = pan_;  // stop means everything: the pan stays where it is
  } else if (c == '?' && !p[1]) {
    send_hello();
  } else {
    send_error(E_UNKNOWN, "unknown command");
  }
}

Outputs Core::tick(const Inputs &in) {
  if (in.loop_us > loop_max_us_) loop_max_us_ = in.loop_us;
  if (!boot_started_) {
    boot_started_ = true;
    boot_ms_ = in.now_ms;
  }

  // F_RAIL follows the rail once it has read the other way for RAIL_HOLD_MS. A change of the input
  // shorter than that never reaches the flag (a dip, or a brief recovery); a longer one only has its
  // edges delayed. The sketch measures the rail once a second and each measurement stands for the
  // next, so from it the hold delays the edges and filters nothing
  // (docs/2026-12-07-rail-telemetry.md). A rail of 0 (not measured) is not outside the limits, and
  // while the rail is untrusted (rail_trusted false: BANDGAP_MV unset, the reading off by up to 10 %)
  // nothing is judged on it: outside stays false, so a flag already up clears after the hold and
  // stays clear.
  const bool outside = in.rail_trusted && in.rail_mv != 0 &&
                       (in.rail_mv < RAIL_MIN_MV || in.rail_mv > RAIL_MAX_MV);
  if (!rail_seen_ || outside == rail_bad_) {
    rail_seen_ = true;
    rail_since_ms_ = in.now_ms;  // the rail agrees with the flag: nothing is pending
  } else if ((uint32_t)(in.now_ms - rail_since_ms_) >= (uint32_t)RAIL_HOLD_MS) {
    rail_bad_ = outside;
    rail_since_ms_ = in.now_ms;
  }

  if (v_pending_) {
    v_pending_ = false;
    have_cmd_ = true;
    last_v_ms_ = in.now_ms;
  }
  if (have_cmd_ && (uint32_t)(in.now_ms - last_v_ms_) >= (uint32_t)CMD_TIMEOUT_MS) {
    have_cmd_ = false;
    if (cmd_l_ || cmd_r_) timed_out_ = true;
    cmd_l_ = cmd_r_ = 0;
  }

  const bool low = in.pack_mv < MIN_PACK_MV;
  const bool forward = cmd_l_ + cmd_r_ > 0;
  const bool low_refuse = low && (cmd_l_ || cmd_r_);
  const uint8_t refusing = low_refuse ? E_LOW_PACK : 0;
  if (refusing && refusing != refusing_) send_error(refusing, "low pack");
  refusing_ = refusing;

  bool slowed = false;
  if (refusing) {
    applied_l_ = applied_r_ = 0;
  } else {
    applied_l_ = cmd_l_;
    applied_r_ = cmd_r_;
    if (forward && in.range_cm < SLOW_CM) {
      const int32_t cap =
          in.range_cm < CREEP_CM
              ? CREEP_PWM
              : CREEP_PWM + (int32_t)(PWM_MAX - CREEP_PWM) * (in.range_cm - CREEP_CM) / (SLOW_CM - CREEP_CM);
      const int32_t l = cmd_l_ < 0 ? -(int32_t)cmd_l_ : cmd_l_;
      const int32_t r = cmd_r_ < 0 ? -(int32_t)cmd_r_ : cmd_r_;
      const int32_t big = l > r ? l : r;
      if (big > cap) {
        applied_l_ = (int16_t)(cmd_l_ * cap / big);
        applied_r_ = (int16_t)(cmd_r_ * cap / big);
        slowed = true;
      }
    }
  }

  // The pan follows its target a degree at a time, so no command can slam the servo.
  if (pan_ == pan_target_) {
    pan_moving_ = false;
  } else if (!pan_moving_) {
    pan_moving_ = true;
    pan_ms_ = in.now_ms;
  } else {
    uint32_t deg = (uint32_t)(in.now_ms - pan_ms_) / PAN_MS_PER_DEG;
    const uint32_t gap = (uint32_t)(pan_ < pan_target_ ? pan_target_ - pan_ : pan_ - pan_target_);
    if (deg > gap) deg = gap;
    pan_ = (int8_t)(pan_ < pan_target_ ? pan_ + (int)deg : pan_ - (int)deg);
    pan_ms_ += deg * PAN_MS_PER_DEG;
  }

  if (!t_started_) {
    t_started_ = true;
    next_t_ms_ = in.now_ms;
  }
  if ((int32_t)(in.now_ms - next_t_ms_) >= 0) {
    send_state(in, applied_l_ || applied_r_, low, slowed, rail_bad_);
    next_t_ms_ += T_PERIOD_MS;
    if ((int32_t)(in.now_ms - next_t_ms_) >= 0) next_t_ms_ = in.now_ms + T_PERIOD_MS;
  }

  Outputs o;
  o.left = applied_l_;
  o.right = applied_r_;
  o.pan = pan_;
  return o;
}

}  // namespace rover

#if !defined(ARDUINO) && !defined(__AVR__)
#include <new>

#define RC_EXPORT extern "C" __attribute__((visibility("default")))

// The hello is queued by the constructor, so whether the board is calibrated (the hello's rail_cal)
// is chosen here, not by a setter after it. rc_host_new() is the uncalibrated board, as the sketch's
// default; the twin's rail is exact, so it makes a calibrated one.
RC_EXPORT void *rc_host_new(void) { return new (std::nothrow) rover::Core(false); }

RC_EXPORT void *rc_host_new_calibrated(uint8_t calibrated) {
  return new (std::nothrow) rover::Core(calibrated != 0);
}

// A core that says why it "restarted", as the sketch's does (the hello's reset fields and F_BOOT).
RC_EXPORT void *rc_host_new_reset(uint8_t calibrated, uint8_t mcusr, uint8_t r2) {
  const rover::ResetInfo info = {mcusr, r2};
  return new (std::nothrow) rover::Core(calibrated != 0, &info);
}

RC_EXPORT void rc_host_free(void *rc) { delete static_cast<rover::Core *>(rc); }

RC_EXPORT void rc_host_rx(void *rc, const uint8_t *data, size_t n) {
  rover::Core *core = static_cast<rover::Core *>(rc);
  for (size_t i = 0; i < n; i++) core->rx(data[i]);
}

RC_EXPORT void rc_host_tick(void *rc, uint32_t now_ms, uint16_t pack_mv, uint16_t rail_mv,
                            uint8_t rail_trusted, uint16_t range_cm, uint32_t loop_us,
                            int16_t *left_pwm, int16_t *right_pwm,
                            int8_t *pan_deg) {
  rover::Inputs in = {now_ms, pack_mv, rail_mv, rail_trusted != 0, range_cm, loop_us};
  rover::Outputs o = static_cast<rover::Core *>(rc)->tick(in);
  *left_pwm = o.left;
  *right_pwm = o.right;
  *pan_deg = o.pan;
}

RC_EXPORT size_t rc_host_tx(void *rc, uint8_t *buf, size_t cap) {
  return static_cast<rover::Core *>(rc)->tx_read(buf, cap);
}
#endif
