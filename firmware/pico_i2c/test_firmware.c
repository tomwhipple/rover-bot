// The logic of the patched USB-to-I2C firmware (rover-bot#143) against a stand-in for the Pico SDK (fake_sdk.h) with a made-up device
// at 0x29 on GP2/GP3, driven with the control transfers Linux's i2c-tiny-usb sends. It runs on the build machine: what it shows is
// main.c's logic, not that the firmware builds for a Pico, enumerates or works on a bus. Built and run by test_firmware.sh.
#include "fake_sdk.h"

#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define main firmware_main
#include "main.c"  // the patched copy test_firmware.sh made
#undef main

#define CHECK(c)                                                      \
  do {                                                                \
    if (!(c)) {                                                       \
      printf("FAIL: test_firmware.c:%d: %s\n", __LINE__, #c);         \
      exit(1);                                                        \
    }                                                                 \
  } while (0)

enum { SDA = 2, SCL = 3, DEVICE = 0x29 };

// --- the board: pins, time, the controller, the device ---
static struct {
  int function;
  bool out, pulled_up;
} pins[30];
static uint64_t now_us;
static bool scl_held, sda_held;  // held low for good, by a fault
static uint64_t stop_ends_us;    // SDA is still low until then: the STOP after a refused read, which the SDK does not wait for
static bool device_present = true;
static int refuse_data_byte = -1;  // the device refuses this byte of a write
static uint8_t memory[65536];
static uint16_t cursor;

i2c_inst_t fake_i2c1;
static uint baud;             // what the controller was last given
static bool controller_hung;  // after a timeout, until i2c_init
static int sda_low_result = PICO_ERROR_TIMEOUT;  // what a transfer returns with SDA held low: a timeout, or GENERIC at once (arbitration lost)
static int inits, messages, stops, restarts;

// The device's side of a message that was cut off, bit by bit, as the lines are moved by hand (the SDK's own transfers are not
// done in bits: begin()). It changes SDA when SCL falls, reads it when SCL rises, and a START or a STOP ends whatever it was doing.
static struct {
  enum { IDLE, SENDING, HOST_ACK, RECEIVING, OWN_ACK } state;
  uint8_t byte;
  int bit;    // SENDING: the bit on the line, 7 first; RECEIVING: how many bits have come
  bool more;  // HOST_ACK: the host has acknowledged, another byte follows
} dev;
static bool was_scl = true, was_sda = true;

static bool driven_low(uint pin) { return pins[pin].function == GPIO_FUNC_SIO && pins[pin].out; }
static bool level(uint pin) {
  if (driven_low(pin)) return false;
  if (pin == SCL && scl_held) return false;
  if (pin == SDA && (sda_held || now_us < stop_ends_us || dev.state == OWN_ACK)) return false;
  if (pin == SDA && dev.state == SENDING && !((dev.byte >> dev.bit) & 1)) return false;
  return pins[pin].pulled_up;
}

static void lines_moved(void) {
  const bool scl = level(SCL);
  if (was_scl && !scl) {
    if (dev.state == SENDING && dev.bit-- == 0) dev.state = HOST_ACK, dev.more = false;
    else if (dev.state == HOST_ACK) dev.state = dev.more ? SENDING : IDLE, dev.bit = 7;
    else if (dev.state == RECEIVING && dev.bit == 8) dev.state = OWN_ACK;
    else if (dev.state == OWN_ACK) dev.state = RECEIVING, dev.bit = 0;
  } else if (!was_scl && scl) {
    if (dev.state == HOST_ACK) dev.more = !level(SDA);
    else if (dev.state == RECEIVING) dev.bit++;
  } else if (scl && was_sda != level(SDA)) {
    dev.state = IDLE;  // SDA moved while SCL was high: a START or a STOP
  }
  was_scl = scl;
  was_sda = level(SDA);
}
static void cut_off(int state, uint8_t byte, int bit) {  // the device is left in the middle of a message, both of the host's lines let go
  dev.state = state;
  dev.byte = byte;
  dev.bit = bit;
  was_scl = level(SCL);
  was_sda = level(SDA);
}

void gpio_init(uint gpio) {
  pins[gpio].out = false;
  pins[gpio].function = GPIO_FUNC_SIO;
  lines_moved();
}
void gpio_set_function(uint gpio, int fn) { pins[gpio].function = fn; }
void gpio_pull_up(uint gpio) { pins[gpio].pulled_up = true; }
void gpio_set_dir(uint gpio, bool out) {
  pins[gpio].out = out;
  lines_moved();
}
bool gpio_get(uint gpio) { return level(gpio); }
void busy_wait_us_32(uint32_t us) { now_us += us; }

uint i2c_set_baudrate(i2c_inst_t* i2c, uint baudrate) {
  CHECK(i2c == i2c1 && baudrate > 0);
  return baud = baudrate;
}
uint i2c_init(i2c_inst_t* i2c, uint baudrate) {
  inits++;
  controller_hung = false;
  i2c->restart_on_next = false;
  return i2c_set_baudrate(i2c, baudrate);
}

// What the two transfers share: the result, or 1 to go on. Time passes at the bus rate, nine clocks a byte.
static int begin(i2c_inst_t* i2c, uint8_t addr, size_t len, uint timeout_us) {
  CHECK(i2c == i2c1);
  if (len == 0) return 0;  // the SDK's loop over the bytes does not run: nothing on the bus, "0 bytes done"
  if (now_us < stop_ends_us) now_us = stop_ends_us;
  messages++;
  if (i2c->restart_on_next) restarts++;
  const bool wired = pins[SDA].function == GPIO_FUNC_I2C && pins[SCL].function == GPIO_FUNC_I2C;
  const uint64_t needs_us = (len + 1) * 9 * 1000000ULL / baud;
  if (wired && !controller_hung && level(SCL) && !level(SDA) && sda_low_result == PICO_ERROR_GENERIC) {
    now_us += 10;
    return PICO_ERROR_GENERIC;  // and no STOP
  }
  if (!wired || controller_hung || !level(SDA) || !level(SCL) || needs_us > timeout_us) {
    if (timeout_us == UINT32_MAX) {
      printf("FAIL: a transfer without a time limit on a stuck bus: it never returns\n");
      exit(1);
    }
    now_us += timeout_us;
    controller_hung = true;
    return PICO_ERROR_TIMEOUT;
  }
  dev.state = IDLE;  // it has seen the START
  if (!device_present || addr != DEVICE) {
    now_us += 9 * 1000000ULL / baud;
    stops++;
    return PICO_ERROR_GENERIC;
  }
  now_us += needs_us;
  return 1;
}

int i2c_write_timeout_us(i2c_inst_t* i2c, uint8_t addr, const uint8_t* src, size_t len, bool nostop, uint timeout_us) {
  int res = begin(i2c, addr, len, timeout_us);
  if (res == 1) {
    res = (int)len;
    if (refuse_data_byte >= 0 && refuse_data_byte < (int)len) res = refuse_data_byte;
    for (int i = 0; i < res; i++) {
      if (i == 0) cursor = (uint16_t)(src[0] << 8);
      else if (i == 1) cursor = (uint16_t)(cursor | src[1]);
      else memory[cursor++] = src[i];
    }
    if (res != (int)len || !nostop) stops++;
  }
  i2c->restart_on_next = nostop;  // the SDK does this after a failure too
  return res;
}
int i2c_read_timeout_us(i2c_inst_t* i2c, uint8_t addr, uint8_t* dst, size_t len, bool nostop, uint timeout_us) {
  int res = begin(i2c, addr, len, timeout_us);
  if (res == 1) {
    for (size_t i = 0; i < len; i++) dst[i] = memory[cursor++];
    res = (int)len;
    if (!nostop) stops++;
  } else if (res == PICO_ERROR_GENERIC) {
    stop_ends_us = now_us + 2 * 1000000ULL / baud;
  }
  i2c->restart_on_next = nostop;
  return res;
}
int i2c_write_blocking(i2c_inst_t* i2c, uint8_t addr, const uint8_t* src, size_t len, bool nostop) {
  return i2c_write_timeout_us(i2c, addr, src, len, nostop, UINT32_MAX);
}
int i2c_read_blocking(i2c_inst_t* i2c, uint8_t addr, uint8_t* dst, size_t len, bool nostop) {
  return i2c_read_timeout_us(i2c, addr, dst, len, nostop, UINT32_MAX);
}

// --- USB: TinyUSB's device side and, below, the kernel driver's host side ---
static jmp_buf booted;
void board_init(void) {}
bool tusb_init(void) { return true; }
void tud_task(void) { longjmp(booted, 1); }  // main()'s loop is reached: the test takes over

static uint8_t* xfer_buffer;
static uint16_t xfer_len;
bool tud_control_xfer(uint8_t rhport, tusb_control_request_t const* request, void* buffer, uint16_t len) {
  (void)rhport;
  xfer_buffer = buffer;
  xfer_len = len < request->wLength ? len : request->wLength;
  return true;
}
bool tud_control_status(uint8_t rhport, tusb_control_request_t const* request) {
  return tud_control_xfer(rhport, request, NULL, 0);
}

// One control transfer: false if the device stalls it. The kernel gives up after 2 s; this firmware must answer in half of that.
static bool control(bool in, uint8_t cmd, uint16_t value, uint16_t index, uint8_t* data, uint16_t len) {
  tusb_control_request_t r = {.bRequest = cmd, .wValue = value, .wIndex = index, .wLength = len};
  r.bmRequestType_bit.type = TUSB_REQ_TYPE_VENDOR;
  r.bmRequestType_bit.direction = in;
  const uint64_t started = now_us;
  xfer_buffer = NULL;
  xfer_len = 0;
  if (!tud_vendor_control_xfer_cb(0, CONTROL_STAGE_SETUP, &r)) return false;
  if (len > 0) {
    CHECK(xfer_buffer != NULL && xfer_len == len);
    if (in) memcpy(data, xfer_buffer, len);
    else memcpy(xfer_buffer, data, len);
    if (!tud_vendor_control_xfer_cb(0, CONTROL_STAGE_DATA, &r)) return false;
  }
  CHECK(tud_vendor_control_xfer_cb(0, CONTROL_STAGE_ACK, &r));
  CHECK(now_us - started < 1000000);
  return true;
}

struct message {
  bool read;
  uint8_t* data;
  uint16_t len;
};
enum { OK = 0, NO_ANSWER = -6, USB_FAILED = -5 };  // the kernel's -ENXIO and -EIO

// drivers/i2c/busses/i2c-tiny-usb.c, usb_xfer(): each message, then its status.
static int transfer(uint8_t addr, const struct message* m, int n) {
  for (int i = 0; i < n; i++) {
    const uint8_t cmd = (uint8_t)(CMD_I2C_IO + (i == 0 ? CMD_I2C_BEGIN : 0) + (i == n - 1 ? CMD_I2C_END : 0));
    if (!control(m[i].read, cmd, m[i].read ? I2C_M_RD : 0, addr, m[i].data, m[i].len)) return USB_FAILED;
    uint8_t status = 0xff;
    if (!control(true, CMD_GET_STATUS, 0, 0, &status, 1)) return USB_FAILED;
    if (status == STATUS_ADDRESS_NAK) return NO_ANSWER;
    CHECK(status == STATUS_ADDRESS_ACK);
  }
  return OK;
}

static uint8_t buf[2048];
static int write_at(uint16_t reg, uint16_t len, uint8_t seed) {  // len data bytes after the register's two
  buf[0] = (uint8_t)(reg >> 8);
  buf[1] = (uint8_t)reg;
  for (int i = 0; i < len; i++) buf[2 + i] = (uint8_t)(seed + i);
  return transfer(DEVICE, &(struct message){false, buf, (uint16_t)(len + 2)}, 1);
}
static int read_at(uint16_t reg, uint8_t* to, uint16_t len) {
  uint8_t r[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
  return transfer(DEVICE, (struct message[]){{false, r, 2}, {true, to, len}}, 2);
}
static int scan(uint8_t addr) { return transfer(addr, &(struct message){false, buf, 0}, 1); }
static bool set_delay(uint16_t us) { return control(false, CMD_SET_DELAY, us, 0, NULL, 0); }

// The bus as it should be between messages, and a write and read-back over it.
static void check_works(uint8_t seed) {
  uint8_t got[128];
  CHECK(pins[SDA].function == GPIO_FUNC_I2C && pins[SCL].function == GPIO_FUNC_I2C);
  CHECK(pins[SDA].pulled_up && pins[SCL].pulled_up);
  CHECK(write_at(0x1000, 128, seed) == OK);
  CHECK(read_at(0x1000, got, 128) == OK);
  for (int i = 0; i < 128; i++) CHECK(got[i] == (uint8_t)(seed + i));
}

int main(void) {
  // start: i2c1 on GP2 and GP3 at 100 kHz, the board's default pins left alone
  if (setjmp(booted) == 0) firmware_main();
  CHECK(inits == 1 && baud == 100000);
  CHECK(pins[PICO_DEFAULT_I2C_SDA_PIN].function == 0 && pins[PICO_DEFAULT_I2C_SCL_PIN].function == 0);
  check_works(1);

  uint8_t func[4];
  CHECK(control(true, CMD_GET_FUNC, 0, 0, func, 4) && (func[0] & I2C_FUNC_I2C));

  // the driver's delay sets the rate: 10 us (its default) is 100 kHz, 2 us is 400 kHz
  const struct { uint16_t delay; uint rate; } rates[] = {{10, 100000}, {0, 100000}, {5, 200000}, {3, 333333}, {2, 400000}, {1, 400000}, {10, 100000}};
  for (size_t i = 0; i < sizeof rates / sizeof rates[0]; i++) CHECK(set_delay(rates[i].delay) && baud == rates[i].rate);

  // the driver's transfer: a write of 2, a repeated start, a read of 128, one STOP
  messages = stops = restarts = 0;
  uint8_t got[1024];
  CHECK(read_at(0x1000, got, 128) == OK);
  CHECK(messages == 2 && stops == 1 && restarts == 1);

  // the longest message, at 100 kHz, is inside the time limit; one byte more is refused before the bus is touched
  CHECK(write_at(0x2000, 1022, 7) == OK);
  CHECK(read_at(0x2000, got, 1022) == OK);
  for (int i = 0; i < 1022; i++) CHECK(got[i] == (uint8_t)(7 + i));
  messages = 0;
  CHECK(write_at(0x2000, 1023, 9) == USB_FAILED);
  CHECK(transfer(DEVICE, &(struct message){true, buf, 1025}, 1) == USB_FAILED);
  CHECK(messages == 0 && memory[0x2000] == 7);
  check_works(2);

  // i2cdetect's empty write; an empty address is not a reason to reset the controller
  inits = 0;
  CHECK(scan(DEVICE) == OK && scan(0x30) == NO_ANSWER);
  CHECK(transfer(DEVICE, &(struct message){true, buf, 0}, 1) == OK);  // an empty read is an empty write's equal
  CHECK(transfer(0x30, &(struct message){true, buf, 0}, 1) == NO_ANSWER);
  device_present = false;
  CHECK(read_at(0x1000, got, 128) == NO_ANSWER && write_at(0x1000, 128, 3) == NO_ANSWER);
  device_present = true;
  CHECK(inits == 0);

  // a failed first message leaves no repeated start behind for the next transfer
  device_present = false;
  CHECK(read_at(0x1000, got, 128) == NO_ANSWER);
  device_present = true;
  restarts = 0;
  CHECK(write_at(0x1000, 4, 3) == OK && restarts == 0);

  // a data byte refused, first, in the middle or last: the write failed
  const int refused[] = {0, 1, 60, 129};
  for (size_t i = 0; i < sizeof refused / sizeof refused[0]; i++) {
    refuse_data_byte = refused[i];
    CHECK(write_at(0x1000, 128, 4) == NO_ANSWER);
  }
  refuse_data_byte = 1;  // and in the register write before a read
  CHECK(read_at(0x1000, got, 128) == NO_ANSWER);
  refuse_data_byte = -1;
  CHECK(inits == 0);
  check_works(5);

  // SCL held low: every kind of message fails in time, the controller is reset at the rate the host chose, and once the line is
  // free the next transfer works
  CHECK(set_delay(2));
  for (int kind = 0; kind < 3; kind++) {
    scl_held = true;
    inits = 0;
    const uint64_t started = now_us;
    const int res = kind == 0 ? write_at(0x1000, 128, 6) : kind == 1 ? transfer(DEVICE, &(struct message){true, buf, 128}, 1) : scan(DEVICE);
    CHECK(res == NO_ANSWER && inits == 1 && baud == 400000);
    CHECK(now_us - started >= 200000 && now_us - started < 500000);
    CHECK(!driven_low(SDA) && !driven_low(SCL));
    scl_held = false;
    check_works((uint8_t)(10 + kind));
  }

  // SDA held low, whichever of its two answers the controller gives
  const int answers[] = {PICO_ERROR_TIMEOUT, PICO_ERROR_GENERIC};
  for (int a = 0; a < 2; a++) {
    sda_low_result = answers[a];

    // by a device cut off while it sent any byte, at any 0 bit of it: one message fails, of any kind, and the bus is free
    int states = 0;
    for (int byte = 0; byte < 256; byte++) {
      for (int bit = 0; bit < 8; bit++) {
        if ((byte >> bit) & 1) continue;
        states++;
        cut_off(SENDING, (uint8_t)byte, bit);
        CHECK(!level(SDA));
        inits = 0;
        const int kind = (byte + bit) % 3;
        const int res = kind == 0 ? write_at(0x1000, 128, 6) : kind == 1 ? transfer(DEVICE, &(struct message){true, buf, 128}, 1) : scan(DEVICE);
        CHECK(res == NO_ANSWER && inits == 1);
        CHECK(level(SDA) && level(SCL) && dev.state == IDLE);
        check_works((uint8_t)byte);
      }
    }
    CHECK(states == 1024);

    // by a device cut off while it acknowledged a byte of a write
    cut_off(OWN_ACK, 0, 0);
    CHECK(scan(DEVICE) == NO_ANSWER && level(SDA) && dev.state == IDLE);
    check_works(30);

    // for good, alone or with SCL: every message fails in time, and all works again when the lines are let go
    for (int both = 0; both < 2; both++) {
      sda_held = true;
      scl_held = both;
      for (int i = 0; i < 3; i++) CHECK(read_at(0x1000, got, 128) == NO_ANSWER && scan(DEVICE) == NO_ANSWER);
      sda_held = scl_held = false;
      check_works(40);
    }
  }

  printf("test_firmware: the patched main.c's logic, on a stand-in SDK: ok\n");
  return 0;
}
