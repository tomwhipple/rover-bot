// A stand-in for the part of the Pico SDK (2.3.1) and TinyUSB that the USB-to-I2C firmware's main.c calls (rover-bot#143).
// test_firmware.sh makes every SDK header name main.c includes a file that includes this one. The behaviour is written from the
// SDK's source (hardware_i2c/i2c.c, hardware_gpio/gpio.c), not taken from a Pico: it shows main.c's logic, nothing about hardware.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef unsigned int uint;

// --- pico/error.h ---
#define PICO_ERROR_GENERIC (-1)
#define PICO_ERROR_TIMEOUT (-2)

// --- boards/pico.h: I2C0's pins, which are the wrong ones for i2c1 ---
#define PICO_DEFAULT_I2C_SDA_PIN 4
#define PICO_DEFAULT_I2C_SCL_PIN 5

// --- hardware/gpio.h ---
#define GPIO_IN false
#define GPIO_OUT true
#define GPIO_FUNC_I2C 3
#define GPIO_FUNC_SIO 5
void gpio_init(uint gpio);
void gpio_set_function(uint gpio, int fn);
void gpio_pull_up(uint gpio);
void gpio_set_dir(uint gpio, bool out);
bool gpio_get(uint gpio);
void busy_wait_us_32(uint32_t us);

// --- hardware/i2c.h ---
typedef struct {
  bool restart_on_next;
} i2c_inst_t;
extern i2c_inst_t fake_i2c1;
#define i2c1 (&fake_i2c1)
uint i2c_init(i2c_inst_t* i2c, uint baudrate);
uint i2c_set_baudrate(i2c_inst_t* i2c, uint baudrate);
int i2c_write_timeout_us(i2c_inst_t* i2c, uint8_t addr, const uint8_t* src, size_t len, bool nostop, uint timeout_us);
int i2c_read_timeout_us(i2c_inst_t* i2c, uint8_t addr, uint8_t* dst, size_t len, bool nostop, uint timeout_us);
// The calls without a time limit, which only the unpatched firmware makes: on a stuck bus they never return (the test fails).
int i2c_write_blocking(i2c_inst_t* i2c, uint8_t addr, const uint8_t* src, size_t len, bool nostop);
int i2c_read_blocking(i2c_inst_t* i2c, uint8_t addr, uint8_t* dst, size_t len, bool nostop);

// --- tusb.h, bsp/board.h ---
#define TUSB_REQ_TYPE_VENDOR 2
enum { CONTROL_STAGE_IDLE, CONTROL_STAGE_SETUP, CONTROL_STAGE_DATA, CONTROL_STAGE_ACK };
typedef struct {
  union {
    struct {
      uint8_t recipient : 5;
      uint8_t type : 2;
      uint8_t direction : 1;
    } bmRequestType_bit;
    uint8_t bmRequestType;
  };
  uint8_t bRequest;
  uint16_t wValue;
  uint16_t wIndex;
  uint16_t wLength;
} tusb_control_request_t;
void board_init(void);
bool tusb_init(void);
void tud_task(void);
bool tud_control_xfer(uint8_t rhport, tusb_control_request_t const* request, void* buffer, uint16_t len);
bool tud_control_status(uint8_t rhport, tusb_control_request_t const* request);
