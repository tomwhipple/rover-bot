// rover-cam firmware: aLaMode (ATmega328P) + Adafruit Motor Shield v1.
// Glue around rover_core; the protocol and limits live there.
// Protocol: docs/serial-protocol.md.
#include <AFMotor.h>
#include <avr/wdt.h>

#include "rover_core.h"

// The pan servo is on the motor shield's S2 header (D9) and the 3-pin Ping))) on S1 (D10). Both pins
// are fixed by the hardware they use: Timer1's OC1A, and pin-change interrupt PCINT2.
const int PIN_SERVO = 9, PIN_VBAT = A0;

// This chip's bandgap reference, the ADC's yardstick for the 5 V rail (the RAIL constants below): 1.0
// to 1.2 V from chip to chip, steady on one. Set it once per board, in the same edit as
// BANDGAP_CALIBRATED below. This board, 2026-12-09: a meter on the shield's 5 V read 4.90 V while the
// firmware reported 4922 mV (mean of 4913 and 4935, one count apart) with the constant at 1100, so
// 1100 * 4900 / 4922 = 1095.
const int BANDGAP_MV = 1095;
// Whether the measured rail is to be trusted: set it to true in the same edit that sets BANDGAP_MV from
// the meter. To calibrate: with the rover idle on the bench, put a meter on the 5 V pin, read the rail
// the firmware reports (T's last field, mV), and set
// BANDGAP_MV = BANDGAP_MV * meter_mV / reported_mV. While it is false the rail is still measured and
// still reported — so the calibration can be done from it — but nothing is judged on its level: RAIL is
// not raised on it, and packMv() goes on using 5000, so an unset constant can neither raise a false
// RAIL nor drag the pack reading, and the low-pack refusal that comes with it, out of true. Until it is
// set the reported rail is off by this chip's share of the 1.0 to 1.2 V spread, as much as 10 %.
const bool BANDGAP_CALIBRATED = true;

// Pan servo calibration, measured on the rover with firmware/pan_cal: the pulse width that points
// the camera straight ahead, and the change in pulse width for 90 degrees to the left (9.8 degrees
// per 100 us, from camera images across 1450..2400 us). The edges the pan stops at are
// PAN_EDGE_LEFT/RIGHT in rover_core.h.
const int PAN_CENTER_US = 1450;
const int PAN_US_PER_90 = 918;

const unsigned long PING_PERIOD_US = 60000UL;
const unsigned long PING_TIMEOUT_US = 25000UL;  // from the trigger: an echo from about 4 m
const unsigned int PING_TRIGGER_US = 5;
const unsigned int PING_TRIGGER_TAIL_US = 10;   // low this long after the trigger before letting go
const unsigned long PING_MIN_ECHO_US = 100;     // real echoes start at 115 us (2 cm)
const unsigned long PING_US_PER_CM = 58;        // round trip at 345 m/s
const unsigned long PACK_PERIOD_MS = 20;

// Why the chip restarted (docs/2026-12-10-firmware-restarts.md). Two copies, both taken before main():
//  - MCUSR itself, read in .init3 and cleared there (a reset flag stays set until cleared, and the
//    next reset would add to it). Whatever the bootloader left in it: Optiboot 4.x, the Arduino
//    core's, clears it first and leaves 0.
//  - r2, in .init0 (the very first instruction): Optiboot 5 and later saves MCUSR there before it
//    clears it. On a bootloader that does not, r2 holds whatever the bootloader used it for, which
//    rover::reset_flags() ignores unless it is only flag bits.
// .noinit: the C runtime does not zero them after we have written them. The watchdog is switched off
// as well, in case a watchdog reset left it running (it would reset the chip every 16 ms); this
// firmware never uses the watchdog.
rover::ResetInfo savedReset __attribute__((section(".noinit")));

void captureR2() __attribute__((naked, used, section(".init0")));
void captureR2() { __asm__ __volatile__("sts %0, r2\n" : "=m"(savedReset.r2) :); }

void captureMcusr() __attribute__((naked, used, section(".init3")));
void captureMcusr() {
  savedReset.mcusr = MCUSR;
  MCUSR = 0;
  wdt_disable();
}

AF_DCMotor leftMotor(3), rightMotor(4);  // M3/M4: PWM on D5/D6, keeps D11 free
// The core is built with the calibration flag and the saved reset cause: the hello (queued by this
// constructor, before setup()) carries them, so they cannot be set later.
rover::Core core(BANDGAP_CALIBRATED, &savedReset);

// The 5 V rail. The pack is read on A0 against AVcc, the rail itself, so a sagging rail reads as a
// high pack (docs/2026-12-07-rail-telemetry.md). The chip can measure its own supply: the rail stays
// the ADC's reference and the bandgap becomes its input, rail_mv = BANDGAP_MV * 1023 / adc. One count
// is 1/225 of the rail near 5 V, about 22 mV; the average of eight conversions shows a change to
// about 5 mV. So it sees a change well; the level is only as good as BANDGAP_MV.
const unsigned long RAIL_PERIOD_MS = 1000;
// The bandgap has a high source impedance. The mux selects it, this long passes with no conversion,
// and the first conversion after it is thrown away. A first value, not checked on the board.
const unsigned long RAIL_SETTLE_US = 2000;
const uint8_t RAIL_SAMPLES = 8;

// The measurement takes a step per loop pass, and no pass waits longer than a pack reading already
// does (one conversion). SETTLE only waits. Its end throws the first conversion away. SAMPLE takes
// one conversion per pass. RELEASE gives A0 back: analogRead() selects the channel itself, but the
// first reading there after the bandgap is disturbed, so it is taken here and thrown away.
enum RailState { RAIL_IDLE, RAIL_SETTLE, RAIL_SAMPLE, RAIL_RELEASE };
RailState railState = RAIL_IDLE;
unsigned long railAtMs = 0;  // when the last measurement began: the period runs from it
unsigned long railAtUs = 0;  // when the mux went over to the bandgap
uint16_t railSum = 0;
uint8_t railN = 0;
uint16_t railMv = 0;         // 0 until the first measurement

// One conversion of the channel ADMUX selects. analogRead() cannot take it: it rewrites ADMUX with a
// pin's channel, and the bandgap is no pin. It waits for the conversion, 13 ADC clocks, 104 us at the
// 125 kHz the Arduino core sets, with the interrupts running.
uint16_t adcConvert() {
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  const uint8_t low = ADCL;  // ADCL first: it holds its byte until ADCH is read
  return (uint16_t)(ADCH << 8 | low);
}

// Called right after a pack reading, so the next is a PACK_PERIOD_MS off and the measurement (about
// 5 ms) has the ADC to itself.
void railBegin(unsigned long ms) {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);  // AVcc the reference, the bandgap the input
  railAtMs = ms ? ms : 1;  // 0 means "never measured"
  railAtUs = micros();
  railState = RAIL_SETTLE;
}

void serviceRail() {
  if (railState == RAIL_SETTLE) {
    if (micros() - railAtUs < RAIL_SETTLE_US) return;
    adcConvert();  // the first conversion after the switch: thrown away
    railSum = 0;
    railN = 0;
    railState = RAIL_SAMPLE;
  } else if (railState == RAIL_SAMPLE) {
    railSum += adcConvert();  // worst case 8 * 1023 = 8184
    if (++railN < RAIL_SAMPLES) return;
    const uint16_t avg = railSum / RAIL_SAMPLES;  // about 225 counts at 5 V
    // A count of 0 cannot happen while the chip runs on the rail it measures; the division is guarded.
    if (avg != 0) {
      // Worst case: 1100 * 1023 = 1,125,300, and a count of 1 makes the quotient as much: 32 bits, both.
      const uint32_t mv = (uint32_t)BANDGAP_MV * 1023 / avg;
      railMv = mv > 0xFFFF ? 0xFFFF : (uint16_t)mv;
    }
    railState = RAIL_RELEASE;
  } else if (railState == RAIL_RELEASE) {
    analogRead(PIN_VBAT);  // selects A0 again; this first reading there is thrown away
    railState = RAIL_IDLE;
  }
}

long packMv() {  // 10k over 4.7k divider on A0, against the measured rail; 5000 while uncalibrated
  // Worst case: 1023 * 65535 = 67,043,505, and after /1023, 65535 * 147 = 9,633,645: 32 bits, both.
  const uint16_t ref = (BANDGAP_CALIBRATED && railMv != 0) ? railMv : 5000;
  return (long)analogRead(PIN_VBAT) * ref / 1023 * 147 / 47;
}

// Range from the Ping))): its one signal pin is D10 (PB2, pin-change interrupt PCINT2). A ping is a
// short high pulse from here; 750 us later the sensor holds the pin high for the echo's round trip.
// The two edges are timed in the interrupt handler, to micros()'s 4 us. Outside that listening
// window the pin is driven low: left floating, the servo pulse on D9 couples into the wire and
// triggers the sensor again, 50 times a second.
enum PingState { PING_IDLE, PING_LISTEN };
PingState pingState = PING_IDLE;
unsigned long pingStartUs = 0;
volatile unsigned long pingRiseUs = 0, pingFallUs = 0;
volatile uint8_t pingEdges = 0;        // 0 none, 1 rise seen, 2 fall seen
uint16_t rangeCm = rover::NO_ECHO_CM;  // 999 = no echo

inline void pingHoldLow() {
  PCMSK0 &= ~_BV(PCINT2);
  PORTB &= ~_BV(PB2);
  DDRB |= _BV(PB2);
}

ISR(PCINT0_vect) {
  const unsigned long t = micros();
  const bool high = PINB & _BV(PB2);
  if (high && pingEdges == 0) {
    pingRiseUs = t;
    pingEdges = 1;
  } else if (!high && pingEdges == 1) {
    pingFallUs = t;
    pingEdges = 2;
    pingHoldLow();
  }
}

void pingBegin() {
  pingHoldLow();
  PCICR |= _BV(PCIE0);
}

void servicePing() {
  const unsigned long now = micros();
  if (pingState == PING_IDLE) {
    if (now - pingStartUs < PING_PERIOD_US) return;
    PORTB |= _BV(PB2);  // the pin is an output, low, between pings
    delayMicroseconds(PING_TRIGGER_US);
    PORTB &= ~_BV(PB2);
    // Released at once, the sensor misses up to a quarter of the triggers.
    delayMicroseconds(PING_TRIGGER_TAIL_US);
    DDRB &= ~_BV(PB2);
    pingEdges = 0;
    pingStartUs = micros();
    PCIFR = _BV(PCIF0);
    PCMSK0 |= _BV(PCINT2);
    pingState = PING_LISTEN;
    return;
  }
  noInterrupts();
  const uint8_t edges = pingEdges;
  const unsigned long us = pingFallUs - pingRiseUs;
  interrupts();
  if (edges == 2) {
    // Shorter than the sensor's shortest echo: it is blinded by something against its face.
    rangeCm = us < PING_MIN_ECHO_US ? 0 : (uint16_t)min((us + PING_US_PER_CM / 2) / PING_US_PER_CM,
                                                        (unsigned long)rover::NO_ECHO_CM);
    pingState = PING_IDLE;
  } else if (now - pingStartUs > PING_TIMEOUT_US) {
    pingHoldLow();
    rangeCm = rover::NO_ECHO_CM;
    pingState = PING_IDLE;
  }
}

int panUs(int8_t deg) {  // deg is -90..90, + to the left
  return PAN_CENTER_US + (int)((long)deg * PAN_US_PER_90 / 90);
}

// The pan pulse comes from Timer1's output compare on D9 (OC1A), not from the Servo library: a
// pulse timed in an interrupt handler is late by a few microseconds whenever another interrupt
// (serial, millis) is running, and the servo ticks at each one. Fast PWM with ICR1 as top: 20 ms
// period, 0.5 us a count at 16 MHz. D10 (OC1B) is left an ordinary pin, for the Ping))).
void panWriteUs(int us) { OCR1A = (uint16_t)(us * 2 - 1); }

void panBegin(int us) {
  TCCR1A = 0;
  TCCR1B = 0;
  ICR1 = 39999;
  panWriteUs(us);
  TCCR1A = _BV(COM1A1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  pinMode(PIN_SERVO, OUTPUT);
}

void spin(AF_DCMotor &m, int v) {
  m.setSpeed(v < 0 ? -v : v);
  m.run(v > 0 ? FORWARD : v < 0 ? BACKWARD : RELEASE);
}

void setup() {
  Serial.begin(115200);
  panBegin(panUs(rover::PAN_DEFAULT));
  pingBegin();
  spin(leftMotor, 0);
  spin(rightMotor, 0);
}

void loop() {
  static unsigned long lastLoopUs = 0, packAt = 0;
  static uint16_t packReading = 0;
  static int16_t appliedL = 0, appliedR = 0;
  static int8_t appliedPan = rover::PAN_DEFAULT;
  unsigned long startUs = micros();

  while (Serial.available()) core.rx((uint8_t)Serial.read());

  servicePing();
  serviceRail();  // a measurement that ends here gives A0 back first
  unsigned long ms = millis();
  const bool packDue = ms - packAt >= PACK_PERIOD_MS || packAt == 0;
  if (packDue) packAt = ms ? ms : 1;
  // While the rail is measured the ADC is the measurement's: a pack reading would switch the mux
  // back under it. One that falls due then is skipped, and the next comes PACK_PERIOD_MS later.
  if (packDue && railState == RAIL_IDLE) {
    long mv = packMv();
    packReading = mv > 0xFFFF ? 0xFFFF : (uint16_t)mv;
    if (railAtMs == 0 || ms - railAtMs >= RAIL_PERIOD_MS) {
      railBegin(ms);
    }
  }

  rover::Inputs in = {ms, packReading, railMv, BANDGAP_CALIBRATED, rangeCm, (uint32_t)lastLoopUs};
  rover::Outputs out = core.tick(in);

  if (out.left != appliedL) { appliedL = out.left; spin(leftMotor, appliedL); }
  if (out.right != appliedR) { appliedR = out.right; spin(rightMotor, appliedR); }
  if (out.pan != appliedPan) { appliedPan = out.pan; panWriteUs(panUs(appliedPan)); }

  while (Serial.availableForWrite() > 0 && core.tx_pending()) Serial.write((uint8_t)core.tx_pop());

  lastLoopUs = micros() - startUs;
}
