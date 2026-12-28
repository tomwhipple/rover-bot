# The Pico as a USB-to-I2C adapter (rover-bot#143, option C)

`rover-i2c.patch` changes `main.c` of a small firmware that makes a Raspberry Pi Pico an I2C bus for Linux's `i2c-tiny-usb` driver.

**State: built, not run on a Pico.** Built twice with no network on 2026-12-28, both times the same UF2; the patch and the build tools are reviewed. The bench steps are in
[docs/2026-12-09-tof-pi-side.md](../../docs/2026-12-09-tof-pi-side.md), "Option C".

| | |
|---|---|
| Upstream | https://github.com/Nicolai-Electronics/rp2040-i2c-interface, commit `b46ae69a74c5b985fd07bb00ddfeebca6c0d586e` |
| Licence | MIT, Copyright (c) 2022 Nicolai Electronics (`upstream/LICENSE_MIT`; the notice in `main.c` stays, and goes with any UF2 passed on) |
| Review | `~/code/claude-runs/reviews/rover-bot-143-rp2040-i2c-interface.review.md`, of upstream; it asks for this patch, and its last two sections review the patch (approved) |
| `upstream/` | `main.c` (kept as `main.c.txt`, so that the lint does not take it for code of ours), `kernel_i2c_flags.h` and the licence, byte for byte (`SHA256SUMS`), so that the test needs no network. Do not edit them |

## What the patch does

* **Pins.** SDA is GP2 and SCL is GP3 (physical pins 4 and 5), on `i2c1`. Upstream takes the board's default pins, which on a Pico are GP4 and GP5: those belong to `i2c0`.
* **A time limit.** Each message gets 250 ms. Upstream waits for ever, so one stuck line hangs the Pico until it is replugged. The longest message
  (1024 bytes) needs 92 ms at 100 kHz, and the kernel gives up after 2 s. At a `delay` over 27 us the longest message would no longer fit.
* **Recovery.** After a timeout, and after any other failure that leaves SDA or SCL low 100 us later (SDA held low may come back at once, looking like an address nobody
  answered): nine clocks by hand if SDA is low and SCL is not, a STOP, then `i2c_init` at the rate the host last chose.
* **Honest status.** A message succeeded only if all its bytes went through. Upstream calls a write whose data byte was refused a success. The protocol has one
  failure code, so all of these reach Linux as errno 6, "No such device or address".
* **After a failure** the next message begins with a START, not with the repeated start the SDK had noted.
* **An empty read** asks the address with a 1-byte read, as upstream does for an empty write. Upstream calls it a success without touching the bus. (Linux does not send one.)

Not in it: a watchdog, which the review calls sensible but does not require. The one wait in the SDK without a limit is for room in the transmit queue, of which these calls use one place at
a time.

## The test

`sh firmware/pico_i2c/test_firmware.sh` from the repo's root (part of `make pi-test`): upstream's checksums, the patch applied without fuzz, the patched `main.c` against
`fake_sdk.h` and `test_firmware.c`, and the unpatched one failing. A device that holds SDA low is played bit by bit, cut off in each of the 1024 states a byte has with SDA low, with both
answers the controller might give (a timeout, or arbitration lost at once). Which one a Pico gives is not known. The stand-in was written from the source of SDK 2.3.1; it says nothing
about timing, signals or USB on a Pico.

## The build

| | |
|---|---|
| UF2 | `~/code/claude-runs/reviews/rover-bot-143-i2c_adapter.uf2` on mira, sha256 `02a9203fb226d9cb691fcd1e5280492c6939a5bc1e4c90d2748e4bce71b76452`, 22124 bytes of flash, RP2040 |
| made from | the upstream commit above and `rover-i2c.patch`, sha256 `2a3f55b1a66fe038f698c40bf8377138afdaed67d411980e2ffb868713879078` |
| pico-sdk 2.3.1 | `079c6f39023649b154152db30f1d781e884879bc` |
| TinyUSB 0.18.0 | `86ad6e56c1700e85f1c5678607a762cfe3aa2f47` |
| picotool 2.3.1 | `2041936441b48a3cc53ae3da9e805229fe8f4e18` |
| compiler | Ubuntu 24.04's `gcc-arm-none-eabi` 15:13.2.rel1-2, in a container |
| review of the tools | `~/code/claude-runs/reviews/rover-bot-143-pico-build-tools.review.md`, with the pins and the scripts (`.plan/`) beside it |

To build again: `run-build.sh SOURCES PATCH OUT` in that `.plan` directory, twice, and compare the two `SHA256SUMS`. A changed patch needs a new review and its new hash in the
script. Not upstream's `Makefile`: its default target flashes. CMake prints "SDA is pin 4" and "SCL is pin 5" (GPIO numbers): that is the board's default, read from the SDK, and it
ignores the patch. The pins are the ones in the patched `main.c`, GP2 and GP3.

## What is left before it goes on the rover

1. Flashing, by the owner, on mira and not on the rover: `sha256sum` of the UF2 compared with the one above, BOOTSEL held while plugging in, then the UF2 copied to the drive that appears.
2. Checks A to F of the bench steps, before the sensor is connected.

Never: upstream's published UF2 files, its `tools/99-pico.rules` or its `example/`, or the kernel module `lm90`, which probes the sensor's address, 0x29.
