# Standard UART-SHTP foundation

**Experimental, hardware acceptance pending. Not UART-RVC.** The existing SPI
implementation and default SPI constructors/factories remain unchanged. UART
is an additional `HalInterface` implementation; CEVA SH-2 stays pinned to v1.4.0
with the existing safety patches and one-open-device-per-process restriction.

## Structure

```text
Bno085 / official CEVA SH-2 / SHTP
                  |
             HalInterface
              /       \
    LinuxSpiHal       LinuxUartHal
      unchanged         |
                bounded UART frame codec
                         |
                raw nonblocking Linux tty
```

* Public configuration/transport: `include/bno08x/linux_uart_hal.hpp`.
* Tty lifetime, receive queue, BSQ/BSN negotiation, pacing: `src/linux_uart_hal.cpp`.
* Incremental bounded framing and advertisement parsing: `src/uart_framing.*`.
* Native codec/PTY/real-CEVA integration tests: `tests/unit/test_uart.cpp`.
* Python API/PTY report decoding: `tests/python/test_uart.py`.
* Bring-up example: `examples/cpp_uart_imu.cpp`.

The UART backend itself does not request GPIO or call SPI. The current combined
SDK build still requires libgpiod for its retained SPI backend; a UART-only build
option is not implemented in this first step.

## Protocol, not a raw SHTP serial dump

Standard BNO08x UART-SHTP uses **3,000,000 baud, 8 data bits, no parity, one stop
bit**, without RTS/CTS or XON/XOFF. The 115,200-baud 19-byte `AA AA` RVC protocol
is different and is not implemented here.

A wire frame is `7E | protocol ID | data | 7E`:

* Protocol 1: SHTP header and cargo/fragment.
* Protocol 0: UART control, **not SHTP channel 0**.
* Escape `7E` and `7D` inside a frame as `7D` followed by byte XOR `20`.
* Buffer Status Query (BSQ): `7E 00 7E`.
* Buffer Status Notification (BSN): protocol 0 with two little-endian bytes of
  available **unescaped SHTP transfer** capacity.

The decoder handles arbitrary tty chunk boundaries, consecutive flags, shared
frame boundaries, escapes, malformed/oversized input and resynchronization.
Decoded frames are bounded to the SDK's 1024-byte inbound limit. The queue is
also bounded (64 transfers by default); overflow raises an error.

Writes use a new BSQ/BSN grant for every SHTP transfer. The backend learns grant
validity from the complete, possibly fragmented channel-0 advertisement's
SHTP GUID 0 / tag `0x81`. Without that advertisement, writes time out rather than
sending blindly. `bsn_validity_override_ms` is an explicit escape hatch only
when the hub's timeout is independently known, not a suggested bring-up tweak.
Grants are single-use, checked against unescaped size, and, when a lifetime is
known, expire conservatively from query start rather than extending their
lifetime by tty receive latency.

### Firmware without UART-timeout metadata: explicit compatibility mode

The user's Orin Nano passive capture contained a valid 272-byte advertisement
cargo with SHTP GUID 0/version 1.0.0 but **no GUID-0 tag 0x81**. Its later
`81 64` is under **sensorhub GUID 2** and contains 100 bytes of report-length
metadata, not a UART lifetime. The exact cargo is preserved in
`tests/fixtures/uart_advert_no_timeout.hex`; product identity was not yet read.

For that observed firmware, opt in with native/Python configuration
`allow_missing_bsn_timeout = true` / `True`, or the example flag:

```bash
cpp_uart_imu --tty /dev/YOUR_UART --allow-missing-bsn-timeout --seconds 10
```

The default remains **strict/false**. Compatibility requires a well-formed SHTP
advertisement actually missing the timeout tag, then a new BSQ/BSN exchange for
**every** write. It discards old grants and rejects a BSN observed before the
query's final flag was submitted. The first frame byte must be submitted
immediately; if the output queue, pacing slot or nonblocking write would require
waiting, discard the grant and query again. Remaining bytes retain normal pacing,
capacity checks, deadlines and partial-transmit poisoning.

This does **not** invent a firmware timeout or prove compliance with an unknown
expiry: scheduling, kernel and bridge latency can still delay wire transmission.
Use it knowingly as an experimental firmware-compatibility policy. A known
advertised/override lifetime always takes precedence, and absent advertisements,
malformed TLVs, zero/invalid timeout tags and expired known lifetimes do not
qualify for the fallback. CEVA's EXEC startup gate is not bypassed.

The host sends each wire byte separately, checks the tty output queue and adds
at least 100 us plus the rounded-up character time between submissions. **This
is host-side pacing, not proof of physical spacing.** USB bridges may buffer or
coalesce bytes, and Linux scheduling/driver behavior needs hardware validation.
Use a deadline for the entire query/grant/paced write; a partial transmission
poisons further writes until close/open **and an external hub reset**. No
unbounded `tcdrain()` is used.

The native example exposes this existing HAL setting as `--tx-gap-us N`
(100..10000, default 100). A controlled `--tx-gap-us 1000` comparison uses 1-ms
host-side gaps, similar to the byte-write delays in Adafruit's CircuitPython
BNO08x UART driver. It leaves baud, framing, and fresh-BSN checks unchanged;
it is not a guarantee of on-wire spacing or a verified target fix. Adafruit's
current driver comments out its BSQ exchange; this SDK does not copy that bypass.

## First-stage reset and timestamps

This first version is **external-reset only**. `LinuxUartHal::reset()` throws;
there is no GPIO reset ownership, automatic software reset during open, HINTN
capture or UART-RVC support. Set both Bno085 flags false:

```cpp
config.hardware_reset_on_open = false;
config.reset_recovery_on_open = false;
```

A new tty open configures raw 3-Mbaud 8N1, verifies termios readback and flushes
stale tty buffers. An already-open transport's `open()` is a no-op and **does not
flush**. Open it before externally resetting the sensor so the unsolicited
advertisement/reset notification is captured. Do not reset first and assume a
closed/unconfigured tty retained the startup stream.

Timestamps are host frame-receipt timestamps, **not** HINTN-edge timestamps.
`poll()` reports tty readability, not GPIO edges or decoded report counts.
Serial errors remain contained at CEVA's C boundary and surface in C++/Python
through the existing exception bridge. Concurrent operations are serialized;
protocol deadlines cannot forcibly interrupt arbitrary stuck kernel calls.

## Hardware requirements — prepare separately from the SPI setup

Power off before changing wiring or protocol straps. Do not run SPI against
UART-strapped hardware or reuse the SPI wiring unchanged.

* **PS1 HIGH, PS0 LOW**, BOOTN HIGH at reset selects standard UART-SHTP.
  PS1 LOW / PS0 HIGH selects RVC instead.
* Use **3.3-V UART logic**, common GND, crossed TX/RX. No RS-232 voltage levels
  and no unverified 5-V TTL adapter. Leave adapter modem/reset outputs unwired.
* On the Adafruit breakout, **SCL becomes sensor RX**, and **SDA becomes sensor
  TX**: host TX -> SCL, host RX <- SDA. DI/MOSI and SPI CS are not UART data pins.
  Verify your exact board schematic before rewiring.
* UART requires the sensor's **external crystal or external clock**; its internal
  oscillator is not accurate enough according to the BNO08x datasheet.
* No Jetson tty name or header UART pinmux is assumed. Enable/identify the proper
  UART and ensure it is not owned by a login console, ModemManager or another
  process. The SDK does not change pinmux, boot configuration or serial services.
* **Jetson Orin Nano 40-pin header UART (`/dev/ttyTHS1`, pins 8 & 10):** on the
  P3768 carrier board, `UART1_TXD` (pin 8) and `UART1_RXD` (pin 10) pass through
  the same **TI TXB0108RGYR** level shifters (~4 kΩ internal steady-state drive,
  requires external pull-ups > 50 kΩ) as the SPI pins. Connecting them directly
  to an Adafruit BNO085 breakout's `SCL`/`SDA` (`BSS138` + `10 kΩ` pull-ups)
  violates the TXB0108 specification ($V_{OL} \approx 1.47\text{ V}$ on TX
  against `10 kΩ || 10 kΩ = 5 kΩ` once the TXB0108 edge accelerator turns off,
  and ~0.94 V passive pull-up contention on RX). Use a 3.3 V unidirectional
  push-pull buffer (e.g., `74LVC125A`/`74AHC125`), a pure-3.3 V breakout without
  BSS138/`10 kΩ` pull-ups, or a true 3 Mbaud-capable 3.3 V USB-UART bridge
  (e.g., `FT232H`/`CP2102N`/`CH343`; not a 2 Mbps-max `CH340`/`CH341`).
* For manual grounding of RST, the host reset output must be disconnected first.

## Native usage

The installed public header is included in normal native builds. Python is not
required. The existing arbitrary-transport Bno085 constructor is used:

```cpp
#include <bno08x/bno085.hpp>
#include <bno08x/linux_uart_hal.hpp>

auto hal = std::make_unique<bno08x::LinuxUartHal>(uart_config);
hal->open();
bno08x::Bno085::Config config;
config.hardware_reset_on_open = false;
config.reset_recovery_on_open = false;
config.advert_timeout = std::chrono::seconds(30);
bno08x::Bno085 device(std::move(hal), config);
// Begin receiving now; externally reset while open() waits for startup.
device.open();
```

The example handles the pre-open/reset prompt explicitly:

```bash
cmake --build "$HOME/bno08x-build-native" -j4
"$HOME/bno08x-build-native/examples/cpp_uart_imu" --help
# Only after preparing/verifying UART wiring, clock source and port:
"$HOME/bno08x-build-native/examples/cpp_uart_imu" --tty /dev/YOUR_UART --seconds 10
```

It opens the tty and immediately starts startup RX with a 30-second reset wait.
**No Enter is needed**: externally reset after the prompt, while open() is
receiving. It then enables the rotation vector at 100 Hz. Printed cached samples
are not evidence of the actual report rate.

For startup diagnosis without the Enter pause or any host writes, use:

```bash
"$HOME/bno08x-build-native/examples/cpp_uart_imu" \
  --tty /dev/YOUR_UART --capture-startup --seconds 20 \
  2>&1 | tee "$HOME/bno08x-uart-passive.log"
```

At `PASSIVE UART CAPTURE`, externally reset the sensor during the capture window.
**Do not wait to press Enter**: reads start immediately and run continuously.
This mode only receives/decodes; it does not open a CEVA session, send BSQs,
query product IDs or enable sensors. Exit status zero only means that some SHTP
frames were received, not that an advertisement or a working stream was proven.
Linux normally buffers input while the regular example waits for Enter; passive
capture removes that timing variable but is not proof of why a frame was missed.

## Python usage

The UART factory is separate from `create_device(spi, config)`; no SPI default
has changed. Reset flags must be explicitly disabled (the factory rejects an
incompatible policy rather than silently overriding it):

```python
import bno08x_sdk as bx

uart = bx.LinuxUartHalConfig()
uart.device_path = "/dev/YOUR_UART"
uart.verbose_bring_up = True
config = bx.Bno085Config()
config.hardware_reset_on_open = False
config.reset_recovery_on_open = False
config.advert_timeout_ms = 30000
# Only for the observed firmware missing a valid UART-timeout tag:
# uart.allow_missing_bsn_timeout = True
device = bx.create_uart_device(uart, config)
try:
    device.transport.open()
    print("UART open: reset the UART-strapped sensor externally now; no Enter needed", flush=True)
    device.open()
    print(device.get_product_ids().summary())
finally:
    device.close()
```

Blocking serial/device calls release the GIL. `transport` retains its owning
Python device through the existing reference-internal policy.

## Diagnosing an unrecognized timeout advertisement

If startup reaches EXEC reset-complete but writes fail with `BSN validity
unknown`, receiving the startup stream has succeeded; this is not evidence that
the tty was opened too late. A channel-0 header alone cannot tell whether UART
timeout tag 0x81 is absent, malformed, under another GUID, or not recognized by
the parser. Do not guess a timeout override or change wiring on that evidence.

With `verbose_bring_up=true` (already enabled by `cpp_uart_imu`), the HAL logs
`UART channel-0 cargo=...` and `UART ch0[....]: ...` hex data for the first two
complete channel-0 cargos, including assembled fragments. Offsets are decimal
cargo offsets, excluding the four-byte SHTP header. The existing 32-line/global
suppression budget still applies; quiet mode emits no dump. The dump does not
relax timeout, framing, or write-permission validation. Preserve these lines and
any `UART BSN available=...` lines for diagnosis. Identical BSN capacities are
logged once until the value changes (and again after reopen), so repeated control
replies cannot consume the startup diagnostic budget. Every grant is still
processed; this only coalesces log messages. A timeout now distinguishes no
complete advertisement received from an advertisement with no recognized timeout.
BSN reception is separately needed to establish the host-query/response path, not just sensor-to-host RX.

A BSN does not acknowledge a subsequent SHTP command. If product IDs time out
and no sensor reports arrive, inspect `UART TX submitted ...` and `UART TX wire:`
lines (up to 64 encoded bytes, subject to the global cap). These are emitted only
**after** transmission, and describe bytes accepted by host writes/output-queue
checks, not physical wire correctness or sensor acceptance. The expected initial
product-ID wire frame is `7e 01 06 00 02 00 f9 00 7e`. The example prints a final
RX/TX/event/error summary and exits nonzero if no rotation-vector sample was
decoded. A successful `enableSensor` return alone is not a sensor acknowledgement.

## Independent direct-write product-ID diagnostic

`examples/uart_product_id_probe.py` is a standalone Python-standard-library
probe, independent of this HAL, CEVA and pyserial. It tests the direct-write
approach used by Adafruit's UART driver without changing SDK defaults. It is
**not** a production replacement or a claim that BSN flow control is unnecessary.
It opens raw 3-Mbaud 8N1, captures advertisement plus EXEC startup, sends exactly
one read-only product-ID request with 1-ms host gaps and no preceding BSQ, and
waits for complete 16-byte F8 responses. There are no sensor enables, flash
commands, software resets or automatic command retries. Tty attributes are
restored on exit; receive, transmit and reply waits are bounded. Physical timing
and loading remain outside what a PTY or host-submission log can prove.

```bash
python3 examples/uart_product_id_probe.py --tty /dev/ttyTHS1 --mode direct
```

Reset externally after the open prompt; no Enter is needed. A complete response
prints `PRODUCT[...]` entries and exits zero. Timeout exits nonzero. Optional
`--mode bsq` sends one BSQ before the same request for a separate controlled run;
it does not claim a known firmware grant lifetime. Externally reset for **each**
run. Do not run this probe concurrently with the SDK or a serial console.
The port remains at 3 Mbaud; this is unrelated to UART-RVC.

`examples/uart_product_id_probe.py` is a standalone Python-standard-library
probe, independent of this HAL, CEVA and pyserial. It tests the direct-write
approach used by Adafruit's UART driver without changing SDK defaults. It is
**not** a production replacement or a claim that BSN flow control is unnecessary.
It opens raw 3-Mbaud 8N1, captures advertisement plus EXEC startup, sends exactly
one read-only product-ID request with 1-ms host gaps and no preceding BSQ, and
waits for complete 16-byte F8 responses. There are no sensor enables, flash
commands, software resets or automatic command retries. Tty attributes are
restored on exit; receive, transmit and reply waits are bounded. Physical timing
and loading remain outside what a PTY or host-submission log can prove.

```bash
python3 examples/uart_product_id_probe.py --tty /dev/ttyTHS1 --mode direct
```

Reset externally after the open prompt; no Enter is needed. A complete response
prints `PRODUCT[...]` entries and exits zero. Timeout exits nonzero. Optional
`--mode bsq` sends one BSQ before the same request for a separate controlled run;
it does not claim a known firmware grant lifetime. Externally reset for **each**
run. Do not run this probe concurrently with the SDK or a serial console.
The port remains at 3 Mbaud; this is unrelated to UART-RVC.

### Battery mode: which host-to-hub write actually lands

`--probe battery` issues a fixed, bounded sequence of read-only commands after the
same startup gate and prints one `ATTEMPT` line each, so the first divergence is
visible rather than guessing from a single timeout:

```bash
python3 examples/uart_product_id_probe.py --tty /dev/ttyTHS1 \
  --probe battery --reply-timeout 0.5
```

1. channel 0 command 1 — ask the hub for **its own error list** (SHTP §5.1.2);
   a response proves protocol-1 host writes are accepted and may name a
   rejected-write cause
2. channel 0 command 0 — ask the hub to **re-send its advertisement**
3. channel 1 executable **on** (value 2)
4. channel 2 product-ID request with SHTP sequence **0, then 1, then 2** — a
   sequence-sensitive rejection shows up as only one of these succeeding
5. channel 1 executable **reset** (value 1), then the product-ID request again

`ch1-exec-reset` genuinely resets the hub, so the run must be repeated from a
clean external reset afterwards. Nothing in the battery writes flash, changes
calibration/tare or issues `SH2_CMD_INITIALIZE`. Frames are always submitted
one byte at a time with at least the configured host gap; sending a frame in one
burst would violate the documented >=100 us spacing and is never done.

Interpretation: `expect=errors -> rx=0` plus `expect=advert -> rx=1` means the hub
accepts protocol-1 writes and the product-ID path specifically fails. If even the
advertisement request and executable reset produce `rx=0`, the hub has never
accepted a protocol-1 host frame, so further SDK changes cannot fix it; that
points at host-to-hub reception or firmware behavior on this board rather than at
the timeout-tag handling already ruled out. CEVA's own driver never sends
executable **on** during ordinary startup (it writes to channel 1 only for reset),
so step 3 is a check, not a documented prerequisite.

## Acceptance gates

PTY tests demonstrate host framing, lifecycle, bounded flow control and real
CEVA integration—not sensor operation. Still unverified: physical 3-Mbaud baud
accuracy, actual inter-byte gaps, BSN behavior/timeouts on BNO085 firmware,
startup capture, clock-source/strap wiring, unplug recovery, overflow/loss at
high report rates, and timing/accuracy without HINTN capture. This is a
foundation for target bring-up, not a certified UART replacement for SPI.

References:

* [BNO08x datasheet v1.16](https://docs.sparkfun.com/SparkFun_VR_IMU_Breakout_BNO086_QWIIC/assets/component_documentation/BNO080_085-Datasheet_v1.16.pdf), §§1.2, 1.2.3, 1.2.3.1.
* [SHTP v1.10](https://docs.sparkfun.com/SparkFun_VR_IMU_Breakout_BNO086_QWIIC/assets/component_documentation/Sensor-Hub-Transport-Protocol.pdf), §§4 and 5.3.
