# Linux I²C-SHTP (experimental)

`LinuxI2cHal` is a separate native transport for BNO08x. It uses Linux `i2c-dev`
and libgpiod v1 or v2. SPI and UART-SHTP are unchanged.

**Hardware result:** One Jetson Orin Nano setup (`/dev/i2c-7`, `0x4a`,
`gpiochip0:105`) decoded startup and completed `--identify-only` with SH-2
part `0x0098a6b4`, firmware `3.2.13`, build `6`. The second reads used SHTP
continuation headers with incremented sequence numbers. A 10 Hz rotation-vector
run with the updated example delivered 96 fresh samples in 10.004 s, with the
last at 9.919 s, zero read/write errors, no in-stream resets, and exit 0.
An earlier 50 Hz run with the old example decoded 218 events but logged 3,196
header-read errors (`EREMOTEIO`), then kept printing the same cached sample.
A same-binary 50 Hz comparison and longer runs are still needed; the cause of
the earlier errors is unknown.

## Wiring: Adafruit BNO08x to Jetson Orin Nano Dev Kit

Power off before rewiring. Disconnect the CH340/CH341 adapter and the old SPI
and UART signal wires before connecting I²C. Use 3.3-V logic, one supply, and a
common ground.

| Adafruit breakout | Jetson 40-pin header / setting |
|---|---|
| VIN | 3.3 V (e.g. physical pin 1) |
| GND | GND (e.g. pin 6) |
| SDA | Pin 3 (SDA) |
| SCL | Pin 5 (SCL) |
| INT (HINTN) | Pin 29 (`PQ.05`) as an input |
| P0, P1 | Both LOW at reset. On the Adafruit board they default LOW if no HIGH wiring or solder bridge is present. |
| DI (SA0) | Use the board default for `0x4a`; deliberate HIGH at reset selects `0x4b`. Do not connect the former MOSI output. |
| RST (NRST) | Optional: pin 31 (`PQ.06`) for automatic reset. Otherwise leave disconnected from the host. |
| CS, BT | No host wiring. Leave the breakout's default biasing in place. |

HINTN is **required for this backend**. Never drive it from the host. The I²C bus
must support clock stretching and have suitable SDA/SCL pull-ups to 3.3 V;
the Adafruit breakout already has pull-ups. Don't add pull-ups blindly. The
BNO08x supports 100 and 400 kHz; use 100 kHz for initial bring-up if supported
by your platform configuration. The SDK does not change clock speed, pinmux,
pull-ups, adapter timeout, or retry settings. It cannot interrupt a blocked
kernel transaction. Do not use a broad `i2cdetect` scan or `i2cget` as a BNO08x
identity test: it is an SHTP packet device, not a register-addressed sensor.

## Automatic reset at launch (optional)

With power off, connect the breakout's `RST` to a free 3.3 V Jetson GPIO. By
default the SDK requests a **push-pull** output (initial value HIGH), which is
required on Jetson Orin Nano 40-pin header GPIOs because they pass through a TI
TXB0108 level shifter (incompatible with open-drain + the Adafruit breakout's
10 kΩ `RST` pull-up). Pass `--nrst-open-drain` (or set `reset_open_drain = true`)
only on boards whose GPIO supports open-drain directly. Disconnect any other
driver on RST and do not manually short RST to GND while it is wired to the
Jetson.

On the Orin Nano Dev Kit, physical pin **31** is `PQ.06` (`soc_gpio33_pq6`,
`extperiph4_clk`). Check the chip and chip-local offset (`gpioinfo`, or
`gpiofind PQ.06` with libgpiod v1). Pin 31 defaults to `unused` / tristate:
on **JetPack 7**, enable `gpio` for Pin 31 (`extperiph4_clk`) in
`sudo /opt/nvidia/jetson-io/jetson-io.py` (*Configure Jetson 40pin Header →
Configure header pins manually*) and reboot; on **JetPack 6**, enable GPIO
output in pinmux (`0x02430070` via `devmem` for testing or a pinmux overlay).
The example below assumes `gpiochip0:106` on the same chip as HINTN. Add
**`--nrst 106`** to any command below, for example:

```bash
build/native/examples/cpp_i2c_imu \
  --i2c /dev/i2c-7 --gpiochip /dev/gpiochip0 --hintn 105 \
  --nrst 106 --address 0x4a --seconds 10 --interval-ms 100
```

The app pulses reset LOW for 20 ms, drives it HIGH, and immediately starts
monitoring `HINTN` (`reset_release_wait` defaults to 0 ms, because BNO085
deasserts unanswered `H_INTN` after ~10 ms; sleeping blindly across the ~94 ms
boot assertion can miss startup). If `HINTN` is still latched LOW immediately at
release (for example through a TXB0108 level shifter without an external `HINTN`
pull-up after a prior active stream), `reset()` waits up to 200 ms for `HINTN`
to return HIGH during boot before reading. No manual reset or Enter is needed.
This is a fresh boot, not an attachment to a stream left running by another
process. Without `--nrst`, the SDK never requests RST. Automatic `--nrst 106`
(push-pull) startup, `--identify-only` (`reset cause 4`), and 10 Hz rotation-vector
streaming (96 fresh samples in 10 s, zero errors) have been confirmed on the
Jetson Orin Nano Dev Kit.

## First run: decode product IDs, no sensor reports enabled

From the repository root (or use an existing native build with examples enabled):

```bash
cmake -S . -B build/native -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_EXAMPLES=ON
cmake --build build/native -j3

i2cdetect -l                 # lists adapters only; does not probe devices
gpiofind PQ.05               # libgpiod v1; with v2, find PQ.05 in `gpioinfo`
```

The header bus is commonly `/dev/i2c-7` on the Orin Nano Dev Kit; confirm your
bus and the `PQ.05` chip/offset. The following example assumes `gpiochip0 105`:

```bash
build/native/examples/cpp_i2c_imu \
  --i2c /dev/i2c-7 --address 0x4a --gpiochip /dev/gpiochip0 --hintn 105 \
  --identify-only --verbose
```

Use a fresh power-on/reset with the I²C straps in place. In external reset mode
(without `--nrst`), reset the breakout at the prompt if it was not freshly
reset; only do this with RST disconnected from host outputs. A startup assertion already LOW
when the program opens is serviced too. The command succeeds only when it has
decoded the EXEC reset notification and retrieved SH-2 product IDs. Then
replace `--identify-only` with `--seconds 10` to request a 50 Hz rotation-vector
stream. After an external reset, `--seconds 10 --interval-ms 100` is a useful
10 Hz comparison that does not change the I²C clock or the wiring.

The streaming example prints only newly received quaternions (at most ten
lines per second), and returns nonzero when no reports arrive, traffic stalls,
I/O fails, or the hub resets during streaming. The summary reports decoded
sensor events and distinct cached samples observed by the loop; a single
service call can decode several events, so these counts can differ. It also
reports when the last fresh sample arrived, the error counts, and the last
service errno. Repeated service errors are logged with their elapsed time,
then suppressed in the output without hiding them in the counters.

If startup times out without a header, first check the I²C boot straps, pinmux
and GPIO coordinates. A NACK or a kernel timeout during a named read/write
instead points to the addressed bus transaction. That can have several causes,
including wrong address/bus and adapter or clock-stretch incompatibility; it is
not by itself evidence of defective firmware. Preserve the exact phase and
errno. `--verbose` prints bounded initial and follow-up header bytes.

## C++ and Python

C++: include `<bno08x/linux_i2c_hal.hpp>`, fill `LinuxI2cHalConfig`, and pass
`std::make_unique<bno08x::LinuxI2cHal>(i2c)` to `bno08x::Bno085`. Set
`i2c.nrst_line_offset` and `config.hardware_reset_on_open = true` to reset on
startup. Without an NRST offset, disable both `hardware_reset_on_open` and
`reset_recovery_on_open` in `Bno085::Config`.

Python, with optional NRST on `gpiochip0:106`:

```python
import bno08x_sdk as bx

i2c = bx.LinuxI2cHalConfig()
i2c.device_path = "/dev/i2c-7"
i2c.address = 0x4A
i2c.gpio_chip_path = "/dev/gpiochip0"
i2c.hintn_line_offset = 105
i2c.nrst_line_offset = 106  # omit this line for external reset

cfg = bx.Bno085Config()
cfg.hardware_reset_on_open = i2c.nrst_line_offset >= 0
cfg.reset_recovery_on_open = False
cfg.enable_default_stream_set = cfg.read_product_ids_on_open = False
cfg.advert_timeout_ms = 30_000
with bx.create_i2c_device(i2c, cfg) as imu:
    print(imu.get_product_ids().summary())
```

The HAL owns the I²C file descriptor, HINTN input, and optionally the NRST
output. The HAL's `open()` alone requests NRST released without pulsing it;
`Bno085.open()` initiates the pulse when `hardware_reset_on_open` is enabled.
The normal one-open-device-per-process limit still applies.

## Wire contract and current limits

- Separate raw `read`/`write` calls, each ending in STOP. No register pointer,
  repeated START, SMBus, or force-address operations.
- With HINTN LOW, read four header bytes. Check the length/channel, then require
  HINTN LOW again before reading the announced byte count, including a header.
  Accept either an exact repeat or a spec continuation with matching channel,
  remaining length, and incremented sequence. Preserve both transfers for the
  CEVA assembler in the continuation case. No automatic replay of failed I/O.
- Maximum 1024 bytes in and 128 per outbound transfer. No smaller-chunk fallback
  for controllers that cannot deliver a length-sized read. The HINTN wait for
  the second read defaults to 125 ms and is distinct from the kernel's I²C
  transaction timeout. No I²C polling on idle (the BNO085 may stretch until it
  has data; the BNO086 does not support this polling mode).
- Receive timestamps are host read-start timestamps, not captured HINTN edge
  timestamps. Syscall simulations check framing, fault handling, and CEVA
  decoding, not actual bus waveform, timing, or adapter compatibility.

References: CEVA BNO08X Datasheet 1000-3927 v1.16 §§1.2.2/6.5.3; CEVA SHTP
1000-3535 v1.10 §§2.3/3.2–3.5; [CEVA I²C HAL demo](https://github.com/ceva-dsp/sh2-demo-nucleo/blob/main/app/i2c_hal.c);
[Adafruit breakout pinout](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/pinouts).
