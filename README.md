# bno08x-linux-sdk

C++17 Linux SPI SDK and separate pybind11 bindings for the **BNO080/BNO085/BNO08x
sensor hub**, built on the official [CEVA SH-2 driver](https://github.com/ceva-dsp/sh2)
(**v1.4.0**). The native `libbno08x_sdk` has no Python dependency.

**Status: experimental / hardware acceptance pending.** The review remediation
adds memory-safety checks, finite protocol deadlines, ownership enforcement and
lifecycle regression tests. Passing mocks and build tests is not evidence of
correct physical SPI behavior, 1 kHz performance, or production readiness.

Two important limitations remain:

* **One open sensor per process.** CEVA v1.4.0 has global SH-2 state and one SHTP
  instance. Separate processes are needed for simultaneous sensors. The router
  and session lease prevent cross-object corruption; they do not make upstream
  multi-instance.
* **Fixed-window SPI receive.** Spidev cannot examine a received header and change
  a later segment's length inside the same ioctl. The HAL uses a configurable
  fixed payload window, not a dynamically sized continuous-CS transaction.
  Excess clocks and HINTN/transaction timing require validation on your hardware.
  Oversized packets fail explicitly; there is no unsafe follow-up tail copy.

## Contents

* [Hardware and wiring](#hardware-and-wiring)
* [Build and install](#build-and-install)
* [C++ API](#c-api)
* [Python API](#python-api)
* [Reports, units and Euler conventions](#reports-units-and-euler-conventions)
* [Calibration, tare and FRS](#calibration-tare-and-frs)
* [Safety and threading](#safety-and-threading)
* [Tests and validation](#tests-and-validation)
* [Deployment](#deployment)
* [License](#license)

## Hardware and wiring

Primary intended target: **NVIDIA Jetson Orin Nano, JetPack 7+, kernel 6.8+**.
The code also builds for other Linux SBCs, including Raspberry Pi, with spidev
and **libgpiod 1.x or 2.x**. Build verification on aarch64 Linux is not board
validation. Raw BMI088/BMM-series sensors are not BNO08x SH-2 hubs.

Use **3.3 V logic**, a common ground, SPI **mode 3**, MSB first, 8 bits/word.
Default SPI clock is **2 MHz**; the SDK caps it at **3 MHz**. Connect:

| Hub signal | Host connection |
|---|---|
| MOSI | SPI MOSI |
| MISO | SPI MISO |
| SCLK | SPI clock |
| CS | CS matching the selected `/dev/spidevX.Y` node |
| HINTN | GPIO input, active low, falling-edge events and pull-up |
| NRST | GPIO output, active-low reset |
| PS0, PS1 | HIGH for SPI boot mode |
| supply/GND | Appropriate breakout supply / common ground |

Only HINTN and NRST use GPIO requests; CS is controlled by spidev. Do not
configure the selected CS pin as an interrupt input. An external pull-up may be
necessary if the GPIO controller cannot provide one reliably.

### Jetson Orin Nano

Enable SPI on the expansion header with:

```bash
sudo /opt/nvidia/jetson-io/jetson-io.py
# Select the appropriate header SPI function, save, then reboot.
ls /dev/spidev* /dev/gpiochip*
gpioinfo --help
```

Typical 40-pin SPI signals are pins **19 (MOSI), 21 (MISO), 23 (SCLK)**, with
**24 (CS0) or 26 (CS1)**. Verify the carrier's pinout and active pinmux. A `.1`
spidev node selects CS1, not CS0. Choose **two additional free GPIOs** for HINTN
and NRST and configure their pinmux appropriately.

The library's historical Jetson preset is `/dev/spidev2.1`, `/dev/gpiochip0`,
HINTN offset 14, NRST offset 18. **These offsets are not physical header pin
numbers and are not established for your board.** Inspect line names/offsets
with the installed version of `gpioinfo`, then set `hintn_line_offset`,
`nrst_line_offset` and `gpio_chip_path` explicitly. GPIO tool CLI syntax differs
between libgpiod versions; consult `--help`. Do not manually drive HINTN while
it is connected to the sensor output.

### Raspberry Pi

Enable SPI with `sudo raspi-config nonint do_spi 0`. A conventional Pi 4 setup:

| Signal | Physical pin | BCM GPIO |
|---|---:|---:|
| MOSI | 19 | 10 |
| MISO | 21 | 9 |
| SCLK | 23 | 11 |
| CS0 | 24 | 8 |
| HINTN | 11 | 17 |
| NRST | 13 | 27 |

`LinuxSpiHal::raspberryPiConfig()` selects `/dev/spidev0.0` and offsets 17/27.
On Pi 5 and newer kernels, verify the GPIO chip rather than assuming chip 0.

## Build and install

### Native C++ only (default)

```bash
sudo apt-get install cmake ninja-build g++ git pkg-config libgpiod-dev
cmake -S . -B build/native -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_BINDINGS=OFF \
  -DBUILD_EXAMPLES=ON -DBNO08X_BUILD_TESTS=ON
cmake --build build/native -j4
ctest --test-dir build/native --output-on-failure
sudo cmake --install build/native
sudo ldconfig  # appropriate for a normal system-library prefix
```

The pinned CEVA sources are fetched by `FetchContent`. For an offline checkout,
pass `-DBNO08X_SH2_SOURCE_DIR=/absolute/path/to/sh2`. Safety patches are applied
to **generated build-directory copies**, not your source checkout. Patch-anchor
mismatches fail configuration; unpatched system SH-2 binaries are rejected.

Native builds default to a shared library. Use `-DBUILD_SHARED_LIBS=OFF` for a
static library. Both forms export `bno08x::bno08x_sdk`; CEVA remains embedded.

For a custom install prefix, pass `-DCMAKE_INSTALL_PREFIX=/path`. Consumers may
need an appropriate runtime loader path for shared libraries. Do not add a
world-writable directory to the loader configuration. Native Python installs
are prefix-relative and carry an origin-relative RPATH to the installed SDK.

To select a particular libgpiod installation:

```bash
cmake -S . -B build/native \
  -DBNO08X_LIBGPIOD_INCLUDE_DIR=/path/include \
  -DBNO08X_LIBGPIOD_LIBRARY=/path/lib/libgpiod.so
```

Configuration inspects the actual header and link-checks the matching API.
Do not combine v2 headers with a v1 library.

### Optional Python bindings / wheels

```bash
sudo apt-get install python3-dev python3-venv
python3 -m venv .venv
. .venv/bin/activate
pip install .                 # root package
# Alternatively: pip install ./python
```

Both entry points build the same project using scikit-build-core. Wheels embed
the native SDK statically; they do not require a separate `libbno08x_sdk.so`.
The system libgpiod runtime is still required. Wheels include the CEVA notice
and Apache-2.0 license. Native C++ builds do not require pybind11 or Python.

To build bindings beside a native SDK, install pybind11 and configure with
`-DBUILD_PYTHON_BINDINGS=ON`. The `.pyi` file is installed with the extension.

### CMake consumer

```cmake
cmake_minimum_required(VERSION 3.22)
project(my_imu_app LANGUAGES CXX)
find_package(bno08x_sdk 1.0 REQUIRED)
add_executable(my_imu_app main.cpp)
target_link_libraries(my_imu_app PRIVATE bno08x::bno08x_sdk)
```

For a non-system install, set `CMAKE_PREFIX_PATH` to its prefix.

## C++ API

```cpp
#include <bno08x/bno085.hpp>
#include <bno08x/linux_spi_hal.hpp>
#include <iostream>

int main() {
  auto spi = bno08x::LinuxSpiHal::raspberryPiConfig(); // verify on your host
  bno08x::Bno085::Config cfg;
  cfg.name = "imu";
  cfg.use_internal_service_thread = false;
  bno08x::Bno085 dev(cfg, spi);
  dev.open();
  dev.enableSensor(bno08x::SensorId::RotationVector,
                   std::chrono::microseconds(10000));
  for (int i = 0; i < 100; ++i) {
    dev.service(std::chrono::milliseconds(10), 32);
    if (const auto e = dev.euler()) std::cout << e->yaw << '\n';
  }
  dev.close();
}
```

See `include/bno08x/bno085.hpp` for the full API and
`examples/cpp_basic_imu.cpp` for argument handling and signal-safe shutdown.
Cached getters return `std::optional` and never perform bus I/O.
`Config::use_internal_service_thread` selects automatic servicing; do not also
run an independent polling loop unless deliberately coordinating it.

## Python API

```python
import bno08x_sdk as bx

cfg = bx.Bno085Config()
cfg.use_internal_service_thread = False
spi = bx.LinuxSpiHalConfig.raspberry_pi()
with bx.Bno085(cfg, spi) as dev:
    dev.enable_sensor(bx.SensorId.ROTATION_VECTOR, 10_000)
    for _ in range(100):
        dev.service(10, 32)
        q = dev.get_quaternion()
        if q is not None:
            print(q.quaternion, dev.get_euler())
```

The factories take **SPI config first**: `create_device(spi, cfg)` constructs a
closed device and `open_device(spi, cfg)` also opens it. For hardware-free work:

```python
import bno08x_sdk as bx
cfg = bx.Bno085Config()
cfg.use_internal_service_thread = False
with bx.mock_open_device(cfg) as dev:
    print(dev.get_product_ids().summary())
```

```bash
python examples/python_basic_imu.py --mock --hz 40 --seconds 2
python examples/python_basic_imu.py --help
```

Blocking bus calls and shutdown release the GIL. Python callbacks reacquire it;
this is not a hard-real-time guarantee. `on_sensor_event(None)` and
`on_reset(None)` remove handlers. Callback tokens are owner-scoped and unique;
`remove_sensor_callback(token)` cannot remove another device's registration.
`clear_callbacks()` clears the module registry. Explicitly close devices,
especially if a callback captures its device strongly.

## Reports, units and Euler conventions

The typed conversion/cache covers these report families:

| Report | ID |
|---|---|
| Rotation / game / geomagnetic rotation vector | `05 / 08 / 09` |
| AR/VR stabilized rotation / game rotation vector | `28 / 29` |
| Gyro-integrated rotation vector | `2A` |
| Calibrated / raw accelerometer | `01 / 14` |
| Calibrated / raw gyroscope | `02 / 15` |
| Calibrated / raw magnetometer | `03 / 16` |
| Linear acceleration / gravity | `04 / 06` |
| Step counter / tap / stability classifier | `11 / 10 / 13` |
| Personal activity classifier | `1E` |

Calibrated acceleration, linear acceleration and gravity are **m/s²**, not g.
Angular velocity is rad/s; calibrated magnetic field is µT. Raw IMU values are
sensor counts. Samples carry device/host timestamps, accuracy and sequence
metadata. Reset/reopen invalidates the cache and enabled-report bookkeeping.

SDK quaternions use `(w,x,y,z)` (real first). Primary Euler getters and
`quaternion_to_euler(q, radians=False)` use aerospace intrinsic **ZYX**,
right-handed roll/pitch/yaw, with clamped pitch and normalized quaternions.
These defaults are **not** CEVA-backed.

For the verbatim CEVA convention use C++ `hubEulerRadians()` /
`hubEulerDegrees()` or Python `hub_quaternion_to_euler()`. CEVA's axis/sign
conventions differ. The upstream `q_to_ypr` declaration and definition disagree
about output pointer order; the SDK uses the individual CEVA helpers instead.
Do not mix the two conventions in one attitude estimator.

## Calibration, tare and FRS

The device exposes `setTareNow`, `persistTare`, `clearTare`, dynamic calibration
configuration, `saveDcdNow`, `requestCalibrationStatus`, product identification,
and bounded `readFrs` / `writeFrs` operations (snake_case Python equivalents).
`setSensorOrientation(q)` persists the system mounting orientation and
reinitializes the hub. Flash writes should not be part of a high-rate loop.

FRS `0x2D3E` is encoded as **four signed Q30 words in X,Y,Z,W order**, per the
[SH-2 Reference Manual v1.2, section 4.3.4 / Figure 7](https://cdn.sparkfun.com/assets/4/d/9/3/8/SH-2-Reference-Manual-v1.2.pdf).
This is different from Q14 report quaternions and from the SDK constructor's
W,X,Y,Z order. The documented all-zero record means no rotation. Persistence
and physical axis direction still require a power-cycle/hardware test.

The default mock rejects FRS requests with a hub error; wire-format regressions
inject explicit responses through the real CEVA decoder. Mock acknowledgement
does not demonstrate flash persistence or calibration quality.

## Safety and threading

* A **process-wide CEVA mutex and session lease** protect every upstream entry
  point. Inactive objects cannot issue commands to the active device.
* User callbacks are queued inside CEVA and dispatched **after leaving its
  frames and locks**. Bus commands/open from callbacks are rejected. Read
  cached samples there or enqueue application work on another thread.
* Callback exceptions are contained. Closing or destroying a device from a
  callback requests teardown after dispatch; shared implementation ownership
  keeps the worker alive until it exits. Normal close joins the worker.
  As with other C++ objects, externally synchronize the public object's lifetime:
  do not destroy/move it while unrelated threads are invoking its methods.
* Python handlers run outside registry locks. Close, context exit and owned
  destruction release the GIL while waiting for worker shutdown.
* SPI/GPIO resource access is serialized. Partial acquisitions roll back;
  requests/lines are released before their chip. Transport moves close the
  destination's previous resources.
* Patched CEVA operations have a **1-second default completion timeout**, while
  existing explicit operation timeouts are preserved. Zero-progress SHTP write
  retries also stop after one second. Shutdown signals cancellation. A transport
  must provide a progressing monotonic microsecond clock.
* These are **protocol deadlines**, not a way to interrupt an arbitrary stuck
  kernel ioctl, a blocking custom HAL, or an application callback that never
  returns. No hard upper bound on total teardown is promised for those cases.
* The startup advertisement gate supplements deadlines; it is not a timeout.
  `advert_timeout` defaults to 1500 ms. Optional recovery adds a bounded
  reinitialize, reset pulse and a second wait. Turning the gate off does not
  disable ownership, cancellation or command deadlines.

### SPI receive and polling

`LinuxSpiHalConfig::read_window_bytes` defaults to **1020 payload bytes**.
Each receive uses one `SPI_IOC_MESSAGE` with a 4-byte header segment and that
fixed window, keeping CS asserted between segments. The advertised length is
validated before any payload copy. If the payload does not fit, the transfer
fails rather than reading/copying beyond the allocation. Changing the window
changes clock traffic; it is not an adaptive protocol guarantee.

`poll(timeout_ms,max_messages)` drains available GPIO edge events and checks
already-low HINTN without waiting for a new edge. Long waits are sliced for
shutdown. Idle command servicing sleeps rather than spinning continuously.
The mock reports encode payload bytes, not physical IRQ/electrical behavior.

### Multiple sensors

The default policy is `Config::SessionPolicy::FailFast`. Sequential callers can
select `WaitUntilReleased` and set `session_lease_timeout`. Only **one** hub can
stream per process. For simultaneous devices, use distinct processes and GPIO
lines; do not claim same-process multi-sensor support from the HAL registry.

## Tests and validation

```bash
ctest --test-dir build/native --output-on-failure
python -m pytest tests/python -q

cmake -S . -B build/asan -G Ninja \
  -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_EXAMPLES=OFF \
  -DCMAKE_BUILD_TYPE=Debug -DBNO08X_SANITIZER=address,undefined
cmake --build build/asan -j4
ASAN_OPTIONS=detect_leaks=1 ctest --test-dir build/asan --output-on-failure
```

Coverage includes report/Euler conversion, real CEVA fragmentation/reassembly,
inactive-session commands, silent hubs, zero-progress writes, malicious FRS
responses, truncated reports, callback exceptions/reentrancy/destruction,
reinitialize/cache invalidation, GPIO-v1 acquisition failure rollback, bounded
SPI reads, and Python lifecycle/ownership/indexing regressions. Python hang
regressions run in subprocesses with external timeouts. Native CTest targets
also have external timeouts. Tests are hardware-free; pytest is a separate
Python test dependency.

Remaining **hardware acceptance requirements**:

1. Confirm board pinmux, offsets, pull-up, NRST polarity/pulse and SPI mode.
2. Capture CS/SCLK/MOSI/MISO/HINTN during startup, short/long receives and writes.
   Establish whether the fixed-window overclocking and handshake are valid.
3. Measure report counts, sequence gaps, CPU load and worst-case latency at
   requested rates, including 1 kHz GIRV and mixed sensor streams.
4. Exercise brown-outs, unplug/IRQ-stuck conditions and shutdown during traffic.
5. Verify tare/DCD behavior and Q30 mounting orientation across a power cycle.
6. Validate separate-process sensors and permissions on the actual deployment.

No throughput, report-loss, hard-real-time, or board-specific acceptance claim
is made until these checks pass. See `SAFETY_FIXES.md` for remediation evidence.

## Deployment

`udev/99-bno08x-jetson.rules` is a **default-device example**, not a universal
policy. It grants access only to `spidev2.1` and `gpiochip0`; edit for your board.
GPIO-chip access permits manipulating more than the two selected lines, so
restrict group membership and prefer a dedicated unprivileged service user.

```bash
sudo groupadd -f spi
sudo groupadd -f gpio
sudo useradd --system --no-create-home --groups spi,gpio bno08x
sudo cp udev/99-bno08x-jetson.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

`systemd/imu-bno085@.service` uses that user. Install the native example under
`/usr/local/bin`, install the unit, inspect and override its GPIO arguments,
then enable an instance such as `imu-bno085@2.1`. The instance includes both
bus and CS (`2.1`, **not** `2-1`). Read the supplied unit before use; its offsets
must match your configuration. Multiple instances need non-conflicting GPIO
assignments and matching per-device udev rules.

If startup fails, inspect the exception, `statistics()`, device permissions,
pinmux, CS node, PS0/PS1 straps and HINTN level. Do not bypass startup checks as
a substitute for validating wiring.

## License

SDK code: MIT, see `LICENSE`. Embedded CEVA SH-2 code: Apache-2.0, see
`third_party/Apache-2.0.txt` and `third_party/sh2-NOTICE.txt`. Generated safety
patches are recorded in `cmake/PatchSh2.cmake`; the upstream checkout is not
modified. Keep the third-party notices when redistributing native or Python
artifacts.
