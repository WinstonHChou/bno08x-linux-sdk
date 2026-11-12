#!/usr/bin/env python3
"""
python_basic_imu.py - Stream a BNO08x from Python on an NVIDIA Jetson Orin Nano.

This example mirrors examples/cpp_basic_imu.cpp and is the reference for the
recommended Python usage pattern:

  * the SDK's own service thread keeps the report cache warm, so reading
    ``get_quaternion()`` / ``get_euler()`` from a 1 kHz control loop is a mutex
    copy and never touches the bus;
  * every call that can block the bus releases the GIL, so this file's reader
    and the driver's IRQ path never contend with the interpreter;
  * callbacks are registered once at startup and must stay short - anything
    expensive belongs on a queue, not on the service thread;
  * durations in the Python API are plain integers in microseconds, never
    ``timedelta`` (pybind11's chrono caster would read a bare number as seconds).

Jetson Orin Nano Developer Kit wiring (40-pin header)
-----------------------------------------------------
    BNO08x  ->  Jetson
    ------      ------
    3.3V    ->  Pin 1   (3V3)
    GND     ->  Pin 6 / 9 / 14 / 20 / 25 / 30 / 34 / 39
    MOSI    ->  Pin 19  (SPI1_MOSI)
    MISO    ->  Pin 21  (SPI1_MISO)
    SCLK    ->  Pin 23  (SPI1_SCLK)
    CS      ->  Pin 26  (CS1 for the default .1 node; verify board mapping)
    PS0     ->  3.3V    (tied HIGH for SPI mode)
    PS1     ->  3.3V    (tied HIGH for SPI mode)
    HINTN   ->  a free GPIO input (select pinmux and verify chip/offset)
    NRST    ->  Pin 18  (system reset, active low)

Enable the SPI node once with ``sudo /opt/nvidia/jetson-io/jetson-io.py``
(Configuring 40x40 header -> spi1) and reboot, then confirm the node names:

    ls -l /dev/spidev*                 # e.g. spidev2.0 / spidev2.1
    sudo gpioinfo /dev/gpiochip0       # find the real HINTN/NRST offsets

Run:
    python3 examples/python_basic_imu.py --hz 200 --seconds 10
    python3 examples/python_basic_imu.py --mock          # no hardware needed
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
from dataclasses import dataclass
from typing import List, Optional

# Imported inside main() so that --help works on a machine without the wheel.
bx = None  # type: ignore[assignment]

JETSON_DEFAULTS = {
    "spidev": "/dev/spidev2.1",
    "gpiochip": "/dev/gpiochip0",
    "hintn": 14,
    "nrst": 18,
    "speed_hz": 2_000_000,
}


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------

@dataclass
class Options:
    spidev: str = JETSON_DEFAULTS["spidev"]
    gpiochip: str = JETSON_DEFAULTS["gpiochip"]
    hintn: int = JETSON_DEFAULTS["hintn"]
    nrst: int = JETSON_DEFAULTS["nrst"]
    speed_hz: int = JETSON_DEFAULTS["speed_hz"]
    hz: float = 100.0
    seconds: float = 20.0
    mock: bool = False
    girv: bool = False
    tare: bool = False
    verbose: bool = False


def parse_args(argv: Optional[List[str]] = None) -> Options:
    parser = argparse.ArgumentParser(
        description="Stream a BNO08x SH-2 hub from Python (defaults: Jetson Orin Nano).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--spidev", default=JETSON_DEFAULTS["spidev"],
                        help="spidev character device")
    parser.add_argument("--gpiochip", default=JETSON_DEFAULTS["gpiochip"],
                        help="libgpiod chip device")
    parser.add_argument("--hintn", type=int, default=JETSON_DEFAULTS["hintn"],
                        help="HINTN line offset (verify with `gpioinfo`)")
    parser.add_argument("--nrst", type=int, default=JETSON_DEFAULTS["nrst"],
                        help="NRST line offset (verify with `gpioinfo`)")
    parser.add_argument("--speed-hz", type=int, default=JETSON_DEFAULTS["speed_hz"],
                        help="SPI clock, capped by the SDK at 3 MHz")
    parser.add_argument("--hz", type=float, default=100.0, help="report rate in Hz")
    parser.add_argument("--seconds", type=float, default=20.0,
                        help="run duration; 0 runs until interrupted (service mode)")
    parser.add_argument("--mock", action="store_true",
                        help="run against the built-in MockHal transport (no hardware)")
    parser.add_argument("--girv", action="store_true",
                        help="use the 1 kHz gyro-integrated rotation vector")
    parser.add_argument("--tare", action="store_true",
                        help="tare the rotation vector once at start-up")
    parser.add_argument("-v", "--verbose", action="store_true", help="print bring-up detail")

    opts = parser.parse_args(argv)

    if opts.hz <= 0 or opts.hz > 1000:
        parser.error("--hz must be inside (0, 1000]")
    if opts.speed_hz > 3_000_000:
        parser.error("--speed-hz is capped at 3 MHz for signal-integrity reasons")
    if opts.speed_hz < 100_000:
        parser.error("--speed-hz must be at least 100 kHz")

    return Options(
        spidev=opts.spidev,
        gpiochip=opts.gpiochip,
        hintn=opts.hintn,
        nrst=opts.nrst,
        speed_hz=opts.speed_hz,
        hz=opts.hz,
        seconds=opts.seconds,
        mock=opts.mock,
        girv=opts.girv,
        tare=opts.tare,
        verbose=opts.verbose,
    )


# ---------------------------------------------------------------------------
# Reader-side accounting
# ---------------------------------------------------------------------------

@dataclass
class Counters:
    samples: int = 0
    events: int = 0
    first_seen: Optional[float] = None
    last_seen: Optional[float] = None

    def record(self) -> None:
        self.samples += 1
        now = time.monotonic()
        if self.first_seen is None:
            self.first_seen = now
        self.last_seen = now

    @property
    def rate(self) -> float:
        if self.first_seen is None or self.last_seen is None:
            return 0.0
        window = self.last_seen - self.first_seen
        return self.samples / window if window > 0 else 0.0


class GracefulExit:
    """Translate SIGINT/SIGTERM into a clean shutdown instead of a traceback."""

    def __init__(self) -> None:
        self.stop = False
        signal.signal(signal.SIGINT, self._handle)
        signal.signal(signal.SIGTERM, self._handle)

    def _handle(self, _signum, _frame) -> None:  # noqa: ANN001
        self.stop = True


# ---------------------------------------------------------------------------
# MockHal helpers: byte-exact SH-2 reports so --mock runs anywhere
# ---------------------------------------------------------------------------

def rotation_vector_report(w: float, x: float, y: float, z: float,
                           sequence: int = 1) -> List[int]:
    """Encode report 0x05 the way the hub sends it: Q14 little-endian i,j,k,real."""
    def q14(value: float) -> int:
        return round(value * 16384.0) & 0xFFFF

    report = [0x05, sequence & 0xFF, 0x03, 0x00]
    for component in (x, y, z, w):
        value = q14(component)
        report += [value & 0xFF, (value >> 8) & 0xFF]
    report += [0x33, 0x00]  # accuracy estimate, Q12 radians
    return report


def accelerometer_report(x: float, y: float, z: float, sequence: int = 2) -> List[int]:
    """Encode report 0x01: Q8 little-endian x,y,z in m/s²."""
    def q8(value: float) -> int:
        return round(value * 256.0) & 0xFFFF

    report = [0x01, sequence & 0xFF, 0x03, 0x00]
    for component in (x, y, z):
        value = q8(component)
        report += [value & 0xFF, (value >> 8) & 0xFF]
    return report


# ---------------------------------------------------------------------------
# Program
# ---------------------------------------------------------------------------

class MockFeeder:
    """Publish byte-exact SH-2 reports from a background thread.

    MockHal is a transport, not a simulator: it hands back whatever you queue.
    Feeding it at the configured rate makes the --mock path exercise the same
    IRQ -> service thread -> decode -> cache pipeline as real silicon, so the
    measured rate below is meaningful rather than cosmetic.
    """

    def __init__(self, hal, interval_s: float) -> None:  # noqa: ANN001
        self._hal = hal
        self._interval = max(0.0002, interval_s)
        self._stop = False
        self._seq = 0
        self._angle = 0.0
        self._thread = threading.Thread(target=self._run, name="bno08x-mock-feeder",
                                        daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop = True
        self._thread.join(timeout=2.0)

    def _run(self) -> None:
        pending = 0
        while not self._stop:
            self._seq = (self._seq + 1) & 0x7F
            self._angle += 0.02
            half = self._angle / 2.0
            self._hal.push_payload(
                rotation_vector_report(math.cos(half), 0.0, 0.0, math.sin(half), self._seq), 3)
            # Gravity tilts with the same angle so the accelerometer stays
            # consistent with the rotation the demo is reporting.
            self._hal.push_payload(
                accelerometer_report(0.1 * math.sin(self._angle), 0.0,
                                     9.80665 * math.cos(self._angle), self._seq), 3)
            pending += 2
            # One IRQ may cover a batch; raise per group like a real hub does.
            if pending >= 4:
                self._hal.raise_irq(pending)
                pending = 0
            time.sleep(self._interval)
        if pending:
            self._hal.raise_irq(pending)


def main(argv: Optional[List[str]] = None) -> int:
    global bx
    options = parse_args(argv)

    try:
        import bno08x_sdk
        bx = bno08x_sdk
    except ImportError as exc:  # pragma: no cover - packaging dependent
        sys.stderr.write(
            "bno08x_sdk is not installed for this interpreter.\n"
            "  build it:  pip install .   (or: cmake -B build "
            "-DBUILD_PYTHON_BINDINGS=ON && cmake --build build)\n"
            f"  import error: {exc}\n")
        return 2

    print(f"bno08x_sdk {bx.__version__} - CEVA sh2 {bx.sh2_version} - "
          f"max SPI {bx.max_spi_speed_hz} Hz")

    interval_us = int(round(1_000_000.0 / options.hz))

    cfg = bx.Bno085Config()
    cfg.name = "python_basic_imu"
    cfg.enable_default_stream_set = False
    cfg.use_internal_service_thread = True
    cfg.max_messages_per_service = 32
    cfg.advert_timeout_ms = 2000

    if options.girv:
        cfg.sensors = [
            (bx.SensorId.GYRO_INTEGRATED_ROTATION_VECTOR, 1000),
            (bx.SensorId.ACCELEROMETER, interval_us),
            (bx.SensorId.GYROSCOPE, interval_us),
        ]
    else:
        cfg.sensors = [
            (bx.SensorId.ROTATION_VECTOR, interval_us),
            (bx.SensorId.ACCELEROMETER, interval_us),
            (bx.SensorId.GYROSCOPE, interval_us),
            (bx.SensorId.MAGNETOMETER, interval_us),
        ]

    cal = bx.DynamicCalibrationConfig()
    cal.accel, cal.gyro, cal.mag = True, True, False
    cfg.dynamic_calibration = cal

    feeder: Optional[MockFeeder] = None
    if options.mock:
        print("  transport : MockHal (hardware-free demonstration)")
        # MockHal has no firmware, so it cannot acknowledge configuration
        # commands: the demo injects reports instead of asking the hub to emit.
        cfg.sensors = []
        cfg.enable_default_stream_set = False
        cfg.advert_timeout_ms = 60  # nothing will advertise; do not wait 2 s
        dev = bx.create_mock_device(cfg)
        dev.open()
        feeder = MockFeeder(dev.transport, 1.0 / options.hz)
        feeder.start()
    else:
        spi_config = bx.LinuxSpiHalConfig()
        spi_config.spidev_path = options.spidev
        spi_config.gpio_chip_path = options.gpiochip
        spi_config.hintn_line_offset = options.hintn
        spi_config.nrst_line_offset = options.nrst
        spi_config.max_speed_hz = options.speed_hz
        spi_config.verbose_bring_up = options.verbose
        print(f"  transport : {options.spidev} @ {options.speed_hz} Hz (SPI mode 3), "
              f"{options.gpiochip} HINTN={options.hintn} NRST={options.nrst}")
        try:
            # open_device() builds the transport, hands it to the device and
            # opens it: the HAL stays owned by the device for its whole life.
            dev = bx.open_device(spi_config, cfg)
        except OSError as exc:
            sys.stderr.write(
                f"\nstart failed: {exc}\n"
                "checklist: 1) SPI enabled (jetson-io.py / raspi-config)\n"
                "           2) udev rules installed and user in spi,gpio\n"
                "           3) correct HINTN/NRST offsets (`gpioinfo "
                f"{options.gpiochip}`)\n"
                "           4) PS0 and PS1 tied HIGH\n")
            return 1

    counters = Counters()

    def on_sensor_event(event) -> None:  # noqa: ANN001
        # Runs on the SDK service thread with the GIL held: keep it cheap.
        counters.events += 1
        if options.verbose:
            print(f"  event {bx.sensor_name(event.id)} seq={event.sequence} "
                  f"accuracy={int(event.accuracy)}")

    def on_reset(event) -> None:  # noqa: ANN001
        print(f"  !! hub event: {event.kind}", file=sys.stderr)

    dev.set_on_sensor_event(on_sensor_event)
    dev.set_on_reset(on_reset)

    cached = dev.cached_product_ids()
    if cached is not None:
        print(f"  hub       : {cached.summary()}")
    print(f"  rate      : {options.hz:g} Hz ({interval_us} us)")
    print(f"  sensors   : {', '.join(bx.sensor_name(s) for s in dev.enabled_sensors())}\n")

    if options.tare and not options.mock:
        try:
            dev.set_tare_now(bx.AxesMask.all(), bx.TareBasis.ROTATION_VECTOR)
            print("  tare      : applied (hold the hub level while you do this)")
        except RuntimeError as exc:
            print(f"  tare skipped: {exc}", file=sys.stderr)

    stop = GracefulExit()
    period = 1.0 / options.hz
    # --seconds 0 means "run until a signal arrives", which is what the shipped
    # systemd template unit asks for.
    deadline = None if options.seconds <= 0 else time.monotonic() + options.seconds

    print("      #  q(w,x,y,z)                          rpy[deg]                "
          "accel[m/s²]           gyro[rad/s]")
    try:
        while not stop.stop and (deadline is None or time.monotonic() < deadline):
            q = dev.get_quaternion()
            e = dev.get_euler()
            a = dev.get_accelerometer()
            g = dev.get_gyroscope()

            if q is None and a is None:
                # Nothing decoded yet: keep pumping the transport instead of
                # printing empty rows.
                dev.service(2)
                time.sleep(0.001)
                continue

            counters.record()
            row = f"{counters.samples:7d} "
            if q is not None:
                qq = q.quaternion
                row += f"({qq.w:+.4f},{qq.x:+.4f},{qq.y:+.4f},{qq.z:+.4f}) "
            else:
                row += "(    -    ,    -    ,    -    ,    -    ) "
            if e is not None:
                row += f"[{e.roll:+8.3f},{e.pitch:+8.3f},{e.yaw:+8.3f}] "
            if a is not None:
                row += (f"[{a.value.x:+7.3f},{a.value.y:+7.3f},{a.value.z:+7.3f}] ")
            if g is not None:
                row += f"[{g.value.x:+7.3f},{g.value.y:+7.3f},{g.value.z:+7.3f}]"
            print(row)

            # Pace the reader only; the driver's service thread does the real work.
            time.sleep(period)
    except KeyboardInterrupt:  # pragma: no cover
        stop.stop = True
    finally:
        print(f"\nread {counters.samples} samples ({counters.rate:.1f} Hz); "
              f"hub delivered {counters.events} events")
        stats = dev.statistics()
        print(f"  SHTP: {stats.shtp_transfers_read} transfers, "
              f"{stats.shtp_bytes_read} bytes, {stats.sensor_events} decoded events")
        print(f"  IRQ : {stats.irq_events} edges, {stats.irq_spurious} spurious, "
              f"read/write errors {stats.read_errors}/{stats.write_errors}")
        if stats.malformed_headers:
            print(f"  !! {stats.malformed_headers} malformed SHTP headers - check "
                  "SPI mode 3, the clock, and the HINTN pull-up")

        if feeder is not None:
            feeder.stop()
        dev.set_on_sensor_event(None)
        dev.set_on_reset(None)
        dev.close()

    return 0 if counters.samples > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
