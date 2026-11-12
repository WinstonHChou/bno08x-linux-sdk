"""
tests/python/test_bindings.py - Hardware-free tests for the pybind11 surface.

These run against the installed wheel (or the in-tree build) and need no BNO08x,
no SPI bus and no GPIO chip: the MockHal transport answers like the hub, so the
whole Python API can be exercised in CI.

    pytest tests/python
"""

import math
import os
import sys

import pytest

bno08x_sdk = pytest.importorskip("bno08x_sdk")
bx = bno08x_sdk

_LIVE_DEVICES = []


@pytest.fixture(autouse=True)
def _close_devices():
    """Never leak the process-wide CEVA session between tests.

    The upstream driver owns a single SHTP instance, so one device that fails to
    close blocks every later test with 'another device already owns the session'.
    """
    _LIVE_DEVICES.clear()
    yield
    for dev in list(_LIVE_DEVICES):
        try:
            dev.close()
        except Exception:  # noqa: BLE001 - cleanup must not mask the real failure
            pass
    _LIVE_DEVICES.clear()


def mock_device(config=None, transport_config=None):
    dev = bx.create_mock_device(config or make_mock_config(), transport_config)
    _LIVE_DEVICES.append(dev)
    return dev


# ---------------------------------------------------------------------------
# Module surface
# ---------------------------------------------------------------------------

def test_module_exports():
    assert isinstance(bx.__version__, str) and bx.__version__
    assert bx.sh2_version.startswith("v")
    assert bx.max_spi_speed_hz == 3_000_000
    for name in ("Bno085", "Bno085Config", "LinuxSpiHal", "LinuxSpiHalConfig",
                 "MockHal", "MockHalConfig", "Quaternion", "Vector3", "SensorId",
                 "open_device", "create_device", "create_mock_device",
                 "quaternion_to_euler", "sensor_name"):
        assert hasattr(bx, name), f"missing export: {name}"


def test_sensor_ids_match_the_sh2_reference_manual():
    assert int(bx.SensorId.ROTATION_VECTOR) == 0x05
    assert int(bx.SensorId.GAME_ROTATION_VECTOR) == 0x08
    assert int(bx.SensorId.GEOMAGNETIC_ROTATION_VECTOR) == 0x09
    assert int(bx.SensorId.ARVR_STABILIZED_ROTATION_VECTOR) == 0x28
    assert int(bx.SensorId.GYRO_INTEGRATED_ROTATION_VECTOR) == 0x2A
    assert int(bx.SensorId.ACCELEROMETER) == 0x01
    assert int(bx.SensorId.MAGNETOMETER) == 0x03
    assert int(bx.SensorId.STEP_COUNTER) == 0x11
    assert int(bx.SensorId.TAP_DETECTOR) == 0x10
    assert int(bx.SensorId.STABILITY_CLASSIFIER) == 0x13
    assert int(bx.SensorId.PERSONAL_ACTIVITY_CLASSIFIER) == 0x1E
    assert bx.is_quaternion_report(bx.SensorId.GAME_ROTATION_VECTOR)
    assert not bx.is_quaternion_report(bx.SensorId.GRAVITY)


# ---------------------------------------------------------------------------
# Math helpers (must agree with the C++ euler code the SDK wraps)
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("angle", [0.0, 0.3, math.pi / 2, -math.pi / 4])
def test_quaternion_to_euler_matches_the_direct_formula(angle):
    half = angle / 2.0
    q = bx.Quaternion(math.cos(half), 0.0, 0.0, math.sin(half))
    e = bx.quaternion_to_euler(q)
    assert e.yaw == pytest.approx(math.degrees(angle), abs=1e-6)
    assert e.roll == pytest.approx(0.0, abs=1e-6)
    assert e.pitch == pytest.approx(0.0, abs=1e-6)


def test_quaternion_to_euler_radians_and_degrees_agree():
    q = bx.Quaternion(0.5, 0.5, 0.5, 0.5)
    deg = bx.quaternion_to_euler(q)
    rad = bx.quaternion_to_euler(q, radians=True)
    assert deg.yaw == pytest.approx(math.degrees(rad.yaw), abs=1e-9)


def test_vector3_is_a_sane_sequence():
    v = bx.Vector3(1.0, 2.0, 3.0)
    assert len(v) == 3
    assert list(v) == [1.0, 2.0, 3.0]
    assert v[0] == 1.0 and v[2] == 3.0
    assert v.norm() == pytest.approx(math.sqrt(14.0))


# ---------------------------------------------------------------------------
# Transport configuration
# ---------------------------------------------------------------------------

def test_linux_spi_hal_defaults_are_the_jetson_orin_nano_wiring():
    c = bx.LinuxSpiHalConfig()
    assert c.spidev_path == "/dev/spidev2.1"
    assert c.gpio_chip_path == "/dev/gpiochip0"
    assert c.hintn_line_offset == 14
    assert c.nrst_line_offset == 18
    assert c.spi_mode == 3
    assert c.max_speed_hz == 2_000_000
    ok, warnings, adjusted = c.validate()
    assert ok and warnings == "" and not adjusted


@pytest.mark.parametrize("speed", [10_000, 4_000_000])
def test_linux_spi_hal_rejects_impossible_clocks(speed):
    # The check runs where the value is set, not when it is used: fail fast.
    c = bx.LinuxSpiHalConfig()
    c.max_speed_hz = speed
    with pytest.raises(ValueError):
        c.validate()


def test_construction_does_not_touch_the_bus_but_open_does():
    c = bx.LinuxSpiHalConfig()
    c.spidev_path = "/dev/spidev9.9-does-not-exist"
    hal = bx.LinuxSpiHal(c)          # constructing must not fail...
    try:
        with pytest.raises(OSError):  # ...opening must
            hal.open()
    finally:
        hal.close()


def test_open_device_raises_oserror_without_hardware():
    c = bx.LinuxSpiHalConfig()
    c.spidev_path = "/dev/spidev9.9-does-not-exist"
    with pytest.raises(OSError):
        bx.open_device(c, bx.Bno085Config())


# ---------------------------------------------------------------------------
# The mock transport, end to end
# ---------------------------------------------------------------------------

def make_mock_config() -> "bx.Bno085Config":
    cfg = bx.Bno085Config()
    cfg.name = "pytest"
    cfg.sensors = []
    cfg.enable_default_stream_set = False
    cfg.use_internal_service_thread = False
    cfg.advert_timeout_ms = 250
    cfg.read_product_ids_on_open = False
    cfg.hardware_reset_on_open = False
    cfg.reset_recovery_on_open = False
    return cfg


def rotation_vector_report(w, x, y, z, seq=1):
    def q14(value):
        return round(value * 16384.0) & 0xFFFF
    report = [0x05, seq & 0xFF, 0x03, 0x00]
    for component in (x, y, z, w):
        value = q14(component)
        report += [value & 0xFF, (value >> 8) & 0xFF]
    report += [0x33, 0x00]
    return report


def test_mock_device_open_and_close():
    dev = mock_device()
    assert not dev.is_open()
    dev.open()
    assert dev.is_open()
    assert dev.name == "pytest"
    dev.close()
    assert not dev.is_open()
    dev.close()  # idempotent


def test_mock_device_double_open_is_a_no_op():
    dev = mock_device()
    dev.open()
    dev.open()
    dev.close()


def test_report_from_the_mock_reaches_the_python_cache():
    cfg = make_mock_config()
    cfg.use_internal_service_thread = True   # the service thread fills the cache
    dev = mock_device(cfg)
    hal = dev.transport
    assert hal is not None

    half = math.pi / 8.0
    hal.push_payload(rotation_vector_report(math.cos(half), 0.0, 0.0, math.sin(half)), 3)
    hal.raise_irq(1)
    dev.open()

    # The service thread needs a moment; pump manually as well.
    for _ in range(200):
        q = dev.get_quaternion()
        if q is not None:
            break
        dev.service(2)
    q = dev.get_quaternion()
    assert q is not None, "the rotation vector never reached the cache"
    assert q.quaternion.z == pytest.approx(math.sin(half), abs=2e-3)

    e = dev.get_euler()
    assert e is not None
    assert e.yaw == pytest.approx(45.0, abs=0.5)

    dev.close()


def test_service_returns_event_and_timing_counters():
    dev = mock_device()
    dev.open()
    events, timed_out, elapsed_us = dev.service(2)
    assert isinstance(events, int)
    assert isinstance(timed_out, bool)
    assert elapsed_us >= 0
    dev.close()


def test_callbacks_are_optional_and_removable():
    dev = mock_device()
    seen = []
    dev.set_on_sensor_event(lambda ev: seen.append(ev))
    dev.set_on_reset(lambda ev: seen.append(ev))
    dev.set_on_sensor_event(None)
    dev.set_on_reset(None)
    dev.set_on_sensor_event(lambda ev: None)
    dev.set_on_reset(None)
    dev.close()


def test_product_ids_come_from_the_emulated_hub():
    cfg = make_mock_config()
    cfg.read_product_ids_on_open = False
    dev = mock_device(cfg)
    dev.open()
    ids = dev.get_product_ids()
    assert ids.num_entries == 4
    assert ids.entries[0].part_number == 10007124
    assert "10007124" not in ids.summary()  # formatted, not raw garbage
    dev.close()


def test_configuration_commands_reach_the_emulated_hub():
    cfg = make_mock_config()
    dev = mock_device(cfg)
    dev.open()
    dev.enable_sensor(bx.SensorId.ROTATION_VECTOR, 10000)
    assert dev.report_interval(bx.SensorId.ROTATION_VECTOR) == 10000
    dev.enable_sensor(bx.SensorId.ACCELEROMETER, 20000)
    names = [bx.sensor_name(s) for s in dev.enabled_sensors()]
    assert "RotationVector" in names

    hal = dev.transport
    hal.set_hub_emulation(True)
    hal.queue_advert()
    assert hal.has_advertised()

    dev.disable_sensor(bx.SensorId.ACCELEROMETER)
    dev.disable_all_sensors()
    dev.close()


def test_tare_and_calibration_commands_are_accepted():
    dev = mock_device()
    dev.open()
    dev.set_tare_now(bx.AxesMask.all(), bx.TareBasis.ROTATION_VECTOR)
    dev.save_dcd_now()
    hal = dev.transport
    tares, dcd_saves, _axes, _basis, _ac, _gy, _mag = hal.hub_state
    assert tares == 1
    assert dcd_saves >= 1
    dev.close()


def test_flash_records_fail_fast_instead_of_hanging():
    dev = mock_device()
    dev.open()
    with pytest.raises(RuntimeError):
        dev.read_frs(0x2D3E)
    with pytest.raises(RuntimeError):
        dev.set_sensor_orientation(bx.Quaternion(1.0, 0.0, 0.0, 0.0))
    dev.close()


def test_statistics_are_reported_and_reset():
    dev = mock_device()
    dev.open()
    dev.service(1)
    stats = dev.statistics()
    assert stats.shtp_transfers_read >= 1
    assert stats.irq_events >= 0
    dev.reset_statistics()
    assert dev.statistics().sensor_events == 0
    dev.close()


def test_session_state_is_visible_from_python():
    # (registered, opened, active_name): registered counts live device objects,
    # opened counts the one that holds the single SHTP instance.
    assert bx.session_state() == (0, 0, "")
    # Untracked on purpose: the test needs the object to die so 'registered'
    # falls back to 0.
    dev = bx.create_mock_device(make_mock_config())
    dev.open()
    registered, opened, active = bx.session_state()
    assert registered == 1 and opened == 1 and active == "pytest"
    dev.close()
    assert bx.session_state()[1] == 0      # the SHTP slot is free again
    assert bx.session_state()[2] == ""
    del dev
    assert bx.session_state() == (0, 0, "")


def test_two_devices_in_one_process_are_refused():
    a = mock_device()
    a.open()
    b = mock_device()
    with pytest.raises(RuntimeError):
        b.open()
    a.close()
    b.open()
    b.close()


def test_silent_mock_is_refused_before_any_command_is_sent():
    cfg = make_mock_config()
    cfg.advert_timeout_ms = 120
    mc = bx.MockHalConfig()
    mc.advertises = False
    dev = mock_device(cfg, mc)
    with pytest.raises(RuntimeError):
        dev.open()
    assert not dev.is_open()
    assert bx.session_state()[1] == 0      # never took the SHTP slot


def test_mock_transport_counters_are_visible():
    mc = bx.MockHalConfig()
    mc.auto_open = True
    hal = bx.MockHal(mc)
    hal.push_payload([0x05, 1, 3, 0] + [0] * 10, 3)
    assert hal.pending_transfers() >= 1
    assert hal.has_advertised()
    hal.raise_irq(3)
    events, timed_out, elapsed = hal.poll(5, 8)
    assert events >= 1
    assert hal.reset_count() == 0
    assert hal.describe().startswith("mock")
    assert "MockHal" in repr(hal)


if __name__ == "__main__":
    sys.exit(pytest.main([os.path.abspath(__file__), "-v"] if len(sys.argv) < 2 else sys.argv[1:]))
