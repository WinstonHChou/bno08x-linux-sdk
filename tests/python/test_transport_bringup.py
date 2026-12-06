"""Public transport options and preserved C-boundary diagnostics."""
import errno
import bno08x_sdk as bx
import pytest


def test_receive_and_reset_options_round_trip():
    c = bx.LinuxSpiHalConfig()
    assert c.read_mode == bx.SpiReadMode.HeaderPeek
    assert c.control_reset is True
    assert c.reset_release_wait_ms == 0
    assert c.wake_line_offset == -1
    assert c.io_ready_timeout_ms == 125
    c.read_mode = bx.SpiReadMode.FixedWindow
    c.control_reset = False
    c.nrst_line_offset = c.hintn_line_offset  # unused NRST does not collide
    c.wake_line_offset = 22
    c.io_ready_timeout_ms = 0
    assert c.validate()[0]
    c.wake_line_offset = -2
    with pytest.raises(ValueError, match="wake_line_offset"):
        c.validate()
    c.wake_line_offset = c.hintn_line_offset
    with pytest.raises(ValueError, match="WAKE and HINTN"):
        c.validate()
    c.wake_line_offset = -1
    for timeout in (-1, 1001):
        c.io_ready_timeout_ms = timeout
        with pytest.raises(ValueError, match="io_ready_timeout"):
            c.validate()


def config():
    c = bx.Bno085Config()
    c.hardware_reset_on_open = c.reset_recovery_on_open = False
    c.read_product_ids_on_open = False
    c.use_internal_service_thread = c.auto_start_service_thread = False
    c.enable_default_stream_set = False
    c.sensors = []
    return c


def test_startup_read_error_retains_errno_and_releases_session():
    d = bx.create_mock_device(config())
    d.transport.set_next_read_throws(True)
    with pytest.raises(OSError, match="injected read failure") as error:
        d.open()
    assert error.value.errno == errno.EIO
    assert bx.session_state()[1] == 0
    d.open()
    d.close()


def test_service_and_command_read_errors_are_not_silent():
    d = bx.create_mock_device(config())
    d.open()
    try:
        for action in (lambda: d.service(0), d.get_product_ids):
            d.transport.set_next_read_throws(True)
            with pytest.raises(OSError, match="injected read failure") as error:
                action()
            assert error.value.errno == errno.EIO
            d.get_product_ids()  # consumed exception must not poison next call
    finally:
        d.close()
