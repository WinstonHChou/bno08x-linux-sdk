"""UART-SHTP foundation API and PTY lifecycle; no physical UART timing claims."""
import os
import termios
import pytest
import bno08x_sdk as bx


def external_config():
    c = bx.Bno085Config()
    c.hardware_reset_on_open = c.reset_recovery_on_open = False
    c.read_product_ids_on_open = False
    c.use_internal_service_thread = c.auto_start_service_thread = False
    c.enable_default_stream_set = False
    c.sensors = []
    return c


def frame(payload):
    body = bytearray([1])
    for byte in payload:
        body.extend([0x7d, byte ^ 0x20] if byte in (0x7d, 0x7e) else [byte])
    return b'\x7e' + body + b'\x7e'


def test_uart_config_is_explicit_and_rejects_rvc_settings():
    c = bx.LinuxUartHalConfig()
    assert c.baud_rate == 3000000
    assert c.inter_byte_delay_us == 100
    assert c.bsn_validity_override_ms == 0
    assert c.allow_missing_bsn_timeout is False
    c.allow_missing_bsn_timeout = True
    assert c.allow_missing_bsn_timeout is True
    c.allow_missing_bsn_timeout = False
    with pytest.raises(ValueError, match='device_path'):
        c.validate()
    c.device_path = '/dev/not-a-real-uart'
    c.baud_rate = 115200
    with pytest.raises(ValueError, match='3000000'):
        c.validate()
    c.baud_rate = 3000000
    c.inter_byte_delay_us = 99
    with pytest.raises(ValueError, match='inter_byte_delay'):
        c.validate()
    c.inter_byte_delay_us = 100
    c.validate()
    h = bx.LinuxUartHal(c)
    with pytest.raises(OSError) as failure:
        h.open()
    assert failure.value.errno == 2
    assert not h.is_open()
    with pytest.raises(ValueError, match='external reset'):
        bx.create_uart_device(c, bx.Bno085Config())


def test_uart_tty_lifecycle_external_reset_and_raw_settings():
    master, slave = os.openpty()
    c = bx.LinuxUartHalConfig()
    c.device_path = os.ttyname(slave)
    os.close(slave)
    h = bx.LinuxUartHal(c)
    try:
        h.open()
        h.open()
        attributes = termios.tcgetattr(master)
        assert attributes[4] == termios.B3000000
        assert attributes[0] == attributes[1] == attributes[3] == 0
        assert h.is_open()
        assert h.statistics().shtp_transfers_read == 0
        assert h.name() == 'linux_uart_shtp'
        assert not h.data_ready()
        assert h.poll(0)[1] is True
        with pytest.raises(RuntimeError, match='external reset'):
            h.reset()
    finally:
        h.close()
        os.close(master)
    assert not h.is_open()


def test_uart_factory_preopen_captures_startup_and_real_ceva_decodes_report():
    master, slave = os.openpty()
    uart = bx.LinuxUartHalConfig()
    uart.device_path = os.ttyname(slave)
    os.close(slave)
    d = bx.create_uart_device(uart, external_config())
    try:
        assert isinstance(d.transport, bx.LinuxUartHal)
        d.transport.open()
        advertisement = [17, 0, 0, 0, 0, 1, 4, 0, 0, 0, 0, 0x81, 4, 100, 0, 0, 0]
        os.write(master, frame(advertisement) + frame([5, 0, 1, 0, 1]))
        d.open()
        report = [5, 1, 3, 0, 0, 0, 0, 0, 0, 0, 0, 64, 0, 0]
        os.write(master, frame([18, 0, 3, 0] + report))
        d.service(0)
        assert d.get_quaternion() is not None
        assert d.statistics().sensor_events == 1
    finally:
        d.close()
        os.close(master)
