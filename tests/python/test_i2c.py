"""I2C-SHTP Python API and error propagation without a physical bus."""
import errno

import pytest

import bno08x_sdk as bx


def test_i2c_requires_bus_address_gpio_and_valid_timeout(tmp_path):
    c = bx.LinuxI2cHalConfig()
    assert c.address == 0x4A
    assert c.nrst_line_offset == -1
    assert c.reset_open_drain is False
    assert c.reset_release_wait_ms == 0
    assert c.continuation_timeout_ms == 125
    with pytest.raises(ValueError, match="device_path"):
        c.validate()
    c.device_path = str(tmp_path / "i2c-device")
    c.address = 0x94
    with pytest.raises(ValueError, match="unshifted"):
        c.validate()
    c.address = 0x4B
    with pytest.raises(ValueError, match="hintn_line_offset"):
        c.validate()
    c.hintn_line_offset = 0
    c.reset_release_wait_ms = -1
    with pytest.raises(ValueError, match="reset_release_wait"):
        c.validate()
    c.reset_release_wait_ms = 0
    c.continuation_timeout_ms = 0
    with pytest.raises(ValueError, match="continuation_timeout"):
        bx.LinuxI2cHal(c)
    c.continuation_timeout_ms = 125
    assert c.validate() is None


def test_i2c_factory_external_reset_and_errno(tmp_path):
    i2c = bx.LinuxI2cHalConfig()
    i2c.device_path = str(tmp_path / "not-present")
    i2c.hintn_line_offset = 105
    cfg = bx.Bno085Config()
    for startup, recovery in ((True, False), (False, True)):
        cfg.hardware_reset_on_open = startup
        cfg.reset_recovery_on_open = recovery
        with pytest.raises(ValueError, match="external reset"):
            bx.create_i2c_device(i2c, cfg)
    cfg.hardware_reset_on_open = cfg.reset_recovery_on_open = False
    d = bx.create_i2c_device(i2c_config=i2c, config=cfg)
    try:
        assert isinstance(d.transport, bx.LinuxI2cHal)
        assert d.transport.name() == "linux_i2c_shtp"
        assert "addr=0x4a" in d.transport.describe()
        assert not d.transport.data_ready()
        assert not d.transport.is_open()
        with pytest.raises(OSError) as error:
            d.open()
        assert error.value.errno == errno.ENOENT
        assert d.transport.last_errno() == errno.ENOENT
        assert not d.transport.is_open()
        assert d.transport.statistics().shtp_transfers_read == 0
        with pytest.raises(RuntimeError, match="external reset"):
            d.transport.reset()
    finally:
        d.close()


def test_i2c_factory_opt_in_nrst(tmp_path):
    i2c = bx.LinuxI2cHalConfig()
    i2c.device_path = str(tmp_path / "not-present")
    i2c.hintn_line_offset = i2c.nrst_line_offset = 105
    with pytest.raises(ValueError, match="distinct"):
        bx.create_i2c_device(i2c, bx.Bno085Config())
    i2c.nrst_line_offset = 106
    cfg = bx.Bno085Config()
    cfg.hardware_reset_on_open = cfg.reset_recovery_on_open = True
    dev = bx.create_i2c_device(i2c, cfg)
    assert "(push-pull)" in dev.transport.describe()
    with pytest.raises(RuntimeError, match="must be open"):
        dev.transport.reset()
    i2c.reset_open_drain = True
    assert "(open-drain)" in bx.LinuxI2cHal(i2c).describe()
