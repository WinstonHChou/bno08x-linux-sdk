"""Check redistribution essentials without installing any build dependencies."""
import sys
import tarfile
import zipfile
from pathlib import Path


def check(path):
    if path.suffix == ".whl":
        with zipfile.ZipFile(path) as archive:
            names = archive.namelist()
            for suffix in ("sh2-NOTICE.txt", "Apache-2.0.txt", "bno08x_sdk.pyi"):
                assert any(n.endswith(suffix) for n in names), (path, suffix)
            assert not any("libbno08x_sdk.so" in n for n in names), path
    else:
        with tarfile.open(path) as archive:
            names = archive.getnames()
            for suffix in ("cmake/PatchSh2.cmake", "tests/unit/test_safety.cpp",
                           "tests/unit/test_orientation.cpp", "SAFETY_FIXES.md",
                           "include/bno08x/linux_uart_hal.hpp", "src/linux_uart_hal.cpp",
                           "src/uart_framing.cpp", "tests/unit/test_uart.cpp",
                           "docs/UART_SHTP.md", "tests/fixtures/uart_advert_no_timeout.hex",
                           "include/bno08x/linux_i2c_hal.hpp", "src/linux_i2c_hal.cpp",
                           "tests/i2c_transport.cpp", "tests/python/test_i2c.py",
                           "examples/cpp_i2c_imu.cpp", "docs/I2C_SHTP.md",
                           "third_party/Apache-2.0.txt", "pyproject.toml"):
                assert any(n.endswith(suffix) for n in names), (path, suffix)
    assert not any("__pycache__" in n or n.endswith(".pyc") for n in names), path
    assert not any(Path(n).name.startswith("pi-session-") and n.endswith(".html") for n in names), path
    print("Artifact essentials passed:", path)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("Usage: python tests/check_artifacts.py ARCHIVE [ARCHIVE ...]")
    for argument in sys.argv[1:]:
        check(Path(argument))
