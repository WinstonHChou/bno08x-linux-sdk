"""PEP 517 adapter for ``pip install ./python`` from a source checkout.

All artifacts use the root project's metadata and include its complete source.
"""
import contextlib
import os
from pathlib import Path
from scikit_build_core import build as _backend


@contextlib.contextmanager
def _root():
    previous = Path.cwd()
    root = Path(__file__).resolve().parent.parent
    if not (root / "CMakeLists.txt").is_file():
        raise RuntimeError("Use the complete bno08x-linux-sdk source distribution")
    os.chdir(root)
    try:
        yield
    finally:
        os.chdir(previous)


def __getattr__(name):
    function = getattr(_backend, name)
    def delegated(*args, **kwargs):
        with _root():
            return function(*args, **kwargs)
    return delegated
