"""Audit regressions run in subprocesses so deadlocks fail with a deadline."""
import subprocess
import sys
import textwrap
import pytest

PREFIX = '''
import bno08x_sdk as bx
import gc, threading, time, weakref
c = bx.Bno085Config()
c.hardware_reset_on_open = False
c.read_product_ids_on_open = False
c.reset_recovery_on_open = False
c.use_internal_service_thread = False
c.auto_start_service_thread = False
c.enable_default_stream_set = False
c.sensors = []
c.advert_timeout_ms = 5
report = [5,1,3,0,0,0,0,0,0,0,0,64,0,0]
'''


def run(code):
    result = subprocess.run([sys.executable, "-c", PREFIX + textwrap.dedent(code)],
                            capture_output=True, text=True, timeout=8)
    assert result.returncode == 0, result.stdout + result.stderr


def test_callback_can_remove_itself_without_registry_deadlock():
    run('''
    d = bx.create_mock_device(c)
    d.open()
    seen = []
    def callback(e):
        seen.append(e)
        assert d.clear_callback(token)
    token = d.set_on_sensor_event(callback)
    d.transport.push_payload(report, 3)
    d.service(0)
    assert len(seen) == 1
    d.close()
    ''')


def test_tokens_are_owner_scoped_and_stale_tokens_do_not_remove_replacements():
    run('''
    a, b = bx.create_mock_device(c), bx.create_mock_device(c)
    old = a.set_on_sensor_event(lambda e: None)
    new = a.set_on_sensor_event(lambda e: None)
    other = a.set_on_reset(lambda e: None)
    assert len({old, new, other}) == 3
    assert not a.clear_callback(old)
    assert not b.clear_callback(new)
    assert a.clear_callback(new)
    assert a.clear_callback(other)
    ''')


def test_replacement_and_none_release_python_references():
    run('''
    class Handler:
        def __call__(self, e): pass
    d = bx.create_mock_device(c)
    h = Handler(); w = weakref.ref(h)
    d.set_on_sensor_event(h); del h
    assert w() is not None
    d.set_on_sensor_event(None)
    gc.collect()
    assert w() is None
    h = Handler(); w = weakref.ref(h)
    d.set_on_sensor_event(h); del h
    d.close(); gc.collect()
    assert w() is None
    ''')


def test_retained_transport_keeps_device_alive():
    run('''
    d = bx.create_mock_device(c); d.open()
    transport = d.transport
    del d; gc.collect()
    assert transport.is_open()
    transport.push_payload(report, 3)
    del transport; gc.collect()
    assert bx.session_state() == (0, 0, '')
    ''')


def test_product_id_count_cannot_enable_out_of_bounds_indexing():
    run('''
    d = bx.create_mock_device(c); d.open()
    ids = d.get_product_ids()
    try:
        ids.num_entries = 255
    except AttributeError: pass
    else: raise AssertionError('count must be readonly')
    for i in (4, 5, 254, -1):
        try: ids[i]
        except IndexError: pass
        else: raise AssertionError('index escaped capacity')
    d.close()
    ''')


def test_context_exit_and_final_reference_destruction_release_gil():
    run('''
    c.use_internal_service_thread = True
    c.auto_start_service_thread = True
    for context_exit in (True, False):
        d = bx.create_mock_device(c)
        started, release = threading.Event(), threading.Event()
        def callback(e):
            started.set()
            release.wait(2)
        d.set_on_sensor_event(callback)
        d.open(); d.transport.push_payload(report, 3)
        assert started.wait(2)
        release.set()
        if context_exit:
            d.__exit__(None, None, None)
        del d; gc.collect()
        assert bx.session_state()[1] == 0
    ''')


def test_silent_commands_are_bounded_after_advertisement():
    run('''
    d = bx.create_mock_device(c); d.open()
    d.transport.set_hub_emulation(False)
    try: d.get_product_ids()
    except RuntimeError: pass
    else: raise AssertionError('silent command unexpectedly succeeded')
    d.close()
    ''')


def test_callback_can_close_its_own_device():
    run('''
    c.use_internal_service_thread = True
    c.auto_start_service_thread = True
    d = bx.create_mock_device(c)
    done = threading.Event()
    def callback(e):
        d.close()
        done.set()
    d.set_on_sensor_event(callback)
    d.open(); d.transport.push_payload(report, 3)
    assert done.wait(2)
    d.close()
    assert bx.session_state()[1] == 0
    ''')
