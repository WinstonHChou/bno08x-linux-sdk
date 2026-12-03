"""Native UART CLI PTYs without Python bindings: passive RX and opt-in streaming.
Captured advertisement plus simulated replies; no physical timing claim. SPDX-License-Identifier: MIT
"""
import errno
import os
import select
import subprocess
import sys
import struct
from pathlib import Path
import time


def frame(payload, protocol=1):
    wire = bytearray([0x7e, protocol])
    for byte in payload:
        wire.extend([0x7d, byte ^ 0x20] if byte in (0x7d, 0x7e) else [byte])
    wire.append(0x7e)
    return wire


def check_capture(executable, include_advert):
    master, slave = os.openpty()
    path = os.ttyname(slave)
    os.close(slave)
    process = None
    try:
        process = subprocess.Popen(
            [executable, '--tty', path, '--capture-startup', '--seconds', '1'],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        fd = process.stdout.fileno()
        os.set_blocking(fd, False)
        output = bytearray()
        deadline = time.monotonic() + 5
        while b'No Enter needed' not in output:
            assert time.monotonic() < deadline, ('no capture prompt', output)
            if select.select([fd], [], [], 0.1)[0]:
                chunk = os.read(fd, 4096)
                assert chunk, ('capture ended before prompt', output)
                output.extend(chunk)
        # stdin stays closed: startup must be read without waiting for Enter.
        wire = bytearray()
        if include_advert:
            wire.extend(frame([17,0,0,0, 0,1,4,0,0,0,0,0x81,4,100,0,0,0]))
        wire.extend(frame([20,0,2,0] + [0] * 16))
        wire.extend(frame([5,0,1,0,1]))
        assert os.write(master, wire) == len(wire)
        tail, _ = process.communicate(timeout=5)
        output.extend(tail)
        text = output.decode(errors='replace')
        assert process.returncode == 0, text
        assert f'SHTP transfers={3 if include_advert else 2}' in text, text
        assert 'malformed frames/headers=0, read errors=0' in text, text
        assert ('UART channel-0 cargo=13 bytes' in text) == include_advert, text
        assert 'product-ID' not in text, text
        # No BSQ, SHTP command, or other host byte may be sent in capture mode.
        os.set_blocking(master, False)
        try:
            assert not os.read(master, 1024), 'passive capture transmitted host data'
        except OSError as error:
            assert error.errno in (errno.EIO, errno.EAGAIN, errno.EWOULDBLOCK), error
    finally:
        if process is not None:
            if process.poll() is None:
                process.kill()
            process.wait()
            process.stdout.close()
        os.close(master)


def check_streaming_compatibility(executable, silent_commands=False, gap=100):
    """Real captured advertisement; simulated BSNs/product IDs/identity quaternion."""
    master, slave = os.openpty()
    path = os.ttyname(slave)
    os.close(slave)
    process = None
    try:
        process = subprocess.Popen(
            [executable, '--tty', path, '--allow-missing-bsn-timeout', '--seconds', '0.3',
             '--tx-gap-us', str(gap)],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        fd = process.stdout.fileno()
        os.set_blocking(fd, False)
        output = bytearray()
        deadline = time.monotonic() + 8
        while b'No Enter needed; startup RX' not in output:
            assert time.monotonic() < deadline, ('no streaming startup prompt', output)
            if select.select([fd], [], [], 0.1)[0]:
                chunk = os.read(fd, 4096)
                assert chunk, ('streaming ended before prompt', output)
                output.extend(chunk)
        cargo = bytes.fromhex((Path(__file__).parent / 'fixtures/uart_advert_no_timeout.hex').read_text())
        assert len(cargo) == 272
        startup = frame([0x14,1,0,0] + list(cargo)) + frame([5,0,1,0,1])
        assert os.write(master, startup) == len(startup)
        os.set_blocking(master, False)
        decoded = bytearray()
        inside = escaped = False
        queries = commands = sequence = 0
        while process.poll() is None:
            assert time.monotonic() < deadline, ('streaming test deadline', output)
            for ready in select.select([fd, master], [], [], 0.05)[0]:
                try:
                    chunk = os.read(ready,4096)
                except OSError as error:
                    if error.errno in (errno.EIO, errno.EAGAIN):
                        continue
                    raise
                if ready == fd:
                    output.extend(chunk)
                    continue
                for byte in chunk:
                    if byte == 0x7e:
                        if inside and decoded:
                            if decoded[0] == 0:
                                assert len(decoded) == 1
                                queries += 1
                                os.write(master,frame([0,1],protocol=0))
                            else:
                                assert decoded[0] == 1 and len(decoded) >= 6
                                commands += 1
                                assert commands <= queries, 'write without a new query'
                                request = decoded[5]
                                if silent_commands:
                                    pass  # BSNs work, but SH-2 commands get no reply.
                                elif request == 0xf9:
                                    # Synthetic identity, not the target sensor's product ID.
                                    payload = bytes([0xf8,1,3,2]) + struct.pack('<IIH',10004000,1,1) + b'\0\0'
                                    for _ in range(4):
                                        os.write(master,frame([20,0,2,sequence] + list(payload)))
                                        sequence += 1
                                elif request == 0xfd:
                                    os.write(master,frame([18,0,3,0, 5,1,3,0,0,0,0,0,0,0,0,64,0,0]))
                                else:
                                    raise AssertionError(('unexpected host command',decoded.hex()))
                        decoded.clear()
                        inside = True
                        escaped = False
                    elif inside:
                        if escaped:
                            decoded.append(byte ^ 0x20)
                            escaped = False
                        elif byte == 0x7d:
                            escaped = True
                        else:
                            decoded.append(byte)
        tail, _ = process.communicate(timeout=2)
        output.extend(tail)
        text = output.decode(errors='replace')
        assert process.returncode == (1 if silent_commands else 0), text
        assert queries >= 2 and commands >= 2, text
        assert 'UART TX wire: 7e 01 06 00 02 00 f9 00 7e' in text, text
        assert 'NOT a sensor ACK' in text, text
        assert 'UART run summary:' in text, text
        assert f'UART configured host TX gap={gap} us' in text, text
        assert 'opted into fresh-BSN/immediate-write' in text, text
        if silent_commands:
            assert 'no rotation-vector sample decoded' in text, text
            assert 'decoded sensor events=0' in text, text
            assert 'optional startup product-ID query failed' in text, text
            assert 'q(w,x,y,z)=' not in text, text
        else:
            assert 'q(w,x,y,z)=1,0,0,0' in text, text
            assert 'optional startup product-ID query failed' not in text, text
    finally:
        if process is not None:
            if process.poll() is None:
                process.kill()
            process.wait()
            process.stdout.close()
        os.close(master)


if __name__ == '__main__':
    check_capture(sys.argv[1], True)
    check_capture(sys.argv[1], False)
    check_streaming_compatibility(sys.argv[1])
    check_streaming_compatibility(sys.argv[1], silent_commands=True)
    check_streaming_compatibility(sys.argv[1], gap=1000)
    for invalid in ('99', '10001', '1000junk'):
        result = subprocess.run([sys.argv[1], '--tty', '/dev/not-opened', '--tx-gap-us', invalid],
                                capture_output=True, timeout=2)
        assert result.returncode == 2, result.stderr
    print('UART CLI PTYs: passive RX and opt-in streaming with captured advertisement passed (no physical timing claim)')
