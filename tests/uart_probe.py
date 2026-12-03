"""Independent UART probe PTYs: captured advertisement, simulated hub policies.
No sensor or physical timing claims. SPDX-License-Identifier: MIT
"""
import importlib.util
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
PROBE = ROOT / 'examples/uart_product_id_probe.py'
spec = importlib.util.spec_from_file_location('probe', PROBE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

CARGO = bytes.fromhex((Path(__file__).parent / 'fixtures/uart_advert_no_timeout.hex').read_text())
assert len(CARGO) == 272
STARTUP = (module.encode(1, bytes([0x14, 1, 0, 0]) + CARGO) +
           module.encode(1, bytes([0x05, 0, 1, 0, 0x01])))


def shtp(channel, sequence, cargo):
    # SHTP length counts the 4-byte header plus cargo.
    packet = bytes([len(cargo) + 4 & 0xFF, (len(cargo) + 4) >> 8 & 0x7F, channel, sequence]) + bytes(cargo)
    assert len(packet) == (packet[0] | (packet[1] << 8))
    return module.encode(1, packet)


def products(seq):
    payload = bytes([0xf8, 1, 3, 2]) + struct.pack('<IIH', 10004000, 9, 1) + b'\0\0'
    return b''.join(shtp(2, (seq + i) & 255, payload) for i in range(4))


class Hub:
    """Policy-driven stand-in for the hub; distinguishes the candidate failure paths."""

    def __init__(self, master, policy):
        self.master = master
        self.policy = policy
        self.decoder = module.Decoder()
        self.queries = 0
        self.last_query = 0.0
        self.requests = []
        self.restarted = False

    def feed(self, data):
        for byte in data:
            frame = self.decoder.feed(byte)
            if frame is not None:
                self.handle(bytes(frame))

    def handle(self, frame):
        if frame[0] == 0:
            assert frame == b'\0', frame
            self.queries += 1
            self.last_query = time.time()
            if self.policy not in ('no_bsn', 'silent', 'spam'):
                os.write(self.master, module.encode(0, b'\0\1'))
            return
        assert frame[0] == 1, frame
        packet = frame[1:]
        self.requests.append(packet)
        length = packet[0] | (packet[1] << 8)
        channel, sequence = packet[2], packet[3]
        assert 4 <= len(packet) == length <= 1024, packet.hex()
        if self.policy == 'deaf' or self.policy == 'silent':
            return
        if self.policy == 'bsn_only':
            # Only ever answers the protocol-0 buffer query.
            return
        if self.policy == 'armed_only':
            # Models the datasheet's low-power rule: a bare write is dropped, but a
            # write armed by a very recent BSN is processed.
            if channel == 2 and packet[4:] == b'\xf9\x00' and time.time() - self.last_query < 0.3:
                os.write(self.master, products(sequence + 1))
            return
        if self.policy == 'spam':
            # Unprompted: repeats the whole startup set forever and answers nothing.
            return
        if self.policy == 'late':
            # Only the second product-ID write produces a complete answer.
            if channel == 2 and packet[4:] == b'\xf9\x00':
                count = sum(1 for p in self.requests if p[2:5] == bytes([2, 0, 0xF9]))
                if count >= 2:
                    os.write(self.master, products(sequence + 1))
            return
        if self.policy == 'novel_only':
            # A reply that is never part of the startup set, but no product-ID.
            if channel == 0 and packet[4:] == b'\x00':
                os.write(self.master, shtp(0, 9, bytes([0x02, 0xAB, 0xCD])))
            return
        if self.policy == 'restart_only':
            if channel == 1 and packet[4:] == b'\x01':
                self.restarted = True
                os.write(self.master, STARTUP)
            return
        if self.policy == 'after_reset':
            if not self.restarted:
                if channel == 1 and packet[4:] == b'\x01':
                    self.restarted = True
                    os.write(self.master, STARTUP)
                return
        if self.policy == 'advert_only':
            if channel == 0 and packet[4:] == b'\x00':
                os.write(self.master, shtp(0, 0, CARGO))
            return
        if self.policy == 'errorlist':
            if channel == 0 and packet[4:] == b'\x01':
                # Response 1 plus one zero-filled record (layout not asserted here).
                os.write(self.master, shtp(0, 0, bytes([0x01, 0, 0, 0, 0, 0, 0])))
            return
        if self.policy == 'sequence_only':
            # Only accepts channel-2 product-ID when SHTP sequence is not 0.
            if channel == 2 and packet[4:] == b'\xf9\x00' and sequence != 0:
                os.write(self.master, products(sequence + 1))
            return
        # 'eager': answers every bounded command the battery can issue.
        if channel == 0 and packet[4:] == b'\x00':
            os.write(self.master, shtp(0, 0, CARGO))
        elif channel == 0 and packet[4:] == b'\x01':
            os.write(self.master, shtp(0, 0, bytes([0x01, 0, 0, 0, 0, 0, 0])))
        elif channel == 2 and packet[4:] == b'\xf9\x00':
            os.write(self.master, products(sequence + 1))


def run_case(policy, probe, mode='direct', expect_rc=0, expect=None, startup=True,
             idle_seconds='1.2', write_count='2', write_gap_ms='0'):
    master, slave = os.openpty()
    original = module.termios.tcgetattr(slave)
    proc = subprocess.Popen(
        [sys.executable, str(PROBE), '--tty', os.ttyname(slave), '--mode', mode, '--probe', probe,
         '--startup-timeout', '.4', '--reply-timeout', '.5', '--idle-seconds', idle_seconds,
         '--write-count', write_count, '--write-gap-ms', write_gap_ms],
        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    hub = Hub(master, policy)
    output = bytearray()
    sent_startup = False
    next_spam = time.monotonic() + .15 if policy == 'spam' else None
    deadline = time.monotonic() + 40
    try:
        while proc.poll() is None:
            assert time.monotonic() < deadline, bytes(output)
            if next_spam is not None and time.monotonic() >= next_spam:
                os.write(master, STARTUP)
                next_spam = time.monotonic() + .15
            for ready in select.select([proc.stdout.fileno(), master], [], [], .02)[0]:
                try:
                    data = os.read(ready, 4096)
                except OSError:
                    continue
                if not data:
                    continue
                if ready == proc.stdout.fileno():
                    output.extend(data)
                    if b'UART open: externally reset' in output and not sent_startup:
                        sent_startup = True
                        if startup:
                            os.write(master, STARTUP)
                else:
                    hub.feed(data)
        output.extend(proc.communicate(timeout=2)[0])
        text = output.decode(errors='replace')
        assert proc.returncode == expect_rc, (expect_rc, text)
        assert expect is None or all(part in text for part in expect), (expect, text)
        if probe == 'battery':
            assert 'ATTEMPT ch0-error-list' in text, text
            if expect_rc == 1:
                assert 'ATTEMPT ch2-prodid-seq2' in text, text
        if probe == 'control':
            assert 'BASELINE silent=' in text and text.count('WRITE ') >= 4, text
            assert 'gain_vs_silence=' in text, text
        assert module.termios.tcgetattr(slave) == original, 'termios not restored'
        return text
    finally:
        if proc.poll() is None:
            proc.kill()
        proc.wait()
        proc.stdout.close()
        os.close(slave)
        os.close(master)


if __name__ == '__main__':
    # Baseline single-command behaviours.
    run_case('eager', 'prodid', expect_rc=0, expect=['product_entries=4/4'])
    run_case('eager', 'prodid', mode='bsq', expect_rc=0, expect=['product_entries=4/4'])
    run_case('deaf', 'prodid', expect_rc=1, expect=['product_entries=0/4'])
    run_case('no_bsn', 'prodid', mode='bsq', expect_rc=1, expect=['No sufficiently large BSN'])
    run_case('deaf', 'prodid', expect_rc=1, expect=['Startup incomplete'], startup=False)

    # Battery: what does the hub report for each bounded command?
    run_case('eager', 'battery', expect_rc=0,
             expect=['product_entries=4/4', 'ATTEMPT ch2-prodid-seq0: frames=4'])
    text = run_case('deaf', 'battery', expect_rc=1,
                    expect=['post-TX RX frames=0', 'no complete product-ID response'])
    assert 'expect=errors -> rx=0' in text and 'expect=prodid -> rx=0' in text, text
    run_case('advert_only', 'battery', expect_rc=1,
             expect=['expect=advert -> rx=1', 'expect=errors -> rx=0'])
    run_case('errorlist', 'battery', expect_rc=1,
             expect=['expect=errors -> rx=1', 'RX channel-0 error-list response'])
    run_case('sequence_only', 'battery', expect_rc=0,
             expect=['product_entries=4/4', 'expect=prodid -> answered'])
    run_case('after_reset', 'battery', expect_rc=0,
             expect=['product_entries=4/4', 'expect=advert -> rx=2'])
    run_case('restart_only', 'battery', expect_rc=1,
             expect=['expect=advert -> rx=2', 'product_entries=0/4'])

    # Control mode: does a write produce anything the silent baseline never showed?
    run_case('silent', 'control', expect_rc=1,
             expect=['protocol0_reply=False', 'protocol1_reply=False',
                     'has not responded to host writes'])
    run_case('spam', 'control', expect_rc=1,
             expect=['unprompted_traffic=True', 'protocol1_reply=False',
                     'traffic the hub produces on its own'])
    run_case('bsn_only', 'control', expect_rc=3,
             expect=['protocol0_reply=True', 'protocol1_reply=False',
                     'answers our protocol-0 buffer query'])
    run_case('armed_only', 'control', expect_rc=0,
             expect=['protocol1_reply=True', 'product_entries=4/4', 'PASS'])
    run_case('novel_only', 'control', expect_rc=2,
             expect=['protocol1_reply=True', 'PARTIAL'])
    run_case('eager', 'control', expect_rc=0, expect=['product_entries=4/4', 'PASS'])
    run_case('late', 'control', expect_rc=0, write_count='3',
             expect=['product_entries=4/4', 'stopping the write phase early'])
    print('Independent probe PTYs passed: policies for deaf/advert/error-list/sequence/'
          'reset-after-write/spam/novel/late, control baselines, direct/BSQ success, '
          'and termios restoration')
