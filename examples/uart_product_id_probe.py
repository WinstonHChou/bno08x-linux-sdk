#!/usr/bin/env python3
"""Bounded, independent standard UART-SHTP product-ID diagnostic.

No SDK, pyserial, GPIO, sensor enable, flash writes or retry of the command.
Direct mode intentionally omits BSQ to compare the Adafruit transmit approach.
It is NOT a production flow-control policy. SPDX-License-Identifier: MIT
"""
import argparse
import array
import fcntl
import os
import select
import struct
import sys
import termios
import time


class Decoder:
    def __init__(self):
        self.inside = self.escaped = self.overflow = False
        self.data = bytearray()
        self.errors = 0

    def feed(self, byte):
        result = None
        if byte == 0x7e:
            if self.inside and (self.escaped or self.overflow):
                self.errors += 1
            elif self.inside and self.data:
                result = bytes(self.data)
            self.inside = True
            self.escaped = self.overflow = False
            self.data.clear()
        elif self.inside and not self.overflow:
            if self.escaped:
                byte ^= 0x20
                self.escaped = False
            elif byte == 0x7d:
                self.escaped = True
                return None
            if len(self.data) >= 1025:
                self.data.clear()
                self.overflow = True
            else:
                self.data.append(byte)
        return result


def encode(protocol, payload):
    wire = bytearray([0x7e])
    for byte in bytes([protocol]) + payload:
        wire.extend([0x7d, byte ^ 0x20] if byte in (0x7d, 0x7e) else [byte])
    wire.append(0x7e)
    return bytes(wire)


class Probe:
    def __init__(self, fd, gap_us):
        self.fd = fd
        self.gap = (gap_us + 4) / 1_000_000
        self.next_tx = 0.0
        self.decoder = Decoder()
        self.advertisement = False
        self.reset = False
        self.credit = 0
        self.transmitted = False
        self.products = []
        self.expected_products = 4
        self.control = bytearray()
        self.remaining = 0
        self.sequence = 0
        self.frames = 0
        self.log_lines = 0
        # Per-attempt observation window (battery mode).
        self.window = {'frames': 0, 'advert': 0, 'errors': 0, 'unexpected': 0, 'exec': 0}
        # Signatures of frames seen in the current window, so "did the hub answer?"
        # is answered by CONTENT rather than by counting anything reply-shaped.
        self.signatures = []

    def open_window(self):
        self.window = {'frames': 0, 'advert': 0, 'errors': 0, 'unexpected': 0, 'exec': 0}
        self.signatures = []

    def distinct_signatures(self, limit=6):
        seen = []
        for sig in self.signatures:
            if sig not in seen:
                seen.append(sig)
        if not seen:
            return 'none'
        shown = ', '.join(seen[:limit])
        return shown + (f' (+{len(seen) - limit} more)' if len(seen) > limit else '')

    def log(self, message):
        # Bound unsolicited device diagnostics, not final results.
        if self.log_lines < 48:
            print(message, flush=True)
        elif self.log_lines == 48:
            print('Further RX diagnostics suppressed', flush=True)
        self.log_lines += 1

    def wait_idle_gap(self, ms):
        """Bounded spacing between control writes; keeps draining RX."""
        if ms <= 0:
            return True
        return self.wait(lambda: False, time.monotonic() + ms / 1000.0)

    def process(self, frame):
        self.frames += 1
        self.window['frames'] += 1
        if frame[0] == 0:
            if len(frame) == 3:
                self.credit = int.from_bytes(frame[1:], 'little')
                self.signatures.append(f'bsn:{self.credit}')
                self.log(f'RX BSN capacity={self.credit}')
            else:
                self.signatures.append('control-malformed:' + frame[:32].hex(' '))
                self.log('RX malformed UART-control frame: ' + frame.hex(' '))
            return
        if frame[0] != 1 or len(frame) < 5:
            self.signatures.append('envelope:' + frame[:32].hex(' '))
            self.log('RX unknown/short envelope: ' + frame[:32].hex(' '))
            return
        packet = frame[1:]
        raw_length, channel, sequence = struct.unpack_from('<HBB', packet)
        length = raw_length & 0x7fff
        continuation = bool(raw_length & 0x8000)
        self.signatures.append(
            f'shtp:ch{channel}seq{sequence}len{length}cont{int(continuation)}'
            f'{packet[4:20].hex(" ")}')
        if not 4 <= len(packet) <= length <= 1024 or channel >= 6:
            self.log('RX invalid SHTP packet: ' + packet[:32].hex(' '))
            return
        self.log(f'RX SHTP channel={channel} seq={sequence} length={length} received={len(packet)} '
                 f'payload={packet[4:36].hex(" ")}')
        if channel == 0 and not continuation and len(packet) == length:
            if packet[4:5] == b'\x00':
                self.advertisement = True
                self.window['advert'] += 1
            elif packet[4:5] == b'\x01':
                # Spec 5.1.2: response 1 carries the hub's own error records.
                self.window['errors'] += 1
                self.log(f'RX channel-0 error-list response: {packet[4:40].hex(" ")}')
            else:
                self.window['unexpected'] += 1
                self.log(f'RX unexpected channel-0 response: {packet[4:40].hex(" ")}')
        if channel == 1:
            self.window['exec'] += 1
        if channel == 1 and not continuation and packet[4:] == b'\x01' and length == 5:
            self.reset = True
        if channel != 2 or not self.transmitted:
            return
        if continuation:
            if not self.remaining or self.remaining != length - 4 or sequence != ((self.sequence + 1) & 255):
                self.control.clear()
                self.remaining = 0
                return
        else:
            self.control.clear()
        if len(self.control) + len(packet) - 4 > 1020:
            self.control.clear()
            self.remaining = 0
            return
        self.control.extend(packet[4:])
        self.remaining = length - len(packet)
        self.sequence = sequence
        if self.remaining:
            return
        # Only accept a complete cargo consisting of exact 16-byte F8 reports.
        payload = bytes(self.control)
        if not payload or len(payload) % 16 or any(payload[i] != 0xf8 for i in range(0, len(payload), 16)):
            return
        for offset in range(0, len(payload), 16):
            reset, major, minor, part, build, patch = struct.unpack_from('<BBBIIH', payload, offset + 1)
            if part in (10004095, 10004818, 10005028):
                self.expected_products = 5
            if len(self.products) < 5:
                self.products.append((reset, major, minor, part, build, patch))

    def pump(self):
        # Bounded even under a continuous stream or malformed peer.
        for _ in range(4):
            try:
                data = os.read(self.fd, 512)
            except BlockingIOError:
                return
            if not data:
                return
            for byte in data:
                frame = self.decoder.feed(byte)
                if frame is not None:
                    self.process(frame)

    def wait(self, condition, deadline):
        while not condition():
            if time.monotonic() >= deadline:
                return False
            ready, _, _ = select.select([self.fd], [], [], min(0.005, max(0, deadline-time.monotonic())))
            if ready:
                self.pump()
        return True

    def send(self, wire, deadline):
        start = time.monotonic()
        for byte in wire:
            while True:
                if time.monotonic() >= deadline:
                    raise TimeoutError('TX deadline; partial transmission possible; externally reset before another run')
                queued = array.array('i', [0])
                fcntl.ioctl(self.fd, termios.TIOCOUTQ, queued, True)
                if queued[0] == 0 and time.monotonic() >= self.next_tx:
                    try:
                        if os.write(self.fd, bytes([byte])) == 1:
                            self.next_tx = time.monotonic() + self.gap
                            break
                    except BlockingIOError:
                        pass
                self.pump()
                time.sleep(0.0001)
            self.pump()
        # Do not call unbounded tcdrain(). Responses are received while waiting
        # below; this timestamp describes submissions, not physical bit timing.
        print(f'TX submitted bytes={len(wire)} elapsed_us={int((time.monotonic()-start)*1e6)} '
              f'wire={wire.hex(" ")} (not a sensor ACK)', flush=True)


def battery(probe, args):
    """Bounded read-only command battery; no flash/calibration/tare/reinitialize.

    Every attempt uses one host write with at least the configured inter-byte
    gap; frames are never sent as one burst because that would violate the
    documented >=100 us host-to-hub byte spacing.
    """
    attempts = [
        # channel 0 command 1: the hub reports its own error list (diagnostic)
        ('ch0-error-list', bytes([5, 0, 0, 0, 0x01]), 'errors'),
        # channel 0 command 0: ask the hub to repeat its advertisement
        ('ch0-get-advertisement', bytes([5, 0, 0, 0, 0x00]), 'advert'),
        # Executable 'on' so configured sensors run after a wake period
        ('ch1-exec-on', bytes([5, 0, 1, 0, 0x02]), 'exec'),
        # The target command, varying only the SHTP sequence number
        ('ch2-prodid-seq0', bytes([6, 0, 2, 0, 0xF9, 0x00]), 'prodid'),
        ('ch2-prodid-seq1', bytes([6, 0, 2, 1, 0xF9, 0x00]), 'prodid'),
        ('ch2-prodid-seq2', bytes([6, 0, 2, 2, 0xF9, 0x00]), 'prodid'),
        # Last resort: the hub restarts and must re-advertise if writes work
        ('ch1-exec-reset', bytes([5, 0, 1, 0, 0x01]), 'advert'),
        ('ch2-prodid-after-reset', bytes([6, 0, 2, 3, 0xF9, 0x00]), 'prodid'),
    ]
    results = []
    for name, packet, expect in attempts:
        if len(probe.products) >= probe.expected_products:
            break
        probe.open_window()
        before = len(probe.products)
        deadline = time.monotonic() + args.reply_timeout
        probe.send(encode(1, packet), deadline)
        if not probe.wait(lambda: len(probe.products) >= probe.expected_products, deadline):
            probe.pump()
        probe.window['products'] = len(probe.products) - before
        verdict = 'answered' if probe.window['products'] else f"rx={probe.window['frames']}"
        print(f"ATTEMPT {name}: {' '.join(f'{k}={v}' for k, v in probe.window.items())} "
              f'expect={expect} -> {verdict}', flush=True)
        results.append((name, probe.window['frames'], probe.window['products']))
    return results


def observe(probe, seconds):
    """Drain the port for a fixed window without transmitting anything."""
    probe.open_window()
    probe.wait(lambda: False, time.monotonic() + seconds)
    return list(probe.signatures)


def count_kind(signatures, kind):
    return sum(1 for s in signatures if s.startswith(kind + ':'))


def control(probe, args):
    """Differential test: does any host frame produce MORE traffic than silence does?

    A silent window of the same length precedes every write, so a hub that
    autonomously re-sends its advertisement or buffer status can never be
    mistaken for a response: only an increase attributable to the write counts.
    """
    signatures = observe(probe, args.idle_seconds)
    baseline = set(signatures)
    print(f'BASELINE silent={args.idle_seconds}s: frames={len(signatures)} '
          f'distinct={probe.distinct_signatures()}', flush=True)
    if not baseline:
        print('BASELINE produced no frames; nothing is being transmitted unprompted, '
              'so any later frame is attributable to our write.', flush=True)

    phases = (
        # (label, uart protocol id, shtp packet, signature kind, arm with a fresh BSN?)
        ('bsq', 0, b'', 'bsn', False),
        ('ch0-get-advertisement', 1, bytes([5, 0, 0, 0, 0x00]), 'shtp', False),
        ('ch2-prodid-seq0', 1, bytes([6, 0, 2, 0, 0xF9, 0x00]), 'shtp', False),
        # Datasheet §1.2.3/SHTP §4.5: a hub in low-power mode may ignore an
        # entire write. Arming with a fresh BSN first is the documented way to
        # write, so test that ordering separately from a bare write.
        ('ch2-prodid-armed-by-bsn', 1, bytes([6, 0, 2, 0, 0xF9, 0x00]), 'shtp', True),
    )
    gains = {}
    for name, protocol, packet, kind, pre_bsq in phases:
        for attempt in range(1, args.write_count + 1):
            silent = observe(probe, args.reply_timeout)
            probe.open_window()
            if pre_bsq:
                # Both transmissions land inside the measured window; the BSN
                # they produce is a 'bsn' signature, so it cannot inflate the
                # 'shtp' gain we are judging this phase on.
                probe.send(encode(0, b''), time.monotonic() + args.reply_timeout / 4)
                probe.wait_idle_gap(5)
            probe.send(encode(protocol, packet), time.monotonic() + args.reply_timeout)
            probe.wait(lambda: False, time.monotonic() + args.reply_timeout)
            after = list(probe.signatures)
            gain = count_kind(after, kind) - count_kind(silent, kind)
            gains[f'{name}#{attempt}'] = gain
            novel = [s for s in after if s not in baseline]
            print(f'WRITE {name}#{attempt}: silent_window={len(silent)} '
                  f'after_write={len(after)} gain_vs_silence={gain} '
                  f'novel_vs_baseline={len(novel)} novel={probe.distinct_signatures()}',
                  flush=True)
            if len(probe.products) >= probe.expected_products:
                print('product-ID completed; stopping the write phase early', flush=True)
                armed = any(g > 0 for key, g in gains.items() if not key.startswith('bsq'))
                return gains, bool(baseline), True, armed
            probe.wait_idle_gap(args.write_gap_ms)
    protocol0 = any(g > 0 for key, g in gains.items() if key.startswith('bsq'))
    protocol1 = any(g > 0 for key, g in gains.items() if not key.startswith('bsq'))
    return gains, bool(baseline), protocol0, protocol1


def run(args):
    fd = os.open(args.tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
    original = None
    exclusive = False
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        original = termios.tcgetattr(fd)
        settings = termios.tcgetattr(fd)
        settings[0] = settings[1] = settings[3] = 0
        settings[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
        settings[4] = settings[5] = termios.B3000000
        settings[6][termios.VMIN] = settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        actual = termios.tcgetattr(fd)
        mask = termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS
        if actual[:2] != [0, 0] or actual[3] != 0 or actual[4:6] != [termios.B3000000]*2 or actual[2] & mask != termios.CS8:
            raise RuntimeError('Raw 3-Mbaud 8N1 readback failed')
        termios.tcflush(fd, termios.TCIOFLUSH)
        probe = Probe(fd, args.tx_gap_us)
        print(f'INDEPENDENT UART PROBE: mode={args.mode}, probe={args.probe}, '
              f'3000000 8N1, gap={args.tx_gap_us} us (host-side spacing, not a physical measurement)', flush=True)
        print('UART open: externally reset the IMU now. No Enter needed. RST must not be driven by Jetson.', flush=True)
        if not probe.wait(lambda: probe.advertisement and probe.reset, time.monotonic()+args.startup_timeout):
            raise TimeoutError('Startup incomplete: need a complete channel-0 advertisement AND EXEC reset; no command sent')
        if args.probe == 'control':
            probe.transmitted = True
            gains, had_baseline, protocol0, protocol1 = control(probe, args)
            print(f'Result: product_entries={len(probe.products)}/{probe.expected_products}, '
                  f'unprompted_traffic={had_baseline}, '
                  f'protocol0_reply={protocol0}, protocol1_reply={protocol1}, '
                  f'gains={gains}')
            if len(probe.products) >= probe.expected_products:
                print('PASS: complete product-ID response decoded beyond what silence produces.')
                return 0
            if protocol1:
                print('PARTIAL: at least one protocol-1 host frame produced traffic that '
                      'silence did not, so host writes do reach the hub; the product-ID '
                      'request itself was not answered.')
                return 2
            if protocol0:
                print('FAIL: the hub answers our protocol-0 buffer query, so host-to-hub '
                      'reception works, but it has never answered a protocol-1 SHTP write, '
                      'even one armed by a fresh BSN. That isolates the failure to SHTP '
                      'frame handling on this firmware, not to cabling, baud or the SDK.',
                      file=sys.stderr)
                return 3
            if had_baseline:
                print('FAIL: every frame this session was traffic the hub produces on its '
                      'own; no host frame of either protocol changed the traffic. '
                      'Host-to-hub writes are not being accepted, so further SDK/pacing '
                      'changes cannot fix it.', file=sys.stderr)
            else:
                print('FAIL: silence produced nothing and no host frame of either protocol '
                      'produced any traffic, so the hub has not responded to host writes '
                      'at all.', file=sys.stderr)
            return 1
        if args.probe == 'battery':
            probe.transmitted = True
            if args.mode == 'bsq':
                probe.credit = 0
                probe.send(encode(0, b''), time.monotonic() + 2)
                if not probe.wait(lambda: probe.credit >= 6, time.monotonic() + args.reply_timeout):
                    raise TimeoutError('No sufficiently large BSN; battery not started')
            results = battery(probe, args)
            for index, (reset, major, minor, part, build, patch) in enumerate(probe.products):
                print(f'PRODUCT[{index}]: part={part} firmware={major}.{minor}.{patch} '
                      f'build={build} reset_cause={reset}')
            rx_total = sum(frames for _, frames, _ in results)
            print(f'Result: product_entries={len(probe.products)}/{probe.expected_products}, '
                  f'attempts={len(results)}, post-TX RX frames={rx_total}, '
                  f'envelope_errors={probe.decoder.errors}')
            if len(probe.products) >= probe.expected_products:
                print('PASS: complete product-ID response decoded. This does not prove streaming or physical byte timing.')
                return 0
            print('FAIL: no complete product-ID response; see ATTEMPT lines for the narrowest failing path.',
                  file=sys.stderr)
            return 1
        if args.mode == 'bsq':
            # Diagnostic comparison only: one query, no firmware expiry assumed.
            probe.credit = 0
            probe.send(encode(0, b''), time.monotonic()+2)
            if not probe.wait(lambda: probe.credit >= 6, time.monotonic()+args.reply_timeout):
                raise TimeoutError('No sufficiently large BSN; no product-ID command sent')
        else:
            print('WARNING: direct diagnostic omits BSQ/BSN permission; not a production flow-control policy', flush=True)
        probe.transmitted = True
        # Exactly one read-only command, channel 2 sequence 0, no auto-retries.
        probe.send(encode(1, bytes.fromhex('06 00 02 00 f9 00')), time.monotonic()+2)
        complete = probe.wait(lambda: len(probe.products) >= probe.expected_products,
                              time.monotonic()+args.reply_timeout)
        for index, (reset, major, minor, part, build, patch) in enumerate(probe.products):
            print(f'PRODUCT[{index}]: part={part} firmware={major}.{minor}.{patch} build={build} reset_cause={reset}')
        print(f'Result: product_entries={len(probe.products)}/{probe.expected_products}, '
              f'RX frames={probe.frames}, envelope_errors={probe.decoder.errors}')
        if complete:
            print('PASS: complete product-ID response decoded. This does not prove streaming or physical byte timing.')
            return 0
        print('FAIL: no complete product-ID response; no sensor configuration was sent.', file=sys.stderr)
        return 1
    finally:
        try:
            if original is not None:
                termios.tcsetattr(fd, termios.TCSANOW, original)
        finally:
            try:
                if exclusive:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
            finally:
                os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tty', required=True)
    parser.add_argument('--mode', choices=('direct', 'bsq'), default='direct')
    parser.add_argument('--probe', choices=('prodid', 'battery', 'control'), default='prodid',
                        help='battery tries bounded read-only commands, varying SHTP sequence, '
                             'the channel-0 error list and the executable on/reset commands; '
                             'control establishes a silent baseline first so repeated '
                             'unsolicited frames cannot be mistaken for replies')
    parser.add_argument('--tx-gap-us', type=int, default=1000)
    parser.add_argument('--startup-timeout', type=float, default=30)
    parser.add_argument('--reply-timeout', type=float, default=2)
    parser.add_argument('--idle-seconds', type=float, default=6.0)
    parser.add_argument('--write-count', type=int, default=3)
    parser.add_argument('--write-gap-ms', type=int, default=250)
    args = parser.parse_args()
    if not 100 <= args.tx_gap_us <= 10000:
        parser.error('--tx-gap-us must be 100..10000')
    if not 0 < args.startup_timeout <= 60 or not 0 < args.reply_timeout <= 10:
        parser.error('startup timeout must be >0..60 s; reply timeout >0..10 s')
    if args.probe == 'battery' and args.reply_timeout < 0.5:
        parser.error('--probe battery needs --reply-timeout >= 0.5')
    if args.probe == 'control' and not 1.0 <= args.idle_seconds <= 30:
        parser.error('--probe control needs --idle-seconds 1..30')
    if not 1 <= args.write_count <= 10 or not 0 <= args.write_gap_ms <= 5000:
        parser.error('--write-count must be 1..10 and --write-gap-ms 0..5000')
    try:
        return run(args)
    except (OSError, RuntimeError, TimeoutError) as error:
        print(f'Probe failed: {error}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('Probe interrupted; externally reset before retrying', file=sys.stderr)
        return 130


if __name__ == '__main__':
    sys.exit(main())
