# Review remediation and remaining acceptance gates

This is a remediation record, not a production-readiness certification. The
original review blocked release; these changes address its reproducible
software defects. Hardware-dependent guarantees and the original multi-instance
requirement remain unresolved as described below. No independent second audit
of the remediation has been performed.

## Changes

| Area | Implementation and regression evidence |
|---|---|
| SPI heap overread / split tail transactions | Bounded header-peek/repeated-packet receive is now default; fixed-window remains selectable. Validate repeated headers and lengths before copying, never append a payload-only tail across a new CS assertion. `tests/transport_faults.cpp` checks both paths, bounds and short transfers. |
| FRS destination overrun | Pass an actual capacity; build-directory CEVA patches independently validate offset/count/capacity and stop after terminal errors. Malicious FRS responses run under ASan/UBSan. |
| Untimed commands / zero-progress writes | Generated CEVA patches add a 1-second default operation deadline, finite write retries and a cancellation hook. Silent-hub and zero-progress transport regressions use external CTest deadlines. |
| Cross-object commands / nested CEVA operations | Every upstream entry point shares a process-wide mutex and checks the active session. User callbacks run outside CEVA frames; callback commands are rejected before modifying upstream operation state. |
| Callback teardown / leaked session | Worker retains shared implementation state; self-close/destruction is deferred, ordinary close joins. Teardown releases the lease, including partial-open failures. Regressions include worker/manual callback destruction, pump destruction, throwing callbacks and move assignment. |
| GPIO lifetime / partial failure | Serialized transport operations; staged RAII rollback; release line/request before chip; close replaced resources during moves. v1 failure injection and real-v2 build/link coverage. |
| Python registry/GIL/lifetimes | Invoke and destroy Python handlers outside registry locks; unique owner-scoped tokens; release GIL for close/context exit/owned deletion. Owner-retaining transport property; read-only product count and independently bounded indexing. Subprocess regressions cover hangs and ownership. |
| Startup transport / diagnostics | Preserve first callback exception until outside CEVA C frames; propagate poll/read/write errors and Python errno. Bounded raw-header logging; accept valid channel-0 advertisements; explicit NRST ownership, no implicit open pulse, real boot-readiness timeout and HINTN-gated writes. Native/Python error regressions and injected transport tests cover these paths. |
| Reset / stale cache / metadata | Invalidate samples, identity and configured-report state on reset/close; protect cached identity; preserve scalar provenance; select the newest cached quaternion family. Reinitialize uses the upstream INITIALIZE acknowledgement rather than demanding a second unsolicited EXEC reset. |
| Orientation wire format / units | Corrected FRS 0x2D3E to four signed Q30 X,Y,Z,W words; injected-response regression verifies both write bytes and readback. Corrected acceleration documentation/example to m/s². |
| Static export / GPIO discovery | Embed CEVA object files, avoid unexported private build targets, install a matching libgpiod finder and link-check the selected header/library API. Clean downstream consumers cover installed shared/static packages. |
| Wheels / archives / install paths | Static SDK inside wheel; include Apache-2.0 text and CEVA notice; self-contained root/standalone-produced sdists; include native tests; prefix-relative native Python install/RPATH. |
| Deployment / documentation | Dedicated service user, exact-device udev examples, corrected instance syntax and CS/GPIO guidance; remove unsubstantiated production/performance claims. |

`cmake/PatchSh2.cmake` patches generated build-directory copies only. It preserves
upstream notices, identifies modified sources and fails closed on unsupported
patch layouts. A prebuilt unpatched system SH-2 binary cannot bypass these
checks. No global git configuration was changed.

## Prior remediation verification

The following records the earlier safety-remediation verification. The SPI
bring-up follow-up and its separately rerun checks are recorded next.

Environment: aarch64 Linux, GCC, CMake 3.28.3, Python 3.12; system libgpiod 1.6.3.
libgpiod 2.2.1 was separately compiled from real upstream sources and explicitly
selected by header/library paths, not simulated by changing a version macro.

* Native unit executable: **79 passed**.
* v1 CTest: unit suite and injected transport-failure suite pass.
* ASan + UBSan + leak detection: both native CTest targets pass, including the
  patched CEVA C sources. This also caught and fixed a short-write-buffer bug in
  the mock emulator during remediation.
* Warnings-as-errors build: native SDK, examples, bindings and tests build; CTest
  and Python tests pass. GCC may still print its non-diagnostic serial-LTO note.
* Python: **35 passed**, including subprocess timeout regressions.
* Real libgpiod v2: native build/link, unit tests, install and downstream consumer
  pass. Physical GPIO requests/events are not exercised by that build test.
* Native installed static and shared package consumers pass; a custom-prefix
  native Python module imports from within that prefix.
* Root and `python/` entry points produce wheels. A wheel built from an extracted
  root sdist imports and passes the Python suite; the extracted archive also
  builds and runs native tests. Wheel inspection confirms CEVA notice and
  Apache-2.0 license inclusion.
* Mock example runs without SPI/GPIO hardware.

Commands are documented in `README.md`. Reusable downstream smoke-test sources
are in `tests/consumer/`. `.github/workflows/ci.yml` encodes native shared/static
and v1/v2 builds, sanitizer tests and artifact checks; hosted CI itself has not
been executed as part of this local session.

## SPI bring-up follow-up

Compared Pika Spark driver `618f399675b1` and its SH-2 fork `f64c44e47b3f`
against the official pinned v1.4.0 source. The fork changes `shtp_service()` to
request a header and packet separately; copying only its HAL would not reproduce
that behavior. Official SH-2 and the generated safety patches remain unchanged.
The new Linux HAL implements the BNO08x datasheet §1.3.1 header-peek/repeat
mechanism internally and hands the official parser a complete repeated packet.

Additional fixes discovered during implementation: the shared decoder previously
rejected valid channel 0, and Python's system-error translator constructed a
message-only OSError without an inspectable `.errno`. Both have regressions.

Rerun follow-up verification:

* **85 native unit tests**, plus the expanded v1 injected-transport target.
* **38 Python tests**, including preserved startup/service/command errors and
  read-mode/reset/readiness option round trips.
* ASan + UBSan + leak detection: both native CTest targets pass.
* Real libgpiod 2.2.1 build/link and native unit suite pass; not physical GPIO.
* Warnings-as-errors SDK/examples/bindings/tests build; native CTest and all
  38 Python tests pass. The Python mock example also runs successfully.

`LinuxSpiHal::open()` no longer pulses reset. The default Bno085 startup reset
owns the pulse. `control_reset=false` never requests NRST; external-reset callers
must disable both startup hardware reset and recovery reset. The C++ example
provides `--external-reset` and `--fixed-window` comparison options.

Target logs subsequently showed invalid/inconsistent repeated headers in
HeaderPeek and mostly all-ones or inconsistent headers in FixedWindow; neither
established a valid EXEC reset notification. As the next isolated comparison,
both receive modes now supply explicit zero-filled TX buffers with separate RX
storage. CS boundaries, transfer lengths and speeds remain unchanged. Injected
transport tests verify every TX byte is zero across the entire read. Null TX is specified by Linux to clock zeros, so this change tests a
controller-path difference; it is not a confirmed protocol fix or hardware cure.

The explicit-TX target run and subsequent external-reset run also failed to
produce a reset-complete notification. Therefore neither null TX nor the Jetson
NRST output alone explains all observed failures. As a further controller-path
comparison, FixedWindow now uses one contiguous full-duplex transfer for the
whole window instead of separate header and payload segments in one message.
The `fixed-window/one-transfer` trace identifies this build. Injected tests reject
two-segment ioctls and verify minimum/maximum windows, channel-0 traffic, short
transfers, caller capacity and zero-filled TX. This comparison retains the same
fixed byte count and validation; it remains hardware-unvalidated.

Following hardware validation of I²C-SHTP on the same Jetson Orin Nano Dev Kit +
Adafruit BNO085 setup, four SPI transport improvements were added to
`LinuxSpiHal` and verified with unit, fault-injection, Python, and libgpiod-v2
syntax checks: (1) `reset_release_wait_ms` now defaults to `0 ms` with a
bounded stale-LOW `HINTN` clearing guard (`min(200 ms, boot_wait_timeout)`),
(2) `HeaderPeek` stages SHTP continuation transfers (`continuation=1`, `seq+1`,
same length) after delivering the 4-byte peek header so CEVA sees exact sequence
continuity, (3) `write()` performs full-duplex RX capture into the staged buffer
rather than discarding simultaneous MISO frames, and (4) optional `PS0/WAKE`
GPIO ownership (`wake_line_offset`, disabled by default at `-1`) was added along
with `cpp_basic_imu --identify-only`, `--wake`, `--reset-wait-ms`, and
`--read-window`.

Target testing at 200 kHz on Jetson Orin Nano (`/dev/spidev0.0`, `HINTN=105`,
`NRST=106`) with the Adafruit BNO085 breakout (PS0/PS1 bridged) isolated the
remaining SPI failure to a **hardware-level electrical incompatibility**:
`NRST` and `HINTN` booted normally and the hub clocked out four startup
transfers before going idle, but received SPI headers were stuck at `ff ff ff ff`
(`HeaderPeek`) or mostly zeros (`00 00 00 10`, `20 00 10 11`, `00 00 01 fc`,
`00 00 80 00` in `FixedWindow`). Inspection of the Adafruit BNO085 schematic
confirms `SCL` (`SCK`) and `SDA` (`MISO`) pass through `Q2` (BSS138 open-drain
MOSFET level shifters) with `10 kΩ` pull-ups (`R3`/`R4`), which violates the
Jetson Orin Nano 40-pin header's TI `TXB0108` requirement (> 50 kΩ pull-ups,
≥ 2 mA push-pull input drive against its ~4 kΩ internal latch; passive `10 kΩ`
pull-up yields ~0.94 V HIGH on `MISO` once latched LOW, and `SCK` LOW divides
against `5 kΩ` to ~1.47 V). Direct SPI between a Jetson Orin Nano 40-pin header
and an Adafruit BNO085 breakout requires an intermediate 3.3 V unidirectional
push-pull buffer (e.g., `74LVC125A`/`74AHC125`/`TXU0304`), a non-BSS138 3.3 V
breakout, a direct-GPIO host such as Raspberry Pi, or using the validated
I²C-SHTP path on `/dev/i2c-7` (which does not use TXB0108).

## Standard UART-SHTP foundation

Added a separate raw-tty `LinuxUartHal` and bounded UART envelope codec without
changing the current SPI implementation. The initial UART backend is external-
reset only, uses 3-Mbaud 8N1, requests fresh BSQ/BSN permission for each write,
learns token lifetime from SHTP GUID 0/tag 0x81, and applies bounded host-side
byte pacing. Partial transmissions require reopen plus external reset. It does
not implement UART-RVC, GPIO/HINTN timestamps, or automatic reset on open.

Native PTY regressions cover framing/escaping/resynchronization, malformed and
oversized input, tty lifecycle/move cleanup, bounded queues, insufficient/
expired/missing grants, single-use permissions, partial-write recovery, and real
CEVA startup/product IDs with a fragmented advertisement. Python PTY tests cover
raw settings, explicit reset policy and real CEVA report decoding. Physical baud,
byte spacing (especially through USB bridges), BNO085 BSN behavior and target
startup/throughput remain acceptance work. See `docs/UART_SHTP.md`.

Local verification for this addition passed: 100 native unit cases plus the
existing injected SPI transport-fault target, 41 Python tests in both the build
tree and an installed wheel, warnings-as-errors builds, ASan/UBSan with leak
detection, real libgpiod-v2 build/tests, and installed shared/static downstream
consumers including the new UART header. Wheel/sdist checks cover the new UART
sources/docs and exclude bytecode caches and local session HTML exports. None
of these results establishes physical UART or SPI operation.

The first target UART run subsequently received 276-byte channel-0 frames and
passed EXEC startup, but did not recognize the advertised UART timeout and could
not enable reports. Headers alone do not distinguish absent firmware metadata
from a parser mismatch. Added verbose, capped hex dumps of the first two complete
channel-0 cargos and replaced the misleading "open tty before external reset"
write-time hint with an unknown-BSN-validity diagnostic. No fallback lifetime or
write bypass was added; SPI remains unchanged. Follow-up verification passed
102 native unit cases, the injected SPI transport target, 41 build-tree Python
tests, and ASan/UBSan/leak checks. Diagnostic tests use synthetic missing-timeout
cargos, not a claimed replay of the still-uncaptured target advertisement.

The next target log contained EXEC/SH-2 startup and repeated BSNs with capacity
256, but no decoded channel-0 frame. This is strong evidence for the UART query/
response path, not evidence that an uncaptured advertisement lacks tag 0x81.
Added `cpp_uart_imu --capture-startup`: continuous passive RX without stdin,
CEVA commands or BSQs. This removes the Enter-prompt delay as a capture variable;
it does not establish why the advertisement was missed. Identical BSN log lines
now coalesce without discarding any grants, and timeout errors distinguish an
unreceived advertisement from unrecognized metadata. No guessed TTL was added.
Verification passed 103 native unit cases, the SPI fault target, a new optional
stdlib-only PTY CLI test (with/without an advertisement, closed stdin and zero
host writes), 41 build-tree Python tests, and native ASan/UBSan/leak checks.

The subsequent passive target capture supplied a complete, well-formed 272-byte
advertisement. SHTP GUID 0 has no UART-timeout tag; the `81 64` entry belongs to
sensorhub GUID 2 and encodes 100 bytes of report lengths, not milliseconds. The
exact cargo is now a regression fixture at
`tests/fixtures/uart_advert_no_timeout.hex`. Product identity remains unknown.

Added explicit `allow_missing_bsn_timeout=false` / CLI
`--allow-missing-bsn-timeout` compatibility policy. Default behavior stays
strict. The opt-in requires valid SHTP metadata with an actually absent timeout,
a fresh sufficiently large BSN per write, and immediate first-byte submission
(no waiting on a grant; otherwise requery). Known expiry still takes precedence;
missing/malformed advertisements, zero/wrong-sized timeout tags, absent/short/
stale grants, and expired known lifetimes do not qualify. No timeout value was
invented. This cannot verify unknown firmware expiry or bound scheduling/driver
latency; it is an experimental, explicitly requested compatibility trade-off.
The normal UART example now receives immediately with a 30-second reset wait
and no Enter pause. SPI source and default startup gate remain unchanged.

Regression replay covers strict refusal and opt-in real-CEVA product IDs,
configuration and quaternion decoding using the captured advertisement with
simulated device replies. A CLI PTY test also exercises the no-Enter opt-in path;
these do not establish physical target streaming or the actual product ID.
Verification passed 106 native unit cases, CLI and injected SPI CTest targets,
41 Python tests in the build tree and a newly installed wheel, ASan/UBSan/leak
checks, and wheel/sdist fixture/license/cache checks. A libgpiod-v2 build and
CLI/unit run also passed during this change. Target compatibility-mode streaming
still requires the next hardware run.

That next compatibility-mode target run passed startup and received BSN=256,
but getProductIds timed out and no samples were printed. This does not establish
SH-2 command acceptance. Added capped post-transmit wire-byte/host-elapsed logs
(no pre-transmit logging delay from these new diagnostics), and a final example
summary with nonzero exit on zero decoded rotation-vector samples. The existing
optional-ID behavior had allowed an apparently successful silent exit. A CLI
regression now simulates exactly the control-plane-only condition (BSNs answered,
SH-2 commands ignored) and checks the nonzero result, summary and product-ID wire
bytes; the positive simulated-stream case remains covered. No baud, pacing,
reset, flow-control or SPI change was made for this diagnostic step.

A subsequent single-command direct probe again received all three startup frames
(channel-0 advertisement, channel-2 command response, EXEC reset), transmitted
the correct product-ID envelope, and got zero replies. That narrowed the failure
to protocol-1 host writes: protocol-0 BSQ frames had previously produced BSN
replies, so the two-wire UART link is not obviously dead. Added `--probe battery`
to the independent probe: after the same startup gate it issues a bounded,
read-only sequence (channel-0 error list, channel-0 advertisement re-request,
executable on, product-ID at sequence 0/1/2, executable reset, then product-ID
again) and prints one `ATTEMPT` line per command so the first divergence is
observable instead of inferring it from one timeout. No flash, calibration, tare
or `SH2_CMD_INITIALIZE` command is issued. PTY coverage now includes hub policies
for eager, deaf, no-BSN, advertisement-only, error-list, sequence-dependent and
reset-before-answer behavior, plus startup gating and tty restoration; 25.7 s of
cases run inside a 90 s CTest limit. CEVA's driver writes channel 1 only for
reset, so executable-on is tested as a possible prerequisite rather than asserted
as one.

Target follow-up: correct product-ID and rotation-vector bytes were submitted,
but there were no responses or events. Unloaded paced 3-Mbaud UART loopback
passed. Increasing host pacing to 1 ms did not fix the ID timeout and the next
grant negotiation timed out. No physical gap or firmware acceptance is proven.
Added an isolated standard-library `examples/uart_product_id_probe.py` to compare
one direct product-ID write (no BSQ) against an optional single-BSQ run. Both
require external startup, have bounded I/O, restore tty state and never enable
sensors or write flash. This deliberately omits grant permission in direct mode,
matching that aspect of Adafruit's reference approach; it does not weaken normal
HAL behavior or establish a target fix. PTYs exercise direct/BSQ success, ignored
commands, missing startup/grant, malformed replies, and termios restoration.
106 native unit cases plus CLI/capture/probe/SPI CTest targets passed locally.

## Remaining limitations — do not claim release acceptance

1. **SPI transaction semantics are not hardware-validated.** HeaderPeek follows
   the documented two-transaction partial-read mechanism, with bounded repeated
   header validation and continuation staging. FixedWindow retains 1020 payload
   clocks by default. Neither mode meets a strict dynamic-length/continuous-CS
   requirement. Optional `PS0/WAKE` GPIO control (`wake_line_offset`) is now
   supported; without it, writes fail on a bounded readiness timeout if the hub
   is idle (`HINTN=1`). Direct Jetson Orin Nano 40-pin SPI (`TXB0108`) to an
   Adafruit BNO085 breakout (`BSS138` + `10 kΩ` pull-ups on `SCK`/`MISO`) is
   electrically incompatible without a unidirectional push-pull buffer; physical
   SPI acceptance still needs a compatible electrical setup (buffered Jetson SPI,
   non-BSS138 3.3 V breakout, or Raspberry Pi).
2. **One open sensor per process.** Upstream remains global/single-instance.
   Registry/serialization is a safety boundary, not simultaneous multi-sensor
   support. Separate processes are the supported workaround.
3. **No measured 1 kHz guarantee.** Throughput, CPU consumption, missed reports,
   report ordering under bursts and maximum latency must be measured on target.
4. **Protocol deadlines cannot interrupt arbitrary external blocking.** A stuck
   kernel ioctl, custom HAL or user callback can prevent shutdown. Custom HALs
   must provide a progressing monotonic clock and bounded I/O. Public C++ object
   destruction/moves must be synchronized with other threads' method calls.
5. **Physical persistence/calibration remains unverified.** Orientation encoding
   now follows the SH-2 Reference Manual v1.2 section 4.3.4/Figure 7, but flash
   persistence, axis direction, tare/DCD quality and reset recovery need real
   devices and power-cycle tests.
6. **Euler default differs from the original CEVA-backed-default requirement.**
   Aerospace ZYX remains the default; explicit CEVA-preserving helpers exist.
7. Jetson pinmux/offsets, voltage/pull-ups/reset timing, Raspberry Pi chip mapping,
   service-manager behavior and actual board/kernel combinations are acceptance
   work, not established by these host-only tests. systemd-analyze was unavailable
   locally; the revised unit has not been executed by a service manager here.

The existing staged Python bytecode artifact was left untouched to preserve the
pre-existing index state; caches are now ignored and excluded from distributions.
The upstream notice is preserved verbatim, including its original whitespace.
