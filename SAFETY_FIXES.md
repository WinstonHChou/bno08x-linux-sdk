# Review remediation and remaining acceptance gates

This is a remediation record, not a production-readiness certification. The
original review blocked release; these changes address its reproducible
software defects. Hardware-dependent guarantees and the original multi-instance
requirement remain unresolved as described below. No independent second audit
of the remediation has been performed.

## Changes

| Area | Implementation and regression evidence |
|---|---|
| SPI heap overread / split tail transactions | Replaced speculative grow-and-copy with one fixed-window, two-segment ioctl; reject lengths before copying. `tests/transport_faults.cpp` checks bounded reads, segment/CS settings and oversized frames. |
| FRS destination overrun | Pass an actual capacity; build-directory CEVA patches independently validate offset/count/capacity and stop after terminal errors. Malicious FRS responses run under ASan/UBSan. |
| Untimed commands / zero-progress writes | Generated CEVA patches add a 1-second default operation deadline, finite write retries and a cancellation hook. Silent-hub and zero-progress transport regressions use external CTest deadlines. |
| Cross-object commands / nested CEVA operations | Every upstream entry point shares a process-wide mutex and checks the active session. User callbacks run outside CEVA frames; callback commands are rejected before modifying upstream operation state. |
| Callback teardown / leaked session | Worker retains shared implementation state; self-close/destruction is deferred, ordinary close joins. Teardown releases the lease, including partial-open failures. Regressions include worker/manual callback destruction, pump destruction, throwing callbacks and move assignment. |
| GPIO lifetime / partial failure | Serialized transport operations; staged RAII rollback; release line/request before chip; close replaced resources during moves. v1 failure injection and real-v2 build/link coverage. |
| Python registry/GIL/lifetimes | Invoke and destroy Python handlers outside registry locks; unique owner-scoped tokens; release GIL for close/context exit/owned deletion. Owner-retaining transport property; read-only product count and independently bounded indexing. Subprocess regressions cover hangs and ownership. |
| Reset / stale cache / metadata | Invalidate samples, identity and configured-report state on reset/close; protect cached identity; preserve scalar provenance; select the newest cached quaternion family. Reinitialize uses the upstream INITIALIZE acknowledgement rather than demanding a second unsolicited EXEC reset. |
| Orientation wire format / units | Corrected FRS 0x2D3E to four signed Q30 X,Y,Z,W words; injected-response regression verifies both write bytes and readback. Corrected acceleration documentation/example to m/s². |
| Static export / GPIO discovery | Embed CEVA object files, avoid unexported private build targets, install a matching libgpiod finder and link-check the selected header/library API. Clean downstream consumers cover installed shared/static packages. |
| Wheels / archives / install paths | Static SDK inside wheel; include Apache-2.0 text and CEVA notice; self-contained root/standalone-produced sdists; include native tests; prefix-relative native Python install/RPATH. |
| Deployment / documentation | Dedicated service user, exact-device udev examples, corrected instance syntax and CS/GPIO guidance; remove unsubstantiated production/performance claims. |

`cmake/PatchSh2.cmake` patches generated build-directory copies only. It preserves
upstream notices, identifies modified sources and fails closed on unsupported
patch layouts. A prebuilt unpatched system SH-2 binary cannot bypass these
checks. No global git configuration was changed.

## Local verification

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

## Remaining limitations — do not claim release acceptance

1. **SPI transaction semantics are not hardware-validated.** Spidev cannot adapt
   a later segment length after receiving an earlier header in one ioctl. The
   replacement uses a fixed `read_window_bytes` (1020 payload bytes by default).
   This removes the out-of-bounds copy and split-tail path but does **not** meet
   a strict dynamic-length/continuous-CS requirement. Excess clocks, HINTN
   readiness, write timing and transaction boundaries need a logic-analyzer
   acceptance test. A different kernel/controller transport may be necessary.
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
