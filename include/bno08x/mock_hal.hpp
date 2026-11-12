/*
 * bno08x/mock_hal.hpp - Deterministic, hardware-free transport used by the
 * unit tests, by CI on machines without a BNO08x, and by applications that
 * want to exercise their own control loops before the hardware is available.
 *
 * MockHal implements the same contract as the CEVA sh2_Hal_t callbacks:
 *   - read()   returns exactly one complete SHTP transfer, or 0 when none is
 *              pending;
 *   - write()  captures the byte stream the CEVA layer produced so tests can
 *              assert on the commands that were sent;
 *   - poll()   releases the queued IRQ edges, which lets the batching logic of
 *              Bno085 be tested for burst draining as well.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_MOCK_HAL_HPP
#define BNO08X_MOCK_HAL_HPP

#include <bno08x/export.hpp>
#include <bno08x/hal_interface.hpp>
#include <bno08x/types.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace bno08x {

/**
 * @brief Byte-exact SH-2 transport simulator.
 *
 * Thread-safe: all state is guarded by an internal mutex, matching the
 * concurrency profile of the real Linux HAL.
 */
class BNO08X_API MockHal final : public HalInterface {
 public:
  /// @brief Firmware identity the emulated hub reports.
  struct BNO08X_API HubIdentity {
    std::uint8_t reset_cause{0};
    std::uint8_t sw_version_major{2};
    std::uint8_t sw_version_minor{0};
    std::uint32_t part_number{10007124u};
    std::uint32_t build_number{0x01020304u};
    std::uint16_t sw_version_patch{17};
    /// Number of product-id records the hub reports (the driver expects 4 for
    /// BNO08x-class parts and 5 for FSP200).
    std::uint8_t entries{4};
  };

  struct BNO08X_API Config {
    /// Start in the open state without an explicit open() call.
    bool auto_open{true};
    /// Simulated per-transfer latency applied inside read().
    std::chrono::microseconds transfer_latency{0};
    /// Microseconds the mock clock advances on every getTimeUs() call.
    std::uint32_t clock_step_us{100};
    /// Fail the next write() with this status once set (one-shot).
    int inject_write_status{status::kOk};
    /// Fail the next read() with this exception instead of returning data.
    bool inject_read_exception{false};
    /// Queue the hub's boot advertisement (EXEC-channel reset-complete) from
    /// open() and reset(), so the CEVA driver considers the hub alive exactly
    /// as real silicon does.  Set false to simulate a hub that never
    /// advertises - which is what a mis-wired or dead part looks like.
    bool advertises{true};
    /// Byte the hub sends on the EXEC channel to signal reset complete.
    std::uint8_t advert_byte{1};
    /// @brief Answer CEVA control-channel requests like a real hub.
    ///
    /// Without this the mock only ever delivers traffic a test queues, which
    /// means every CEVA operation that waits for a response - and the upstream
    /// opProcess loop has no completion timeout for most of them - would block
    /// forever.  With it, the mock acknowledges configuration commands,
    /// replays product ids, reports calibration and counter results, and
    /// answers flash-record requests with a hub error so the call fails fast
    /// instead of hanging.  Set false to observe raw, unanswered commands.
    bool emulates_hub{true};
    /// Values the emulated hub reports from sh2_getProdIds().
    HubIdentity identity{};
  };

  MockHal();
  explicit MockHal(Config config);
  ~MockHal() override;

  MockHal(const MockHal&) = delete;
  MockHal& operator=(const MockHal&) = delete;

  // ---- HalInterface -------------------------------------------------------
  void open() override;
  void close() noexcept override;
  bool isOpen() const noexcept override;
  int read(std::uint8_t* buffer, unsigned len, std::uint32_t& timestamp_us) override;
  int write(const std::uint8_t* data, unsigned len) override;
  std::uint32_t getTimeUs() const noexcept override;
  void reset() override;
  PollResult poll(std::chrono::milliseconds timeout, unsigned max_messages) override;
  bool dataReady() const noexcept override;
  const char* name() const noexcept override { return "mock"; }
  std::string describe() const override;

  // ---- test control -------------------------------------------------------

  /// Queue one hub payload; the 4-byte SHTP header and, when needed, the
  /// continuation fragments are generated for you.
  void pushPayload(const std::vector<std::uint8_t>& payload, std::uint8_t channel = 1);

  /// Queue one raw, byte-exact transfer (header included).  Use this to test
  /// malformed framing.
  void pushTransfer(const std::vector<std::uint8_t>& raw_transfer);

  /// Number of transfers still queued.
  std::size_t pendingTransfers() const;

  /// Transfers delivered to the caller of read() since the last reset.
  std::vector<std::vector<std::uint8_t>> deliveredTransfers() const;

  /// Every transfer written by the CEVA layer, oldest first.
  std::vector<std::vector<std::uint8_t>> writtenTransfers() const;

  /// Most recent write, or an empty vector when nothing was written.
  std::vector<std::uint8_t> lastWrite() const;

  /// Drop queued transfers and/or the write log.
  void clearQueuedTransfers() noexcept;
  void clearWrites() noexcept;

  /// Queue the EXEC-channel reset-complete advertisement on the hub's behalf.
  /// Called automatically from open() and reset() when Config::advertises is
  /// set; call it manually to re-advertise after a mid-session reset.
  void queueAdvert();

  /// True when the hub has ever advertised, i.e. when a CEVA command is safe.
  bool hasAdvertised() const noexcept;

  /// Enable/disable the control-channel emulator at runtime.
  void setHubEmulation(bool enabled) noexcept;

  /// What the emulated hub recorded from the last configuration commands, so a
  /// test can assert that a tare or a calibration mask actually reached it.
  struct BNO08X_API HubState {
    std::uint32_t tares{0};          ///< count of accepted SH2_CMD_TARE commands
    std::uint32_t dcd_saves{0};      ///< count of accepted DCD / DCD_SAVE commands
    std::uint8_t tare_axes{0};       ///< axes mask of the last tare
    std::uint8_t tare_basis{0};      ///< basis of the last tare
    bool cal_accel{false};
    bool cal_gyro{false};
    bool cal_mag{false};
  };

  HubState hubState() const noexcept;

  /// Configuration the emulated hub last accepted for a sensor, keyed by SH-2
  /// sensor id (see sh2_SensorId_t).  Empty when nothing was configured.
  std::vector<std::uint8_t> hubSensorConfig(std::uint8_t sensor_id) const;

  /// Pretend the hub asserted HINTN @p events more times.
  void raiseIrq(unsigned events = 1) noexcept;

  /// Override the value reported by dataReady().
  void setDataReady(bool ready) noexcept;

  /// Configure the outcome of the next write(): 0 accepts, negative fails.
  void setNextWriteStatus(int status) noexcept;

  /// Make the next read() throw std::system_error (bus error simulation).
  void setNextReadThrows(bool throw_read) noexcept;

  /// Make reset() record a reset and re-assert HINTN, as a real hub does.
  std::uint32_t resetCount() const noexcept;

  /// Directly set the mock microsecond clock.
  void setClock(std::uint32_t us) noexcept;

  /// Snapshot of the mock's internal counters.
  Statistics statistics() const;
  void resetStatistics() noexcept;

 private:
  static constexpr std::uint8_t kExecChannel = 1u;

  struct QueuedTransfer {
    std::vector<std::uint8_t> bytes;
    std::uint32_t timestamp_us{0};
  };

  mutable std::mutex mutex_;
  Config config_;
  bool opened_{false};
  bool data_ready_{false};
  mutable std::uint32_t clock_us_{0};
  std::uint32_t resets_{0};
  unsigned pending_irq_{0};
  int next_write_status_{status::kOk};
  bool next_read_throws_{false};
  void queueAdvertLocked();  ///< Caller must hold mutex_.
  /// Answer one control-channel report written by the CEVA layer.
  void emulateControlWriteLocked(const std::uint8_t* payload, std::size_t len);
  /// Queue a hub->host payload on the control channel.
  void queueControlResponseLocked(std::vector<std::uint8_t> payload);

  std::deque<QueuedTransfer> queue_;
  /// Per-channel SHTP transmit sequence, so the driver's rxAssemble() does not
  /// flag every mock transfer as out of order.
  std::array<std::uint8_t, 8> next_out_seq_{};
  bool advertised_{false};
  bool hub_emulation_enabled_{true};
  std::map<std::uint8_t, std::vector<std::uint8_t>> sensor_configs_;

  // ---- emulated hub state (only touched while the emulator answers writes) --
  std::uint32_t counts_offered_{1234u};
  std::uint32_t counts_accepted_{1230u};
  std::uint32_t counts_on_{1230u};
  std::uint32_t counts_attempted_{1228u};
  std::uint8_t osc_type_{0};
  std::uint32_t dcd_saves_{0};
  std::uint32_t tares_{0};
  std::uint8_t tare_axes_{0};
  std::uint8_t tare_basis_{0};
  bool cal_accel_{false};
  bool cal_gyro_{false};
  bool cal_mag_{false};
  std::vector<std::vector<std::uint8_t>> writes_;
  std::vector<std::vector<std::uint8_t>> delivered_;
  Statistics stats_;
};

}  // namespace bno08x

#endif  // BNO08X_MOCK_HAL_HPP
