/*
 * src/mock_hal.cpp - Deterministic SH-2 transport simulator.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include <bno08x/mock_hal.hpp>

#include "shtp_framing.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>
#include <utility>

namespace bno08x {

namespace {

constexpr std::uint32_t kIdlePollSliceUs = 200u;


constexpr std::uint8_t kCtrlChannel = 2u;

// Control-channel report ids, mirrored from sh2.c so the mock speaks the same
// protocol as a real BNO08x.
constexpr std::uint8_t kFlushReq = 0xF0;            // SENSORHUB_FORCE_SENSOR_FLUSH
constexpr std::uint8_t kCommandResp = 0xF1;         // SENSORHUB_COMMAND_RESP
constexpr std::uint8_t kCommandReq = 0xF2;          // SENSORHUB_COMMAND_REQ
constexpr std::uint8_t kFrsReadResp = 0xF3;         // SENSORHUB_FRS_READ_RESP
constexpr std::uint8_t kFrsReadReq = 0xF4;          // SENSORHUB_FRS_READ_REQ
constexpr std::uint8_t kFrsWriteResp = 0xF5;        // SENSORHUB_FRS_WRITE_RESP
constexpr std::uint8_t kFrsWriteDataReq = 0xF6;     // SENSORHUB_FRS_WRITE_DATA_REQ
constexpr std::uint8_t kFrsWriteReq = 0xF7;         // SENSORHUB_FRS_WRITE_REQ
constexpr std::uint8_t kProdIdResp = 0xF8;          // SENSORHUB_PROD_ID_RESP
constexpr std::uint8_t kProdIdReq = 0xF9;           // SENSORHUB_PROD_ID_REQ
constexpr std::uint8_t kGetFeatureResp = 0xFC;      // SENSORHUB_GET_FEATURE_RESP
constexpr std::uint8_t kSetFeatureCmd = 0xFD;       // SENSORHUB_SET_FEATURE_CMD
constexpr std::uint8_t kGetFeatureReq = 0xFE;       // SENSORHUB_GET_FEATURE_REQ

// Command codes (sh2.c SH2_CMD_*).
constexpr std::uint8_t kCmdErrors = 1;
constexpr std::uint8_t kCmdCounts = 2;
constexpr std::uint8_t kCmdCal = 0x0C;
constexpr std::uint8_t kCmdGetOscType = 0x0A;

// Byte widths the driver's getReportLen() table expects for each response.
constexpr std::size_t kCommandRespLen = 16;
constexpr std::size_t kProdIdRespLen = 16;
constexpr std::size_t kGetFeatureRespLen = 17;

// getErrorsRx stops when r[2] carries this "no more errors" marker.
constexpr std::uint8_t kNoErrorRecord = 255;
// FRS statuses: answer with an error rather than hang the opProcess loop, which
// has no completion timeout.
constexpr std::uint8_t kFrsReadStatusDeviceError = 8;
constexpr std::uint8_t kFrsWriteStatusFailed = 5;

void putU32At(std::vector<std::uint8_t>& out, std::size_t at, std::uint32_t value) {
  out[at + 0] = static_cast<std::uint8_t>(value & 0xFFu);
  out[at + 1] = static_cast<std::uint8_t>((value >> 8) & 0xFFu);
  out[at + 2] = static_cast<std::uint8_t>((value >> 16) & 0xFFu);
  out[at + 3] = static_cast<std::uint8_t>((value >> 24) & 0xFFu);
}

}  // namespace

namespace {
}  // namespace

MockHal::MockHal() : MockHal(Config{}) {}

MockHal::MockHal(Config config) : config_(config), opened_(config.auto_open) {
  if (opened_) {
    // A hub that is already up has already advertised; the driver must see that
    // advertisement or it will treat every command as unsafe.
    queueAdvert();
  }
}

MockHal::~MockHal() { close(); }

/* -------------------------------------------------------------------------- */
/*  Lifecycle                                                                 */
/* -------------------------------------------------------------------------- */

void MockHal::open() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!opened_) {
    opened_ = true;
    stats_.open_count += 1;
    if (config_.advertises && !advertised_) {
      queueAdvertLocked();
    }
  }
}

void MockHal::queueAdvert() {
  std::lock_guard<std::mutex> lock(mutex_);
  queueAdvertLocked();
}

bool MockHal::hasAdvertised() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return advertised_;
}

void MockHal::close() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  opened_ = false;
  pending_irq_ = 0u;
  data_ready_ = false;
  // Closing is power removal: the next open() must re-advertise, exactly as a
  // hub that loses power only ever announces reset-complete after booting.
  advertised_ = false;
}

bool MockHal::isOpen() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return opened_;
}

std::string MockHal::describe() const {
  return "mock{queued=0, opened=" + std::string(isOpen() ? "true" : "false") + "}";
}

/* -------------------------------------------------------------------------- */
/*  CEVA contract                                                             */
/* -------------------------------------------------------------------------- */

void MockHal::queueAdvertLocked() {
  if (!config_.advertises || advertised_) {
    return;
  }
  // The advertisement goes to the head of the queue: it is a boot event, and a
  // test that pre-loaded reports still expects the driver to see it first.
  const auto fragments = detail::fragmentPayload({config_.advert_byte}, kExecChannel,
                                                next_out_seq_[kExecChannel]);
  next_out_seq_[kExecChannel] = static_cast<std::uint8_t>(
      next_out_seq_[kExecChannel] + fragments.size());
  for (const auto& f : fragments) {
    queue_.push_front(QueuedTransfer{f, clock_us_});
    ++pending_irq_;
  }
  advertised_ = true;
}

void MockHal::pushPayload(const std::vector<std::uint8_t>& payload, std::uint8_t channel) {
  std::lock_guard<std::mutex> lock(mutex_);
  // The driver validates the per-channel sequence, so the mock must count it the
  // way shtp.c does: one increment per fragment, wrapping at 8 bits.
  const auto fragments = detail::fragmentPayload(payload, channel, next_out_seq_[channel & 7u]);
  next_out_seq_[channel & 7u] =
      static_cast<std::uint8_t>(next_out_seq_[channel & 7u] + fragments.size());
  for (const auto& f : fragments) {
    queue_.push_back(QueuedTransfer{f, clock_us_});
    ++pending_irq_;
  }
  data_ready_ = !queue_.empty();
}

void MockHal::pushTransfer(const std::vector<std::uint8_t>& raw_transfer) {
  std::lock_guard<std::mutex> lock(mutex_);
  queue_.push_back(QueuedTransfer{raw_transfer, clock_us_});
  ++pending_irq_;
  data_ready_ = true;
}

std::size_t MockHal::pendingTransfers() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return queue_.size();
}

std::vector<std::vector<std::uint8_t>> MockHal::deliveredTransfers() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return delivered_;
}

std::vector<std::vector<std::uint8_t>> MockHal::writtenTransfers() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return writes_;
}

std::vector<std::uint8_t> MockHal::lastWrite() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (writes_.empty()) {
    return {};
  }
  return writes_.back();
}

void MockHal::clearQueuedTransfers() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  queue_.clear();
  pending_irq_ = 0u;
  data_ready_ = false;
  advertised_ = false;
}

void MockHal::clearWrites() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  writes_.clear();
}

void MockHal::raiseIrq(unsigned events) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  pending_irq_ += events;
  data_ready_ = true;
}

void MockHal::setDataReady(bool ready) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  data_ready_ = ready;
}

void MockHal::setNextWriteStatus(int status) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  next_write_status_ = status;
}

void MockHal::setNextReadThrows(bool throw_read) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  next_read_throws_ = throw_read;
}

std::uint32_t MockHal::resetCount() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return resets_;
}

void MockHal::setClock(std::uint32_t us) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  clock_us_ = us;
}

Statistics MockHal::statistics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void MockHal::resetStatistics() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  stats_ = Statistics{};
}

/* -------------------------------------------------------------------------- */
/*  Transfers                                                                 */
/* -------------------------------------------------------------------------- */

int MockHal::read(std::uint8_t* buffer, unsigned len, std::uint32_t& timestamp_us) {
  std::unique_lock<std::mutex> lock(mutex_);
  if (!opened_) {
    return 0;
  }
  if (next_read_throws_) {
    next_read_throws_ = false;
    ++stats_.read_errors;
    throw std::system_error(EIO, std::system_category(), "MockHal: injected read failure");
  }
  if (queue_.empty()) {
    if (config_.transfer_latency.count() > 0) {
      const auto latency = config_.transfer_latency;
      lock.unlock();
      std::this_thread::sleep_for(latency);
    }
    return 0;
  }

  QueuedTransfer& front = queue_.front();
  if (len < front.bytes.size()) {
    ++stats_.payload_too_large;
    return 0;  // caller must supply at least SH2_HAL_MAX_TRANSFER_IN bytes
  }
  std::copy(front.bytes.begin(), front.bytes.end(), buffer);
  timestamp_us = front.timestamp_us;
  const unsigned n = static_cast<unsigned>(front.bytes.size());
  delivered_.push_back(front.bytes);
  queue_.pop_front();
  if (pending_irq_ > 0u) {
    --pending_irq_;
  }
  data_ready_ = !queue_.empty();

  ++stats_.shtp_transfers_read;
  stats_.shtp_bytes_read += n;
  return static_cast<int>(n);
}

int MockHal::write(const std::uint8_t* data, unsigned len) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!opened_) {
    return status::kError;
  }
  if (next_write_status_ != status::kOk) {
    const int injected = next_write_status_;
    next_write_status_ = status::kOk;
    ++stats_.write_errors;
    return injected;
  }
  if (data == nullptr || len == 0u) {
    return 0;
  }
  if (len > shtp::kMaxTransferOut) {
    ++stats_.write_errors;
    return status::kBadParam;
  }
  writes_.emplace_back(data, data + len);
  ++stats_.shtp_transfers_written;
  stats_.shtp_bytes_written += len;

  if (len >= shtp::kHeaderLength && hub_emulation_enabled_ && config_.emulates_hub) {
    const detail::ShtpHeader header = detail::decodeHeader(data);
    if (header.well_formed && !header.continuation && header.channel == kCtrlChannel) {
      const std::size_t available =
          static_cast<std::size_t>(header.payloadLength());
      const std::size_t payload_len =
          std::min(available, static_cast<std::size_t>(len) - shtp::kHeaderLength);
      emulateControlWriteLocked(data + shtp::kHeaderLength, payload_len);
    }
  }
  return static_cast<int>(len);
}

std::uint32_t MockHal::getTimeUs() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  // The CEVA command loops derive elapsed time from this counter, so it must
  // advance on every call or a failing command would never time out.
  const std::uint32_t now = clock_us_;
  clock_us_ += config_.clock_step_us;
  return now;
}

void MockHal::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  ++resets_;
  stats_.reset_count += 1;
  queue_.clear();
  pending_irq_ = 0u;
  advertised_ = false;
  if (config_.advertises) {
    queueAdvertLocked();
  }
  data_ready_ = !queue_.empty();
}

PollResult MockHal::poll(std::chrono::milliseconds timeout, unsigned max_messages) {
  const auto start = std::chrono::steady_clock::now();
  PollResult result;
  if (max_messages == 0u) {
    max_messages = 1u;
  }

  std::unique_lock<std::mutex> lock(mutex_);
  if (!opened_) {
    result.timed_out = true;
    return result;
  }

  // Drain everything already queued first; only then honour the timeout.
  const unsigned available = std::min(pending_irq_, max_messages);
  if (available > 0u) {
    pending_irq_ -= available;
    result.events = available;
    ++stats_.irq_events;
    result.elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start);
    return result;
  }

  const auto deadline = start + timeout;
  for (;;) {
    if (pending_irq_ > 0u) {
      const unsigned n = std::min(pending_irq_, max_messages);
      pending_irq_ -= n;
      result.events = n;
      ++stats_.irq_events;
      break;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      result.timed_out = true;  // a quiet timeout is not a spurious edge
      break;
    }
    lock.unlock();
    std::this_thread::sleep_for(std::chrono::microseconds(kIdlePollSliceUs));
    lock.lock();
  }

  result.elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - start);
  return result;
}

/* -------------------------------------------------------------------------- */
/*  Hub emulation                                                             */
/* -------------------------------------------------------------------------- */

void MockHal::setHubEmulation(bool enabled) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  hub_emulation_enabled_ = enabled;
}

MockHal::HubState MockHal::hubState() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  HubState st;
  st.tares = tares_;
  st.dcd_saves = dcd_saves_;
  st.tare_axes = tare_axes_;
  st.tare_basis = tare_basis_;
  st.cal_accel = cal_accel_;
  st.cal_gyro = cal_gyro_;
  st.cal_mag = cal_mag_;
  return st;
}

std::vector<std::uint8_t> MockHal::hubSensorConfig(std::uint8_t sensor_id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = sensor_configs_.find(sensor_id);
  if (it == sensor_configs_.end()) {
    return {};
  }
  return it->second;
}

void MockHal::queueControlResponseLocked(std::vector<std::uint8_t> payload) {
  const auto fragments = detail::fragmentPayload(payload, kCtrlChannel,
                                                next_out_seq_[kCtrlChannel]);
  next_out_seq_[kCtrlChannel] = static_cast<std::uint8_t>(
      next_out_seq_[kCtrlChannel] + fragments.size());
  for (const auto& f : fragments) {
    queue_.push_back(QueuedTransfer{f, clock_us_});
    ++pending_irq_;
  }
  data_ready_ = true;
}

void MockHal::emulateControlWriteLocked(const std::uint8_t* payload, std::size_t len) {
  std::size_t cursor = 0;
  while (cursor < len) {
    const std::uint8_t report_id = payload[cursor];
    switch (report_id) {
      case kCommandReq: {
        // CommandReq_t {reportId, seq, command, p[9]}
        if (len - cursor < 12u) {
          return;
        }
        const std::uint8_t command_seq = payload[cursor + 1];
        const std::uint8_t command = payload[cursor + 2];
        const std::uint8_t* params = payload + cursor + 3;
        cursor += 12;  // CommandReq_t is exactly reportId + seq + command + 9 bytes

        auto make_resp = [&](std::uint8_t resp_seq) {
          std::vector<std::uint8_t> resp(kCommandRespLen, 0);
          resp[0] = kCommandResp;
          resp[1] = resp_seq;             // our own sequence
          resp[2] = command;              // must match _sh2.lastCmdId
          resp[3] = command_seq;          // must match _sh2.cmdSeq
          resp[4] = resp_seq;             // r[] index selector
          return resp;
        };

        if (command == kCmdCounts) {
          // Two responses: offered/accepted, then on/attempted.
          std::vector<std::uint8_t> first = make_resp(0);
          putU32At(first, 5 + 3, counts_offered_);
          putU32At(first, 5 + 7, counts_accepted_);
          queueControlResponseLocked(std::move(first));

          std::vector<std::uint8_t> second = make_resp(1);
          putU32At(second, 5 + 3, counts_on_);
          putU32At(second, 5 + 7, counts_attempted_);
          queueControlResponseLocked(std::move(second));
          break;
        }

        std::vector<std::uint8_t> resp = make_resp(0);
        if (command == kCmdErrors) {
          // One record-free answer so the driver's loop terminates cleanly.
          resp[5 + 2] = kNoErrorRecord;
        } else if (command == kCmdGetOscType) {
          resp[5] = osc_type_;
        } else if (command == kCmdCal) {
          // r[1] is the calibration status; SH2_CAL_SUCCESS is 0, which the
          // zero-initialised response already carries.
        } else if (command == 6 /* SH2_CMD_DCD */ || command == 9 /* DCD_SAVE */) {
          ++dcd_saves_;
        }
        // Tare (3), ME_CAL (7), INITIALIZE (4), CLEAR_DCD (0x0B) and
        // DR_CAL_SAVE (0x10) all succeed with r[0] == 0.
        if (command == 3 /* SH2_CMD_TARE */) {
          // CommandReq_t.p = {SH2_TARE_TARE_NOW, axes, basis, ...}
          ++tares_;
          tare_axes_ = params[1];
          tare_basis_ = params[2];
        }
        if (command == 7 /* SH2_CMD_ME_CAL */) {
          // p = {accel, gyro, mag, subcommand, planar, on_table, ...}
          cal_accel_ = params[0] != 0;
          cal_gyro_ = params[1] != 0;
          cal_mag_ = params[2] != 0;
        }
        queueControlResponseLocked(std::move(resp));
        break;
      }

      case kSetFeatureCmd: {
        // SetFeatureReport_t {reportId, featureReportId, flags, changeSensitivity,
        // reportInterval, batchInterval, sensorSpecific}
        if (len - cursor < 17u) {
          return;
        }
        const std::uint8_t sensor_id = payload[cursor + 1];
        sensor_configs_[sensor_id] = std::vector<std::uint8_t>(payload + cursor, payload + cursor + 17);
        cursor += 17;
        break;
      }

      case kGetFeatureReq: {
        // GetFeatureReq_t {reportId, featureReportId}
        if (len - cursor < 2u) {
          return;
        }
        const std::uint8_t sensor_id = payload[cursor + 1];
        std::vector<std::uint8_t> resp(kGetFeatureRespLen, 0);
        resp[0] = kGetFeatureResp;
        resp[1] = sensor_id;
        const auto it = sensor_configs_.find(sensor_id);
        if (it != sensor_configs_.end() && it->second.size() == kGetFeatureRespLen) {
          // Echo what SET_FEATURE accepted, so getSensorConfig() round-trips.
          resp[2] = it->second[2];   // flags
          resp[3] = it->second[3];   // changeSensitivity
          resp[4] = it->second[4];
          for (std::size_t i = 5; i < 9; ++i) {
            resp[i] = it->second[i];  // reportInterval
          }
          for (std::size_t i = 9; i < 13; ++i) {
            resp[i] = it->second[i];  // batchInterval
          }
          for (std::size_t i = 13; i < 17; ++i) {
            resp[i] = it->second[i];  // sensorSpecific
          }
        }
        queueControlResponseLocked(std::move(resp));
        cursor += 2;
        break;
      }

      case kProdIdReq: {
        // ProdIdReq_t {reportId, reserved}
        for (std::uint8_t entry = 0; entry < config_.identity.entries; ++entry) {
          std::vector<std::uint8_t> resp(kProdIdRespLen, 0);
          resp[0] = kProdIdResp;
          resp[1] = config_.identity.reset_cause;
          resp[2] = config_.identity.sw_version_major;
          resp[3] = config_.identity.sw_version_minor;
          resp[4] = 0;  // padding before the packed u32 fields below
          // The layout is packed: reportId, resetCause, major, minor, then the
          // two u32s and the u16 patch follow directly.
          std::size_t at = 4;
          for (std::size_t i = 0; i < 4; ++i) {
            resp[at + i] = static_cast<std::uint8_t>((config_.identity.part_number >> (8 * i)) & 0xFFu);
          }
          at += 4;
          for (std::size_t i = 0; i < 4; ++i) {
            resp[at + i] = static_cast<std::uint8_t>(
                (config_.identity.build_number >> (8 * i)) & 0xFFu);
          }
          at += 4;
          resp[at] = static_cast<std::uint8_t>(config_.identity.sw_version_patch & 0xFFu);
          resp[at + 1] = static_cast<std::uint8_t>((config_.identity.sw_version_patch >> 8) & 0xFFu);
          queueControlResponseLocked(std::move(resp));
        }
        cursor += 2;
        break;
      }

      case kFlushReq: {
        if (len - cursor < 2u) {
          return;
        }
        std::vector<std::uint8_t> resp(2, 0);
        resp[0] = 0xEF;  // SENSORHUB_FLUSH_COMPLETED
        resp[1] = payload[cursor + 1];
        queueControlResponseLocked(std::move(resp));
        cursor += 2;
        break;
      }

      case kFrsWriteReq:
      case kFrsWriteDataReq: {
        std::vector<std::uint8_t> resp(4, 0);
        resp[0] = kFrsWriteResp;
        resp[1] = kFrsWriteStatusFailed;
        queueControlResponseLocked(std::move(resp));
        cursor += (report_id == kFrsWriteReq) ? 6u : 16u;
        break;
      }

      case kFrsReadReq: {
        std::vector<std::uint8_t> resp(kProdIdRespLen, 0);
        resp[0] = kFrsReadResp;
        resp[1] = kFrsReadStatusDeviceError;
        queueControlResponseLocked(std::move(resp));
        cursor += 10u;
        break;
      }

      default:
        // An unrecognised report: leave it unanswered.  Commands the mock does
        // not model must not hang the caller, which is why every request that
        // can arrive here is listed above.
        return;
    }
  }
}


bool MockHal::dataReady() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return opened_ && data_ready_;
}

}  // namespace bno08x
