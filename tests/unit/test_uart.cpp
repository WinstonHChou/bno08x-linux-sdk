/* Standard UART-SHTP foundation: codec and Linux pseudo-terminal tests.
 * No sensor or physical UART timing claims. SPDX-License-Identifier: MIT */
#include "unit_test.hpp"
#include "uart_framing.hpp"
#include <bno08x/linux_uart_hal.hpp>
#include <bno08x/bno085.hpp>
#include <bno08x/mock_hal.hpp>
#include <termios.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <atomic>
#include <array>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <functional>
#include <fstream>
#include <system_error>
#include <thread>
using namespace bno08x;
namespace {
using Bytes = std::vector<std::uint8_t>;
using Clock = std::chrono::steady_clock;
struct Pty {
  int master{-1};
  std::string path;
  Pty() {
    master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (master < 0 || ::grantpt(master) || ::unlockpt(master)) {
      if (master >= 0) ::close(master);
      throw std::runtime_error("create test PTY");
    }
    char name[256]{};
    if (::ptsname_r(master, name, sizeof(name))) { ::close(master); throw std::runtime_error("PTY name"); }
    path = name;
  }
  ~Pty() { if (master >= 0) ::close(master); }
  LinuxUartHalConfig config() const {
    LinuxUartHalConfig c; c.device_path = path; c.write_timeout = std::chrono::milliseconds(120); return c;
  }
};
struct StderrCapture {
  FILE* file{nullptr};
  int saved{-1};
  StderrCapture() {
    file = std::tmpfile();
    if (!file) throw std::runtime_error("create UART log capture");
    saved = ::dup(STDERR_FILENO);
    std::fflush(stderr);
    if (saved < 0 || ::dup2(::fileno(file), STDERR_FILENO) < 0) {
      if (saved >= 0) ::close(saved);
      std::fclose(file);
      throw std::runtime_error("redirect UART logs");
    }
  }
  ~StderrCapture() {
    if (saved >= 0) { std::fflush(stderr); ::dup2(saved, STDERR_FILENO); ::close(saved); }
    std::fclose(file);
  }
  std::string finish() {
    std::fflush(stderr);
    if (::dup2(saved, STDERR_FILENO) < 0) throw std::runtime_error("restore UART log stream");
    ::close(saved); saved = -1;
    std::rewind(file);
    std::string result;
    std::array<char,512> buffer{};
    while (const auto count = std::fread(buffer.data(),1,buffer.size(),file)) result.append(buffer.data(),count);
    return result;
  }
};
void sendRaw(int fd, const Bytes& bytes) {
  std::size_t offset = 0;
  const auto deadline = Clock::now() + std::chrono::seconds(1);
  while (offset < bytes.size()) {
    const auto n = ::write(fd, bytes.data() + offset, bytes.size() - offset);
    if (n > 0) offset += static_cast<std::size_t>(n);
    else if (n < 0 && errno != EAGAIN && errno != EINTR) throw std::runtime_error("PTY peer write failed");
    if (Clock::now() >= deadline) throw std::runtime_error("PTY peer write deadline");
    if (n <= 0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}
void sendFrame(int fd, std::uint8_t protocol, const Bytes& bytes) {
  sendRaw(fd, detail::encodeUartFrame(protocol, bytes.data(), bytes.size()));
}
Bytes advert(std::uint32_t timeout = 100) {
  // Response 0, GUID=0, tag 0x81, uint32 milliseconds.
  return {17,0,0,0, 0,1,4,0,0,0,0,0x81,4,
          static_cast<std::uint8_t>(timeout), static_cast<std::uint8_t>(timeout >> 8),
          static_cast<std::uint8_t>(timeout >> 16), static_cast<std::uint8_t>(timeout >> 24)};
}
Bytes capturedAdvert() {
  // Exact cargo from the user's Orin Nano /dev/ttyTHS1 passive capture.
  // Its GUID-2 tag 0x81 is a report-length table, not a UART timeout.
  std::ifstream input(std::string(BNO08X_TEST_FIXTURE_DIR) + "/uart_advert_no_timeout.hex");
  Bytes bytes{0x14,1,0,0};
  unsigned value = 0;
  while (input >> std::hex >> value) {
    if (value > 255) throw std::runtime_error("invalid UART fixture byte");
    bytes.push_back(static_cast<std::uint8_t>(value));
  }
  if (bytes.size() != 276) throw std::runtime_error("missing/truncated UART advertisement fixture");
  return bytes;
}
void primeAdvert(Pty& p, LinuxUartHal& hal, std::uint32_t timeout = 100) {
  sendFrame(p.master, 1, advert(timeout));
  std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
  CHECK_EQ(hal.read(buffer.data(), buffer.size(), stamp), 17);
}
struct Peer {
  std::atomic<bool> stop{false};
  std::exception_ptr error;
  std::thread thread;
  Peer(int fd, std::function<void(const detail::UartFrame&)> callback) {
    thread = std::thread([this, fd, callback = std::move(callback)] {
      try {
        detail::UartFrameDecoder decoder;
        std::array<std::uint8_t,512> buffer{};
        while (!stop.load()) {
          pollfd event{fd,POLLIN,0};
          if (::poll(&event,1,2) <= 0) continue;
          const auto n = ::read(fd,buffer.data(),buffer.size());
          if (n < 0 && errno != EAGAIN && errno != EINTR) throw std::runtime_error("PTY peer read failed");
          for (ssize_t i = 0; i < n; ++i) {
            const auto frame = decoder.feed(buffer[static_cast<std::size_t>(i)]);
            if (frame) callback(*frame);
          }
        }
      } catch (...) { error = std::current_exception(); }
    });
  }
  void finish() {
    stop.store(true); if (thread.joinable()) thread.join();
    if (error) std::rethrow_exception(error);
  }
  ~Peer() { stop.store(true); if (thread.joinable()) thread.join(); }
};
void waitDone(const std::atomic<bool>& done) {
  const auto deadline = Clock::now() + std::chrono::seconds(1);
  while (!done.load() && Clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  CHECK_TRUE(done.load());
}
}
TEST_CASE("uart", "wire format escapes only reserved bytes and round trips all byte values") {
  CHECK_TRUE(detail::encodeUartFrame(0,nullptr,0) == Bytes({0x7e,0,0x7e}));
  Bytes bytes;
  for (unsigned i = 0; i < 256; ++i) bytes.push_back(static_cast<std::uint8_t>(i));
  auto wire = detail::encodeUartFrame(1,bytes.data(),bytes.size());
  CHECK_EQ(wire.size(), 261u);
  detail::UartFrameDecoder decoder;
  std::optional<detail::UartFrame> result;
  for (auto byte : wire) if (auto frame = decoder.feed(byte)) result = std::move(frame);
  CHECK_TRUE(result.has_value()); CHECK_EQ(result->protocol, 1);
  CHECK_TRUE(result->payload == bytes); CHECK_EQ(decoder.errors(), 0u);
}
TEST_CASE("uart", "decoder resynchronizes after garbage repeated flags dangling escapes and overflow") {
  detail::UartFrameDecoder decoder;
  for (auto c : Bytes({0,1,2,0x7e,0x7e,1,0x7d,0x7e})) decoder.feed(c);
  CHECK_EQ(decoder.errors(), 1u);
  decoder.feed(1);
  for (unsigned i = 0; i < 1100; ++i) decoder.feed(0);
  decoder.feed(0x7e); CHECK_EQ(decoder.errors(), 2u);
  unsigned count = 0;
  const auto wire = detail::encodeUartFrame(1,Bytes({5,0,1,0,1}).data(),5);
  for (auto c : wire) if (decoder.feed(c)) ++count;
  CHECK_EQ(count, 1u);
  CHECK_THROWS_AS(detail::encodeUartFrame(1,nullptr,1), std::invalid_argument);
}
TEST_CASE("uart", "advertised BSN timeout respects GUID scope and rejects truncated TLVs") {
  auto packet = advert(0x12345678);
  auto timeout = detail::uartAdvertisedTimeout(packet.data()+4,packet.size()-4);
  CHECK_TRUE(timeout.has_value()); CHECK_EQ(*timeout, 0x12345678u);
  for (std::size_t n = 0; n < packet.size()-4; ++n)
    CHECK_FALSE(detail::uartAdvertisedTimeout(packet.data()+4,n).has_value());
  packet[7] = 1; // GUID 1, not SHTP
  CHECK_FALSE(detail::uartAdvertisedTimeout(packet.data()+4,packet.size()-4).has_value());
}
TEST_CASE("uart", "captured advertisement is valid but sensorhub tag 0x81 is not a UART timeout") {
  const auto packet = capturedAdvert();
  const auto info = detail::inspectUartAdvertisement(packet.data()+4,packet.size()-4);
  CHECK_TRUE(info.well_formed); CHECK_TRUE(info.shtp_guid_seen);
  CHECK_FALSE(info.timeout_tag_seen); CHECK_FALSE(info.timeout.has_value());
  CHECK_FALSE(detail::uartAdvertisedTimeout(packet.data()+4,packet.size()-4).has_value());
  auto invalid = advert(0);
  const auto zero = detail::inspectUartAdvertisement(invalid.data()+4,invalid.size()-4);
  CHECK_TRUE(zero.well_formed && zero.timeout_tag_seen); CHECK_FALSE(zero.timeout.has_value());
  invalid.pop_back();
  CHECK_FALSE(detail::inspectUartAdvertisement(invalid.data()+4,invalid.size()-4).well_formed);
}
TEST_CASE("uart", "configuration requires a tty and standard UART settings") {
  LinuxUartHalConfig c;
  CHECK_THROWS_AS(c.validate(),std::invalid_argument);
  c.device_path = "/dev/null"; c.baud_rate = 115200;
  CHECK_THROWS_AS(c.validate(),std::invalid_argument);
  c.baud_rate = 3000000; c.inter_byte_delay_us = 99;
  CHECK_THROWS_AS(c.validate(),std::invalid_argument);
  c.inter_byte_delay_us = 100; c.max_queued_transfers = 0;
  CHECK_THROWS_AS(c.validate(),std::invalid_argument);
  c.max_queued_transfers = 64;
  LinuxUartHal hal(c);
  CHECK_THROWS_AS(hal.open(),std::system_error); CHECK_FALSE(hal.isOpen());
  hal.close();
}
TEST_CASE("uart", "raw 3 Mbaud tty open is idempotent external reset is explicit") {
  Pty p; LinuxUartHal hal(p.config());
  hal.open(); hal.open();
  termios actual{}; CHECK_EQ(::tcgetattr(p.master,&actual),0);
  CHECK_EQ(::cfgetospeed(&actual), B3000000);
  CHECK_EQ(actual.c_lflag,0u); CHECK_EQ(actual.c_iflag,0u); CHECK_EQ(actual.c_oflag,0u);
  CHECK_EQ(hal.statistics().open_count,1u);
  CHECK_THROWS_AS(hal.reset(),std::logic_error);
  hal.close(); hal.close(); CHECK_FALSE(hal.isOpen());
}
TEST_CASE("uart", "partial escaped frames and multiple frames preserve packet boundaries") {
  Pty p; LinuxUartHal hal(p.config()); hal.open();
  Bytes packet{6,0,2,0,0x7e,0x7d};
  auto wire = detail::encodeUartFrame(1,packet.data(),packet.size());
  sendRaw(p.master,Bytes(wire.begin(),wire.begin()+5));
  std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
  CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),0);
  sendRaw(p.master,Bytes(wire.begin()+5,wire.end()));
  sendFrame(p.master,0,{128,0}); sendFrame(p.master,1,{5,0,1,0,1});
  CHECK_THROWS_AS(hal.read(buffer.data(),4,stamp),std::runtime_error);
  CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),6);
  CHECK_TRUE(Bytes(buffer.begin(),buffer.begin()+6) == packet);
  CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),5);
  CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),0);
  CHECK_EQ(hal.statistics().shtp_transfers_read,2u);
}
TEST_CASE("uart", "poll reports tty readiness and close releases replaced resources") {
  Pty p, q; LinuxUartHal hal(p.config()), replacement(q.config());
  hal.open(); replacement.open();
  CHECK_TRUE(hal.poll(std::chrono::milliseconds(0),1).timed_out);
  sendFrame(p.master,1,{5,0,1,0,1});
  CHECK_EQ(hal.poll(std::chrono::milliseconds(20),1).events,1u);
  replacement = std::move(hal);
  LinuxUartHal reopened(q.config()); CHECK_NO_THROW(reopened.open());
  std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
  CHECK_EQ(replacement.read(buffer.data(),buffer.size(),stamp),5);
  replacement.close();
  CHECK_EQ(replacement.read(buffer.data(),buffer.size(),stamp),0);
}
TEST_CASE("uart", "BSQ BSN gates writes by unescaped size and preserves incoming data") {
  Pty p; LinuxUartHal hal(p.config()); hal.open(); primeAdvert(p,hal);
  const Bytes command{6,0,2,0,0x7d,0x7e};
  Bytes observed;
  std::atomic<unsigned> queries{0}; std::atomic<bool> done{false};
  Peer peer(p.master,[&](const detail::UartFrame& frame) {
    if (frame.protocol == 0) {
      ++queries;
      sendFrame(p.master,1,{5,0,1,0,1});
      sendFrame(p.master,0,{6,0}); // enough unescaped bytes, less than encoded size
    } else { observed = frame.payload; done.store(true); }
  });
  CHECK_EQ(hal.write(command.data(),command.size()),6);
  waitDone(done); peer.finish();
  CHECK_TRUE(observed == command); CHECK_EQ(queries.load(),1u);
  std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
  CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),5);
}
TEST_CASE("uart", "insufficient grants retry and an old grant cannot authorize another write") {
  Pty p; auto c = p.config(); c.write_timeout = std::chrono::milliseconds(70);
  LinuxUartHal hal(c); hal.open(); primeAdvert(p,hal);
  std::atomic<unsigned> queries{0}; std::atomic<bool> done{false};
  Peer peer(p.master,[&](const detail::UartFrame& frame) {
    if (frame.protocol == 0) {
      const auto q = ++queries;
      sendFrame(p.master,0,{static_cast<std::uint8_t>(q == 1 ? 4 : q == 2 ? 128 : 0),0});
    } else done.store(true);
  });
  const Bytes command{6,0,2,0,0xf9,0};
  CHECK_EQ(hal.write(command.data(),command.size()),6);
  waitDone(done);
  CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
  peer.finish(); CHECK_TRUE(queries.load() >= 3);
}
TEST_CASE("uart", "missing BSN or missing timeout advertisement has a finite write deadline") {
  for (bool grant : {false,true}) {
    Pty p; auto c = p.config(); c.write_timeout = std::chrono::milliseconds(40);
    LinuxUartHal hal(c); hal.open();
    Peer peer(p.master,[&](const detail::UartFrame& frame) {
      if (grant && frame.protocol == 0) sendFrame(p.master,0,{128,0});
    });
    const Bytes command{6,0,2,0,0xf9,0};
    const auto start = Clock::now();
    CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
    CHECK_TRUE(Clock::now()-start < std::chrono::seconds(1));
    CHECK_EQ(hal.statistics().shtp_transfers_written,0u);
    peer.finish();
  }
}
TEST_CASE("uart", "missing-timeout advertisement diagnostics retain full cargo without authorizing writes") {
  for (bool verbose : {false,true}) {
    Pty p; auto c = p.config(); c.verbose_bring_up = verbose;
    c.write_timeout = std::chrono::milliseconds(40);
    LinuxUartHal hal(c);
    StderrCapture capture;
    hal.open();
    // Synthetic 276-byte transfer, not a captured sensor packet. Unknown
    // application TLVs are legal and do not constitute UART timeout tag 0x81.
    Bytes packet{0x14,1,0,0, 0,1,4,0,0,0,0, 0x82,255};
    packet.insert(packet.end(),255,0);
    packet.insert(packet.end(),{0x83,6,0x12,0x34,0x56,0x78,0x9a,0xbc});
    std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
    for (unsigned i = 0; i < 2; ++i) {
      sendFrame(p.master,1,packet);
      CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),276);
    }
    std::atomic<unsigned> data_frames{0};
    Peer peer(p.master,[&](const detail::UartFrame& frame) {
      if (frame.protocol == 0) sendFrame(p.master,0,{128,0});
      else ++data_frames;
    });
    const Bytes command{6,0,2,0,0xf9,0};
    CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
    peer.finish();
    const auto log = capture.finish();
    CHECK_EQ(data_frames.load(),0u);
    if (verbose) {
      CHECK_TRUE(log.find("UART channel-0 cargo=272 bytes") != std::string::npos);
      CHECK_TRUE(log.find("UART ch0[0000]: 00 01 04 00 00 00 00 82 ff") != std::string::npos);
      CHECK_TRUE(log.find("UART ch0[0256]:") != std::string::npos);
      CHECK_TRUE(log.find("12 34 56 78 9a bc") != std::string::npos);
      CHECK_TRUE(log.find("UART BSN available=128") != std::string::npos);
      CHECK_TRUE(log.find("BSN validity unknown") != std::string::npos);
      CHECK_TRUE(log.find("open tty before external reset") == std::string::npos);
    } else CHECK_TRUE(log.empty());
  }
}
TEST_CASE("uart", "advertisement dumps and line budget reset only when a new session opens") {
  Pty p; auto c = p.config(); c.verbose_bring_up = true;
  LinuxUartHal hal(c);
  StderrCapture capture;
  hal.open();
  for (unsigned i = 0; i < 40; ++i) primeAdvert(p,hal);
  hal.close(); hal.open(); primeAdvert(p,hal);
  const auto log = capture.finish();
  unsigned dumps = 0;
  for (std::size_t offset = 0; (offset = log.find("UART channel-0 cargo=",offset)) != std::string::npos; ++offset) ++dumps;
  CHECK_EQ(dumps,3u); // first two of session one, first of session two
  const auto notice = log.find("further UART diagnostics suppressed");
  CHECK_TRUE(notice != std::string::npos);
  CHECK_TRUE(log.find("further UART diagnostics suppressed",notice+1) == std::string::npos);
  CHECK_TRUE(log.size() < 8192u);
}
TEST_CASE("uart", "identical BSN logs coalesce without losing fresh grants or later startup diagnostics") {
  Pty p; auto c = p.config(); c.verbose_bring_up = true;
  LinuxUartHal hal(c);
  StderrCapture capture;
  hal.open();
  std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
  for (unsigned i = 0; i < 40; ++i) {
    sendFrame(p.master,0,{0,1});
    CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),0);
  }
  primeAdvert(p,hal);
  std::atomic<unsigned> queries{0}, completed{0};
  std::atomic<bool> done{false};
  Peer peer(p.master,[&](const detail::UartFrame& frame) {
    if (frame.protocol == 0) { ++queries; sendFrame(p.master,0,{0,1}); }
    else if (++completed == 2) done.store(true);
  });
  Bytes command{6,0,2,0,0xf9,0};
  CHECK_EQ(hal.write(command.data(),command.size()),6);
  command[3] = 1;
  CHECK_EQ(hal.write(command.data(),command.size()),6);
  waitDone(done); peer.finish();
  sendFrame(p.master,0,{128,0}); hal.read(buffer.data(),buffer.size(),stamp);
  hal.close(); hal.open();
  sendFrame(p.master,0,{0,1}); hal.read(buffer.data(),buffer.size(),stamp);
  const auto log = capture.finish();
  CHECK_EQ(queries.load(),2u); CHECK_EQ(completed.load(),2u);
  const auto first = log.find("UART BSN available=256");
  const auto second = log.find("UART BSN available=256",first+1);
  CHECK_TRUE(first != std::string::npos && second != std::string::npos);
  CHECK_TRUE(log.find("UART BSN available=256",second+1) == std::string::npos);
  CHECK_TRUE(log.find("UART BSN available=128") != std::string::npos);
  CHECK_TRUE(log.find("UART ch0[0000]:") != std::string::npos);
  CHECK_TRUE(log.find("diagnostics suppressed") == std::string::npos);
}
TEST_CASE("uart", "expired grants are not used") {
  Pty p; auto c = p.config(); c.write_timeout = std::chrono::milliseconds(50);
  c.inter_byte_delay_us = 10000;
  LinuxUartHal hal(c); hal.open(); primeAdvert(p,hal,1);
  std::atomic<unsigned> data_frames{0};
  Peer peer(p.master,[&](const detail::UartFrame& frame) {
    if (frame.protocol == 0) sendFrame(p.master,0,{128,0}); else ++data_frames;
  });
  const Bytes command{6,0,2,0,0xf9,0};
  CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
  CHECK_EQ(data_frames.load(),0u); peer.finish();
}
TEST_CASE("uart", "a partial transmit requires recovery instead of retrying a new frame") {
  Pty p; auto c = p.config(); c.write_timeout = std::chrono::milliseconds(5);
  c.inter_byte_delay_us = 10000; // deadline falls after the first BSQ flag
  LinuxUartHal hal(c); hal.open();
  const Bytes command{6,0,2,0,0xf9,0};
  CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
  CHECK_EQ(hal.lastErrno(), ETIMEDOUT);
  CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
  CHECK_EQ(hal.lastErrno(), EIO); // poisoned, no second transaction attempted
}
TEST_CASE("uart", "queue overflow is explicit and malformed messages never reach CEVA") {
  Pty p; auto c = p.config(); c.max_queued_transfers = 1;
  LinuxUartHal hal(c); hal.open();
  sendFrame(p.master,2,{1,2}); sendFrame(p.master,0,{1});
  sendFrame(p.master,1,{5,0,0x40,0,1});
  sendFrame(p.master,1,{5,0,1,0,1}); sendFrame(p.master,1,{5,0,1,1,1});
  std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
  CHECK_THROWS_AS(hal.read(buffer.data(),buffer.size(),stamp),std::system_error);
  CHECK_TRUE(hal.statistics().malformed_headers >= 3);
}
TEST_CASE("uart", "missing-timeout opt-in rejects invalid metadata absent short stale and expired grants") {
  for (unsigned scenario = 0; scenario < 9; ++scenario) {
    Pty p; auto c = p.config(); c.allow_missing_bsn_timeout = true;
    c.write_timeout = std::chrono::milliseconds(45); c.inter_byte_delay_us = 1000;
    if (scenario == 8) c.bsn_validity_override = std::chrono::milliseconds(1);
    LinuxUartHal hal(c); hal.open();
    if (scenario) {
      auto packet = scenario >= 5 ? capturedAdvert() : advert(scenario == 2 ? 0 : 1);
      if (scenario == 1 || scenario == 3) {
        packet.pop_back(); packet[0] = 16;
        if (scenario == 3) packet[12] = 3; // present tag, wrong numeric size
      }
      sendFrame(p.master,1,packet);
      std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
      CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),static_cast<int>(packet.size()));
    }
    if (scenario == 7) {
      // An unsolicited pre-query grant cannot authorize the subsequent write.
      sendFrame(p.master,0,{0,1});
      std::array<std::uint8_t,1024> buffer{}; std::uint32_t stamp = 0;
      CHECK_EQ(hal.read(buffer.data(),buffer.size(),stamp),0);
    }
    std::atomic<unsigned> data_frames{0};
    Peer peer(p.master,[&](const detail::UartFrame& frame) {
      if (frame.protocol == 0) {
        if (scenario == 6) sendFrame(p.master,0,{4,0});
        else if (scenario != 5 && scenario != 7) sendFrame(p.master,0,{0,1});
      } else ++data_frames;
    });
    const Bytes command{6,0,2,0,0xf9,0};
    CHECK_THROWS_AS(hal.write(command.data(),command.size()),std::system_error);
    peer.finish(); CHECK_EQ(data_frames.load(),0u);
  }
}
TEST_CASE("uart", "captured no-timeout firmware stays strict by default and works with explicit fresh-BSN opt-in") {
  for (bool compatibility : {false,true}) {
    Pty p; auto c = p.config(); c.allow_missing_bsn_timeout = compatibility;
    c.write_timeout = std::chrono::milliseconds(120);
    auto transport = std::make_unique<LinuxUartHal>(c); transport->open();
    sendFrame(p.master,1,capturedAdvert()); sendFrame(p.master,1,{5,0,1,0,1});
    MockHal mock; mock.open();
    std::array<std::uint8_t,1024> raw{}; std::uint32_t stamp = 0;
    mock.read(raw.data(),raw.size(),stamp);
    std::atomic<unsigned> queries{0}, commands{0};
    Peer peer(p.master,[&](const detail::UartFrame& frame) {
      if (frame.protocol == 0) { ++queries; sendFrame(p.master,0,{0,1}); }
      else {
        ++commands; mock.write(frame.payload.data(),frame.payload.size());
        for (;;) {
          const int n = mock.read(raw.data(),raw.size(),stamp);
          if (n <= 0) break;
          sendFrame(p.master,1,Bytes(raw.begin(),raw.begin()+n));
        }
      }
    });
    Bno085::Config config;
    config.hardware_reset_on_open = config.reset_recovery_on_open = false;
    config.read_product_ids_on_open = config.enable_default_stream_set = false;
    config.use_internal_service_thread = config.auto_start_service_thread = false;
    Bno085 device(std::move(transport),config); device.open();
    if (compatibility) {
      CHECK_TRUE(device.getProductIds().num_entries > 0);
      device.enableSensor(SensorId::RotationVector,std::chrono::microseconds(10000));
      sendFrame(p.master,1,{18,0,3,0, 5,1,3,0,0,0,0,0,0,0,0,64,0,0});
      device.service(std::chrono::milliseconds(0));
      CHECK_TRUE(device.quaternion().has_value());
      CHECK_TRUE(commands.load() >= 2); CHECK_TRUE(queries.load() >= commands.load());
    } else {
      CHECK_THROWS_AS(device.getProductIds(),std::system_error);
      CHECK_EQ(commands.load(),0u);
    }
    peer.finish(); device.close();
  }
}
TEST_CASE("uart", "silent UART startup fails with transport-neutral guidance and releases the session") {
  Pty p; auto transport = std::make_unique<LinuxUartHal>(p.config());
  Bno085::Config config;
  config.hardware_reset_on_open = config.reset_recovery_on_open = false;
  config.advert_timeout = std::chrono::milliseconds(1);
  config.use_internal_service_thread = false;
  Bno085 device(std::move(transport),config);
  bool caught = false;
  try { device.open(); } catch (const Sh2Error& e) {
    caught = true;
    CHECK_TRUE(std::string(e.what()).find("open the tty before external reset") != std::string::npos);
    CHECK_TRUE(std::string(e.what()).find("tied HIGH") == std::string::npos);
  }
  CHECK_TRUE(caught); CHECK_FALSE(device.isOpen());
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
}
TEST_CASE("uart", "real CEVA opens with a fragmented advertisement and gets IDs through UART flow control") {
  Pty p; auto c = p.config();
  auto transport = std::make_unique<LinuxUartHal>(c); transport->open();
  const auto advertisement = advert();
  Bytes first{17,0,0,0}, second{11,0x80,0,1};
  first.insert(first.end(),advertisement.begin()+4,advertisement.begin()+10);
  second.insert(second.end(),advertisement.begin()+10,advertisement.end());
  sendFrame(p.master,1,first); sendFrame(p.master,1,second);
  sendFrame(p.master,1,{5,0,1,0,1});
  MockHal mock;
  mock.open(); // discard its initial EXEC notification; above simulates reset
  std::array<std::uint8_t,1024> raw{}; std::uint32_t timestamp = 0;
  mock.read(raw.data(),raw.size(),timestamp);
  Peer peer(p.master,[&](const detail::UartFrame& frame) {
    if (frame.protocol == 0) sendFrame(p.master,0,{128,0});
    else {
      mock.write(frame.payload.data(),frame.payload.size());
      for (;;) {
        const int n = mock.read(raw.data(),raw.size(),timestamp);
        if (n <= 0) break;
        sendFrame(p.master,1,Bytes(raw.begin(),raw.begin()+n));
      }
    }
  });
  Bno085::Config config;
  config.hardware_reset_on_open = config.reset_recovery_on_open = false;
  config.read_product_ids_on_open = config.enable_default_stream_set = false;
  config.use_internal_service_thread = config.auto_start_service_thread = false;
  Bno085 device(std::move(transport),config);
  CHECK_NO_THROW(device.open());
  CHECK_TRUE(device.getProductIds().num_entries > 0);
  peer.finish(); device.close();
}
