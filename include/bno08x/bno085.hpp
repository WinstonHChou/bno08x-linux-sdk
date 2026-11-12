/*
 * bno08x/bno085.hpp - Public C++17 API for the BNO08x (CEVA SH-2) sensor hub.
 *
 * A Bno085 object owns exactly one physical device: one spidev node, the two
 * GPIO lines that drive it, and the CEVA SH-2 protocol session attached to
 * them.  The class is thread-safe:
 *
 *   - Every cached getter takes a lock-free fast path plus a shared_mutex on
 *     the data cache and therefore never touches the bus.  They are safe to
 *     call from a 1 kHz control loop.
 *   - Every command that talks to the hub (enable a sensor, tare, read an FRS
 *     record, ...) is serialised against the internal service thread by a
 *     recursive ownership mutex, so only one thread drives the CEVA state
 *     machine at a time.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_BNO085_HPP
#define BNO08X_BNO085_HPP

#include <bno08x/export.hpp>
#include <bno08x/hal_interface.hpp>
#include <bno08x/linux_spi_hal.hpp>
#include <bno08x/types.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace bno08x {

class Bno085Impl;  ///< Pimpl; defined in src/bno085.cpp.

/**
 * @brief Process-wide view of the CEVA SH-2 library session.
 *
 * Upstream CEVA keeps *all* protocol state in one global structure
 * (`sh2_t _sh2`, sh2.c) and hard-codes a single SHTP instance
 * (`#define SHTP_INSTANCES (1)`, shtp.c).  Consequentially a process may hold
 * at most one *streaming* SHTP session.  The SDK is written so that this is a
 * checked, first-class condition instead of an implicit corruption:
 *
 *   - the transport, IRQ routing and data cache are genuinely per-device;
 *   - `Sh2Session` lets applications and tests assert the current state;
 *   - Bno085::Config::SessionPolicy selects the behaviour when a second device
 *     is opened while the first one is still streaming.
 *
 * Recommended production topology for simultaneous multi-sensor systems is one
 * process per bus (systemd template unit or ROS 2 node per device); the SDK is
 * built so that this costs nothing - nothing in it is process-global except the
 * CEVA library itself.
 */
class BNO08X_API Sh2Session {
 public:
  static Sh2Session& instance() noexcept;

  /// Devices currently registered with the CEVA library.
  std::size_t registeredDeviceCount() const;
  /// Devices with an open, streaming SHTP session.
  std::size_t openDeviceCount() const;
  bool hasOpenDevice() const noexcept;
  /// Name of the device that currently owns the session ("" when none).
  std::string activeDeviceName() const;

  /// True when the device identified by @p owner may take the CEVA session now
  /// (nothing is streaming, or this very device already holds it).
  bool canAcquireSession(const void* owner) const;

  /// Bookkeeping hooks used by Bno085; applications should treat these as
  /// read-only and use the queries above.  The @p owner token is the address of
  /// the owning device, which is what makes the "one streaming device per
  /// process" rule reliable even when two devices share a display name.
  bool acquire(const std::string& name, const void* owner);
  void release(const std::string& name, const void* owner) noexcept;
  void registerDevice(const std::string& name, const void* owner);
  void unregisterDevice(const void* owner) noexcept;
  void shutdownAll() noexcept;

 private:
  /// Defined in src/sh2_bridge.cpp: it must allocate the bookkeeping state,
  /// which is why the constructor cannot be defaulted in the header.
  Sh2Session();
  ~Sh2Session();
  Sh2Session(const Sh2Session&) = delete;
  Sh2Session& operator=(const Sh2Session&) = delete;

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/**
 * @brief Thread-safe, feature-complete driver for the BNO08x 9-DOF sensor hub.
 */
class BNO08X_API Bno085 {
 public:
  /**
   * @brief Startup and runtime policy.
   *
   * Pass to the constructor; values are copied and frozen until close().
   */
  struct BNO08X_API Config {
    /// Sensors enabled during open(); an empty vector means "use the default
    /// streaming set" (see @c enable_default_stream_set).
    std::vector<std::pair<SensorId, ReportInterval>> sensors;

    /// Applied to every entry of @c sensors that requests 0 Hz.
    ReportInterval default_report_interval{kDefaultReportInterval};

    /// The 0x2a report is special: it is the only one the hub runs at 1 kHz.
    ReportInterval gyro_integrated_rv_interval{ReportInterval(1000)};

    /// When @c sensors is empty, open() enables Rotation Vector,
    /// Accelerometer, Gyroscope and Magnetometer at @c default_report_interval.
    bool enable_default_stream_set{true};

    /// Own a background thread that batches IRQs and pumps the CEVA state
    /// machine.  Set false to drive the device from your own loop by calling
    /// service() - the right choice for a realtime or cooperative scheduler.
    bool use_internal_service_thread{true};

    /// Start the service thread from open() (requires
    /// @c use_internal_service_thread).
    bool auto_start_service_thread{true};

    /// Timeout passed to HalInterface::poll() by the service thread.
    std::chrono::milliseconds service_timeout{5};

    /// Upper bound on SHTP transfers drained per service cycle.
    unsigned max_messages_per_service{32};

    /// Toggle NRST before the SHTP handshake so the hub is in a known state.
    bool hardware_reset_on_open{true};

    /// Read and cache sh2_getProdIds() during open().
    bool read_product_ids_on_open{true};

    /// Retry the startup handshake with a bounded reinitialize command when
    /// no unsolicited reset notification arrives in the first window.
    bool reset_recovery_on_open{true};
    /// @brief Refuse every CEVA command until the hub has advertised itself.
    ///
    /// This proof-of-life gate supplements (but does not replace) the patched
    /// driver's finite operation deadlines. Setting false bypasses only the
    /// advertisement check, never ownership, cancellation, or deadlines.
    bool require_advert_before_commands{true};

    /// How long open() waits for the hub's unsolicited reset-complete
    /// advertisement before giving up (or retrying, when reset_recovery_on_open
    /// is set).  Shorten it only for simulators; the hub normally advertises
    /// within a few milliseconds of a clean reset.
    std::chrono::milliseconds advert_timeout{1500};

    /// Fail vs. wait when another device already owns the CEVA session.
    enum class SessionPolicy : std::uint8_t {
      FailFast = 0,       ///< throw std::runtime_error immediately (default)
      WaitUntilReleased = 1,  ///< block until the other session closes
    };
    SessionPolicy session_policy{SessionPolicy::FailFast};

    /// Maximum block time for SessionPolicy::WaitUntilReleased.
    std::chrono::milliseconds session_lease_timeout{5000};

    /// Throw on a negative SH-2 return code instead of returning a status.
    bool throw_on_sh2_error{true};

    /// Keep a mutex-protected snapshot of every report; disable to save the
    /// copies if you only consume the callbacks.
    bool cache_reports{true};

    /// Free-form label used in diagnostics and by Sh2Session.
    std::string name{"bno085"};

    /// Optional dynamic-calibration mask written during open().
    std::optional<DynamicCalibrationConfig> dynamic_calibration;

    /// Optional mounting orientation written to FRS 0x2d3e during open().
    std::optional<Quaternion> system_orientation;

    /// Reject absurd intervals early (0.001 ms .. 10 s).
    static bool isSaneInterval(ReportInterval interval) noexcept;
  };

  using SensorEventCallback = std::function<void(const SensorEvent&)>;
  using ResetCallback = std::function<void(const AsyncEvent&)>;

  /// Construct a device on the default Linux SPI bus (Jetson Orin Nano pins)
  /// with the default streaming configuration.
  Bno085();

  /// Construct a device on the default Linux SPI bus with an explicit policy.
  explicit Bno085(Config config);

  /// Construct a device on a caller-supplied Linux SPI bus.
  Bno085(Config config, const LinuxSpiHalConfig& spi_config);

  /// Construct a device over an arbitrary transport (I2C backend, simulator,
  /// replay of a captured session, MockHal for hardware-free tests).
  explicit Bno085(std::unique_ptr<HalInterface> hal);

  /// Construct a device over an arbitrary transport with an explicit policy.
  Bno085(std::unique_ptr<HalInterface> hal, Config config);

  /// Closes the device if still open and stops the service thread.
  ~Bno085();

  Bno085(const Bno085&) = delete;
  Bno085& operator=(const Bno085&) = delete;
  Bno085(Bno085&&) noexcept;
  Bno085& operator=(Bno085&&) noexcept;

  // ---------------------------------------------------------------------------
  //  Lifecycle
  // ---------------------------------------------------------------------------

  /**
   * @brief Bring the device up: open the transport, reset, handshake, enable
   *        the configured sensors and start the service thread.
   *
   * @throws std::system_error        transport failure
   * @throws Sh2Error                 the hub refused the handshake
   * @throws std::runtime_error       another device owns the CEVA session and
   *                                  the configured SessionPolicy forbids it
   */
  void open();

  /// Idempotent; safe from any thread other than an in-flight transfer.
  void close() noexcept;

  bool isOpen() const noexcept;

  /// Name from Config, used in diagnostics.
  const std::string& name() const noexcept;

  /// The active configuration (copy).
  Config config() const;

  /**
   * @brief Access to the transport for statistics and diagnostics.
   *
   * The device owns the transport object; the pointer is only valid while this
   * Bno085 instance is alive.  Use it to read bus counters, to inject payloads
   * into a MockHal, or to issue a transport-level reset.
   */
  HalInterface* transport() const noexcept;

  /// Transport statistics (device + HAL counters merged).
  Statistics statistics() const;
  void resetStatistics() noexcept;

  // ---------------------------------------------------------------------------
  //  Sensor streaming control
  // ---------------------------------------------------------------------------

  /// Enable @p id at @p interval (0 = disable).  Safe to call while streaming.
  void enableSensor(SensorId id,
                    ReportInterval interval = ReportInterval{kDefaultReportInterval});

  /// Disable @p id and drop it from the enabled set.
  void disableSensor(SensorId id);

  /// Convenience overload: enable a whole set atomically (best effort).
  void configureSensors(const std::vector<std::pair<SensorId, ReportInterval>>& sensors);

  /// The interval last acknowledged by the hub, or kDisabledSensor.
  ReportInterval reportInterval(SensorId id) const;

  /// Full per-sensor configuration round-trip (change sensitivity, wake, ...).
  void setSensorConfig(SensorId id, const SensorConfig& config);
  SensorConfig getSensorConfig(SensorId id) const;

  /// Ask the hub to immediately deliver everything buffered for @p id.
  void flush(SensorId id);

  /// Disable every sensor that this object previously enabled.
  void disableAllSensors() noexcept;

  /// Sensors currently believed to be enabled (updated from hub responses).
  std::vector<SensorId> enabledSensors() const;

  /// True when @p id is enabled and produced a report within @p max_age.
  bool hasFreshData(SensorId id, Microseconds max_age) const;

  // ---------------------------------------------------------------------------
  //  Non-blocking cached getters
  //
  //  Every getter returns std::nullopt until the hub has delivered that report
  //  at least once.  They never block on I/O and never throw.
  // ---------------------------------------------------------------------------

  /// Best available quaternion: the last of RV / AR-VR / GRV / GIRV seen.
  std::optional<QuaternionSample> quaternion() const;
  std::optional<QuaternionSample> rotationVector() const;              ///< 0x05
  std::optional<QuaternionSample> gameRotationVector() const;          ///< 0x08
  std::optional<QuaternionSample> geomagneticRotationVector() const;   ///< 0x09
  std::optional<QuaternionSample> arVrStabilizedRotationVector() const;   ///< 0x28
  std::optional<QuaternionSample> arVrStabilizedGeomagneticVector() const;///< 0x29
  std::optional<GyroIntegratedRvSample> gyroIntegratedRotationVector() const; ///< 0x2a

  /// Roll/pitch/yaw derived from the freshest quaternion, degrees and radians.
  std::optional<EulerAnglesDegrees> euler() const;
  std::optional<EulerAngles> eulerRadians() const;

  std::optional<Vector3Sample> accelerometer() const;        ///< 0x01  [m/s^2]
  std::optional<RawImuSample> rawAccelerometer() const;      ///< 0x14  [ADC]
  std::optional<GyroscopeSample> gyroscope() const;          ///< 0x02  [rad/s]
  std::optional<GyroscopeSample> uncalibratedGyroscope() const; ///< 0x07
  std::optional<RawImuSample> rawGyroscope() const;          ///< 0x15  [ADC]
  std::optional<Vector3Sample> magnetometer() const;         ///< 0x03  [uT]
  std::optional<Vector3Sample> uncalibratedMagnetometer() const; ///< 0x0f
  std::optional<RawImuSample> rawMagnetometer() const;       ///< 0x16  [ADC]
  std::optional<Vector3Sample> linearAcceleration() const;   ///< 0x04  [m/s^2]
  std::optional<Vector3Sample> gravity() const;              ///< 0x06  [m/s^2]

  std::optional<StepCounterSample> stepCounter() const;      ///< 0x11
  std::optional<TapSample> tapDetector() const;              ///< 0x10
  std::optional<StabilitySample> stabilityClassifier() const;   ///< 0x13
  std::optional<ActivitySample> personalActivity() const;    ///< 0x1e
  std::optional<ScalarSample> pressure() const;              ///< 0x0a  [hPa]
  std::optional<ScalarSample> temperature() const;           ///< 0x0e  [C]
  std::optional<ScalarSample> ambientLight() const;          ///< 0x0b  [lux]
  std::optional<ScalarSample> humidity() const;              ///< 0x0c  [%RH]
  std::optional<ScalarSample> proximity() const;             ///< 0x0d  [cm]

  /// Full last-event snapshot for a specific report id.
  std::optional<SensorEvent> lastEvent(SensorId id) const;

  // ---------------------------------------------------------------------------
  //  Callbacks
  // ---------------------------------------------------------------------------

  /// Installed before open(); replacing one while streaming is allowed.
  void setOnSensorEvent(SensorEventCallback callback);
  void clearOnSensorEvent() noexcept;
  void setOnReset(ResetCallback callback);
  void clearOnReset() noexcept;

  /// True when either callback slot is populated (lets the SDK skip copies).
  bool hasObservers() const noexcept;

  // ---------------------------------------------------------------------------
  //  Calibration, tare and the Flash Record System
  // ---------------------------------------------------------------------------

  /// sh2_setTareNow(): rotate the world frame so the current pose becomes the
  /// origin.  @p axes selects the axes, @p basis the source quaternion.
  void setTareNow(AxesMask axes = AxesMask::all(),
                  TareBasis basis = TareBasis::RotationVector);

  /// sh2_clearTare(): undo the running tare without touching flash.
  void clearTare();

  /// sh2_persistTare(): make the current tare survive a power cycle.
  void persistTare();

  /// sh2_setReorientation(): runtime reorientation quaternion (identity clears it).
  void setReorientation(const Quaternion& orientation);

  /// sh2_setCalConfig(): enable/disable the dynamic calibration engine per sensor.
  void setDynamicCalibration(const DynamicCalibrationConfig& cal);
  void setDynamicCalibration(bool accel, bool gyro, bool mag);

  /// sh2_getCalConfig(): read back the active mask.
  DynamicCalibrationConfig dynamicCalibration() const;

  /// sh2_saveDcdNow(): commit the dynamic calibration data to flash.
  void saveDcdNow();

  /// sh2_setDcdAutoSave(): let the hub commit DCD itself when it deems it valid.
  void setDcdAutoSave(bool enabled);

  /// sh2_clearDcdAndReset(): wipe RAM DCD and reboot the hub (destructive).
  void clearDcdAndReset();

  /// sh2_startCal()/sh2_finishCal(): the hub-side simple self-calibration flow.
  void startCalibration(ReportInterval interval);
  CalibrationStatus finishCalibration();

  /// Write the persistent mounting orientation to FRS @c 0x2d3e and reboot the
  /// hub so it takes effect (sh2_setFrs + sh2_reinitialize).
  void setSensorOrientation(const Quaternion& orientation);

  /// Read back FRS @c 0x2d3e.  nullopt when no orientation is stored.
  std::optional<Quaternion> sensorOrientation() const;

  /// Low-level FRS access.  @p words must be <= frs::kMaxFrsWords.
  std::vector<std::uint32_t> readFrs(std::uint16_t record_id) const;
  void writeFrs(std::uint16_t record_id, const std::vector<std::uint32_t>& words);
  /// Deleting a record is a 0-word write, which the hub treats as "restore default".
  void deleteFrs(std::uint16_t record_id);

  // ---------------------------------------------------------------------------
  //  Identity and hub diagnostics
  // ---------------------------------------------------------------------------

  /// Firmware part number / build / version records (cached by open()).
  ProductIds getProductIds();
  /// Version cached during open() if Config::read_product_ids_on_open was set.
  std::optional<ProductIds> cachedProductIds() const;

  OscillatorType oscillatorType() const;
  SensorCounts getCounts(SensorId id) const;
  void clearCounts(SensorId id);
  std::vector<ErrorRecord> getErrors(std::uint8_t severity) const;
  SensorMetadata getMetadata(SensorId id) const;

  // ---------------------------------------------------------------------------
  //  Hub control
  // ---------------------------------------------------------------------------

  /// Full SHTP re-initialisation (equivalent to a soft reboot of the hub).
  void reinitialize();

  /// sh2_devReset()/sh2_devOn()/sh2_devSleep() - the hub-side power states.
  void devReset();
  void devOn();
  void devSleep();

  /// Drive the state machine from the calling thread.  Only meaningful with
  /// Config::use_internal_service_thread == false; @p timeout is spent inside
  /// HalInterface::poll().
  PollResult service(std::chrono::milliseconds timeout);

  /// Blocking helper used by examples: pump the hub for @p duration and return
  /// the number of sensor events delivered.
  std::uint64_t pumpFor(std::chrono::milliseconds duration);

 private:
  friend class Bno085Impl;

  /// Bring the hub to the configured state after the SHTP handshake.
  void applyStartupConfiguration();

  /// Spin the transport until the hub reports its reset-complete advertisement.
  bool waitForReset(std::chrono::milliseconds timeout);

  /// Write FRS 0x2d3e without rebooting the hub (used during open()).
  void writeOrientationRecord(const Quaternion& orientation);

  std::shared_ptr<Bno085Impl> impl_;

  void throwIfError(int code, const char* op, SensorId id = SensorId::Reserved17) const;
};

}  // namespace bno08x

#endif  // BNO08X_BNO085_HPP
