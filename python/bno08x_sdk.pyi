"""
Type stubs for the ``bno08x_sdk`` pybind11 extension module.

The module wraps the native C++17 library ``libbno08x_sdk``.  Everything that
can block the bus releases the GIL; every cached getter is served from a
mutex-protected snapshot and never performs I/O.

This file is the canonical reference for the Python API.  It is intentionally
verbose: editors (pyright, mypy, PyCharm) resolve every attribute of the
compiled module from here.

@license MIT
@copyright 2026 Winston Chou
"""

from __future__ import annotations

import array
from enum import Enum, IntEnum
from typing import Callable, Iterator, List, Optional, Sequence, Tuple, Union

__version__: str
sh2_version: str
max_spi_speed_hz: int

# -----------------------------------------------------------------------------
# Enums
# -----------------------------------------------------------------------------

class SensorId(IntEnum):
    ACCELEROMETER = 0x01
    GYROSCOPE = 0x02
    MAGNETOMETER = 0x03
    LINEAR_ACCELERATION = 0x04
    ROTATION_VECTOR = 0x05
    GRAVITY = 0x06
    GYROSCOPE_UNCALIBRATED = 0x07
    GAME_ROTATION_VECTOR = 0x08
    GEOMAGNETIC_ROTATION_VECTOR = 0x09
    PRESSURE = 0x0A
    AMBIENT_LIGHT = 0x0B
    HUMIDITY = 0x0C
    PROXIMITY = 0x0D
    TEMPERATURE = 0x0E
    MAGNETOMETER_UNCALIBRATED = 0x0F
    TAP_DETECTOR = 0x10
    STEP_COUNTER = 0x11
    SIGNIFICANT_MOTION = 0x12
    STABILITY_CLASSIFIER = 0x13
    ACCELEROMETER_RAW = 0x14
    GYROSCOPE_RAW = 0x15
    MAGNETOMETER_RAW = 0x16
    STEP_DETECTOR = 0x18
    SHAKE_DETECTOR = 0x19
    FLIP_DETECTOR = 0x1A
    PICKUP_DETECTOR = 0x1B
    STABILITY_DETECTOR = 0x1C
    PERSONAL_ACTIVITY_CLASSIFIER = 0x1E
    SLEEP_DETECTOR = 0x1F
    TILT_DETECTOR = 0x20
    POCKET_DETECTOR = 0x21
    CIRCLE_DETECTOR = 0x22
    HEART_RATE_MONITOR = 0x23
    ARVR_STABILIZED_ROTATION_VECTOR = 0x28
    ARVR_STABILIZED_GEOMAGNETIC_VECTOR = 0x29
    GYRO_INTEGRATED_ROTATION_VECTOR = 0x2A
    DEAD_RECKONING_POSE = 0x2D
    WHEEL_ENCODER = 0x2E

class SensorAccuracy(IntEnum):
    UNRELIABLE = 0
    LOW = 1
    MEDIUM = 2
    HIGH = 3

class StabilityClass(IntEnum):
    UNKNOWN = 0
    ON_TABLE = 1
    STATIONARY = 2
    STABLE = 3
    MOTION = 4

class ActivityState(IntEnum):
    UNKNOWN = 0
    IN_VEHICLE = 1
    ON_BICYCLE = 2
    ON_FOOT = 3
    STILL = 4
    TILTING = 5
    WALKING = 6
    RUNNING = 7

class TareBasis(IntEnum):
    ROTATION_VECTOR = 0
    GAMING_ROTATION_VECTOR = 1
    GEOMAGNETIC_ROTATION_VECTOR = 2

class OscillatorType(IntEnum):
    INTERNAL = 0
    EXTERNAL_CRYSTAL = 1
    EXTERNAL_CLOCK = 2

class CalibrationStatus(IntEnum):
    SUCCESS = 0
    NO_ZRO = 1
    NO_STATIONARY_DETECTION = 2
    ROTATION_OUTSIDE_SPEC = 3
    ZRO_OUTSIDE_SPEC = 4
    ZGO_OUTSIDE_SPEC = 5
    GYRO_GAIN_OUTSIDE_SPEC = 6
    GYRO_PERIOD_OUTSIDE_SPEC = 7
    GYRO_DROPS_OUTSIDE_SPEC = 8

class AsyncEventKind(IntEnum):
    RESET = 0
    SHTP_TX_DISCARD = 1
    SHTP_SHORT_FRAGMENT = 2
    SHTP_TOO_LARGE_PAYLOADS = 3
    SHTP_BAD_RX_CHAN = 4
    SHTP_BAD_TX_CHAN = 5
    SHTP_BAD_FRAGMENT = 6
    SHTP_BAD_SEQUENCE = 7
    SHTP_INTERRUPTED_PAYLOAD = 8
    GET_FEATURE_RESPONSE = 9

# -----------------------------------------------------------------------------
# Geometry and samples
# -----------------------------------------------------------------------------

class Vector3:
    """3-axis physical quantity in sensor-frame coordinates."""

    x: float
    y: float
    z: float

    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None: ...
    def norm(self) -> float: ...
    def normalized(self) -> "Vector3": ...
    def is_sane(self) -> bool: ...
    def __iter__(self) -> Iterator[float]: ...
    def __repr__(self) -> str: ...

class Quaternion:
    """Unit quaternion ordered ``(w, x, y, z)``."""

    w: float
    x: float
    y: float
    z: float

    def __init__(self, w: float = 1.0, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None: ...
    def norm(self) -> float: ...
    def normalized(self) -> "Quaternion": ...
    def is_sane(self) -> bool: ...
    @staticmethod
    def identity() -> "Quaternion": ...
    def __repr__(self) -> str: ...

class EulerAngles:
    roll: float
    pitch: float
    yaw: float

    def __init__(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> None: ...
    def degrees(self) -> "EulerAnglesDegrees": ...

class EulerAnglesDegrees:
    """Roll, pitch and yaw in degrees (CEVA euler.c convention)."""

    roll: float
    pitch: float
    yaw: float

    def __init__(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> None: ...
    def radians(self) -> EulerAngles: ...
    def __repr__(self) -> str: ...

class AxesMask:
    bits: int

    def __init__(self, bits: int = 0) -> None: ...
    @staticmethod
    def all() -> "AxesMask": ...
    @staticmethod
    def axes(x: bool, y: bool, z: bool) -> "AxesMask": ...
    def has_x(self) -> bool: ...
    def has_y(self) -> bool: ...
    def has_z(self) -> bool: ...
    def empty(self) -> bool: ...
    def __bool__(self) -> bool: ...

class TapFlags:
    bits: int

    def __init__(self, bits: int = 0) -> None: ...
    def has_x(self) -> bool: ...
    def has_y(self) -> bool: ...
    def has_z(self) -> bool: ...
    def is_positive_direction(self) -> bool: ...
    def is_double_tap(self) -> bool: ...
    def primary_axis(self) -> SensorId: ...
    def __str__(self) -> str: ...

class SampleInfo:
    sequence: int
    accuracy: SensorAccuracy

    @property
    def device_timestamp_us(self) -> int: ...
    @property
    def host_timestamp_ns(self) -> int: ...

class QuaternionSample(SampleInfo):
    quaternion: Quaternion
    accuracy_estimate_rad: float

    def euler_degrees(self) -> EulerAnglesDegrees: ...
    def euler_radians(self) -> EulerAngles: ...

class Vector3Sample(SampleInfo):
    value: Vector3

class GyroscopeSample(SampleInfo):
    value: Vector3
    bias: Vector3
    has_bias: bool

class RawImuSample(SampleInfo):
    x: int
    y: int
    z: int
    temperature: int
    device_tick: int
    has_temperature: bool

    def as_vector(self) -> Vector3: ...

class GyroIntegratedRvSample(SampleInfo):
    quaternion: Quaternion
    angular_velocity: Vector3

class StepCounterSample(SampleInfo):
    latency_us: int
    steps: int

class TapSample(SampleInfo):
    flags: TapFlags

class StabilitySample(SampleInfo):
    classification: StabilityClass

class ActivitySample(SampleInfo):
    page: int
    last_page: bool
    most_likely_state: ActivityState
    confidence: List[int]

class ScalarSample(SampleInfo):
    value: float

class SensorEvent:
    id: SensorId
    sequence: int
    accuracy: SensorAccuracy
    quaternion: Quaternion
    accuracy_estimate_rad: float
    vector: Vector3
    bias: Vector3
    has_bias: bool
    raw: RawImuSample
    step: StepCounterSample
    tap: TapSample
    stability: StabilitySample
    activity: ActivitySample
    gyro_integrated: GyroIntegratedRvSample
    scalar: ScalarSample

    @property
    def device_timestamp_us(self) -> int: ...
    @property
    def host_timestamp_ns(self) -> int: ...
    def as_quaternion(self) -> QuaternionSample: ...
    def as_vector3(self) -> Vector3Sample: ...
    def as_gyroscope(self) -> GyroscopeSample: ...
    def __repr__(self) -> str: ...

class AsyncEvent:
    kind: AsyncEventKind
    raw_event_id: int
    shtp_code: int
    sensor_id: SensorId

# -----------------------------------------------------------------------------
# Configuration records
# -----------------------------------------------------------------------------

class SensorConfig:
    report_interval_us: int
    change_sensitivity_enabled: bool
    change_sensitivity_relative: bool
    wakeup_enabled: bool
    always_on_enabled: bool
    sniff_enabled: bool
    change_sensitivity: int
    sensor_specific: int

class DynamicCalibrationConfig:
    accel: bool
    gyro: bool
    mag: bool
    planar: bool
    on_table: bool

    def to_cal_mask(self) -> int: ...
    @staticmethod
    def from_cal_mask(mask: int) -> "DynamicCalibrationConfig": ...

class Statistics:
    shtp_transfers_read: int
    shtp_bytes_read: int
    shtp_transfers_written: int
    shtp_bytes_written: int
    irq_events: int
    irq_spurious: int
    read_errors: int
    write_errors: int
    malformed_headers: int
    payload_too_large: int
    sensor_events: int
    service_cycles: int

    def reset(self) -> None: ...

class SensorCounts:
    offered: int
    accepted: int
    on: int
    attempted: int

class ErrorRecord:
    severity: int
    sequence: int
    source: int
    error: int
    module: int
    code: int

class SensorMetadata:
    motion_engine_version: int
    motion_hub_version: int
    sensor_hub_version: int
    range: int
    resolution: int
    min_period_us: int
    max_period_us: int
    vendor_id: str

class ProductIdEntry:
    reset_cause: int
    version_major: int
    version_minor: int
    version_patch: int
    part_number: int
    build_number: int

    def version_string(self) -> str: ...

class ProductIds:
    entries: List[ProductIdEntry]
    @property
    def num_entries(self) -> int: ...

    def summary(self) -> str: ...
    def __len__(self) -> int: ...
    def __getitem__(self, index: int) -> ProductIdEntry: ...

# -----------------------------------------------------------------------------
# Transports
# -----------------------------------------------------------------------------

class SpiReadMode(Enum):
    HeaderPeek = 0
    FixedWindow = 1

class LinuxSpiHalConfig:
    spidev_path: str
    gpio_chip_path: str
    hintn_line_offset: int
    nrst_line_offset: int
    wake_line_offset: int
    hintn_line_name: str
    nrst_line_name: str
    wake_line_name: str
    max_speed_hz: int
    read_mode: SpiReadMode
    read_window_bytes: int
    io_ready_timeout_ms: int
    spi_mode: int
    allow_non_mode3: bool
    bits_per_word: int
    lsb_first: bool
    gpio_consumer: str
    hintn_debounce_us: int
    control_reset: bool
    reset_open_drain: bool
    reset_assert_ms: int
    reset_release_wait_ms: int
    boot_wait_timeout_ms: int
    idle_sleep_us: int
    write_guard_us: int
    event_batch_size: int
    verbose_bring_up: bool

    @staticmethod
    def jetson_orin_nano() -> "LinuxSpiHalConfig": ...
    @staticmethod
    def raspberry_pi() -> "LinuxSpiHalConfig": ...
    def validate(self) -> Tuple[bool, str, bool]: ...

class LinuxI2cHalConfig:
    device_path: str
    address: int
    gpio_chip_path: str
    hintn_line_offset: int
    nrst_line_offset: int
    reset_open_drain: bool
    reset_release_wait_ms: int
    continuation_timeout_ms: int
    verbose_bring_up: bool
    def __init__(self) -> None: ...
    def validate(self) -> None: ...

class LinuxUartHalConfig:
    device_path: str
    baud_rate: int
    inter_byte_delay_us: int
    max_queued_transfers: int
    write_timeout_ms: int
    bsn_validity_override_ms: int
    allow_missing_bsn_timeout: bool
    exclusive: bool
    verbose_bring_up: bool
    def __init__(self) -> None: ...
    def validate(self) -> None: ...

class HalInterface:
    def open(self) -> None: ...
    def close(self) -> None: ...
    def is_open(self) -> bool: ...
    def get_time_us(self) -> int: ...
    def reset(self) -> None: ...
    def data_ready(self) -> bool: ...
    def name(self) -> str: ...
    def describe(self) -> str: ...
    def poll(self, timeout_ms: int = 5, max_messages: int = 32) -> Tuple[int, bool, int]: ...

class LinuxSpiHal(HalInterface):
    def __init__(self, config: LinuxSpiHalConfig) -> None: ...
    def statistics(self) -> Statistics: ...
    def reset_statistics(self) -> None: ...
    def last_errno(self) -> int: ...

class LinuxI2cHal(HalInterface):
    def __init__(self, config: LinuxI2cHalConfig) -> None: ...
    def statistics(self) -> Statistics: ...
    def reset_statistics(self) -> None: ...
    def last_errno(self) -> int: ...

class LinuxUartHal(HalInterface):
    def __init__(self, config: LinuxUartHalConfig) -> None: ...
    def statistics(self) -> Statistics: ...
    def reset_statistics(self) -> None: ...
    def last_errno(self) -> int: ...

class MockHalConfig:
    """Knobs for the hardware-free transport."""
    auto_open: bool
    advertises: bool
    emulates_hub: bool
    clock_step_us: int
    transfer_latency_us: int
    def __init__(self) -> None: ...

class MockHal(HalInterface):
    def __init__(self, config: MockHalConfig = ...) -> None: ...
    def queue_advert(self) -> None:
        """Queue the EXEC-channel reset-complete advertisement."""
    def has_advertised(self) -> bool: ...
    def set_hub_emulation(self, enabled: bool) -> None: ...
    @property
    def hub_state(self) -> Tuple[int, int, int, int, bool, bool, bool]:
        """(tares, dcd_saves, tare_axes, tare_basis, cal_accel, cal_gyro, cal_mag)."""
    def hub_sensor_config(self, sensor_id: int) -> List[int]: ...
    def push_payload(self, payload: Sequence[int], channel: int = 3) -> None: ...
    def push_transfer(self, raw_transfer: Sequence[int]) -> None: ...
    def pending_transfers(self) -> int: ...
    def written_transfers(self) -> List[List[int]]: ...
    def raise_irq(self, events: int = 1) -> None: ...
    def set_data_ready(self, ready: bool) -> None: ...
    def set_next_read_throws(self, enabled: bool) -> None: ...
    def reset_count(self) -> int: ...

# -----------------------------------------------------------------------------
# Device
# -----------------------------------------------------------------------------

SensorSpec = Tuple[SensorId, int]

class Bno085Config:
    class SessionPolicy(IntEnum):
        FAIL_FAST = 0
        WAIT_UNTIL_RELEASED = 1
    sensors: List[SensorSpec]
    default_report_interval_us: int
    gyro_integrated_rv_interval_us: int
    service_timeout_ms: int
    advert_timeout_ms: int
    session_lease_timeout_ms: int
    dynamic_calibration: Optional[DynamicCalibrationConfig]
    system_orientation: Optional[Quaternion]
    enable_default_stream_set: bool
    use_internal_service_thread: bool
    auto_start_service_thread: bool
    max_messages_per_service: int
    hardware_reset_on_open: bool
    read_product_ids_on_open: bool
    reset_recovery_on_open: bool
    require_advert_before_commands: bool
    throw_on_sh2_error: bool
    cache_reports: bool
    name: str
    session_policy: SessionPolicy

    def __init__(self) -> None: ...

SessionPolicy = Bno085Config.SessionPolicy

class Sh2Error(RuntimeError):
    """Raised when the hub or the CEVA protocol layer rejects an operation."""

SensorCallback = Callable[[SensorEvent], None]
ResetCallback = Callable[[AsyncEvent], None]

class Bno085:
    """Thread-safe driver for a single BNO08x sensor hub."""

    def __init__(
        self,
        config: Bno085Config,
        spi_config: LinuxSpiHalConfig = ...,
    ) -> None: ...
    def open(self) -> None: ...
    def close(self) -> None: ...
    def is_open(self) -> bool: ...
    @property
    def name(self) -> str: ...
    @property
    def transport(self) -> HalInterface: ...
    def config(self) -> Bno085Config: ...
    def statistics(self) -> Statistics: ...
    def reset_statistics(self) -> None: ...

    # streaming
    def enable_sensor(self, sensor: SensorId, interval_us: int = 10000) -> None: ...
    def disable_sensor(self, sensor: SensorId) -> None: ...
    def configure_sensors(self, sensors: Sequence[SensorSpec]) -> None: ...
    def set_sensor_config(self, sensor: SensorId, config: SensorConfig) -> None: ...
    def get_sensor_config(self, sensor: SensorId) -> SensorConfig: ...
    def report_interval(self, sensor: SensorId) -> int: ...
    def flush(self, sensor: SensorId) -> None: ...
    def disable_all_sensors(self) -> None: ...
    def enabled_sensors(self) -> List[SensorId]: ...
    def has_fresh_data(self, sensor: SensorId, max_age_us: int) -> bool: ...

    # cached, non-blocking getters
    def get_quaternion(self) -> Optional[QuaternionSample]: ...
    def get_euler(self) -> Optional[EulerAnglesDegrees]: ...
    def get_euler_radians(self) -> Optional[EulerAngles]: ...
    def get_rotation_vector(self) -> Optional[QuaternionSample]: ...
    def get_game_rotation_vector(self) -> Optional[QuaternionSample]: ...
    def get_geomagnetic_rotation_vector(self) -> Optional[QuaternionSample]: ...
    def get_arvr_stabilized_rotation_vector(self) -> Optional[QuaternionSample]: ...
    def get_arvr_stabilized_geomagnetic_vector(self) -> Optional[QuaternionSample]: ...
    def get_gyro_integrated_rotation_vector(self) -> Optional[GyroIntegratedRvSample]: ...
    def get_accelerometer(self) -> Optional[Vector3Sample]: ...
    def get_accelerometer_raw(self) -> Optional[RawImuSample]: ...
    def get_gyroscope(self) -> Optional[GyroscopeSample]: ...
    def get_gyroscope_uncalibrated(self) -> Optional[GyroscopeSample]: ...
    def get_gyroscope_raw(self) -> Optional[RawImuSample]: ...
    def get_magnetometer(self) -> Optional[Vector3Sample]: ...
    def get_magnetometer_uncalibrated(self) -> Optional[Vector3Sample]: ...
    def get_magnetometer_raw(self) -> Optional[RawImuSample]: ...
    def get_linear_acceleration(self) -> Optional[Vector3Sample]: ...
    def get_gravity(self) -> Optional[Vector3Sample]: ...
    def get_step_counter(self) -> Optional[StepCounterSample]: ...
    def get_tap(self) -> Optional[TapSample]: ...
    def get_stability(self) -> Optional[StabilitySample]: ...
    def get_personal_activity(self) -> Optional[ActivitySample]: ...
    def get_pressure(self) -> Optional[ScalarSample]: ...
    def get_temperature(self) -> Optional[ScalarSample]: ...
    def get_ambient_light(self) -> Optional[ScalarSample]: ...
    def get_humidity(self) -> Optional[ScalarSample]: ...
    def get_proximity(self) -> Optional[ScalarSample]: ...
    def get_last_event(self, sensor: SensorId) -> Optional[SensorEvent]: ...

    # callbacks
    def set_on_sensor_event(self, callback: Optional[SensorCallback]) -> int: ...
    def set_on_reset(self, callback: Optional[ResetCallback]) -> int: ...
    def clear_callback(self, callback_id: int) -> bool: ...
    def has_observers(self) -> bool: ...

    # calibration / tare / FRS
    def set_tare_now(self, axes: AxesMask = ..., basis: TareBasis = ...) -> None: ...
    def clear_tare(self) -> None: ...
    def persist_tare(self) -> None: ...
    def set_reorientation(self, orientation: Quaternion) -> None: ...
    def set_dynamic_calibration(
        self, accel: bool, gyro: bool, mag: bool
    ) -> None: ...
    def configure_dynamic_calibration(
        self, config: DynamicCalibrationConfig
    ) -> None: ...
    def dynamic_calibration(self) -> DynamicCalibrationConfig: ...
    def save_dcd_now(self) -> None: ...
    def set_dcd_auto_save(self, enabled: bool) -> None: ...
    def clear_dcd_and_reset(self) -> None: ...
    def start_calibration(self, interval_us: int) -> None: ...
    def finish_calibration(self) -> CalibrationStatus: ...
    def set_sensor_orientation(self, orientation: Quaternion) -> None: ...
    def get_sensor_orientation(self) -> Optional[Quaternion]: ...
    def read_frs(self, record_id: int) -> List[int]: ...
    def write_frs(self, record_id: int, words: Sequence[int]) -> None: ...
    def delete_frs(self, record_id: int) -> None: ...

    # identity / diagnostics
    def get_product_ids(self) -> ProductIds: ...
    def cached_product_ids(self) -> Optional[ProductIds]: ...
    def oscillator_type(self) -> OscillatorType: ...
    def get_counts(self, sensor: SensorId) -> SensorCounts: ...
    def clear_counts(self, sensor: SensorId) -> None: ...
    def get_errors(self, severity: int = 0) -> List[ErrorRecord]: ...
    def get_metadata(self, sensor: SensorId) -> SensorMetadata: ...

    # hub control
    def reinitialize(self) -> None: ...
    def dev_reset(self) -> None: ...
    def dev_on(self) -> None: ...
    def dev_sleep(self) -> None: ...
    def service(self, timeout_ms: int = 5) -> Tuple[int, bool, int]: ...
    def pump_for(self, duration_ms: int) -> int: ...

    def __enter__(self) -> "Bno085": ...
    def __exit__(self, exc_type, exc_value, traceback) -> bool: ...

# -----------------------------------------------------------------------------
# Module functions
# -----------------------------------------------------------------------------

def quaternion_to_euler(q: Quaternion, radians: bool = False) -> Union[EulerAnglesDegrees, EulerAngles]:
    """Aerospace intrinsic-ZYX Euler angles (roll +X, pitch +Y, yaw +Z)."""
def hub_quaternion_to_euler(q: Quaternion, radians: bool = False) -> Union[EulerAnglesDegrees, EulerAngles]:
    """CEVA euler.c convention: names shuffled, yaw is a compass bearing."""
def quaternion_to_euler_radians(q: Quaternion) -> EulerAngles: ...
def euler_to_quaternion(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Quaternion: ...
def sensor_id_from_raw(raw: int) -> SensorId: ...
def sensor_id_to_raw(sensor: SensorId) -> int: ...
def sensor_name(sensor: SensorId) -> str: ...
def is_quaternion_report(sensor: SensorId) -> bool: ...
def is_vector_report(sensor: SensorId) -> bool: ...
def is_event_report(sensor: SensorId) -> bool: ...
def open_device(
    spi_config: LinuxSpiHalConfig, config: Bno085Config = ...
) -> Bno085:
    """Build the transport, open the hub and return a device ready to stream."""
def create_i2c_device(i2c_config: LinuxI2cHalConfig, config: Bno085Config) -> Bno085: ...
def create_uart_device(
    uart_config: LinuxUartHalConfig, config: Bno085Config
) -> Bno085: ...

def create_device(
    spi_config: LinuxSpiHalConfig,
    config: Bno085Config = ...,
) -> Bno085:
    """Construct without opening; call :meth:`Bno085.open` yourself."""
def create_mock_device(
    config: Bno085Config = ...,
    transport_config: Optional[MockHalConfig] = ...,
) -> Bno085:
    """Device backed by :class:`MockHal`, for hardware-free development."""
def session_state() -> Tuple[int, int, str]:
    """(registered, opened, active_device_name) for the process-wide session."""
max_spi_speed_hz: int
__version__: str
sh2_version: str
def sh2_driver_version() -> str: ...  # deprecated alias of sh2_version
def clear_callbacks() -> None: ...

__all__ = [
    "ActivitySample",
    "ActivityState",
    "AsyncEvent",
    "AsyncEventKind",
    "AxesMask",
    "Bno085",
    "Bno085Config",
    "CalibrationStatus",
    "DynamicCalibrationConfig",
    "ErrorRecord",
    "EulerAngles",
    "EulerAnglesDegrees",
    "HalInterface",
    "LinuxI2cHal",
    "LinuxI2cHalConfig",
    "create_i2c_device",
    "LinuxSpiHal",
    "LinuxSpiHalConfig",
    "LinuxUartHalConfig",
    "LinuxUartHal",
    "create_uart_device",
    "SpiReadMode",
    "MockHal",
    "OscillatorType",
    "ProductIdEntry",
    "ProductIds",
    "Quaternion",
    "QuaternionSample",
    "RawImuSample",
    "SampleInfo",
    "ScalarSample",
    "SensorAccuracy",
    "SensorConfig",
    "SensorCounts",
    "SensorEvent",
    "SensorId",
    "SensorMetadata",
    "SessionPolicy",
    "Sh2Error",
    "StabilityClass",
    "StabilitySample",
    "Statistics",
    "StepCounterSample",
    "TapFlags",
    "TapSample",
    "TareBasis",
    "Vector3",
    "Vector3Sample",
    "GyroIntegratedRvSample",
    "clear_callbacks",
    "euler_to_quaternion",
    "is_event_report",
    "is_quaternion_report",
    "is_vector_report",
    "library_version",
    "max_spi_speed_hz",
    "open_device",
    "quaternion_to_euler",
    "quaternion_to_euler_radians",
    "sensor_id_from_raw",
    "sensor_id_to_raw",
    "sensor_name",
    "session_state",
    "sh2_driver_version",
]
