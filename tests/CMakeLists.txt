# =============================================================================
#  tests/CMakeLists.txt - hardware-free unit and pipeline tests (no GoogleTest,
#  so the suite configures identically on a Jetson, a CI container, and a
#  cross-compilation sysroot).
# =============================================================================

# shtp_framing.cpp is compiled into the test binary as well: its symbols are
# hidden inside libbno08x_sdk.so on purpose, and the framing unit tests need
# direct access to them.  Both copies are identical translations, and hidden
# visibility guarantees the linker never sees them as duplicates.
add_executable(bno08x_unit_tests
  ../src/shtp_framing.cpp
  unit/test_main.cpp
  unit/test_types.cpp
  unit/test_euler.cpp
  unit/test_shtp_framing.cpp
  unit/test_hal_config.cpp
  unit/test_bno085_pipeline.cpp
  unit/test_safety.cpp
  unit/test_orientation.cpp
)

target_compile_features(bno08x_unit_tests PRIVATE cxx_std_17)

target_include_directories(bno08x_unit_tests PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/../src"
)

target_link_libraries(bno08x_unit_tests PRIVATE
  bno08x_sdk
  bno08x::compiler_settings
  Threads::Threads
)

if(NOT BNO08X_ENABLE_WERROR)
  # The harness deliberately exercises every error path; warnings from
  # intentionally-wrong inputs are noise.
  target_compile_options(bno08x_unit_tests PRIVATE -Wno-unused-variable)
endif()

add_test(NAME bno08x.unit COMMAND bno08x_unit_tests)
set_tests_properties(bno08x.unit PROPERTIES
  LABELS "unit"
  TIMEOUT 30
)

if(BNO08X_GPIOD_VERSION_MAJOR EQUAL 1)
  add_executable(bno08x_transport_faults transport_faults.cpp
    ../src/linux_spi_hal.cpp ../src/shtp_framing.cpp ../src/hal_interface.cpp)
  target_include_directories(bno08x_transport_faults PRIVATE
    "${PROJECT_SOURCE_DIR}/include" "${PROJECT_BINARY_DIR}/include")
  target_link_libraries(bno08x_transport_faults PRIVATE Bno08x::gpiod
    bno08x::compiler_settings Threads::Threads)
  target_link_options(bno08x_transport_faults PRIVATE
    -Wl,--wrap=open -Wl,--wrap=close -Wl,--wrap=ioctl)
  add_test(NAME bno08x.transport_faults COMMAND bno08x_transport_faults)
  set_tests_properties(bno08x.transport_faults PROPERTIES TIMEOUT 10)
endif()
