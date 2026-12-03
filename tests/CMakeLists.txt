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
  ../src/uart_framing.cpp
  unit/test_main.cpp
  unit/test_types.cpp
  unit/test_euler.cpp
  unit/test_shtp_framing.cpp
  unit/test_hal_config.cpp
  unit/test_bno085_pipeline.cpp
  unit/test_safety.cpp
  unit/test_transport_errors.cpp
  unit/test_uart.cpp
  unit/test_orientation.cpp
)

target_compile_features(bno08x_unit_tests PRIVATE cxx_std_17)
target_compile_definitions(bno08x_unit_tests PRIVATE
  BNO08X_TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")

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

# Optional stdlib-only CLI test; the native SDK itself never requires Python.
if(TARGET cpp_uart_imu AND NOT CMAKE_CROSSCOMPILING)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME bno08x.uart_capture
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/uart_capture.py" "$<TARGET_FILE:cpp_uart_imu>")
    set_tests_properties(bno08x.uart_capture PROPERTIES TIMEOUT 15 LABELS "transport;example")
    add_test(NAME bno08x.uart_probe
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/uart_probe.py")
    set_tests_properties(bno08x.uart_probe PROPERTIES TIMEOUT 150 LABELS "transport;example")
  endif()
endif()

if(TARGET cpp_i2c_imu)
  add_test(NAME bno08x.i2c_cli_help COMMAND cpp_i2c_imu --help)
  set_tests_properties(bno08x.i2c_cli_help PROPERTIES LABELS "example" TIMEOUT 5)
endif()

if(BNO08X_GPIOD_VERSION_MAJOR EQUAL 1)
  add_executable(bno08x_i2c_transport i2c_transport.cpp unit/test_main.cpp
    ../src/linux_i2c_hal.cpp ../src/shtp_framing.cpp)
  target_include_directories(bno08x_i2c_transport PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(bno08x_i2c_transport PRIVATE bno08x_sdk Bno08x::gpiod bno08x::compiler_settings)
  target_link_options(bno08x_i2c_transport PRIVATE
    -Wl,--wrap=open -Wl,--wrap=close -Wl,--wrap=ioctl -Wl,--wrap=read -Wl,--wrap=write)
  add_test(NAME bno08x.i2c_transport COMMAND bno08x_i2c_transport)
  set_tests_properties(bno08x.i2c_transport PROPERTIES LABELS "transport" TIMEOUT 10)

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
