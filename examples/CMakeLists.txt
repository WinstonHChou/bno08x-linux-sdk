# =============================================================================
#  examples/CMakeLists.txt
#
#  Two demonstration programs: a native C++ streaming example and (when the
#  Python bindings are enabled) a Python example that can be run directly from
#  the build tree.
# =============================================================================

add_executable(cpp_basic_imu cpp_basic_imu.cpp)
target_compile_features(cpp_basic_imu PRIVATE cxx_std_17)
target_link_libraries(cpp_basic_imu PRIVATE
  bno08x_sdk
  bno08x::compiler_settings
  Threads::Threads
)
set_target_properties(cpp_basic_imu PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/examples"
  FOLDER "bno08x_sdk/examples"
)

if(BNO08X_INSTALL)
  install(TARGETS cpp_basic_imu
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}/bno08x_sdk"
  )
endif()

add_executable(cpp_uart_imu cpp_uart_imu.cpp)
target_compile_features(cpp_uart_imu PRIVATE cxx_std_17)
target_link_libraries(cpp_uart_imu PRIVATE bno08x_sdk bno08x::compiler_settings Threads::Threads)
set_target_properties(cpp_uart_imu PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/examples"
  FOLDER "bno08x_sdk/examples")
if(BNO08X_INSTALL)
  install(TARGETS cpp_uart_imu RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}/bno08x_sdk")
endif()

add_executable(cpp_i2c_imu cpp_i2c_imu.cpp)
target_compile_features(cpp_i2c_imu PRIVATE cxx_std_17)
target_link_libraries(cpp_i2c_imu PRIVATE bno08x_sdk bno08x::compiler_settings Threads::Threads)
set_target_properties(cpp_i2c_imu PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/examples"
  FOLDER "bno08x_sdk/examples")
if(BNO08X_INSTALL)
  install(TARGETS cpp_i2c_imu RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}/bno08x_sdk")
endif()

# ---------------------------------------------------------------------------
# The Python example is exercised by `ctest` only when the bindings and an
# interpreter are both available; it never requires hardware because the SDK's
# MockHal path is used when --mock is passed.
# ---------------------------------------------------------------------------
if(BUILD_PYTHON_BINDINGS)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME bno08x.example.python
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/python_basic_imu.py" --help
    )
    set_tests_properties(bno08x.example.python PROPERTIES
      LABELS "example"
      TIMEOUT 60
    )
  endif()
endif()
