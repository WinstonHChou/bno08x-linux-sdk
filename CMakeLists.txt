# =============================================================================
#  bno08x-linux-sdk
#  Experimental C++17 SDK for the BNO08x (CEVA SH-2) sensor hub over SPI on
#  Linux SBCs, built on the official ceva-dsp/sh2 driver.
#
#  Core library: libbno08x_sdk      -> zero Python dependencies
#  Extension:    bno08x_sdk (pybind11 module, see python/)
#
#  Licensed under the MIT License (see LICENSE).
# =============================================================================
cmake_minimum_required(VERSION 3.22)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

project(bno08x_sdk
  VERSION 1.0.0
  DESCRIPTION "Experimental C++17 SDK for BNO08x/SH-2 sensor hubs on Linux SPI"
  HOMEPAGE_URL "https://github.com/winston-chou/bno08x-linux-sdk"
  LANGUAGES C CXX
)

# -----------------------------------------------------------------------------
# User-facing options
# -----------------------------------------------------------------------------
# scikit-build-core exports SKBUILD_PROJECT_NAME when building a wheel.
if(DEFINED SKBUILD_PROJECT_NAME)
  set(BNO08X_PYTHON_DEFAULT ON)
else()
  set(BNO08X_PYTHON_DEFAULT OFF)
endif()

option(BUILD_PYTHON_BINDINGS "Build the pybind11 Python extension module" "${BNO08X_PYTHON_DEFAULT}")
option(BUILD_EXAMPLES        "Build the C++ example applications"          ON)

# A Python wheel must be self-contained: a wheel-carried extension module linked
# against libbno08x_sdk.so.1 would fail to import on the user's machine because
# the shared library is not installed.  For wheel builds the SDK is therefore
# compiled as a static archive and absorbed into the extension.  This is forced
# into the cache so a stale configure cannot silently undo it.
if(DEFINED SKBUILD_PROJECT_NAME)
  set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build libbno08x_sdk as a static archive" FORCE)
else()
  option(BUILD_SHARED_LIBS "Build libbno08x_sdk as a shared library" ON)
endif()
option(BNO08X_BUILD_TESTS    "Build and register the unit test suite"      ON)
option(BNO08X_ENABLE_WERROR  "Treat compiler warnings as errors"           OFF)
option(BNO08X_INSTALL        "Install the library and CMake package"       ON)
option(BNO08X_USE_SYSTEM_SH2 "Link against an already-installed CEVA sh2"  OFF)
option(BNO08X_WITH_MOCK_HAL  "Ship the hardware-free MockHal transport"     ON)

set(BNO08X_SH2_TAG "v1.4.0" CACHE STRING "Git tag of ceva-dsp/sh2 to fetch")
set(BNO08X_SH2_URL "https://github.com/ceva-dsp/sh2.git" CACHE STRING "Git URL of ceva-dsp/sh2")
set(BNO08X_SH2_SOURCE_DIR "" CACHE PATH "Use a local CEVA sh2 source tree instead of FetchContent")
set(BNO08X_MAX_SPI_SPEED_HZ 3000000 CACHE STRING "Hard ceiling for the SPI clock [Hz]")

if(BNO08X_MAX_SPI_SPEED_HZ LESS 100000 OR BNO08X_MAX_SPI_SPEED_HZ GREATER 10000000)
  message(FATAL_ERROR "BNO08X_MAX_SPI_SPEED_HZ must be between 100000 and 10000000 Hz")
endif()

# -----------------------------------------------------------------------------
# Build environment modules
# -----------------------------------------------------------------------------
include(CMakePackageConfigHelpers)
include(GNUInstallDirs)
include(Bno08xCompilerSettings)
include(Bno08xFetchSh2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(CMAKE_INCLUDE_CURRENT_DIR OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)

# -----------------------------------------------------------------------------
# CEVA SH-2 driver (pinned upstream release, built as a private static object)
# -----------------------------------------------------------------------------
bno08x_provide_sh2()
if(NOT BNO08X_SANITIZER STREQUAL "none")
  target_compile_options(bno08x_sh2 PRIVATE -fsanitize=${BNO08X_SANITIZER}
    -fno-omit-frame-pointer -g)
endif()

# -----------------------------------------------------------------------------
# Core C++ SDK: libbno08x_sdk  (zero Python dependencies)
# -----------------------------------------------------------------------------
set(BNO08X_PUBLIC_HEADERS
  include/bno08x/types.hpp
  include/bno08x/hal_interface.hpp
  include/bno08x/linux_spi_hal.hpp
  include/bno08x/linux_uart_hal.hpp
  include/bno08x/linux_i2c_hal.hpp
  include/bno08x/bno085.hpp
)
if(BNO08X_WITH_MOCK_HAL)
  list(APPEND BNO08X_PUBLIC_HEADERS include/bno08x/mock_hal.hpp)
endif()

set(BNO08X_SOURCES
  src/types.cpp
  src/hal_interface.cpp
  src/shtp_framing.cpp
  src/sh2_bridge.cpp
  src/linux_spi_hal.cpp
  src/linux_uart_hal.cpp
  src/linux_i2c_hal.cpp
  src/uart_framing.cpp
  src/bno085.cpp
)
if(BNO08X_WITH_MOCK_HAL)
  list(APPEND BNO08X_SOURCES src/mock_hal.cpp)
endif()

add_library(bno08x_sdk ${BNO08X_SOURCES})
add_library(bno08x::bno08x_sdk ALIAS bno08x_sdk)
target_sources(bno08x_sdk PRIVATE $<BUILD_INTERFACE:${BNO08X_PUBLIC_HEADERS}>)

set_target_properties(bno08x_sdk PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR}
  EXPORT_NAME bno08x_sdk
  PUBLIC_HEADER "${BNO08X_PUBLIC_HEADERS}"
  C_VISIBILITY_PRESET hidden
  CXX_VISIBILITY_PRESET hidden
)

target_compile_features(bno08x_sdk PUBLIC cxx_std_17)

target_include_directories(bno08x_sdk
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

target_sources(bno08x_sdk PRIVATE $<TARGET_OBJECTS:bno08x_sh2>)
target_include_directories(bno08x_sdk SYSTEM PRIVATE "${BNO08X_SH2_SOURCE_DIR}")
target_link_libraries(bno08x_sdk
  PUBLIC Threads::Threads
  PRIVATE m $<BUILD_INTERFACE:bno08x::compiler_settings>
)

# ---- libgpiod (v2 preferred; v1.5+ supported through a compatibility shim) ---
find_package(Bno08xLibgpiod REQUIRED)
target_link_libraries(bno08x_sdk PRIVATE Bno08x::gpiod)
target_compile_definitions(bno08x_sdk PRIVATE BNO08X_HAVE_LIBGPIOD=1)

target_compile_definitions(bno08x_sdk PRIVATE BNO08X_MAX_SPI_SPEED_HZ=${BNO08X_MAX_SPI_SPEED_HZ})

# Export macro header (single-shot generation into the build tree).
configure_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/export.hpp.in"
  "${CMAKE_CURRENT_BINARY_DIR}/include/bno08x/export.hpp"
  @ONLY
)

# -----------------------------------------------------------------------------
# Python bindings: pybind11 extension module "bno08x_sdk"
# -----------------------------------------------------------------------------
if(BUILD_PYTHON_BINDINGS)
  add_subdirectory(python)
endif()

# -----------------------------------------------------------------------------
# Examples
# -----------------------------------------------------------------------------
if(BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()

# -----------------------------------------------------------------------------
# Unit tests
# -----------------------------------------------------------------------------
if(BNO08X_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

# -----------------------------------------------------------------------------
# Installation and package export
# -----------------------------------------------------------------------------
if(BNO08X_INSTALL)
  install(TARGETS bno08x_sdk
    EXPORT bno08x_sdkTargets
    RUNTIME       DESTINATION "${CMAKE_INSTALL_BINDIR}"
    LIBRARY       DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    ARCHIVE       DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    PUBLIC_HEADER DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/bno08x"
  )

  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/include/bno08x/export.hpp"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/bno08x"
  )

  install(EXPORT bno08x_sdkTargets
    FILE      bno08x_sdkTargets.cmake
    NAMESPACE bno08x::
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/bno08x_sdk"
  )

  configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/bno08x_sdkConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/bno08x_sdkConfig.cmake"
    INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/bno08x_sdk"
    PATH_VARS CMAKE_INSTALL_LIBDIR CMAKE_INSTALL_INCLUDEDIR
  )
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/bno08x_sdkConfigVersion.cmake"
    COMPATIBILITY SameMajorVersion
  )
  install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/bno08x_sdkConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/bno08x_sdkConfigVersion.cmake"
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/FindBno08xLibgpiod.cmake"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/bno08x_sdk"
  )

  configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/bno08x_sdk.pc.in"
    "${CMAKE_CURRENT_BINARY_DIR}/bno08x_sdk.pc"
    @ONLY
  )
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/bno08x_sdk.pc"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/pkgconfig"
  )

  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/udev/"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/bno08x_sdk/udev"
    FILES_MATCHING PATTERN "*.rules"
  )

  # A template unit per SPI bus is the supported multi-hub topology (the driver
  # allows one SHTP instance per process), and the CEVA attribution notice has to
  # travel with anything that links the fetched driver.
  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/systemd/"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/bno08x_sdk/systemd"
    FILES_MATCHING PATTERN "*.service"
  )
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/third_party/sh2-NOTICE.txt"
                "${CMAKE_CURRENT_SOURCE_DIR}/third_party/Apache-2.0.txt"
                "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/doc/bno08x_sdk"
  )
endif()

# -----------------------------------------------------------------------------
# Configuration summary
# -----------------------------------------------------------------------------
get_target_property(BNO08X_SH2_LOCATION bno08x_sh2 BNO08X_SOURCE_DIR)
if(NOT BNO08X_SH2_LOCATION OR BNO08X_SH2_LOCATION STREQUAL "BNO08X_SH2_LOCATION-NOTFOUND")
  set(BNO08X_SH2_LOCATION "<system libsh2>")
endif()
message(STATUS "")
message(STATUS "bno08x_sdk ${PROJECT_VERSION} configuration summary")
message(STATUS "  build type ......... ${CMAKE_BUILD_TYPE}")
message(STATUS "  shared library ..... ${BUILD_SHARED_LIBS}")
message(STATUS "  python bindings .... ${BUILD_PYTHON_BINDINGS}")
message(STATUS "  examples ........... ${BUILD_EXAMPLES}")
message(STATUS "  unit tests ......... ${BNO08X_BUILD_TESTS}")
message(STATUS "  CEVA sh2 source .... ${BNO08X_SH2_LOCATION} (${BNO08X_SH2_TAG})")
message(STATUS "  max SPI clock ...... ${BNO08X_MAX_SPI_SPEED_HZ} Hz")
message(STATUS "")
