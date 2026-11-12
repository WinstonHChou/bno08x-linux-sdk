# =============================================================================
#  Bno08xFetchSh2.cmake
#
#  Provides the pinned CEVA SH-2 driver (ceva-dsp/sh2) as the imported static
#  target bno08x_sh2.  Three sourcing modes are supported, in this order:
#
#    1. BNO08X_SH2_SOURCE_DIR=/path/to/sh2   (offline / vendored / Yocto recipe)
#    2. FETCHCONTENT_SOURCE_DIR_SH2=/path     (standard FetchContent override)
#    3. git clone of ${BNO08X_SH2_URL} at tag ${BNO08X_SH2_TAG}
#
#  The upstream tree is header+source only (it has no CMakeLists.txt), so the
#  sources are compiled here into a private, position-independent, symbol-hiding
#  static archive that never leaks CEVA symbols into a host application.
# =============================================================================
include(FetchContent)
include(CMakeParseArguments)

set(BNO08X_SH2_REQUIRED_FILES
  sh2.c sh2.h sh2_hal.h sh2_err.h shtp.c shtp.h
  sh2_SensorValue.c sh2_SensorValue.h sh2_util.c sh2_util.h
  euler.c euler.h
)

function(_bno08x_validate_sh2_source dir)
  if(NOT IS_DIRECTORY "${dir}")
    message(FATAL_ERROR
      "CEVA sh2 source directory '${dir}' does not exist.\n"
      "Point -DBNO08X_SH2_SOURCE_DIR=<path>/sh2 at a checkout of "
      "https://github.com/ceva-dsp/sh2 (tag ${BNO08X_SH2_TAG} or newer).")
  endif()
  foreach(f ${BNO08X_SH2_REQUIRED_FILES})
    if(NOT EXISTS "${dir}/${f}")
      message(FATAL_ERROR
        "CEVA sh2 source tree '${dir}' is missing '${f}'.\n"
        "The SDK requires the complete upstream driver; fetched trees are "
        "validated at configure time to give a precise error instead of an "
        "obscure link failure.")
    endif()
  endforeach()
  if(EXISTS "${dir}/.git")
    find_package(Git QUIET)
    if(GIT_FOUND)
      execute_process(
        COMMAND "${GIT_EXECUTABLE}" describe --tags --always
        WORKING_DIRECTORY "${dir}"
        OUTPUT_VARIABLE _sh2_desc OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET RESULT_VARIABLE _rc)
      if(_rc EQUAL 0)
        message(STATUS "bno08x_sdk: CEVA sh2 checkout reports '${_sh2_desc}'")
      endif()
    endif()
  endif()
endfunction()

# -----------------------------------------------------------------------------
# bno08x_provide_sh2()
#   -> creates the STATIC imported-style target bno08x_sh2 (+ alias bno08x::sh2)
# -----------------------------------------------------------------------------
function(bno08x_provide_sh2)
  if(TARGET bno08x_sh2)
    return()
  endif()

  if(BNO08X_USE_SYSTEM_SH2)
    message(FATAL_ERROR "System SH-2 binaries are unsupported: the SDK requires its audited bounds/deadline patches. Supply BNO08X_SH2_SOURCE_DIR instead.")
    find_library(BNO08X_SYSTEM_SH2_LIBRARY NAMES sh2 sh2lib libbno08x_sh2)
    find_path(BNO08X_SYSTEM_SH2_INCLUDE_DIR NAMES sh2.h)
    if(NOT BNO08X_SYSTEM_SH2_LIBRARY OR NOT BNO08X_SYSTEM_SH2_INCLUDE_DIR)
      message(FATAL_ERROR
        "BNO08X_USE_SYSTEM_SH2=ON but no system libsh2 (and/or sh2.h) was found.\n"
        "Install the CEVA driver, or build against the bundled FetchContent "
        "copy by turning the option OFF.")
    endif()
    add_library(bno08x_sh2 UNKNOWN IMPORTED GLOBAL)
    set_target_properties(bno08x_sh2 PROPERTIES
      IMPORTED_LOCATION "${BNO08X_SYSTEM_SH2_LIBRARY}"
      INTERFACE_INCLUDE_DIRECTORIES "${BNO08X_SYSTEM_SH2_INCLUDE_DIR}"
      BNO08X_SOURCE_DIR "<system libsh2>")
    add_library(bno08x::sh2 ALIAS bno08x_sh2)
    message(STATUS "bno08x_sdk: using system CEVA sh2 ${BNO08X_SYSTEM_SH2_LIBRARY}")
    return()
  endif()

  # ---- resolve the source location ------------------------------------------
  if(BNO08X_SH2_SOURCE_DIR)
    set(_src "${BNO08X_SH2_SOURCE_DIR}")
    _bno08x_validate_sh2_source("${_src}")
    message(STATUS "bno08x_sdk: using local CEVA sh2 source ${_src}")
  elseif(DEFINED FETCHCONTENT_SOURCE_DIR_SH2 AND FETCHCONTENT_SOURCE_DIR_SH2)
    set(_src "${FETCHCONTENT_SOURCE_DIR_SH2}")
    _bno08x_validate_sh2_source("${_src}")
    message(STATUS "bno08x_sdk: using FetchContent-overridden CEVA sh2 source ${_src}")
  else()
    # GIT_SHALLOW keeps the clone to a single tag (~400 KB) which matters for
    # containerised/CI builds that repeat the configure step.
    FetchContent_Declare(sh2
      GIT_REPOSITORY "${BNO08X_SH2_URL}"
      GIT_TAG        "${BNO08X_SH2_TAG}"
      GIT_SHALLOW    TRUE
      GIT_PROGRESS   TRUE
      GIT_REMOTE_UPDATE_STRATEGY CHECKOUT
      UPDATE_DISCONNECTED TRUE
      PATCH_COMMAND ""
    )
    set(FETCHCONTENT_QUIET OFF)
    FetchContent_MakeAvailable(sh2)
    FetchContent_GetProperties(sh2 SOURCE_DIR _src)
    _bno08x_validate_sh2_source("${_src}")
  endif()

  # ---- build the upstream driver as a private, in-tree OBJECT library -------
  # An OBJECT library is used deliberately: its objects are absorbed directly
  # into libbno08x_sdk.so / libbno08x_sdk.a, so the exported CMake package never
  # has to publish a `bno08x_sh2` target and downstream consumers never need the
  # CEVA headers nor the ability to resolve CEVA symbols.
  include("${CMAKE_CURRENT_FUNCTION_LIST_DIR}/PatchSh2.cmake")
  set(_patched "${CMAKE_CURRENT_BINARY_DIR}/sh2-safe")
  bno08x_patch_sh2("${_src}" "${_patched}")
  add_library(bno08x_sh2 OBJECT
    "${_patched}/sh2.c"
    "${_patched}/shtp.c"
    "${_src}/sh2_SensorValue.c"
    "${_src}/sh2_util.c"
    "${_src}/euler.c"
  )
  add_library(bno08x::sh2 ALIAS bno08x_sh2)

  set_target_properties(bno08x_sh2 PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
    C_VISIBILITY_INLINES_HIDDEN ON
    EXPORT_NAME sh2
    FOLDER "bno08x_sdk/third_party"
    BNO08X_SOURCE_DIR "${_src}"
  )

  target_include_directories(bno08x_sh2 SYSTEM PUBLIC "${_src}")
  target_compile_features(bno08x_sh2 PRIVATE c_std_99)

  # Upstream is C89/C99 legacy code written for a different toolchain: keep our
  # own quality gate out of it, but never let a genuine compile error slip by.
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    target_compile_options(bno08x_sh2 PRIVATE -w)
  elseif(MSVC)
    target_compile_options(bno08x_sh2 PRIVATE /W0)
  endif()

  # Math functions are used by euler.c.
  include(CheckLibraryExists)
  check_library_exists(m pow "" BNO08X_HAVE_LIBM)
  if(BNO08X_HAVE_LIBM)
    target_link_libraries(bno08x_sh2 PUBLIC m)
  endif()

  set(BNO08X_SH2_SOURCE_DIR "${_src}" CACHE INTERNAL "Resolved CEVA sh2 source directory")
endfunction()
