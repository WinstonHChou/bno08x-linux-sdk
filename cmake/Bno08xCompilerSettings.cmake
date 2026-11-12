# =============================================================================
#  Bno08xCompilerSettings.cmake
#
#  Centralised warning/definition/optimisation policy for every target in the
#  project, exposed as the interface library bno08x::compiler_settings.
#  Upstream (third-party) sources deliberately do NOT inherit these flags.
# =============================================================================
if(TARGET bno08x::compiler_settings)
  return()
endif()

add_library(bno08x_compiler_settings INTERFACE)
add_library(bno08x::compiler_settings ALIAS bno08x_compiler_settings)

target_compile_features(bno08x_compiler_settings INTERFACE cxx_std_17)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" OR CMAKE_SYSTEM_NAME STREQUAL "Android")
  target_compile_definitions(bno08x_compiler_settings INTERFACE
    $<$<CONFIG:Debug>:_GLIBCXX_ASSERTIONS>
  )
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
  target_compile_options(bno08x_compiler_settings INTERFACE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wcast-qual
    -Wdouble-promotion
    -Wformat=2
    -Wimplicit-fallthrough=5
    -Wnon-virtual-dtor
    -Wold-style-cast
    -Woverloaded-virtual
    -Wpointer-arith
    -Wredundant-decls
    -Wundef
    -Wvla
    -Wno-unused-parameter
    $<$<COMPILE_LANGUAGE:CXX>:-Wno-old-style-cast>
    $<$<CONFIG:Release>:-O2>
    $<$<CONFIG:RelWithDebInfo>:-O2>
  )
  if(NOT CMAKE_CROSSCOMPILING OR CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm")
    target_compile_options(bno08x_compiler_settings INTERFACE
      $<$<CONFIG:Release>:-fno-plt>
    )
  endif()
elseif(MSVC)
  target_compile_options(bno08x_compiler_settings INTERFACE
    /W4
    /permissive-
    /EHsc
    /MP
    $<$<CONFIG:Release>:/O2>
  )
  target_compile_definitions(bno08x_compiler_settings INTERFACE
    _CRT_SECURE_NO_WARNINGS
    NOMINMAX
  )
endif()

if(BNO08X_ENABLE_WERROR)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    target_compile_options(bno08x_compiler_settings INTERFACE -Werror)
  elseif(MSVC)
    target_compile_options(bno08x_compiler_settings INTERFACE /WX)
  endif()
endif()

# Sanitiser helpers driven by BNO08X_SANITIZER=<address|undefined|thread|none>.
set(BNO08X_SANITIZER "none" CACHE STRING "Enable a compiler sanitizer (none|address|undefined|thread)")
set_property(CACHE BNO08X_SANITIZER PROPERTY STRINGS none address undefined thread)

if(NOT BNO08X_SANITIZER STREQUAL "none")
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
    message(FATAL_ERROR "BNO08X_SANITIZER=${BNO08X_SANITIZER} requires GCC or Clang")
  endif()
  message(STATUS "bno08x_sdk: enabling sanitizer '${BNO08X_SANITIZER}'")
  target_compile_options(bno08x_compiler_settings INTERFACE
    -fsanitize=${BNO08X_SANITIZER} -fno-omit-frame-pointer -g)
  target_link_options(bno08x_compiler_settings INTERFACE -fsanitize=${BNO08X_SANITIZER})
endif()

unset(BNO08X_SANITIZER)
