/*
 * src/sh2_headers.hpp - single choke point that pulls the CEVA SH-2 C headers
 * into the C++ translation units with correct language linkage.
 *
 * Every SDK translation unit includes this file instead of the CEVA headers
 * directly.  Benefits:
 *   - one place to fix __has_include / version probing if upstream moves files;
 *   - guaranteed extern "C" for every symbol, which the CEVA headers do not do
 *     themselves (they are plain C headers);
 *   - no CEVA macro (SH2_OK, SH2_HAL_MAX_TRANSFER_IN, ...) leaks into the
 *     public headers or into user code.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_SRC_SH2_HEADERS_HPP
#define BNO08X_SRC_SH2_HEADERS_HPP

#if defined(__has_include)
#  if !__has_include("sh2.h")
#    error "The CEVA sh2 headers were not found on the include path."
#  endif
#endif

#if defined(__cplusplus)
extern "C" {
#endif

#include "sh2_err.h"
#include "sh2_hal.h"
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "euler.h"

#if defined(__cplusplus)
}  /* extern "C" */
#endif

/* Compile-time proof that the pinned upstream release really is recent enough
 * for this SDK: the AR/VR-stabilised reports and the 1 kHz gyro-integrated RV
 * arrived with SH-2 1.2, and the reset-recovery path with 1.4.  These are enum
 * values, not macros, so they are checked with static_assert rather than #if. */
#if defined(__cplusplus)
static_assert(SH2_MAX_SENSOR_ID >= 0x2A,
              "CEVA sh2 is too old: SH2_MAX_SENSOR_ID must cover 0x2a "
              "(Gyro Integrated Rotation Vector).");
static_assert(SH2_MAX_SENSOR_EVENT_LEN >= 60,
              "CEVA sh2 is too old: the sensor event buffer is smaller than the "
              "documented maximum.");
#endif

#if !defined(SH2_HAL_MAX_TRANSFER_IN) || (SH2_HAL_MAX_TRANSFER_IN < 1024)
#  error "CEVA sh2 is too old: SH2_HAL_MAX_TRANSFER_IN must be >= 1024."
#endif

#endif  /* BNO08X_SRC_SH2_HEADERS_HPP */
