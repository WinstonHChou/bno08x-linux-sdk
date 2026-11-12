/*
 * src/hal_interface.cpp - Out-of-line definition of the transport interface's
 * key function.
 *
 * Giving HalInterface a single translation unit that owns its vtable keeps the
 * typeinfo emitted exactly once, which is what makes dynamic_cast and the
 * polymorphic delete work reliably when an application builds its own HAL
 * (I2C backend, simulator) against the shared library.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include <bno08x/hal_interface.hpp>

namespace bno08x {

HalInterface::~HalInterface() = default;

std::string HalInterface::describe() const {
  // A minimal transport only has to provide a name; this keeps the default
  // description informative without forcing every implementation to override it.
  return std::string(name()) + "{}";
}

}  // namespace bno08x
