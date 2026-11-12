/*
 * tests/unit/test_main.cpp - entry point for the unit test binary.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "unit_test.hpp"

int main() {
  std::cout << "bno08x_sdk unit tests\n";
  std::cout << "=====================\n";
  return btest::runAll();
}
