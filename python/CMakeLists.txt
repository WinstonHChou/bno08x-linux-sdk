# =============================================================================
#  python/CMakeLists.txt - pybind11 extension module "bno08x_sdk"
#
#  Works from both entry points:
#    * pip install .          -> scikit-build-core drives this file
#    * cmake -B build ...     -> a plain system build of the module
# =============================================================================

# ---------------------------------------------------------------------------
# Interpreter and development headers
# ---------------------------------------------------------------------------
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)

# ---------------------------------------------------------------------------
# pybind11: prefer an installed CMake package (apt / conan / prefix path),
# otherwise fall back to the one imported from the active interpreter, which is
# exactly what scikit-build-core injects via its build-system requirements.
# ---------------------------------------------------------------------------
find_package(pybind11 CONFIG QUIET)
if(NOT pybind11_FOUND)
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "-c"
            "import pybind11, sys; sys.stdout.write(pybind11.get_cmake_dir())"
    RESULT_VARIABLE _pybind11_probe_result
    OUTPUT_VARIABLE _pybind11_cmake_dir
    ERROR_QUIET OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(_pybind11_probe_result EQUAL 0 AND _pybind11_cmake_dir)
    list(APPEND CMAKE_PREFIX_PATH "${_pybind11_cmake_dir}")
    find_package(pybind11 CONFIG QUIET)
  endif()
endif()

if(NOT pybind11_FOUND)
  message(FATAL_ERROR
    "pybind11 was not found. Install it with one of:\n"
    "  pip install 'pybind11>=2.12'     (recommended; also used by pip install .)\n"
    "  sudo apt-get install pybind11-dev\n"
    "  cmake -Dpybind11_DIR=<prefix>/lib/cmake/pybind11 ...")
endif()

# ---------------------------------------------------------------------------
# The extension module
# ---------------------------------------------------------------------------
# Note the target name: the core C++ library already occupies bno08x_sdk, so
# the module target is bno08x_python and only its *output* is named bno08x_sdk.
pybind11_add_module(bno08x_python bindings.cpp)

set_target_properties(bno08x_python PROPERTIES
  OUTPUT_NAME bno08x_sdk
  PREFIX ""
  C_VISIBILITY_PRESET hidden
  CXX_VISIBILITY_PRESET hidden
  LTO_ON_RELEASE ON
)

target_compile_features(bno08x_python PRIVATE cxx_std_17)
target_compile_definitions(bno08x_python PRIVATE BNO08X_PYTHON_MODULE=1)

# The module links the SDK exactly like any other consumer: this is the proof
# that the core library is complete on its own, without Python in sight.
target_link_libraries(bno08x_python PRIVATE
  bno08x::bno08x_sdk
  bno08x::compiler_settings
  pybind11::module
)

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
if(DEFINED SKBUILD_PROJECT_NAME)
  # Wheel build: drop the extension at the wheel root next to its stub file.
  install(TARGETS bno08x_python
    LIBRARY DESTINATION .
    COMPONENT wheel
  )
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/bno08x_sdk.pyi"
    DESTINATION .
    COMPONENT wheel
  )
  install(FILES "${PROJECT_SOURCE_DIR}/third_party/sh2-NOTICE.txt"
                "${PROJECT_SOURCE_DIR}/third_party/Apache-2.0.txt"
    DESTINATION bno08x_sdk_licenses COMPONENT wheel)
else()
  # Regular CMake build: keep the module out of the library install set so that
  # `find_package(bno08x_sdk)` never picks up Python bits by accident.
  set(BNO08X_PYTHON_SITE_REL
    "${CMAKE_INSTALL_LIBDIR}/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages"
    CACHE STRING "Prefix-relative Python extension install directory")
  if(IS_ABSOLUTE "${BNO08X_PYTHON_SITE_REL}" OR BNO08X_PYTHON_SITE_REL MATCHES "(^|/)\\.\\.(/|$)")
    message(FATAL_ERROR "BNO08X_PYTHON_SITE_REL must remain inside the install prefix")
  endif()
  set_target_properties(bno08x_python PROPERTIES INSTALL_RPATH "$ORIGIN/../..")
  install(TARGETS bno08x_python
    LIBRARY DESTINATION "${BNO08X_PYTHON_SITE_REL}"
    COMPONENT python
  )
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/bno08x_sdk.pyi"
    DESTINATION "${BNO08X_PYTHON_SITE_REL}"
    COMPONENT python
  )
endif()

message(STATUS "bno08x_sdk: building Python extension module 'bno08x_sdk' "
               "against Python ${Python3_VERSION} and pybind11 ${pybind11_VERSION}")
