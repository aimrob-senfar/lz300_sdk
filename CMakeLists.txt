# Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.10)
project(amc_lz300_sdk VERSION 1.0 LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "The LZ300 SDK targets Linux POSIX serial ports.")
endif()

option(AMC_LZ300_SDK_BUILD_TESTS "Build the protocol and serial integration tests" ON)
option(AMC_LZ300_SDK_BUILD_EXAMPLES "Build the read-only serial smoke utility" ON)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
if(AMC_LZ300_SDK_BUILD_TESTS)
  enable_testing()
endif()

add_subdirectory(sdk/common)
add_subdirectory(sdk/products/LZ300)

set(LZ300_CMAKE_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/amc_lz300_sdk)
configure_package_config_file(cmake/amc_lz300_sdk-config.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/amc_lz300_sdk-config.cmake
  INSTALL_DESTINATION ${LZ300_CMAKE_INSTALL_DIR})
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/amc_lz300_sdk-config-version.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion)
install(EXPORT amc_lz300_sdk_targets
  FILE amc_lz300_sdk-targets.cmake NAMESPACE amc::
  DESTINATION ${LZ300_CMAKE_INSTALL_DIR})
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/amc_lz300_sdk-config.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/amc_lz300_sdk-config-version.cmake
  DESTINATION ${LZ300_CMAKE_INSTALL_DIR})
