# Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
add_library(amc_lz300_serial_transport src/serial/posix_serial_transport.cpp)
add_library(amc::lz300_serial_transport ALIAS amc_lz300_serial_transport)
set_target_properties(amc_lz300_serial_transport PROPERTIES EXPORT_NAME lz300_serial_transport)
target_compile_features(amc_lz300_serial_transport PUBLIC cxx_std_17)
target_include_directories(amc_lz300_serial_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
install(TARGETS amc_lz300_serial_transport EXPORT amc_lz300_sdk_targets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
