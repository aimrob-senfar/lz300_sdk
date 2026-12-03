# Copyright (c) 2026 Shenzhen Senfar Intelligent Co., Ltd.
# SPDX-License-Identifier: Apache-2.0
add_library(amc_lz300_sdk src/lz_serial_protocol.cpp src/lz_serial_chassis.cpp)
add_library(amc::lz300_sdk ALIAS amc_lz300_sdk)
set_target_properties(amc_lz300_sdk PROPERTIES EXPORT_NAME lz300_sdk)
target_compile_features(amc_lz300_sdk PUBLIC cxx_std_17)
target_include_directories(amc_lz300_sdk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(amc_lz300_sdk PUBLIC amc::lz300_serial_transport)
install(TARGETS amc_lz300_sdk EXPORT amc_lz300_sdk_targets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

if(AMC_LZ300_SDK_BUILD_EXAMPLES)
  add_executable(lz300_serial_smoke_test examples/serial_smoke_test.cpp)
  target_link_libraries(lz300_serial_smoke_test PRIVATE amc::lz300_sdk)
endif()

if(AMC_LZ300_SDK_BUILD_TESTS)
  add_executable(test_lz300_serial_protocol tests/test_lz_serial_protocol.cpp)
  target_link_libraries(test_lz300_serial_protocol PRIVATE amc::lz300_sdk)
  add_test(NAME lz300_serial_protocol COMMAND test_lz300_serial_protocol)

  add_executable(test_lz300_serial_chassis tests/test_lz_serial_chassis.cpp)
  target_link_libraries(test_lz300_serial_chassis PRIVATE amc::lz300_sdk)
  add_test(NAME lz300_serial_chassis COMMAND test_lz300_serial_chassis)

  add_executable(test_lz300_serial_pty tests/test_serial_pty.cpp)
  target_link_libraries(test_lz300_serial_pty PRIVATE amc::lz300_sdk)
  add_test(NAME lz300_serial_pty COMMAND test_lz300_serial_pty)
  set_tests_properties(lz300_serial_protocol lz300_serial_chassis lz300_serial_pty
    PROPERTIES TIMEOUT 15)
endif()
