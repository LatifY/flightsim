add_library(fsim_hil
  src/cobs.cpp
  src/crc16.cpp
  src/flight_controller.cpp
  src/frame.cpp
  src/messages.cpp
)
add_library(fsim::hil ALIAS fsim_hil)

target_include_directories(fsim_hil PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fsim_hil PUBLIC fsim::fsim PRIVATE fsim_warnings)

if(FSIM_BUILD_TESTS)
  add_executable(fsim_hil_tests
    tests/flight_controller_test.cpp
    tests/framing_test.cpp
  )
  target_link_libraries(fsim_hil_tests PRIVATE
    fsim::hil
    fsim_warnings
    GTest::gtest_main
  )
  include(GoogleTest)
  gtest_discover_tests(fsim_hil_tests)
endif()
