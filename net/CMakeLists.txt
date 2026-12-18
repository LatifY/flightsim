add_library(fsim_net
  src/protocol.cpp
)
add_library(fsim::net ALIAS fsim_net)

target_include_directories(fsim_net PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fsim_net PUBLIC fsim::fsim PRIVATE fsim_warnings)

if(FSIM_BUILD_TESTS)
  add_executable(fsim_net_tests
    tests/protocol_test.cpp
  )
  target_link_libraries(fsim_net_tests PRIVATE
    fsim::net
    fsim_warnings
    GTest::gtest_main
  )
  include(GoogleTest)
  gtest_discover_tests(fsim_net_tests)
endif()
