add_library(fsim_server_support STATIC
  file_descriptor.cpp
  fixed_step_clock.cpp
  hil_session.cpp
  pilot_input.cpp
  serial_port.cpp
  timing_stats.cpp
)
target_include_directories(fsim_server_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fsim_server_support PUBLIC fsim::hil fsim::net PRIVATE fsim_warnings)

add_executable(fsim_server
  flight_server.cpp
  main.cpp
  server_options.cpp
  udp_socket.cpp
)
target_link_libraries(fsim_server PRIVATE fsim_server_support fsim_warnings)

if(FSIM_BUILD_TESTS)
  add_executable(fsim_server_tests
    tests/hil_session_test.cpp
    tests/server_support_test.cpp
  )
  target_link_libraries(fsim_server_tests PRIVATE
    fsim_server_support
    fsim_warnings
    GTest::gtest_main
  )
  include(GoogleTest)
  gtest_discover_tests(fsim_server_tests)

  add_test(NAME fsim_server.rejects_unknown_option
    COMMAND fsim_server --no-such-option
  )
  set_tests_properties(fsim_server.rejects_unknown_option PROPERTIES WILL_FAIL TRUE)

  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME fsim_server.udp_end_to_end
      COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/udp_client.py
        --spawn $<TARGET_FILE:fsim_server> --seconds 3
    )
    set_tests_properties(fsim_server.udp_end_to_end PROPERTIES TIMEOUT 30)
  endif()
endif()
