add_executable(fsim_cli
  csv_writer.cpp
  main.cpp
  options.cpp
  scenario.cpp
)
target_link_libraries(fsim_cli PRIVATE fsim::fsim fsim_warnings)

if(FSIM_BUILD_TESTS)
  add_test(NAME fsim_cli.doublet_smoke
    COMMAND fsim_cli --duration 2 --output ${CMAKE_CURRENT_BINARY_DIR}/smoke.csv
  )
  add_test(NAME fsim_cli.autopilot_smoke
    COMMAND fsim_cli --scenario autopilot --duration 2 --output ${CMAKE_CURRENT_BINARY_DIR}/autopilot_smoke.csv
  )
  add_test(NAME fsim_cli.rejects_unknown_option
    COMMAND fsim_cli --no-such-option
  )
  set_tests_properties(fsim_cli.rejects_unknown_option PROPERTIES WILL_FAIL TRUE)
endif()
