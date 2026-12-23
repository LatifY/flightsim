add_executable(fsim_board
  main.cpp
  pseudo_terminal.cpp
)
target_link_libraries(fsim_board PRIVATE fsim_server_support fsim_warnings)

if(FSIM_BUILD_TESTS)
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME fsim_board.virtual_hil_end_to_end
      COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/hil_check.py
        --server $<TARGET_FILE:fsim_server> --board $<TARGET_FILE:fsim_board>
    )
    set_tests_properties(fsim_board.virtual_hil_end_to_end PROPERTIES TIMEOUT 60)
  endif()
endif()
