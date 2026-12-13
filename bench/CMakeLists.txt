add_executable(fsim_bench
  step_benchmark.cpp
)

target_link_libraries(fsim_bench PRIVATE
  fsim::fsim
  fsim_warnings
)
