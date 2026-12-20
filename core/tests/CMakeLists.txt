add_executable(fsim_tests
  aero_test.cpp
  atmosphere_test.cpp
  autopilot_test.cpp
  integration_test.cpp
  mat3_test.cpp
  pid_test.cpp
  quat_test.cpp
  rigid_body_test.cpp
  trim_test.cpp
  vec3_test.cpp
  version_test.cpp
)

target_link_libraries(fsim_tests PRIVATE
  fsim::fsim
  fsim_warnings
  GTest::gtest_main
)
target_compile_definitions(fsim_tests PRIVATE FSIM_EXPECTED_VERSION="${PROJECT_VERSION}")

include(GoogleTest)
gtest_discover_tests(fsim_tests)
