add_library(fsim
  src/aero.cpp
  src/aerosonde.cpp
  src/airplane.cpp
  src/atmosphere.cpp
  src/autopilot.cpp
  src/autopilot_design.cpp
  src/autopilot_loop.cpp
  src/math/mat3.cpp
  src/math/quat.cpp
  src/math/vec3.cpp
  src/pid.cpp
  src/rigid_body.cpp
  src/sensors.cpp
  src/trim.cpp
  src/version.cpp
)
add_library(fsim::fsim ALIAS fsim)

target_include_directories(fsim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fsim PUBLIC cxx_std_20)
target_compile_definitions(fsim PRIVATE FSIM_VERSION_STRING="${PROJECT_VERSION}")
target_link_libraries(fsim PRIVATE fsim_warnings)

if(FSIM_BUILD_TESTS)
  add_subdirectory(tests)
endif()
