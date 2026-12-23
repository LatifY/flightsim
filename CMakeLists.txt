cmake_minimum_required(VERSION 3.25)

project(flightsim
  VERSION 0.1.0
  DESCRIPTION "6-DOF fixed-wing flight dynamics core"
  LANGUAGES CXX
)

set(CMAKE_CXX_EXTENSIONS OFF)

option(FSIM_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(FSIM_ENABLE_SANITIZERS "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(FSIM_BUILD_TESTS "Build unit tests" ${PROJECT_IS_TOP_LEVEL})
option(FSIM_BUILD_BENCH "Build benchmarks" ${PROJECT_IS_TOP_LEVEL})
option(FSIM_BUILD_APPS "Build command-line applications" ${PROJECT_IS_TOP_LEVEL})

if(FSIM_ENABLE_SANITIZERS)
  set(fsim_sanitizer_flags
    -fsanitize=address,undefined
    -fno-sanitize-recover=undefined
    -fno-omit-frame-pointer
  )
  add_compile_options(${fsim_sanitizer_flags})
  add_link_options(${fsim_sanitizer_flags})
endif()

add_library(fsim_warnings INTERFACE)
target_compile_options(fsim_warnings INTERFACE
  -Wall
  -Wextra
  -Wpedantic
  -Wshadow
  -Wconversion
  $<$<BOOL:${FSIM_WARNINGS_AS_ERRORS}>:-Werror>
)

if(FSIM_BUILD_TESTS)
  enable_testing()

  include(FetchContent)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/releases/download/v1.18.0/googletest-1.18.0.tar.gz
    URL_HASH SHA256=6e3191c1455468b3fc35a417fb565c1c5071aee1b7e7f85e30cf48a98d37d8b5
    SYSTEM
  )
  set(BUILD_GMOCK OFF)
  set(INSTALL_GTEST OFF)
  FetchContent_MakeAvailable(googletest)
endif()

add_subdirectory(core)
add_subdirectory(net)
add_subdirectory(hil)

if(FSIM_BUILD_BENCH)
  add_subdirectory(bench)
endif()

if(FSIM_BUILD_APPS)
  add_subdirectory(apps/fsim_cli)
  add_subdirectory(apps/fsim_server)
  add_subdirectory(apps/fsim_board)
endif()
