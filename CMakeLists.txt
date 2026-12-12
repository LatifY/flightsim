cmake_minimum_required(VERSION 3.25)

project(flightsim
  VERSION 0.1.0
  DESCRIPTION "6-DOF fixed-wing flight dynamics core"
  LANGUAGES CXX
)

set(CMAKE_CXX_EXTENSIONS OFF)

option(FSIM_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(FSIM_ENABLE_SANITIZERS "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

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

add_subdirectory(core)
