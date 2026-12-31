cmake_minimum_required(VERSION 3.20)
project(cloth_simulation LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")  # the posts measure at -O2
enable_testing()

function(add_program name source)
  add_executable(${name} ${source})
  target_include_directories(${name} PRIVATE include)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
endfunction()

add_program(stability apps/stability.cpp)
add_program(cloth_test tests/cloth_test.cpp)
add_test(NAME cloth COMMAND cloth_test)
