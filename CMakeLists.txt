cmake_minimum_required(VERSION 3.20)

project(mavex VERSION 1.0 LANGUAGES CXX)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# the library: header-only, so INTERFACE (nothing to compile)
add_library(mavex INTERFACE)
target_include_directories(mavex INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(mavex INTERFACE cxx_std_17)

# test programs: only when mavex is the top-level project (standalone, on the Mac)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  add_executable(core debug/corefunc.cpp)
  target_link_libraries(core PRIVATE mavex)

  add_executable(rot debug/rotations.cpp)
  target_link_libraries(rot PRIVATE mavex)

  add_executable(eigs debug/eig.cpp)
  target_link_libraries(eigs PRIVATE mavex)
endif()
