# SpatialSound: a static library for macOS (14.0 and later, Apple silicon
# and Intel), its tests and tools.
#
#   cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
#   cmake --build build && ctest --test-dir build
#   cmake --install build --prefix <dir>   # include/spatialsound.h, lib/libspatialsound.a
#
# A host links lib/libspatialsound.a with the frameworks AudioToolbox,
# CoreAudio, CoreMotion and Foundation (the target's INTERFACE does it when
# this is a subproject).
cmake_minimum_required(VERSION 3.20)
set(CMAKE_OSX_DEPLOYMENT_TARGET 14.0 CACHE STRING "The oldest macOS it runs on")
project(SpatialSound VERSION 0.1.0 LANGUAGES C CXX OBJCXX)

if(NOT APPLE)
  message(FATAL_ERROR "SpatialSound is for macOS (Apple's AUSpatialMixer and CoreMotion)")
endif()

add_library(spatialsound STATIC
  src/engine.cpp
  src/head.mm
  src/pose.cpp
  src/route.cpp)
target_include_directories(spatialsound PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(spatialsound PRIVATE cxx_std_20)
target_compile_options(spatialsound PRIVATE -Wall -Wextra -Wno-unused-parameter)
set_source_files_properties(src/head.mm PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
target_link_libraries(spatialsound INTERFACE
  "-framework AudioToolbox" "-framework CoreAudio" "-framework CoreMotion" "-framework Foundation")

install(TARGETS spatialsound ARCHIVE DESTINATION lib)
install(FILES include/spatialsound.h DESTINATION include)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  option(SPATIALSOUND_TESTS "Build the tests and tools" ON)
else()
  option(SPATIALSOUND_TESTS "Build the tests and tools" OFF)
endif()

if(SPATIALSOUND_TESTS)
  enable_testing()
  # The head's pose maths, fed quaternions (no Apple frameworks).
  add_executable(pose_test tests/pose_test.cpp src/pose.cpp)
  target_include_directories(pose_test PRIVATE src)
  target_compile_features(pose_test PRIVATE cxx_std_20)
  add_test(NAME pose COMMAND pose_test)
  # Sounds at known places rendered offline through AUSpatialMixer: levels,
  # interaural delay, head turns, Doppler, the voice pool, and the cost.
  add_executable(render_test tests/render_test.cpp)
  target_include_directories(render_test PRIVATE tools)
  target_compile_features(render_test PRIVATE cxx_std_20)
  target_link_libraries(render_test PRIVATE spatialsound)
  add_test(NAME render COMMAND render_test)
  # Offline renders to listen to, and the benchmark.
  add_executable(ss-render tools/ss-render.cpp)
  target_compile_features(ss-render PRIVATE cxx_std_20)
  target_link_libraries(ss-render PRIVATE spatialsound)
endif()
