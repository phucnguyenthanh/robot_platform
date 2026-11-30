cmake_minimum_required(VERSION 3.16)
project(rc_host VERSION 1.1.0 LANGUAGES C CXX)

# Protocol code shared with the MCU firmware (robot_core/src/rc_protocol.c)
set(RC_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../robot_core" CACHE PATH "robot_core directory (MCU firmware)")
option(RC_HOST_BUILD_TOOLS "Build rc_ctl" ON)
option(RC_HOST_BUILD_TESTS "Build tests (needs robot_core to build the virtual MCU)" OFF)
option(RC_HOST_WERROR "Treat warnings as errors" OFF)
option(RC_HOST_SANITIZE "Enable ASan/UBSan (tests)" OFF)
option(RC_HOST_TSAN "Enable ThreadSanitizer (tests)" OFF)

if(NOT EXISTS "${RC_CORE_DIR}/src/rc_protocol.c")
  message(FATAL_ERROR "robot_core not found at ${RC_CORE_DIR}. Set -DRC_CORE_DIR=...")
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
find_package(Threads REQUIRED)

set(WARN -Wall -Wextra -Wshadow -Wnon-virtual-dtor -Wpedantic)
if(RC_HOST_WERROR)
  list(APPEND WARN -Werror)
endif()
if(RC_HOST_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
if(RC_HOST_TSAN)
  add_compile_options(-fsanitize=thread)
  add_link_options(-fsanitize=thread)
endif()

# ---------------------------------------------------------------------------
add_library(rc_host
  src/types.cpp
  src/protocol.cpp
  src/serial_port.cpp
  src/robot_client.cpp
  src/realtime.cpp
  src/describe.cpp
  src/calibration.cpp
  ${RC_CORE_DIR}/src/rc_protocol.c)
add_library(rc_host::rc_host ALIAS rc_host)
target_include_directories(rc_host
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>
  PRIVATE ${RC_CORE_DIR}/include)
target_compile_features(rc_host PUBLIC cxx_std_17)
target_compile_options(rc_host PRIVATE $<$<COMPILE_LANGUAGE:CXX>:${WARN}>)
target_link_libraries(rc_host PUBLIC Threads::Threads)
# PIC: so it can be linked into the ros2_control plugin .so
set_target_properties(rc_host PROPERTIES POSITION_INDEPENDENT_CODE ON VERSION ${PROJECT_VERSION})

if(RC_HOST_BUILD_TOOLS)
  add_executable(rc_ctl tools/rc_ctl.cpp)
  target_link_libraries(rc_ctl PRIVATE rc_host)
  target_compile_options(rc_ctl PRIVATE ${WARN})
  install(TARGETS rc_ctl RUNTIME DESTINATION bin)
endif()

# ---------------------------------------------------------------------------
# Install + export for other packages: find_package(rc_host) -> rc_host::rc_host
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS rc_host EXPORT rc_hostTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT rc_hostTargets NAMESPACE rc_host:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rc_host)
configure_package_config_file(cmake/rc_hostConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/rc_hostConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rc_host)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/rc_hostConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/rc_hostConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/rc_hostConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rc_host)
# For colcon (cmake-type package): register in the ament index so ros2 pkg can see it
install(FILES package.xml DESTINATION share/rc_host)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/ament_index_marker "")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/ament_index_marker
  DESTINATION share/ament_index/resource_index/packages RENAME rc_host)

# ---------------------------------------------------------------------------
if(RC_HOST_BUILD_TESTS)
  enable_testing()
  # Virtual MCU built from the robot_core firmware code itself (simulated HAL + pty)
  file(GLOB RC_CORE_SIM_SRC
    ${RC_CORE_DIR}/src/*.c ${RC_CORE_DIR}/drivers/*.c ${RC_CORE_DIR}/profiles/*.c
    ${RC_CORE_DIR}/ports/posix/*.c
    ${RC_CORE_DIR}/examples/hexapod/hexapod_config.c ${RC_CORE_DIR}/examples/diffdrive/diffdrive_config.c)
  add_executable(rc_sim ${RC_CORE_DIR}/examples/sim_main.c ${RC_CORE_SIM_SRC})
  target_include_directories(rc_sim PRIVATE ${RC_CORE_DIR}/include ${RC_CORE_DIR}/ports/posix ${RC_CORE_DIR}/examples)
  target_link_libraries(rc_sim PRIVATE m Threads::Threads)

  add_executable(rc_host_tests tests/tc_main.cpp tests/test_unit.cpp tests/test_client.cpp)
  target_link_libraries(rc_host_tests PRIVATE rc_host)
  target_include_directories(rc_host_tests PRIVATE ${RC_CORE_DIR}/include)
  target_compile_options(rc_host_tests PRIVATE ${WARN})
  add_dependencies(rc_host_tests rc_sim)
  if(RC_HOST_BUILD_TOOLS)
    add_dependencies(rc_host_tests rc_ctl)
  endif()
  add_test(NAME rc_host_tests
    COMMAND rc_host_tests --sim $<TARGET_FILE:rc_sim> --ctl $<TARGET_FILE_DIR:rc_host_tests>/rc_ctl
            --json ${CMAKE_CURRENT_BINARY_DIR}/results_host.json)
endif()
