cmake_minimum_required(VERSION 3.22)
project(soccat_onboard LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
option(SOCCAT_STATIC "Link statically: one file to copy to the board" OFF)

add_library(soccat STATIC
  src/model.cpp src/network.cpp src/policy.cpp
  src/serial_port.cpp src/dynamixel.cpp src/imu.cpp src/body.cpp
  src/controller.cpp src/link.cpp src/robot_config.cpp)
target_include_directories(soccat PUBLIC src)
target_compile_options(soccat PRIVATE -Wall -Wextra -Wconversion -Wshadow)

function(soccat_program name source)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE soccat)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wshadow)
  if(SOCCAT_STATIC)
    target_link_options(${name} PRIVATE -static)
  endif()
endfunction()

soccat_program(soccat-policy src/policy_main.cpp)
soccat_program(soccat-bus src/bus_main.cpp)
soccat_program(soccat-control src/control_main.cpp)
soccat_program(body-tool tests/body_tool.cpp)  # drives the servo driver for tests/test_body.py
soccat_program(controller-tool tests/controller_tool.cpp)  # steps the controller for tests/test_controller.py
