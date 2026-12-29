# SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
cmake_minimum_required(VERSION 3.16)
project(xsim_consumer LANGUAGES CXX)

set(XSIM_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH "XSim source tree")
set(XSIM_WORLD_ONLY ON)
add_subdirectory("${XSIM_SOURCE_DIR}" xsim-build EXCLUDE_FROM_ALL)

add_executable(xsim_embedded_example main.cpp)
target_link_libraries(xsim_embedded_example PRIVATE XSim::World)
enable_testing()
add_test(NAME xsim_embedded COMMAND xsim_embedded_example)
