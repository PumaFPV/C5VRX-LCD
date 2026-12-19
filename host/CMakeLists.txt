# C5VRX-LCD port: host build of the portable composite decoder.
#   cmake -S host -B host/build && cmake --build host/build
cmake_minimum_required(VERSION 3.16)
project(cvbs_host C)
set(CMAKE_C_STANDARD 11)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wshadow -Wno-unused-parameter)
set(DEC ${CMAKE_CURRENT_LIST_DIR}/../components/cvbs_decoder)
add_executable(cvbs_tool cvbs_tool.c ${DEC}/cvbs_decoder.c ${DEC}/cvbs_synth.c)
target_include_directories(cvbs_tool PRIVATE ${DEC}/include)
