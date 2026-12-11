# The NES tools: the reference (nesref) and the lift's oracle, built only for development, never into a game.
#
#     cmake -S tools/core/nes -B build/nes -G Ninja -DCMAKE_BUILD_TYPE=Release
#     cmake --build build/nes
#
# The programs go to build/bin. The board is ares's Famicom core ported to C (reference/ares/, ISC licence).
cmake_minimum_required(VERSION 3.20)
project(nes_tools C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT MSVC)
	add_compile_options(-Wall -Wextra)
endif()

set(NES ${CMAKE_CURRENT_LIST_DIR})
set(NES_BIN ${CMAKE_BINARY_DIR}/../bin)

set(NES_REFERENCE ${NES}/reference)
include(${NES_REFERENCE}/reference.cmake)

# other tools of this folder bring their own file (the 6502 disassembler's oracle, say)
if(EXISTS ${NES}/oracle/oracle.cmake)
	include(${NES}/oracle/oracle.cmake)
endif()
