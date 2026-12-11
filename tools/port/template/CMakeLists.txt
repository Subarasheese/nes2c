# A game as a native program: its readable C on the NES port toolkit (tools/port/). Copy this folder to
# games/<game>/port/, fill in game.c, and give the game's generated C (nes2c's OUT/c) as GAME_C_DIR:
#
#     cmake -S games/<game>/port -B build/<game>/port -G Ninja -DCMAKE_BUILD_TYPE=Release -DGAME_C_DIR=OUT/c
#     cmake --build build/<game>/port
#     build/<game>/port/game [your own ROM]
cmake_minimum_required(VERSION 3.20)
project(game_port C)

get_filename_component(NES_TO_C_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../.. ABSOLUTE)
set(GAME_C_DIR ${NES_TO_C_ROOT}/build/game/c CACHE PATH "the game's generated C (nes2c's OUT/c)")
include(${NES_TO_C_ROOT}/tools/port/port.cmake)

nes_port(game C_DIR ${GAME_C_DIR} GAME ${CMAKE_CURRENT_LIST_DIR}/game.c)
