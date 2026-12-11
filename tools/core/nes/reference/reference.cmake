# The NES's reference tools, built only for development, never into a game (included from ../CMakeLists.txt with
# NES_REFERENCE set to this folder).

# ares's Famicom core, ported to C (ares/, ISC licence), and its two timings (nes_machine.c)
add_library(nes_board STATIC ${NES_REFERENCE}/ares/m6502.c ${NES_REFERENCE}/ares/nes.c ${NES_REFERENCE}/ares/ppu.c
	${NES_REFERENCE}/ares/apu.c ${NES_REFERENCE}/ares/board.c ${NES_REFERENCE}/ares/boards_nintendo.c
	${NES_REFERENCE}/ares/boards_mmc5.c ${NES_REFERENCE}/ares/boards_konami.c
	${NES_REFERENCE}/ares/boards_namco_sunsoft.c ${NES_REFERENCE}/ares/boards_others.c
	${NES_REFERENCE}/ares/boards_homebrew.c ${NES_REFERENCE}/nes_machine.c)
target_include_directories(nes_board PUBLIC ${NES_REFERENCE} ${NES_REFERENCE}/ares)
if(NOT MSVC)
	target_link_libraries(nes_board PUBLIC m)
endif()

# the reference: the original game, with per-frame hashes and traces
add_executable(nesref ${NES_REFERENCE}/nesref.c)
target_link_libraries(nesref PRIVATE nes_board)
set_target_properties(nesref PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${NES_BIN})

# the lift's oracle: one instruction at a time on the reference's 6502 core
add_executable(oracle_6502_step ${NES_REFERENCE}/oracle_6502_step.c ${NES_REFERENCE}/ares/m6502.c)
target_include_directories(oracle_6502_step PRIVATE ${NES_REFERENCE}/ares)
set_target_properties(oracle_6502_step PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${NES_BIN})

# the reference running a game's translated C (never committed) in place of its core: -DNES_TRANSLATED=<its folder>
# builds nesref_translated, whose hashes must equal the lazy reference's
if(NES_TRANSLATED)
	file(GLOB NES_TRANSLATED_SOURCES ${NES_TRANSLATED}/*.c)
	add_executable(nesref_translated ${NES_REFERENCE}/nesref.c ${NES_TRANSLATED_SOURCES})
	target_compile_definitions(nesref_translated PRIVATE NES_TRANSLATED)
	target_link_libraries(nesref_translated PRIVATE nes_board)
	set_source_files_properties(${NES_TRANSLATED_SOURCES} PROPERTIES COMPILE_OPTIONS "-O1;-w")
	set_target_properties(nesref_translated PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${NES_BIN})
endif()

# the reference running a game's readable C (never committed; tools/core/nes/decompile_6502.py) with its runtime
# (../runtime/): -DNES_READABLE=<its folder> builds nesref_readable, whose hashes must equal the lazy reference's
if(NES_READABLE)
	file(GLOB_RECURSE NES_READABLE_SOURCES ${NES_READABLE}/*.c)
	add_executable(nesref_readable ${NES_REFERENCE}/nesref.c ${NES_REFERENCE}/../runtime/nes_readable.c
		${NES_READABLE_SOURCES})
	target_compile_definitions(nesref_readable PRIVATE NES_READABLE)
	# -DNES_NO_TIMING=ON: the C without the branches' and page crossings' cycles (runtime/nes_runtime.h)
	if(NES_NO_TIMING)
		target_compile_definitions(nesref_readable PRIVATE NES_NO_TIMING)
	endif()
	target_include_directories(nesref_readable PRIVATE ${NES_REFERENCE}/../runtime ${NES_READABLE})
	target_link_libraries(nesref_readable PRIVATE nes_board)
	set_source_files_properties(${NES_READABLE_SOURCES} PROPERTIES COMPILE_OPTIONS "-O1;-w")
	set_target_properties(nesref_readable PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${NES_BIN})
endif()
