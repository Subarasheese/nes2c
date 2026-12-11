/**
 *    Name:        game.c
 *    Description: a game's port: what the toolkit's frontend (tools/port/) needs to know of it. Copy this folder
 *                 to games/<game>/port/ and fill in the game's title, its file names and its ROM's SHA-1 (of the
 *                 dump without an iNES header)
 */
#include "port.h"

const PortGame port_game = {
	.title = "GAME TITLE",
	.short_name = "game",
	.rom_name = "game.nes",
	.sha1 = "0000000000000000000000000000000000000000",
};
