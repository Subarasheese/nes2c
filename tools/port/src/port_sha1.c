/**
 *    Name:        port_sha1.c
 *    Description: SHA-1 (FIPS 180-4), to know the player's dump is the game's, and the dump without its iNES header
 */
#include <stdio.h>
#include <string.h>

#include "port.h"

static uint32_t rotate(uint32_t value, int bits) { return value << bits | value >> (32 - bits); }

static void block(uint32_t h[5], const uint8_t *data)
{
	uint32_t w[80];
	for (int i = 0; i < 16; i++)
		w[i] = (uint32_t)data[4 * i] << 24 | (uint32_t)data[4 * i + 1] << 16 | (uint32_t)data[4 * i + 2] << 8
			| data[4 * i + 3];
	for (int i = 16; i < 80; i++)
		w[i] = rotate(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
	uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
	for (int i = 0; i < 80; i++)
	{
		uint32_t f, k;
		if (i < 20)
			f = (b & c) | (~b & d), k = 0x5a827999;
		else if (i < 40)
			f = b ^ c ^ d, k = 0x6ed9eba1;
		else if (i < 60)
			f = (b & c) | (b & d) | (c & d), k = 0x8f1bbcdc;
		else
			f = b ^ c ^ d, k = 0xca62c1d6;
		const uint32_t t = rotate(a, 5) + f + e + k + w[i];
		e = d, d = c, c = rotate(b, 30), b = a, a = t;
	}
	h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e;
}

void port_sha1(const uint8_t *data, size_t size, char hex[41])
{
	uint32_t h[5] = { 0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0 };
	size_t done = 0;
	for (; done + 64 <= size; done += 64)
		block(h, data + done);
	/* the rest, a 1 bit, zeros and the length in bits (big-endian) */
	uint8_t last[128] = { 0 };
	const size_t rest = size - done;
	memcpy(last, data + done, rest);
	last[rest] = 0x80;
	const size_t blocks = rest + 9 <= 64 ? 1 : 2;
	const uint64_t bits = (uint64_t)size * 8;
	for (int i = 0; i < 8; i++)
		last[blocks * 64 - 1 - i] = (uint8_t)(bits >> (8 * i));
	for (size_t i = 0; i < blocks; i++)
		block(h, last + 64 * i);
	for (int i = 0; i < 5; i++)
		snprintf(hex + 8 * i, 9, "%08x", (unsigned)h[i]);
}

const uint8_t *port_rom_body(const uint8_t *data, size_t size, size_t *body_size)
{
	if (size >= 16 && !memcmp(data, "NES\x1a", 4))
	{
		const size_t skip = 16 + ((data[6] & 4) ? 512 : 0);
		if (size >= skip)
		{
			*body_size = size - skip;
			return data + skip;
		}
	}
	*body_size = size;
	return data;
}
