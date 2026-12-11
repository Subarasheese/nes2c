/*
 * The NES's APU (the 2A03's sound, NTSC), ported to C from ares (commit 99a40a4): ares/fc/apu/ (apu.cpp,
 * dmc.cpp, envelope.cpp, framecounter.cpp, length.cpp, noise.cpp, pulse.cpp, sweep.cpp, triangle.cpp). See nes.h
 * for ares's licence and what differs: the mixed sample of each cycle is kept without ares's filters.
 *
 *   ares
 *
 *   Copyright (c) 2004-2025 ares team, Near et al
 *
 *   Permission to use, copy, modify, and/or distribute this software for any
 *   purpose with or without fee is hereby granted, provided that the above
 *   copyright notice and this permission notice appear in all copies.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *   WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *   MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *   ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *   WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *   ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *   OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */
#include <string.h>

#include "nes.h"

#define A (nes.apu)

static uint16_t pulseDAC[32];
static uint16_t dmcTriangleNoiseDAC[128][16][16];

static const uint8_t lengthTable[32] = {
	0x0a, 0xfe, 0x14, 0x02, 0x28, 0x04, 0x50, 0x06,
	0xa0, 0x08, 0x3c, 0x0a, 0x0e, 0x0c, 0x1a, 0x0e,
	0x0c, 0x10, 0x18, 0x12, 0x30, 0x14, 0x60, 0x16,
	0xc0, 0x18, 0x48, 0x1a, 0x10, 0x1c, 0x20, 0x1e,
};

static const uint16_t periodNTSC[2][6] = {
	{ 7457, 7456, 7458, 7457, 1, 1 },
	{ 7457, 7456, 7458, 7458, 7452, 1 },
};

static const uint16_t noisePeriodTableNTSC[16] = {
	4, 8, 16, 32, 64, 96, 128, 160, 202, 254, 380, 508, 762, 1016, 2034, 4068,
};

static const uint16_t dmcPeriodTableNTSC[16] = {
	428, 380, 340, 320, 286, 254, 226, 214, 190, 160, 142, 128, 106, 84, 72, 54,
};

void nes_apu_line(bool line);           // (nes.c: the CPU's IRQ input from the APU)
void nes_dmc_dma_pending(void);         // (nes.c: a DMC DMA wanted)

static void setIRQ(void)
{
	nes_apu_line((A.frame.irqPending && !A.frame.irqInhibit) || A.dmc.irqPending);
}

// ---- length.cpp ----

static void length_main(NesLength *l)
{
	if (l->halt == 0 && l->counter)
		l->counter--;
	if (l->delayHalt)
	{
		l->delayHalt = false;
		l->halt = l->newHalt;
	}
	if (l->delayCounter)
	{
		l->delayCounter = false;
		if (l->counter == 0)
			l->counter = lengthTable[l->counterIndex];
	}
}

static void length_power(NesLength *l, bool reset, bool isTriangle)
{
	l->enable = 0;
	if (!reset || !isTriangle)
	{
		l->counter = 0;
		l->halt = 0;
		l->delayHalt = false;
		l->newHalt = 0;
		l->delayCounter = false;
		l->counterIndex = 0;
	}
}

static void length_setEnable(NesLength *l, bool value)
{
	l->enable = value;
	if (!l->enable)
		l->counter = 0;
}

static void length_setHalt(NesLength *l, bool lengthClocking, bool value)
{
	if (!lengthClocking)
		l->halt = value;
	else
	{
		l->delayHalt = true;
		l->newHalt = value;
	}
}

static void length_setCounter(NesLength *l, bool lengthClocking, uint8_t index)
{
	if (l->enable)
	{
		if (!lengthClocking)
			l->counter = lengthTable[index & 0x1f];
		else
		{
			l->delayCounter = true;
			l->counterIndex = index & 0x1f;
		}
	}
}

// ---- envelope.cpp ----

static uint32_t envelope_volume(const NesEnvelope *e)
{
	return e->useSpeedAsVolume ? e->speed : e->decayVolume;
}

static void envelope_clock(NesEnvelope *e)
{
	if (e->reloadDecay)
	{
		e->reloadDecay = 0;
		e->decayVolume = 0xf;
		e->decayCounter = (uint8_t)(e->speed + 1);
		return;
	}
	if (--e->decayCounter == 0)
	{
		e->decayCounter = (uint8_t)(e->speed + 1);
		if (e->decayVolume || e->loopMode)
			e->decayVolume = (e->decayVolume - 1) & 0xf;
	}
}

// ---- sweep.cpp ----

static bool sweep_checkPeriod(const NesSweep *s)
{
	if (s->pulsePeriod > 0x7ff)
		return false;
	if (s->decrement == 0)
		if ((s->pulsePeriod + (s->pulsePeriod >> s->shift)) & 0x800)
			return false;
	return true;
}

static void sweep_clock(NesSweep *s, uint32_t channel)
{
	if (--s->counter == 0)
	{
		s->counter = (uint8_t)(s->period + 1);
		if (s->enable && s->shift && s->pulsePeriod > 8)
		{
			const int32_t delta = s->pulsePeriod >> s->shift;
			if (s->decrement)
			{
				s->pulsePeriod = (uint16_t)((s->pulsePeriod - delta) & 0x7ff);
				if (channel == 0)
					s->pulsePeriod = (s->pulsePeriod - 1) & 0x7ff;
			}
			else if ((s->pulsePeriod + delta) < 0x800)
				s->pulsePeriod = (uint16_t)(s->pulsePeriod + delta);
		}
	}
	if (s->reload)
	{
		s->reload = false;
		s->counter = (uint8_t)(s->period + 1);
	}
}

// ---- pulse.cpp ----

static uint8_t pulse_clock(NesPulse *p)
{
	if (!sweep_checkPeriod(&p->sweep)) return 0;
	if (p->length.counter == 0) return 0;

	static const uint8_t dutyTable[4][8] = {
		{ 0, 0, 0, 0, 0, 0, 0, 1 },     // 12.5%
		{ 0, 0, 0, 0, 0, 0, 1, 1 },     // 25.0%
		{ 0, 0, 0, 0, 1, 1, 1, 1 },     // 50.0%
		{ 1, 1, 1, 1, 1, 1, 0, 0 },     // 25.0% (negated)
	};
	uint8_t result = dutyTable[p->duty][p->dutyCounter] ? (uint8_t)envelope_volume(&p->envelope) : 0;
	if (p->sweep.pulsePeriod < 0x008) result = 0;

	if (--p->periodCounter == 0)
	{
		p->periodCounter = (uint16_t)((p->sweep.pulsePeriod + 1) * 2);
		p->dutyCounter = (p->dutyCounter - 1) & 7;
	}
	return result;
}

static void pulse_power(NesPulse *p, bool reset)
{
	length_power(&p->length, reset, false);
	p->envelope = (NesEnvelope){ 0 };
	p->sweep = (NesSweep){ 0 };
	p->sweep.counter = 1;
	p->periodCounter = 1;
	p->duty = 0;
	p->dutyCounter = 0;
	p->period = 0;
}

// ---- triangle.cpp ----

static void triangle_clockLinearLength(NesTriangle *t)
{
	if (t->reloadLinear)
		t->linearLengthCounter = t->linearLength;
	else if (t->linearLengthCounter)
		t->linearLengthCounter--;
	if (t->length.halt == 0)
		t->reloadLinear = false;
}

static uint8_t triangle_clock(NesTriangle *t)
{
	uint8_t result = t->stepCounter & 0x0f;
	if ((t->stepCounter & 0x10) == 0) result ^= 0x0f;
	if (t->length.counter == 0 || t->linearLengthCounter == 0) return result;

	if (--t->periodCounter == 0)
	{
		t->stepCounter = (t->stepCounter + 1) & 0x1f;
		t->periodCounter = (uint16_t)(t->period + 1);
	}
	return result;
}

static void triangle_power(NesTriangle *t, bool reset)
{
	length_power(&t->length, reset, true);
	t->periodCounter = 1;
	t->linearLength = 0;
	t->period = 0;
	t->stepCounter = 16;
	t->linearLengthCounter = 0;
	t->reloadLinear = 0;
}

// ---- noise.cpp ----

static uint8_t noise_clock(NesNoise *n)
{
	if (n->length.counter == 0) return 0;

	uint8_t result = (n->lfsr & 1) ? (uint8_t)envelope_volume(&n->envelope) : 0;

	if (--n->periodCounter == 0)
	{
		uint32_t feedback;
		if (n->shortMode)
			feedback = ((n->lfsr >> 0) & 1) ^ ((n->lfsr >> 6) & 1);
		else
			feedback = ((n->lfsr >> 0) & 1) ^ ((n->lfsr >> 1) & 1);
		n->lfsr = (uint16_t)(((n->lfsr >> 1) | (feedback << 14)) & 0x7fff);
		n->periodCounter = noisePeriodTableNTSC[n->period];
	}
	return result;
}

static void noise_power(NesNoise *n, bool reset)
{
	length_power(&n->length, reset, false);
	n->envelope = (NesEnvelope){ 0 };
	n->periodCounter = 1;
	n->period = 0;
	n->shortMode = 0;
	n->lfsr = 1;
}

// ---- dmc.cpp ----

static void dmc_start(NesDmc *d)
{
	if (d->lengthCounter == 0)
	{
		d->readAddress = (uint16_t)((0x4000 + (d->addressLatch << 6)) & 0x7fff);
		d->lengthCounter = (uint16_t)((d->lengthLatch << 4) + 1);
		if (!d->dmaBufferValid)
			d->dmaDelayCounter = d->periodCounter & 1 ? 2 : 3;
	}
}

static void dmc_stop(NesDmc *d) { d->lengthCounter = 0; }

static uint8_t dmc_clock(NesDmc *d)
{
	uint8_t result = d->dacLatch;
	if (--d->periodCounter == 0)
	{
		if (d->sampleValid)
		{
			const int32_t delta = (((d->sample >> d->bitCounter) & 1) << 2) - 2;
			const uint32_t data = (uint32_t)(d->dacLatch + delta);
			if ((data & 0x80) == 0) d->dacLatch = (uint8_t)data;
		}
		d->bitCounter = (d->bitCounter + 1) & 7;
		if (d->bitCounter == 0)
		{
			if (d->dmaBufferValid)
			{
				d->sampleValid = true;
				d->sample = d->dmaBuffer;
				d->dmaBufferValid = false;
				if (d->lengthCounter > 0)
					nes_dmc_dma_pending();
			}
			else
				d->sampleValid = false;
		}
		d->periodCounter = dmcPeriodTableNTSC[d->period];
	}
	if (d->dmaDelayCounter > 0 && --d->dmaDelayCounter == 0)
		nes_dmc_dma_pending();
	return result;
}

static void dmc_power(NesDmc *d)
{
	*d = (NesDmc){ 0 };
	d->periodCounter = dmcPeriodTableNTSC[0];
}

// the byte a DMC DMA read (DMC::setDMABuffer)
void apu_dmc_buffer(uint8_t data)
{
	NesDmc *d = &A.dmc;
	d->dmaBuffer = data;
	d->dmaBufferValid = true;
	d->lengthCounter--;
	d->readAddress = (d->readAddress + 1) & 0x7fff;
	if (d->lengthCounter == 0)
	{
		if (d->loopMode)
		{
			d->readAddress = (uint16_t)((0x4000 + (d->addressLatch << 6)) & 0x7fff);
			d->lengthCounter = (uint16_t)((d->lengthLatch << 4) + 1);
		}
		else if (d->irqEnable)
		{
			d->irqPending = true;
			setIRQ();
		}
	}
}

uint16_t apu_dmc_address(void) { return (uint16_t)(0x8000 | A.dmc.readAddress); }

// ---- framecounter.cpp ----

static uint16_t frame_period(void) { return periodNTSC[A.frame.mode][A.frame.step]; }

static bool frame_lengthClocking(void)
{
	// because the CPU writes before the APU clock, the counter must be 1
	return A.frame.counter == 1 && (A.frame.step == 1 || A.frame.step == 4);
}

static void clockQuarterFrame(void)
{
	envelope_clock(&A.pulse1.envelope);
	envelope_clock(&A.pulse2.envelope);
	triangle_clockLinearLength(&A.triangle);
	envelope_clock(&A.noise.envelope);
}

static void clockHalfFrame(void)
{
	length_main(&A.pulse1.length);
	sweep_clock(&A.pulse1.sweep, 0);
	length_main(&A.pulse2.length);
	sweep_clock(&A.pulse2.sweep, 1);
	length_main(&A.triangle.length);
	length_main(&A.noise.length);

	envelope_clock(&A.pulse1.envelope);
	envelope_clock(&A.pulse2.envelope);
	triangle_clockLinearLength(&A.triangle);
	envelope_clock(&A.noise.envelope);
}

static void frame_main(void)
{
	NesFrameCounter *f = &A.frame;
	--f->counter;
	f->odd = !f->odd;

	if (!f->odd)
	{
		// the IRQ is reset on the next GET cycle
		if (f->delayIRQ)
		{
			f->delayIRQ = false;
			f->irqPending = 0;
			setIRQ();
		}
		// the counter is reloaded on the GET cycle after next
		if (f->delayCounter[0])
		{
			f->step = 0;
			f->counter = frame_period();
			if (f->mode == 1)
				clockHalfFrame();
		}
		f->delayCounter[0] = f->delayCounter[1];
		f->delayCounter[1] = false;
	}

	if (f->counter != 0)
		return;

	switch (f->step)
	{
	case 0:
		f->step = 1;
		clockQuarterFrame();
		break;
	case 1:
		f->step = 2;
		clockHalfFrame();
		break;
	case 2:
		f->step = 3;
		clockQuarterFrame();
		break;
	case 3:
		f->step = 4;
		if (f->mode == 0) f->irqPending = 1;
		break;
	case 4:
		f->step = 5;
		clockHalfFrame();
		if (f->mode == 0)
		{
			f->irqPending = 1;
			setIRQ();
		}
		break;
	case 5:
		f->step = 0;
		if (f->mode == 0)
		{
			f->irqPending = !f->irqInhibit;
			setIRQ();
		}
		break;
	}
	f->counter = frame_period();
}

static void frame_power(bool reset)
{
	NesFrameCounter *f = &A.frame;
	f->irqInhibit = 0;
	if (!reset) f->mode = 0;
	f->irqPending = 0;
	f->step = 0;
	f->counter = frame_period();
	f->odd = true;
	f->delayIRQ = false;
	f->delayCounter[0] = false;
	f->delayCounter[1] = false;
}

static void frame_write(uint8_t data)
{
	NesFrameCounter *f = &A.frame;
	f->mode = data >> 7;
	f->delayCounter[1] = true;
	f->irqInhibit = (data >> 6) & 1;
	if (f->irqInhibit)
	{
		f->irqPending = 0;
		setIRQ();
	}
}

// ---- apu.cpp ----

void apu_init(void)
{
	for (uint32_t amp = 0; amp < 32; amp++)
		pulseDAC[amp] = amp == 0 ? 0 : (uint16_t)(32768.0 * 95.88 / (8128.0 / amp + 100.0));
	for (uint32_t dmcAmp = 0; dmcAmp < 128; dmcAmp++)
		for (uint32_t triangleAmp = 0; triangleAmp < 16; triangleAmp++)
			for (uint32_t noiseAmp = 0; noiseAmp < 16; noiseAmp++)
				dmcTriangleNoiseDAC[dmcAmp][triangleAmp][noiseAmp] = dmcAmp == 0 && triangleAmp == 0 && noiseAmp == 0
					? 0 : (uint16_t)(32768.0 * 159.79 / (100.0 + 1.0 / (triangleAmp / 8227.0 + noiseAmp / 12241.0
						+ dmcAmp / 22638.0)));
}

void apu_tick(void)
{
	const uint32_t pulseOutput = (uint32_t)pulse_clock(&A.pulse1) + pulse_clock(&A.pulse2);
	const uint32_t triangleOutput = triangle_clock(&A.triangle);
	const uint32_t noiseOutput = noise_clock(&A.noise);
	const uint32_t dmcOutput = dmc_clock(&A.dmc);
	frame_main();

	int32_t output = 0;
	output += pulseDAC[pulseOutput & 31];
	output += dmcTriangleNoiseDAC[dmcOutput & 127][triangleOutput & 15][noiseOutput & 15];
	output += nes.cart.audio;   // the cartridge's expansion sound (board.h)
	if (output > 32767) output = 32767;
	if (output < -32768) output = -32768;
	if (nes.sampleCount < NES_SAMPLES_MAX)
		nes.samples[nes.sampleCount++] = (int16_t)output;
}

void apu_power(void)
{
	memset(&A, 0, sizeof A);
	pulse_power(&A.pulse1, false);
	pulse_power(&A.pulse2, false);
	triangle_power(&A.triangle, false);
	noise_power(&A.noise, false);
	dmc_power(&A.dmc);
	frame_power(false);
	setIRQ();
}

uint8_t apu_read_io(uint16_t address)
{
	uint8_t data = nes.openBus;
	if (address == 0x4015)
	{
		data = (uint8_t)((data & 0x20) | (A.pulse1.length.counter != 0) | (A.pulse2.length.counter != 0) << 1
			| (A.triangle.length.counter != 0) << 2 | (A.noise.length.counter != 0) << 3
			| (A.dmc.lengthCounter != 0) << 4 | A.frame.irqPending << 6 | A.dmc.irqPending << 7);
		A.frame.delayIRQ = true;
	}
	return data;
}

void apu_write_io(uint16_t address, uint8_t data)
{
	switch (address)
	{
	case 0x4000:
	case 0x4004:
	{
		NesPulse *p = address == 0x4000 ? &A.pulse1 : &A.pulse2;
		p->envelope.speed = data & 15;
		p->envelope.useSpeedAsVolume = (data >> 4) & 1;
		p->envelope.loopMode = (data >> 5) & 1;
		length_setHalt(&p->length, frame_lengthClocking(), (data >> 5) & 1);
		p->duty = data >> 6;
		return;
	}
	case 0x4001:
	case 0x4005:
	{
		NesPulse *p = address == 0x4001 ? &A.pulse1 : &A.pulse2;
		p->sweep.shift = data & 7;
		p->sweep.decrement = (data >> 3) & 1;
		p->sweep.period = (data >> 4) & 7;
		p->sweep.enable = (data >> 7) & 1;
		p->sweep.reload = true;
		return;
	}
	case 0x4002:
	case 0x4006:
	{
		NesPulse *p = address == 0x4002 ? &A.pulse1 : &A.pulse2;
		p->period = (uint16_t)((p->period & 0x700) | data);
		p->sweep.pulsePeriod = (uint16_t)((p->sweep.pulsePeriod & 0x700) | data);
		return;
	}
	case 0x4003:
	case 0x4007:
	{
		NesPulse *p = address == 0x4003 ? &A.pulse1 : &A.pulse2;
		p->period = (uint16_t)((p->period & 0xff) | (data & 7) << 8);
		p->sweep.pulsePeriod = (uint16_t)((p->sweep.pulsePeriod & 0xff) | (data & 7) << 8);
		p->dutyCounter = 0;
		p->envelope.reloadDecay = true;
		length_setCounter(&p->length, frame_lengthClocking(), data >> 3);
		return;
	}
	case 0x4008:
		A.triangle.linearLength = data & 0x7f;
		length_setHalt(&A.triangle.length, frame_lengthClocking(), data >> 7);
		return;
	case 0x400a:
		A.triangle.period = (uint16_t)((A.triangle.period & 0x700) | data);
		return;
	case 0x400b:
		A.triangle.period = (uint16_t)((A.triangle.period & 0xff) | (data & 7) << 8);
		A.triangle.reloadLinear = true;
		length_setCounter(&A.triangle.length, frame_lengthClocking(), data >> 3);
		return;
	case 0x400c:
		A.noise.envelope.speed = data & 15;
		A.noise.envelope.useSpeedAsVolume = (data >> 4) & 1;
		length_setHalt(&A.noise.length, frame_lengthClocking(), (data >> 5) & 1);
		A.noise.envelope.loopMode = (data >> 5) & 1;
		return;
	case 0x400e:
		A.noise.period = data & 15;
		A.noise.shortMode = data >> 7;
		return;
	case 0x400f:
		A.noise.envelope.reloadDecay = true;
		length_setCounter(&A.noise.length, frame_lengthClocking(), data >> 3);
		return;
	case 0x4010:
		A.dmc.period = data & 15;
		A.dmc.loopMode = (data >> 6) & 1;
		A.dmc.irqEnable = data >> 7;
		A.dmc.irqPending = A.dmc.irqPending && A.dmc.irqEnable && !A.dmc.loopMode;
		setIRQ();
		return;
	case 0x4011:
		A.dmc.dacLatch = data & 0x7f;
		return;
	case 0x4012:
		A.dmc.addressLatch = data;
		return;
	case 0x4013:
		A.dmc.lengthLatch = data;
		return;
	case 0x4015:
		length_setEnable(&A.pulse1.length, data & 1);
		length_setEnable(&A.pulse2.length, (data >> 1) & 1);
		length_setEnable(&A.triangle.length, (data >> 2) & 1);
		length_setEnable(&A.noise.length, (data >> 3) & 1);
		if (((data >> 4) & 1) == 0) dmc_stop(&A.dmc);
		if (((data >> 4) & 1) == 1) dmc_start(&A.dmc);
		A.dmc.irqPending = false;
		setIRQ();
		return;
	case 0x4017:
		frame_write(data);
		return;
	}
}
