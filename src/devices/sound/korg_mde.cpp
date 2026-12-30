// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg MDE (Fujitsu MB87405) effects processor

    128 words of 48 bits, 64Kx20 delay RAM, two LFO phases
    4 input buses, 4 outputs to a time-shared converter
    Used in: Korg M1, M1R, M3R, 01/W, 01R/W, 03R/W

    TODO:
    - LFO tables are fitted to recordings
    - LFO waveform 3 is a rising ramp read from the Wavestation's pitch
      shifters; its scale and wrap are unverified
    - products are rounded up before the sign, as recordings show; untested at the pins
    - control register: bit 0 is assumed to hold the accumulator at zero

***************************************************************************/

#include "emu.h"
#include "korg_mde.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_MDE, korg_mde_device, "korg_mde", "Korg MDE Effects Processor")

korg_mde_device::korg_mde_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_MDE, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_stream(nullptr)
{
}

void korg_mde_device::device_start()
{
	m_ram = make_unique_clear<s32 []>(0x10000);
	std::fill(std::begin(m_program), std::end(m_program), 0);
	std::fill(std::begin(m_latch), std::end(m_latch), 0);
	std::fill(std::begin(m_phase), std::end(m_phase), 0);
	std::fill(std::begin(m_out), std::end(m_out), 0);
	std::fill(std::begin(m_dac), std::end(m_dac), 0);
	m_control = 0;
	m_acc = m_t = m_t_previous = m_memory = m_cr = m_mod = 0;
	m_base = m_pointer = 0;
	m_sum = 0;
	m_sign = false;

	static constexpr double SKEW = 0.245;
	for (unsigned step = 0; step < 128; step++)
	{
		const unsigned m = std::min(step, 127 - step);
		const double angle = M_PI * (m + 0.5) / 64.0;
		const double shape = sin(angle) * sin(angle) / (1.0 + SKEW * cos(angle));
		m_wave[0][step] = std::lround(4096.0 * (1.0 - cos(angle)));
		m_wave[1][step] = std::max<s32>(std::lround(8066.0 * shape) - 3, 0);
		m_wave[2][step] = m * 128;
		m_wave[3][step] = step * 64;
	}

	m_stream = stream_alloc(CHANNELS, CHANNELS, clock() / 1024);

	save_pointer(NAME(m_ram), 0x10000);
	save_item(NAME(m_program));
	save_item(NAME(m_latch));
	save_item(NAME(m_control));
	save_item(NAME(m_acc));
	save_item(NAME(m_t));
	save_item(NAME(m_t_previous));
	save_item(NAME(m_memory));
	save_item(NAME(m_cr));
	save_item(NAME(m_mod));
	save_item(NAME(m_base));
	save_item(NAME(m_pointer));
	save_item(NAME(m_phase));
	save_item(NAME(m_sum));
	save_item(NAME(m_sign));
	save_item(NAME(m_out));
	save_item(NAME(m_dac));
}

void korg_mde_device::device_reset()
{
}

void korg_mde_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 1024);
}

void korg_mde_device::write(offs_t offset, u8 data)
{
	if (offset < 6)
	{
		m_latch[offset] = data;
		return;
	}

	m_stream->update();
	if (offset == 6)
	{
		u64 word = 0;
		for (unsigned i = 0; i < 6; i++)
			word |= u64(m_latch[i]) << (i * 8);
		m_program[data & 0x7f] = word;
	}
	else
		m_control = data;
}

s32 korg_mde_device::lfo(u64 word) const
{
	static constexpr u32 QUADRANT[4] = { 0x40000, 0x80000, 0xc0000, 0x00000 };

	const u32 phase = (m_sum + QUADRANT[BIT(word, 42, 2)]) & 0xfffff;
	return m_wave[(BIT(word, 45) << 1) | BIT(word, 44)][phase >> 13];
}

void korg_mde_device::run(const s32 (&bus)[CHANNELS])
{
	for (unsigned i = 0; i < WORDS; i++)
	{
		const unsigned number = (FRAME_START + i) & (WORDS - 1);
		const u64 word = m_program[number];
		const u64 next = m_program[(number + 1) & (WORDS - 1)];
		const u16 a = BIT(word, 0, 16);
		const unsigned x = BIT(word, 27, 3);
		const unsigned h = BIT(word, 40, 2);
		const s32 previous = m_acc;

		if (i == 0)
			m_pointer--;
		if (!(i % (WORDS / CHANNELS)))
			m_dac[i / (WORDS / CHANNELS)] = m_out[i / (WORDS / CHANNELS)];

		const unsigned q = BIT(word, 32, 2);
		if (q != (((number + 2) >> 5) & 3))
			m_out[q] = previous;

		s32 operand = 0;
		if (x == 3)
			operand = lfo(word);
		else
		{
			switch (x)
			{
			case 0: operand = m_memory; break;
			case 1: operand = m_acc; break;
			case 2: operand = BIT(word, 35) ? m_t_previous : m_t; break;
			default: operand = bus[x & 3]; break;
			}

			const bool negative = operand < 0;
			if (BIT(word, 43) && m_sign)
			{
				m_acc = saturate(-s64(m_acc));
				if (x == 1)
					operand = m_acc;
			}
			if (BIT(word, 42))
				m_sign = negative;
		}

		const s32 coefficient = BIT(word, 26) ? m_cr : s32(BIT(word, 16, 9));
		s64 product = (s64(operand) * coefficient + 0x1ff) >> 9;
		if (BIT(word, 25))
			product = -product;

		if (BIT(h, 1))
			m_sum = (m_phase[h & 1] + a) & 0xfffff;
		else
		{
			const u16 address = m_pointer + a + (BIT(h, 0) ? m_base + (m_mod >> 5) : 0);
			if (BIT(next, 46))
				m_ram[address] = previous;
			else
				m_memory = m_ram[address];
		}

		switch (BIT(next, 30, 2))
		{
		case 0: m_acc = saturate(product); break;
		case 1: m_acc = saturate(operand + product); break;
		case 2: m_acc = saturate(m_acc + product); break;
		case 3: m_acc = saturate(m_t + product); break;
		}
		if (BIT(m_control, 0))
			m_acc = 0;

		if (BIT(next, 35))
		{
			m_t_previous = m_t;
			m_t = m_acc;
		}

		const unsigned g = BIT(next, 36, 4);
		if (BIT(h, 1))
		{
			if ((g & 3) == 3)
				m_cr = BIT(m_sum, 4, 9);
			if (BIT(g, 3))
				m_phase[h & 1] = m_sum;
		}
		else
		{
			if (BIT(g, 2))
			{
				if (BIT(h, 0))
					m_cr = (m_mod & 0x1f) << 4;
				else
					m_base = a;
			}
			if (BIT(g, 0))
				m_cr = std::min(m_acc >> 4, 511) & 511;
			if (BIT(g, 1))
			{
				m_mod = m_acc;
				m_cr = (m_acc & 0x1f) << 4;
			}
		}
	}
}

void korg_mde_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
	{
		s32 bus[CHANNELS];
		for (unsigned i = 0; i < CHANNELS; i++)
			bus[i] = s32(stream.get(i, sample) * 524288.0F);

		run(bus);

		for (unsigned i = 0; i < CHANNELS; i++)
		{
			const s32 value = m_dac[3 - i];
			const s32 magnitude = value < 0 ? ~value : value;
			const unsigned shift = magnitude < 0x20000 ? 2 : magnitude < 0x40000 ? 3 : 4;
			stream.put_int(i, sample, (value >> shift) << shift, 524288);
		}
	}
}
