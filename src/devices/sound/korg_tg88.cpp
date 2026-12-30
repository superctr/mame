// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg TG88 (Fujitsu MB87726) tone generator

    32 voices, 16-bit samples, 16 banks of 1M words
    Used in: Korg 01/W, 01R/W, 03R/W, Wavestation A/D, Wavestation SR

    TODO:
    - interpolation kernel is fitted to recordings
    - hard sync is unverified: when and where the slave restarts, and its delay
    - 48 kHz mode

***************************************************************************/

#include "emu.h"
#include "korg_tg88.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_TG88, korg_tg88_device, "korg_tg88", "Korg TG88 Tone Generator")

korg_tg88_device::korg_tg88_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_TG88, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, device_rom_interface(mconfig, *this)
	, m_stream(nullptr)
	, m_wave_inputs(0)
	, m_wave_input{ }
{
}

void korg_tg88_device::device_start()
{
	static constexpr double SERIES[] = { 1.0, 2.0177, 1.8596, 1.5115, 0.8269, 0.1604 };
	static constexpr s32 UNITY = 2048;
	static constexpr double LAG = 0.045; // words

	m_kernel = std::make_unique<s16 []>(PHASES * TAPS);
	for (unsigned phase = 0; phase < PHASES; phase++)
	{
		s16 *const row = &m_kernel[phase * TAPS];
		s32 rest = UNITY;
		for (unsigned tap = 0; tap < TAPS; tap++)
		{
			const double position = double(phase) / PHASES + tap - TAPS / 2.0 - LAG;
			double sum = 0.0;
			for (unsigned n = 0; n < std::size(SERIES); n++)
				sum += SERIES[n] * cos(n * M_PI * position * 2.0 / TAPS);
			row[tap] = s16(std::lround(sum * UNITY / TAPS));
			rest -= row[tap];
		}
		*std::max_element(row, row + TAPS) += rest;
	}

	if (m_wave_inputs > MAX_WAVE_INPUTS)
		fatalerror("%s: %u wave inputs, at most %u\n", tag(), m_wave_inputs, MAX_WAVE_INPUTS);
	m_stream = stream_alloc(m_wave_inputs, VOICES, clock() / 1024);

	std::fill(std::begin(m_register), std::end(m_register), 0);
	std::fill(std::begin(m_voice), std::end(m_voice), voice{ });

	save_item(NAME(m_register));
	save_item(STRUCT_MEMBER(m_voice, start));
	save_item(STRUCT_MEMBER(m_voice, address));
	save_item(STRUCT_MEMBER(m_voice, fraction));
	save_item(STRUCT_MEMBER(m_voice, level));
	save_item(STRUCT_MEMBER(m_voice, target));
	save_item(STRUCT_MEMBER(m_voice, rate));
	save_item(STRUCT_MEMBER(m_voice, pending));
	save_item(STRUCT_MEMBER(m_voice, looped));
	save_item(STRUCT_MEMBER(m_voice, active));
	save_item(STRUCT_MEMBER(m_voice, restart));
}

void korg_tg88_device::device_reset()
{
	m_stream->update();
	for (voice &v : m_voice)
		v.active = false;
}

void korg_tg88_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 1024);
}

void korg_tg88_device::rom_bank_pre_change()
{
	m_stream->update();
}

u32 korg_tg88_device::bank(unsigned number) const
{
	return ((m_register[number * REGISTERS + 1] & 0x0f) ^ 0x08) << 20;
}

u32 korg_tg88_device::start(unsigned number) const
{
	const u16 *const reg = &m_register[number * REGISTERS];
	return reg[2] | ((reg[3] & 0x0f) << 16);
}

u32 korg_tg88_device::loop(unsigned number) const
{
	const u16 *const reg = &m_register[number * REGISTERS];
	return reg[4] | ((reg[5] & 0x0f) << 16);
}

u32 korg_tg88_device::end(unsigned number) const
{
	const u16 *const reg = &m_register[number * REGISTERS];
	return -(reg[6] | (reg[7] << 16)) & 0xfffff;
}

void korg_tg88_device::sync(unsigned number)
{
	for (unsigned slave = 0; slave < VOICES; slave++)
	{
		const u16 *const reg = &m_register[slave * REGISTERS];
		const u32 source = BIT(reg[3], 4, 4) | (BIT(reg[5], 7) << 4);
		if (BIT(reg[1], 6) && source == number)
			m_voice[slave].restart = true;
	}
}

u16 korg_tg88_device::read(offs_t offset, u16 mem_mask)
{
	switch (offset)
	{
	case 0:
		return 0;

	case 1:
	case 2:
		{
			m_stream->update();
			u16 result = 0;
			for (unsigned i = 0; i < 16; i++)
				result |= m_voice[(offset - 1) * 16 + i].active ? 1 << i : 0;
			return result;
		}

	case 3:
		{
			const u16 data = read_word((bank(0) | start(0)) << 1);
			return (data >> 1) | (data << 15);
		}
	}

	if (!machine().side_effects_disabled())
		logerror("%s: unknown read %03x\n", machine().describe_context(), offset * 2);
	return 0;
}

void korg_tg88_device::write(offs_t offset, u16 data, u16 mem_mask)
{
	m_stream->update();

	if ((offset % REGISTERS) == 0x0d)
	{
		const unsigned number = data & 0x1f;
		voice &v = m_voice[number];
		v.active = BIT(data, 7);
		v.start = start(number);
		v.address = v.start + TAPS / 2;
		v.fraction = 0;
		v.looped = false;
		v.restart = false;
		return;
	}

	COMBINE_DATA(&m_register[offset]);
	if (!ACCESSING_BITS_0_7)
		return;

	voice &v = m_voice[offset / REGISTERS];
	const u16 value = m_register[offset];
	switch (offset % REGISTERS)
	{
	case 8:
		v.pending = 2;
		break;

	case 9:
		if (v.pending == 2)
		{
			v.level = value & 0x7fff;
			v.rate = 0;
			v.pending = 1;
		}
		else
		{
			v.target = m_register[offset - 1];
			v.rate = value;
			v.pending = 0;
		}
		break;
	}
}

void korg_tg88_device::step_level(voice &v)
{
	v.level += v.rate;
	if ((v.rate > 0 && v.level > v.target) || (v.rate < 0 && v.level < v.target))
		v.level = v.target;
}

s32 korg_tg88_device::update_voice(unsigned number)
{
	voice &v = m_voice[number];
	const u32 base = bank(number);
	const s32 loop_start = loop(number);
	const s32 loop_end = end(number);
	const s32 length = loop_end - loop_start;
	const s16 *const coefficient = &m_kernel[(v.fraction >> 1) * TAPS];

	s32 sum = 0;
	for (unsigned tap = 0; tap < TAPS; tap++)
	{
		s32 address = s32(v.address) - tap;
		if (v.looped)
		{
			while (address < loop_start && length > 0)
				address += length;
		}
		else if (address < s32(v.start))
			continue;
		sum += s16(read_word((base | (address & 0xfffff)) << 1)) * coefficient[tap];
	}

	if (v.restart)
	{
		v.start = start(number);
		v.address = v.start + TAPS / 2;
		v.fraction = 0;
		v.looped = false;
		v.restart = false;
	}
	else
	{
		const u32 position = v.fraction + m_register[number * REGISTERS];
		v.address += position >> 13;
		v.fraction = position & 0x1fff;
		if (s32(v.address) >= loop_end)
		{
			if (BIT(m_register[number * REGISTERS + 1], 7))
				v.active = false;
			else
			{
				if (length > 0)
					v.address = loop_start + (v.address - loop_start) % length;
				v.looped = true;
				sync(number);
			}
		}
	}

	return (std::clamp<s64>(sum >> 7, -0x80000, 0x7ffff) * v.level) >> 15;
}

void korg_tg88_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
	{
		for (unsigned input = 0; input < m_wave_inputs; input++)
			m_wave_input[input] = stream.get(input, sample);
		for (unsigned number = 0; number < VOICES; number++)
		{
			step_level(m_voice[number]);
			if (m_voice[number].active)
				stream.put_int(number, sample, update_voice(number), 0x80000);
		}
	}
}
