// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg DF88 (Fujitsu MB87727) digital filter and amplifier

    32 voices, treble emphasis, four-pole lowpass filter, linear ramps for
    the filter coefficient and amplitude, pan to 4 buses
    Used in: Korg 01/W, 01R/W, 03R/W

    TODO:
    - widths, rounding and output shift are assumed
    - read port at 000 as at 300 is assumed
    - serial output, filter modes

***************************************************************************/

#include "emu.h"
#include "korg_df88.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_DF88, korg_df88_device, "korg_df88", "Korg DF88 Digital Filter")

korg_df88_device::korg_df88_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_DF88, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_stream(nullptr)
	, m_address(0)
	, m_late{ 0, 0, 0, 0 }
	, m_shift(7)
{
}

void korg_df88_device::device_start()
{
	m_stream = stream_alloc(VOICES, BUSES, clock() / 1024);

	for (auto &bank : m_register)
		std::fill(std::begin(bank), std::end(bank), 0);
	std::fill(std::begin(m_amplitude_target), std::end(m_amplitude_target), 0);
	std::fill(std::begin(m_pole_target), std::end(m_pole_target), 0);
	std::fill(std::begin(m_amplitude), std::end(m_amplitude), 0);
	std::fill(std::begin(m_pole), std::end(m_pole), 0);

	save_item(NAME(m_register));
	save_item(NAME(m_address));
	save_item(NAME(m_amplitude_target));
	save_item(NAME(m_pole_target));
	save_item(NAME(m_amplitude));
	save_item(NAME(m_pole));
	save_item(NAME(m_input));
	save_item(NAME(m_state));
	save_item(NAME(m_late));
}

void korg_df88_device::device_reset()
{
	m_stream->update();
	for (auto &input : m_input)
		std::fill(std::begin(input), std::end(input), 0);
	for (auto &state : m_state)
		std::fill(std::begin(state), std::end(state), 0);
}

void korg_df88_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 1024);
}

u16 korg_df88_device::read(offs_t offset)
{
	switch (offset)
	{
	case 0x000:
	case 0x180:
		{
			const unsigned voice = m_address & 0x1f;
			switch (BIT(m_address, 5, 3))
			{
			case AMPLITUDE_LEVEL:
				m_stream->update();
				return m_amplitude[voice];

			case POLE_LEVEL:
				m_stream->update();
				return m_pole[voice];
			}
			return m_register[BIT(m_address, 5, 3)][voice];
		}

	case 0x1e0: // busy
		return 0;
	}

	if (!machine().side_effects_disabled())
		logerror("%s: unknown read %03x\n", machine().describe_context(), offset * 2);
	return 0;
}

void korg_df88_device::write(offs_t offset, u16 data, u16 mem_mask)
{
	if (offset == 0x180)
	{
		COMBINE_DATA(&m_address);
		return;
	}
	if (offset >= 0x100)
	{
		logerror("%s: unknown write %03x = %04x\n", machine().describe_context(), offset * 2, data);
		return;
	}

	m_stream->update();
	const unsigned bank = BIT(offset, 5, 3);
	const unsigned voice = offset & 0x1f;
	COMBINE_DATA(&m_register[bank][voice]);
	if (!ACCESSING_BITS_0_7)
		return;

	if (bank == AMPLITUDE_RATE)
		m_amplitude_target[voice] = m_register[AMPLITUDE_TARGET][voice];
	else if (bank == POLE_RATE)
		m_pole_target[voice] = m_register[POLE_TARGET][voice];
}

void korg_df88_device::step(s32 &level, u16 rate, u16 target)
{
	const s32 delta = s16(rate);
	const s32 limit = target & 0x7fff;
	level += delta;
	if ((delta > 0 && level > limit) || (delta < 0 && level < limit))
		level = limit;
}

s32 korg_df88_device::emphasis(unsigned voice, s32 input)
{
	const s32 depth = m_register[EMPHASIS_SEND][voice] >> 8;
	const s32 middle = m_input[voice][0];
	const s32 output = middle - s32((s64(2 * middle - input - m_input[voice][1]) * depth) >> 8);

	m_input[voice][1] = middle;
	m_input[voice][0] = input;
	return output;
}

s32 korg_df88_device::filter(unsigned voice, s32 input)
{
	const s32 pole = m_pole[voice];
	for (s32 &state : m_state[voice])
	{
		state = (s64(0x8000 - pole) * input + s64(pole) * state) >> 15;
		input = state;
	}
	return input;
}

void korg_df88_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
	{
		s32 bus[BUSES];
		std::copy(std::begin(m_late), std::end(m_late), std::begin(bus));
		std::fill(std::begin(m_late), std::end(m_late), 0);

		for (unsigned voice = 0; voice < VOICES; voice++)
		{
			step(m_amplitude[voice], m_register[AMPLITUDE_RATE][voice], m_amplitude_target[voice]);
			step(m_pole[voice], m_register[POLE_RATE][voice], m_pole_target[voice]);

			const s32 input = emphasis(voice, s32(stream.get(voice, sample) * 524288.0F) * 16);
			const s32 output = (s64(filter(voice, input)) * m_amplitude[voice]) >> 18;

			const u16 pan = m_register[PAN][voice];
			const u16 send = m_register[EMPHASIS_SEND][voice];
			const s32 gain[BUSES] = { pan & 0xff, pan >> 8, BIT(send, 1) ? 0x100 : 0, BIT(send, 7) ? 0x100 : 0 };
			for (unsigned i = 0; i < BUSES; i++)
				(voice < LATE_VOICES[i] ? m_late[i] : bus[i]) += (s64(output) * gain[i]) >> 8;
		}

		for (unsigned i = 0; i < BUSES; i++)
			stream.put_int_clamp(i, sample, bus[i] >> (8 - m_shift), 0x80000);
	}
}
