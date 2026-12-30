// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg WS89 (Fujitsu MB635107) waveshaper

    32 voices, 64 transfer curves of 1024 words in an external ROM,
    interpolated, with the DC offset removed after them
    Used in: Korg 01/W, 01R/W

    TODO:
    - width and rounding of the entries are assumed
    - state of the DC filter at a voice's start

***************************************************************************/

#include "emu.h"
#include "korg_ws89.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_WS89, korg_ws89_device, "korg_ws89", "Korg WS89 Waveshaper")

korg_ws89_device::korg_ws89_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_WS89, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_table(*this, finder_base::DUMMY_TAG)
	, m_stream(nullptr)
{
}

void korg_ws89_device::device_start()
{
	m_stream = stream_alloc(VOICES, VOICES, clock() / 1024);

	std::fill(std::begin(m_shape), std::end(m_shape), 0x80);

	std::fill(std::begin(m_last), std::end(m_last), 0);
	std::fill(std::begin(m_state), std::end(m_state), 0);

	save_item(NAME(m_shape));
	save_item(NAME(m_last));
	save_item(NAME(m_state));
}

void korg_ws89_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 1024);
}

void korg_ws89_device::write(offs_t offset, u8 data)
{
	if (offset < VOICES)
	{
		m_stream->update();
		m_shape[offset] = data;
	}
	else
		logerror("%s: unknown write %02x = %02x\n", machine().describe_context(), offset, data);
}

s32 korg_ws89_device::shape(unsigned voice, s32 input)
{
	const unsigned position = std::clamp<s32>(input, -0x80000, 0x7ffff) + 0x80000;
	const u16 *const curve = &m_table[(m_shape[voice] & 0x3f) << 10];
	const unsigned index = position >> 10;
	const s32 first = s16(curve[index]);
	const s32 second = s16(curve[std::min(index + 1, 0x3ffU)]);
	const s32 value = -((first * 1024 + (second - first) * s32(position & 0x3ff)) >> 3);

	m_state[voice] += value - m_last[voice] - (m_state[voice] >> 9);
	m_last[voice] = value;
	return (m_state[voice] >> 4) * 2;
}

void korg_ws89_device::sound_stream_update(sound_stream &stream)
{
	for (unsigned voice = 0; voice < VOICES; voice++)
	{
		if (BIT(m_shape[voice], 7))
		{
			for (int sample = 0; sample < stream.samples(); sample++)
				stream.put_int(voice, sample, s32(stream.get(voice, sample) * 524288.0F) * 2, 0x80000);
			continue;
		}
		for (int sample = 0; sample < stream.samples(); sample++)
			stream.put_int(voice, sample, shape(voice, s32(stream.get(voice, sample) * 524288.0F)), 0x80000);
	}
}
