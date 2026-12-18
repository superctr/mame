// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Fujitsu MB635107 (Korg WS89) waveshaper

    32 voices, 64 transfer curves in a 128 KB external ROM
    Used in: Korg 01/W, 01R/W

    TODO:
    - the curves, which need a dump of the table ROM: every voice is
      passed through as if bypassed

***************************************************************************/

#include "emu.h"
#include "mb635107.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(MB635107, mb635107_device, "mb635107", "Fujitsu MB635107 Waveshaper")

mb635107_device::mb635107_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MB635107, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_stream(nullptr)
{
}

void mb635107_device::device_start()
{
	m_stream = stream_alloc(VOICES, VOICES, clock() / 1024);

	std::fill(std::begin(m_shape), std::end(m_shape), 0x80);

	save_item(NAME(m_shape));
}

void mb635107_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 1024);
}

void mb635107_device::write(offs_t offset, u8 data)
{
	if (offset < VOICES)
	{
		m_stream->update();
		m_shape[offset] = data;
	}
	else
		logerror("%s: unknown write %02x = %02x\n", machine().describe_context(), offset, data);
}

void mb635107_device::sound_stream_update(sound_stream &stream)
{
	for (unsigned voice = 0; voice < VOICES; voice++)
		stream.copy(voice, voice);
}
