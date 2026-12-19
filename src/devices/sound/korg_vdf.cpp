// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg VDF (Fujitsu MB87404) digital filter and amplifier

    16 voices, one-pole lowpass sections with coefficients from an
    external ROM, linear ramps for cutoff and amplitude, pan to 4 buses
    OSEL low: voices out, for a second VDF; high: buses out, for the MDE
    Used in: Korg M1 (two in series), M1R, M3R

    TODO:
    - widths and rounding are assumed
    - reads return a busy status

***************************************************************************/

#include "emu.h"
#include "korg_vdf.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_VDF, korg_vdf_device, "korg_vdf", "Korg VDF Digital Filter")

korg_vdf_device::korg_vdf_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_VDF, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_table_rom(*this, finder_base::DUMMY_TAG)
	, m_stream(nullptr)
	, m_osel(true)
	, m_late{ 0, 0 }
	, m_latch(0)
{
}

void korg_vdf_device::device_start()
{
	m_pole = std::make_unique<s16 []>(0x1000);
	m_gain = std::make_unique<s16 []>(0x1000);
	for (unsigned i = 0; i < 0x1000; i++)
	{
		m_pole[i] = m_table_rom[i] | (m_table_rom[0x1000 | i] << 8);
		m_gain[i] = m_table_rom[0x2000 | i] | (m_table_rom[0x3000 | i] << 8);
	}

	m_stream = stream_alloc(VOICES, m_osel ? BUSES : VOICES, clock() / 1024);

	std::fill(std::begin(m_amplitude), std::end(m_amplitude), ramp{ });
	std::fill(std::begin(m_cutoff), std::end(m_cutoff), ramp{ });
	std::fill(std::begin(m_pan), std::end(m_pan), 0);

	save_item(STRUCT_MEMBER(m_amplitude, next_rate));
	save_item(STRUCT_MEMBER(m_amplitude, rate));
	save_item(STRUCT_MEMBER(m_amplitude, target));
	save_item(STRUCT_MEMBER(m_amplitude, level));
	save_item(STRUCT_MEMBER(m_cutoff, next_rate));
	save_item(STRUCT_MEMBER(m_cutoff, rate));
	save_item(STRUCT_MEMBER(m_cutoff, target));
	save_item(STRUCT_MEMBER(m_cutoff, level));
	save_item(NAME(m_pan));
	save_item(NAME(m_x1));
	save_item(NAME(m_y1));
	save_item(NAME(m_late));
	save_item(NAME(m_latch));
}

void korg_vdf_device::device_reset()
{
	m_stream->update();
	for (unsigned voice = 0; voice < VOICES; voice++)
	{
		std::fill(std::begin(m_x1[voice]), std::end(m_x1[voice]), 0);
		std::fill(std::begin(m_y1[voice]), std::end(m_y1[voice]), 0);
	}
}

void korg_vdf_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 1024);
}

u8 korg_vdf_device::read(offs_t offset)
{
	return 0;
}

void korg_vdf_device::write(offs_t offset, u8 data)
{
	if (!BIT(offset, 0))
	{
		m_latch = data;
		return;
	}

	m_stream->update();

	const unsigned voice = BIT(offset, 1, 4);
	u16 *reg = nullptr;
	switch (BIT(offset, 5, 3))
	{
	case 0: reg = &m_amplitude[voice].next_rate; break;
	case 1: reg = &m_amplitude[voice].target; break;
	case 2: reg = &m_cutoff[voice].next_rate; break;
	case 3: reg = &m_cutoff[voice].target; break;
	case 4: reg = &m_pan[voice]; break;
	default:
		logerror("%s: unknown write %02x = %02x\n", machine().describe_context(), offset, data);
		return;
	}

	*reg = m_latch | (data << 8);
	if (reg == &m_amplitude[voice].target)
		m_amplitude[voice].rate = m_amplitude[voice].next_rate;
	else if (reg == &m_cutoff[voice].target)
		m_cutoff[voice].rate = m_cutoff[voice].next_rate;
}

void korg_vdf_device::ramp::step()
{
	const s32 delta = s16(rate);
	const s32 limit = (target & 0x1fff) << FRACTION;
	level += delta;
	if ((delta > 0 && level > limit) || (delta < 0 && level < limit))
		level = limit;
}

s32 korg_vdf_device::filter(unsigned voice, s32 input)
{
	const unsigned index = m_cutoff[voice].level >> (1 + FRACTION);
	for (unsigned pass = 0; pass < PASSES; pass++)
	{
		const s64 sum = s64(m_gain[index]) * (input + m_x1[voice][pass]) - s64(m_pole[index]) * m_y1[voice][pass];
		m_x1[voice][pass] = input;
		m_y1[voice][pass] = std::clamp<s64>(sum >> 13, -0x80000, 0x7ffff);
		input = m_y1[voice][pass];
	}
	return input;
}

void korg_vdf_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
	{
		for (unsigned voice = 0; voice < VOICES; voice++)
		{
			m_amplitude[voice].step();
			m_cutoff[voice].step();
		}

		s32 bus[BUSES] = { m_late[0], 0, m_late[1], 0 };
		m_late[0] = m_late[1] = 0;
		for (unsigned voice = 0; voice < VOICES; voice++)
		{
			const s32 input = s32(stream.get(voice, sample) * 32768.0F) << 4;
			const s32 output = s32((s64(filter(voice, input)) * m_amplitude[voice].level) >> (13 + FRACTION));

			if (!m_osel)
			{
				stream.put_int(voice, sample, output >> 4, 32768);
				continue;
			}

			const u16 pan = m_pan[voice];
			(voice < LATE_VOICES ? m_late[0] : bus[0]) += (output * BIT(pan, 0, 6)) >> 6;
			bus[1] += (output * BIT(pan, 6, 6)) >> 6;
			if (BIT(pan, 12))
				m_late[1] += output;
			if (BIT(pan, 13))
				bus[3] += output;
		}

		if (m_osel)
			for (unsigned i = 0; i < BUSES; i++)
				stream.put_int_clamp(i, sample, (bus[i] >> 4) * 4, 0x80000);
	}
}
