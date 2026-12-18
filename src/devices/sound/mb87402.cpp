// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Fujitsu MB87402 / MB87403A (Korg TG I / TG II) tone generator

    16 voices, 16-bit samples, 8-tap interpolation from an external ROM
    TG I generates the addresses, TG II interpolates
    Used in: Korg M1, M1R, M3R

    TODO:
    - output scaling is assumed
    - unknown registers (0x111, 0x12c, 0x12e-0x130, 0x133, 0x138)

***************************************************************************/

#include "emu.h"
#include "mb87402.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(MB87402, mb87402_device, "mb87402", "Fujitsu MB87402/MB87403A Tone Generator")

mb87402_device::mb87402_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MB87402, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, device_rom_interface(mconfig, *this)
	, m_kernel_rom(*this, finder_base::DUMMY_TAG)
	, m_stream(nullptr)
	, m_host_address(0)
	, m_host_data(0)
{
}

void mb87402_device::device_start()
{
	static constexpr u8 TAP_SHIFT[TAPS] = { 0, 0, 1, 3, 3, 1, 0, 0 };

	m_kernel = std::make_unique<s16 []>(PHASES * TAPS);
	for (unsigned i = 0; i < PHASES * TAPS; i++)
		m_kernel[i] = s8(m_kernel_rom[i]) * (1 << TAP_SHIFT[i % TAPS]);

	m_stream = stream_alloc(0, VOICES, clock() / 512);

	std::fill(std::begin(m_voice), std::end(m_voice), voice{ });

	save_item(STRUCT_MEMBER(m_voice, pitch));
	save_item(STRUCT_MEMBER(m_voice, address));
	save_item(STRUCT_MEMBER(m_voice, loop));
	save_item(STRUCT_MEMBER(m_voice, end));
	save_item(STRUCT_MEMBER(m_voice, start));
	save_item(STRUCT_MEMBER(m_voice, looped));
	save_item(STRUCT_MEMBER(m_voice, active));
	save_item(NAME(m_host_address));
	save_item(NAME(m_host_data));
}

void mb87402_device::device_reset()
{
	m_stream->update();
	for (voice &v : m_voice)
		v.active = false;
}

void mb87402_device::device_clock_changed()
{
	m_stream->set_sample_rate(clock() / 512);
}

void mb87402_device::rom_bank_pre_change()
{
	m_stream->update();
}

u32 &mb87402_device::voice_register(unsigned number, unsigned which)
{
	voice &v = m_voice[number];
	switch (which)
	{
	case 0: return v.pitch;
	case 1: return v.address;
	case 2: return v.loop;
	default: return v.end;
	}
}

u8 mb87402_device::read(offs_t offset)
{
	if (offset >= 0x100 && offset < 0x110)
	{
		m_stream->update();
		return m_voice[offset & 0x0f].active ? 1 : 0;
	}

	switch (offset)
	{
	case 0x11c: return m_host_data & 0xff;
	case 0x11d: return m_host_data >> 8;
	case 0x12a: return 0;
	}

	if (!machine().side_effects_disabled())
		logerror("%s: unknown read %03x\n", machine().describe_context(), offset);
	return 0;
}

void mb87402_device::write(offs_t offset, u8 data)
{
	m_stream->update();

	if (offset < 0x100)
	{
		const unsigned number = BIT(offset, 2, 4);
		const unsigned shift = (offset & 3) * 8;
		u32 &reg = voice_register(number, BIT(offset, 6, 2));
		reg = (reg & ~(u32(0xff) << shift)) | (u32(data) << shift);
	}
	else if (offset < 0x110)
	{
		voice &v = m_voice[offset & 0x0f];
		if (BIT(data, 0) && !v.active)
		{
			v.start = v.address >> 12;
			v.looped = false;
		}
		v.active = BIT(data, 0);
	}
	else switch (offset)
	{
	case 0x118:
	case 0x119:
	case 0x11a:
		{
			const unsigned shift = (offset - 0x118) * 8;
			m_host_address = (m_host_address & ~(u32(0xff) << shift)) | (u32(data) << shift);
		}
		break;

	case 0x131:
		if (BIT(data, 0))
			m_host_data = read_word(m_host_address << 1);
		break;

	case 0x12d:
	case 0x133:
		break;

	default:
		if (data)
			logerror("%s: unknown write %03x = %02x\n", machine().describe_context(), offset, data);
		break;
	}
}

s16 mb87402_device::fetch(const voice &v, s32 address)
{
	if (v.looped)
	{
		const s32 loop = v.loop & 0xfffff;
		const s32 length = s32(v.end & 0xfffff) - loop;
		while (address < loop && length > 0)
			address += length;
	}
	else if (address < s32(v.start))
		return 0;

	return read_word((((address - 2) & 0xfffff) | (v.end & 0xf00000)) << 1);
}

s32 mb87402_device::update_voice(voice &v)
{
	const s32 address = v.address >> 12;
	const s16 *const coefficient = &m_kernel[(v.address & 0xfff) * TAPS];

	s32 sum = 0;
	for (unsigned tap = 0; tap < TAPS; tap++)
		sum += fetch(v, address - tap) * coefficient[tap];

	v.address += v.pitch >> 16;

	const u32 loop = v.loop & 0xfffff;
	const u32 end = v.end & 0xfffff;
	if ((v.address >> 12) >= end)
	{
		if (!BIT(v.loop, 26))
			v.active = false;
		else if (end > loop)
		{
			const u32 length = (end - loop) << 12;
			v.address = (loop << 12) + (v.address - (loop << 12)) % length;
		}
		v.looped = true;
	}

	return sum >> 11;
}

void mb87402_device::sound_stream_update(sound_stream &stream)
{
	for (unsigned number = 0; number < VOICES; number++)
	{
		voice &v = m_voice[number];
		if (!v.active)
			continue;
		for (int sample = 0; v.active && sample < stream.samples(); sample++)
			stream.put_int(number, sample, update_voice(v), 32768);
	}
}
