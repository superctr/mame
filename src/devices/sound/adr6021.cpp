// license:BSD-3-Clause
// copyright-holders:superctr

#include "emu.h"
#include "adr6021.h"

DEFINE_DEVICE_TYPE(ADR6021, adr6021_device, "adr6021", "Akai ADR6021")

namespace {

constexpr double GAIN[4] = { 0.4926 / 0.1231, 1.0, 2.041 / 0.1231, 0.5102 / 0.1231 };

void range_pick(s32 v, s16 &word, u8 &code)
{
	if (v >= -0x8000 && v < 0x8000)
	{
		word = v;
		code = 1;
	}
	else if (v >= -0x20000 && v < 0x20000)
	{
		word = v >> 2;
		code = 0;
	}
	else
	{
		word = std::clamp(v >> 4, -0x8000, 0x7fff);
		code = 2;
	}
}

sound_stream::sample_t analogue(s16 word, u8 code)
{
	return sound_stream::sample_t(word * GAIN[code & 3] / double(1 << 19));
}

} // anonymous namespace

adr6021_device::adr6021_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, ADR6021, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_stream(nullptr)
{
}

void adr6021_device::device_start()
{
	m_stream = stream_alloc(OUT_COUNT, OUT_COUNT, clock() / CLOCKS_PER_SAMPLE);

	save_item(NAME(m_send_word));
	save_item(NAME(m_send_code));
	save_item(NAME(m_ext_word));
	save_item(NAME(m_ext_code));
	save_item(NAME(m_ext_enable));
	save_item(NAME(m_femix));
}

void adr6021_device::device_reset()
{
	m_send_word = 0;
	m_send_code = 1;
	m_ext_word[0] = m_ext_word[1] = 0;
	m_ext_code[0] = m_ext_code[1] = 1;
	m_ext_enable = false;
	m_femix = false;
}

void adr6021_device::sound_stream_update(sound_stream &stream)
{
	for (int s = 0; s < stream.samples(); s++)
	{
		sound_stream::sample_t out[OUT_COUNT];
		for (int i = 0; i < OUT_COUNT; i++)
		{
			const s32 v = std::clamp<s32>(s32(stream.get(i, s) * (1 << 19)), -0x80000, 0x7ffff);
			s16 word;
			u8 code;
			range_pick(v, word, code);
			out[i] = analogue(word, code);
			if (i == OUT_EFFECT)
			{
				m_send_word = word;
				m_send_code = code;
			}
		}

		if (m_ext_enable)
		{
			out[OUT_MONO + 6] = analogue(m_ext_word[0], m_ext_code[0]);
			out[OUT_MONO + 7] = analogue(m_ext_word[1], m_ext_code[1]);
		}
		if (m_femix)
		{
			out[OUT_STEREO_L] += out[OUT_MONO + 6];
			out[OUT_STEREO_R] += out[OUT_MONO + 7];
		}

		for (int i = 0; i < OUT_COUNT; i++)
			stream.put(i, s, out[i]);
	}
}

u16 adr6021_device::send_word_r()
{
	m_stream->update();
	return m_send_word;
}

u8 adr6021_device::send_code_r()
{
	m_stream->update();
	return m_send_code;
}

void adr6021_device::ext_w(offs_t offset, u16 word, u8 code)
{
	m_stream->update();
	m_ext_word[offset & 1] = word;
	m_ext_code[offset & 1] = code & 3;
}

void adr6021_device::ext_enable_w(int state)
{
	m_stream->update();
	m_ext_enable = state;
}

void adr6021_device::femix_w(int state)
{
	m_stream->update();
	m_femix = state;
}
