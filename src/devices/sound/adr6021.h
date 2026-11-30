// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Akai ADR6021 output converter (S1100)

    - Eleven serial 16-bit DAC streams: 8 individual outputs, stereo L/R,
      effect send; each with a 2-bit code switching its analogue gain
    - The effect send goes to the DSP board; the DSP board can drive
      outputs 7 and 8, which the FEMIX switch adds into the stereo pair

    TODO:
    - The FLR's bus format and how the range is picked
    - The digital output (DM0/DM1, CXD1211P)

***************************************************************************/

#ifndef MAME_SOUND_ADR6021_H
#define MAME_SOUND_ADR6021_H

#pragma once

class adr6021_device : public device_t, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	enum
	{
		OUT_MONO,
		OUT_STEREO_L = 8,
		OUT_STEREO_R,
		OUT_EFFECT,
		OUT_COUNT
	};

	adr6021_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	u16 send_word_r();
	u8 send_code_r();

	void ext_w(offs_t offset, u16 word, u8 code);
	void ext_enable_w(int state);
	void femix_w(int state);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr unsigned CLOCKS_PER_SAMPLE = 768;

	sound_stream *m_stream;

	s16 m_send_word;
	u8 m_send_code;
	s16 m_ext_word[2];
	u8 m_ext_code[2];
	bool m_ext_enable;
	bool m_femix;
};

DECLARE_DEVICE_TYPE(ADR6021, adr6021_device)

#endif // MAME_SOUND_ADR6021_H
