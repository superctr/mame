// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg DF88 (Fujitsu MB87727) digital filter and amplifier

***************************************************************************/
#ifndef MAME_SOUND_KORG_DF88_H
#define MAME_SOUND_KORG_DF88_H

#pragma once

class korg_df88_device : public device_t, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	korg_df88_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_shift(u8 shift) { m_shift = shift & 7; }

	u16 read(offs_t offset);
	void write(offs_t offset, u16 data, u16 mem_mask = ~0);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr unsigned VOICES = 32;
	static constexpr unsigned BUSES = 4;
	static constexpr unsigned POLES = 4;
	static constexpr unsigned LATE_VOICES[BUSES] = { 8, 0, 24, 16 };

	enum : unsigned
	{
		AMPLITUDE_RATE,
		AMPLITUDE_TARGET,
		AMPLITUDE_LEVEL,
		EMPHASIS_SEND,
		POLE_RATE,
		POLE_TARGET,
		POLE_LEVEL,
		PAN,
		REGISTERS
	};

	sound_stream *m_stream;

	u16 m_register[REGISTERS][VOICES];
	u16 m_address;
	u16 m_amplitude_target[VOICES];
	u16 m_pole_target[VOICES];
	s32 m_amplitude[VOICES];
	s32 m_pole[VOICES];
	s32 m_input[VOICES][2];
	s32 m_state[VOICES][POLES];
	s32 m_late[BUSES];
	u8 m_shift;

	static void step(s32 &level, u16 rate, u16 target);
	s32 emphasis(unsigned voice, s32 input);
	s32 filter(unsigned voice, s32 input);
};

DECLARE_DEVICE_TYPE(KORG_DF88, korg_df88_device)

#endif // MAME_SOUND_KORG_DF88_H
