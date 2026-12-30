// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg TG88 (Fujitsu MB87726) tone generator

***************************************************************************/
#ifndef MAME_SOUND_KORG_TG88_H
#define MAME_SOUND_KORG_TG88_H

#pragma once

#include "dirom.h"

class korg_tg88_device : public device_t,
	public device_sound_interface,
	public device_rom_interface<25, 1, 0, ENDIANNESS_LITTLE>
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	korg_tg88_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_wave_inputs(unsigned count) { m_wave_inputs = count; }
	sound_stream::sample_t wave_input(unsigned channel) const { return m_wave_input[channel]; }

	u16 read(offs_t offset, u16 mem_mask = ~0);
	void write(offs_t offset, u16 data, u16 mem_mask = ~0);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;
	virtual void rom_bank_pre_change() override;

private:
	static constexpr unsigned VOICES = 32;
	static constexpr unsigned REGISTERS = 16;
	static constexpr unsigned TAPS = 8;
	static constexpr unsigned PHASES = 4096;
	static constexpr unsigned MAX_WAVE_INPUTS = 2;

	struct voice
	{
		u32 start;
		u32 address;
		u16 fraction;
		s32 level;
		u16 target;
		s16 rate;
		u8 pending;
		bool looped;
		bool active;
		bool restart;
	};

	sound_stream *m_stream;
	std::unique_ptr<s16 []> m_kernel;
	unsigned m_wave_inputs;
	sound_stream::sample_t m_wave_input[MAX_WAVE_INPUTS];

	u16 m_register[VOICES * REGISTERS];
	voice m_voice[VOICES];

	u32 bank(unsigned number) const;
	u32 start(unsigned number) const;
	u32 loop(unsigned number) const;
	u32 end(unsigned number) const;
	void sync(unsigned number);
	void step_level(voice &v);
	s32 update_voice(unsigned number);
};

DECLARE_DEVICE_TYPE(KORG_TG88, korg_tg88_device)

#endif // MAME_SOUND_KORG_TG88_H
