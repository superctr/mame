// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Fujitsu MB87726 (Korg TG88) tone generator

***************************************************************************/
#ifndef MAME_SOUND_MB87726_H
#define MAME_SOUND_MB87726_H

#pragma once

#include "dirom.h"

class mb87726_device : public device_t,
	public device_sound_interface,
	public device_rom_interface<25, 1, 0, ENDIANNESS_LITTLE>
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	mb87726_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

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
	};

	sound_stream *m_stream;
	std::unique_ptr<s16 []> m_kernel;

	u16 m_register[VOICES * REGISTERS];
	voice m_voice[VOICES];

	u32 bank(unsigned number) const;
	u32 start(unsigned number) const;
	u32 loop(unsigned number) const;
	u32 end(unsigned number) const;
	void step_level(voice &v);
	s32 update_voice(unsigned number);
};

DECLARE_DEVICE_TYPE(MB87726, mb87726_device)

#endif // MAME_SOUND_MB87726_H
