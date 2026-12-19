// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg TG I / TG II (Fujitsu MB87402 / MB87403A) tone generator

***************************************************************************/
#ifndef MAME_SOUND_KORG_TG_H
#define MAME_SOUND_KORG_TG_H

#pragma once

#include "dirom.h"

class korg_tg_device : public device_t,
	public device_sound_interface,
	public device_rom_interface<25, 1, 0, ENDIANNESS_LITTLE>
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	korg_tg_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	template <typename T> void set_kernel_tag(T &&tag) { m_kernel_rom.set_tag(std::forward<T>(tag)); }

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;
	virtual void rom_bank_pre_change() override;

private:
	static constexpr unsigned VOICES = 16;
	static constexpr unsigned TAPS = 8;
	static constexpr unsigned PHASES = 4096;

	struct voice
	{
		u32 pitch;
		u32 address;
		u32 loop;
		u32 end;
		u32 start;
		bool looped;
		bool active;
	};

	required_region_ptr<u8> m_kernel_rom;
	sound_stream *m_stream;
	std::unique_ptr<s16 []> m_kernel;

	voice m_voice[VOICES];
	u32 m_host_address;
	u16 m_host_data;

	u32 &voice_register(unsigned number, unsigned which);
	s16 fetch(const voice &v, s32 address);
	s32 update_voice(voice &v);
};

DECLARE_DEVICE_TYPE(KORG_TG, korg_tg_device)

#endif // MAME_SOUND_KORG_TG_H
