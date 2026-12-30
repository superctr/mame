// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg MDE (Fujitsu MB87405) effects processor

***************************************************************************/
#ifndef MAME_SOUND_KORG_MDE_H
#define MAME_SOUND_KORG_MDE_H

#pragma once

#include <algorithm>

class korg_mde_device : public device_t, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	korg_mde_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void write(offs_t offset, u8 data);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr unsigned CHANNELS = 4;
	static constexpr unsigned WORDS = 128;
	static constexpr unsigned FRAME_START = 126;

	sound_stream *m_stream;
	std::unique_ptr<s32 []> m_ram;
	s32 m_wave[4][128];

	u64 m_program[WORDS];
	u8 m_latch[6];
	u8 m_control;

	s32 m_acc;
	s32 m_t;
	s32 m_t_previous;
	s32 m_memory;
	s32 m_cr;
	s32 m_mod;
	u16 m_base;
	u16 m_pointer;
	u32 m_phase[2];
	u32 m_sum;
	bool m_sign;
	s32 m_out[CHANNELS];
	s32 m_dac[CHANNELS];

	static s32 saturate(s64 value) { return s32(std::clamp<s64>(value, -0x80000, 0x7ffff)); }
	s32 lfo(u64 word) const;
	void run(const s32 (&bus)[CHANNELS]);
};

DECLARE_DEVICE_TYPE(KORG_MDE, korg_mde_device)

#endif // MAME_SOUND_KORG_MDE_H
