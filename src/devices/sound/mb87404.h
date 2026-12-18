// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Fujitsu MB87404 (Korg VDF) digital filter and amplifier

***************************************************************************/
#ifndef MAME_SOUND_MB87404_H
#define MAME_SOUND_MB87404_H

#pragma once

class mb87404_device : public device_t, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	mb87404_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	template <typename T> void set_table_tag(T &&tag) { m_table_rom.set_tag(std::forward<T>(tag)); }
	void set_osel(int state) { m_osel = state; }

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr unsigned VOICES = 16;
	static constexpr unsigned BUSES = 4;
	static constexpr unsigned PASSES = 2;
	static constexpr unsigned LATE_VOICES = 6;
	static constexpr unsigned AMPLITUDE_FRACTION = 2;

	struct ramp
	{
		u16 rate;
		u16 target;
		s32 level;

		void step(unsigned fraction);
	};

	required_region_ptr<u8> m_table_rom;
	sound_stream *m_stream;
	std::unique_ptr<s16 []> m_pole;
	std::unique_ptr<s16 []> m_gain;
	bool m_osel;

	ramp m_amplitude[VOICES];
	ramp m_cutoff[VOICES];
	u16 m_pan[VOICES];
	s32 m_x1[VOICES][PASSES];
	s32 m_y1[VOICES][PASSES];
	s32 m_late[2];
	u8 m_latch;

	s32 filter(unsigned voice, s32 input);
};

DECLARE_DEVICE_TYPE(MB87404, mb87404_device)

#endif // MAME_SOUND_MB87404_H
