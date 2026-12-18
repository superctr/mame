// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Fujitsu MB635107 (Korg WS89) waveshaper

***************************************************************************/
#ifndef MAME_SOUND_MB635107_H
#define MAME_SOUND_MB635107_H

#pragma once

class mb635107_device : public device_t, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	mb635107_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	template <typename T> void set_table_tag(T &&tag) { m_table.set_tag(std::forward<T>(tag)); }

	void write(offs_t offset, u8 data);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr unsigned VOICES = 32;

	required_region_ptr<u16> m_table;
	sound_stream *m_stream;
	u8 m_shape[VOICES];
	s32 m_last[VOICES];
	s32 m_state[VOICES];

	s32 shape(unsigned voice, s32 input);
};

DECLARE_DEVICE_TYPE(MB635107, mb635107_device)

#endif // MAME_SOUND_MB635107_H
