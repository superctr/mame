// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Roland WSP (T6TZ3AFG-0001, T6TZ3XBG-0001)

    Two XV-family cores behind two 512-byte host windows (+000, +200):
    per core a 1536-row DSP program, 192 ERAM transfer records, 64
    parameters and a 64-voice register file; one shared external RAM.

***************************************************************************/

#ifndef MAME_SOUND_ROLAND_WSP_H
#define MAME_SOUND_ROLAND_WSP_H

#pragma once

class roland_wsp_device : public device_t
{
public:
	static constexpr unsigned ROWS = 1536;
	static constexpr unsigned RECORDS = 192;
	static constexpr unsigned VOICES = 64;

	roland_wsp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	auto int_callback() { return m_int_cb.bind(); }

	u16 host_r(offs_t offset, u16 mem_mask = ~0);
	void host_w(offs_t offset, u16 data, u16 mem_mask = ~0);

	static constexpr feature_type unemulated_features() { return feature::SOUND; }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	struct core
	{
		u16 reg[0x100];
		u16 addr;
		u16 latch;
		u16 enable;
		u16 pending;
		u16 voice[VOICES][0xa0];
		u32 param[64];
	};

	void space_w(int c, u16 data);
	u16 space_r(int c);
	void update_int();

	devcb_write_line m_int_cb;
	memory_share_array_creator<u16, 2> m_pram;
	memory_share_array_creator<u32, 2> m_records;
	memory_share_array_creator<u16, 2> m_space4000;
	core m_core[2];
};

DECLARE_DEVICE_TYPE(ROLAND_WSP, roland_wsp_device)

#endif // MAME_SOUND_ROLAND_WSP_H
