// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Roland WSP (T6TZ3AFG-0001, T6TZ3XBG-0001)

    - two XV-family cores behind two 512-byte host windows (+000, +200)
    - per core: 1536 DSP rows a sample, 192 22-bit ERAM records, 64
      parameters, 64 voices taking their input from the mix cells
    - one external RAM of 2^21 cells shared by both cores
    - serial pins SD0-SD7 configured by core 0's words 0x40-0x5f

***************************************************************************/

#ifndef MAME_SOUND_ROLAND_WSP_H
#define MAME_SOUND_ROLAND_WSP_H

#pragma once

#include "roland_xv.h"

class roland_wsp_core_device : public roland_xv_device
{
public:
	static constexpr int ROWS = 1536;
	static constexpr int ROW_SLOTS = 1536;
	static constexpr int ERAM_BITS = 21;
	static constexpr int STATIC_LINKS = (IBUS_MIX - IBUS_STATIC) / 2;
	static constexpr int PINS = 8;

	roland_wsp_core_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_shared(s32 *eram, roland_wsp_core_device *peer) { m_eram_cells = eram; m_peer = peer; }

protected:
	virtual void device_start() override ATTR_COLD;

	virtual void serial_out() override;
	virtual void before_frames() override;
	virtual void row_written(int n, u16 w0, u16 w1) override;

private:
	void snapshot();

	roland_wsp_core_device *m_peer;
	s32 m_static_out[STATIC_LINKS];
	s32 m_high[0x40];
};

class roland_wsp_device : public device_t, public device_mixer_interface
{
public:
	roland_wsp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	auto int_callback() { return m_int_cb.bind(); }

	u16 host_r(offs_t offset, u16 mem_mask = ~0);
	void host_w(offs_t offset, u16 data, u16 mem_mask = ~0);

	static constexpr feature_type imperfect_features() { return feature::SOUND; }

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static bool paired(unsigned word);
	void core_int(int c, int state);
	void core_w(int c, unsigned word, u16 data);
	u16 core_r(int c, unsigned word);

	required_device_array<roland_wsp_core_device, 2> m_core;
	devcb_write_line m_int_cb;
	std::unique_ptr<s32[]> m_eram;
	bool m_int[2];
	s16 m_pending_word[2];
	u16 m_pending_data[2];
	s16 m_high_word[2];
	u16 m_high_data[2];
};

DECLARE_DEVICE_TYPE(ROLAND_WSP_CORE, roland_wsp_core_device)
DECLARE_DEVICE_TYPE(ROLAND_WSP, roland_wsp_device)

#endif // MAME_SOUND_ROLAND_WSP_H
