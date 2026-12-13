// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Toshiba TC200E06 (Roland PPC gate array)

***************************************************************************/

#ifndef MAME_ROLAND_TC200E06_H
#define MAME_ROLAND_TC200E06_H

#pragma once

class tc200e06_device : public device_t, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	static constexpr u32 SLOTS = 8;
	static constexpr u32 DA_LINES = 3;

	tc200e06_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// frames from SYI instead of the clock
	void set_external_sync(bool sync) { m_external_sync = sync; }

	// CPU-DMARQ0 (input FIFO), CPU-DMARQ1 (output FIFO)
	template <unsigned N> auto dreq_callback() { return m_dreq_cb[N].bind(); }

	// TRS: the CPU's output slots, 24-bit words
	auto trs_callback() { return m_trs_cb.bind(); }

	// the frame boundary, between TRS and TRR
	auto frame_callback() { return m_frame_cb.bind(); }

	// TRR-A: 0-7 the CPU's input slots, 8 + 2n and 9 + 2n DA line n left and right; 24-bit words
	auto trr_callback() { return m_trr_cb.bind(); }

	// host interface: CPU-ADRS[9:8] on A17:A16, CPU-ADRS[7:2] on A7:A2
	void map(address_map &map) ATTR_COLD;

	void sync_w(int state);

	void update() { m_stream->update(); }

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_sound_interface implementation
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr u32 OUT_WORDS = 16 * SLOTS;
	static constexpr u32 IN_WORDS = 4 * SLOTS;

	TIMER_CALLBACK_MEMBER(frame_timer);

	void frame();
	void request();
	void served(int n);

	void out_w(offs_t offset, u32 data, u32 mem_mask);
	u32 in_r(offs_t offset);
	u32 ctrl_r(offs_t offset, u32 mem_mask);
	void ctrl_w(offs_t offset, u32 data, u32 mem_mask);

	devcb_write_line::array<2> m_dreq_cb;
	devcb_write32 m_trs_cb;
	devcb_write_line m_frame_cb;
	devcb_read32 m_trr_cb;
	sound_stream *m_stream;
	emu_timer *m_timer;
	bool m_external_sync;

	u32 m_ctrl[2];
	s32 m_out[OUT_WORDS];
	u32 m_out_head;
	u32 m_out_count;
	s32 m_in[IN_WORDS];
	u32 m_in_head;
	u32 m_in_count;
	s32 m_da[2 * DA_LINES];
	int m_syi;
	bool m_dreq[2];
};

DECLARE_DEVICE_TYPE(TC200E06, tc200e06_device)

#endif // MAME_ROLAND_TC200E06_H
