// license:BSD-3-Clause
// copyright-holders:superctr
#ifndef MAME_ROLAND_TC160G22AF_H
#define MAME_ROLAND_TC160G22AF_H

#pragma once


class tc160g22af_device : public device_t
{
public:
	tc160g22af_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	void set_lcd_bus(bool lcd) { m_lcd_bus = lcd; }

	auto int_callback() { return m_int_cb.bind(); }
	template <u32 N> auto read_row() { return m_row_cb[N].bind(); }
	auto read_encoder() { return m_encoder_cb.bind(); }
	template <u32 N> auto read_port() { return m_port_cb[N].bind(); }
	auto write_leds() { return m_leds_cb.bind(); }
	auto write_lcd() { return m_lcd_cb.bind(); }
	auto write_lp() { return m_lp_cb.bind(); }
	auto write_port() { return m_port_out_cb.bind(); }

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);
	void midi_in_w(int state);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr u32 SOURCES = 16;
	static constexpr u32 ROWS = 8;
	static constexpr u32 LED_ROWS = 16;
	static constexpr u32 FIFO_SIZE = 64;
	static constexpr u32 FIRST_TIMER = 7;
	static constexpr u32 TIMERS = 5;

	enum : u8
	{
		SOURCE_KEY = 0,
		SOURCE_ENCODER = 1,
		SOURCE_MIDI = 7
	};

	enum : u8
	{
		REG_LEDS = 0x10,
		REG_LP_HIGH = 0x38,
		REG_LP_LOW = 0x39,
		REG_PORT0 = 0x3a,
		REG_PORT1 = 0x3b,
		REG_ENABLE_LOW = 0x3e,
		REG_ENABLE_HIGH = 0x3f,
		REG_SOURCE = 0x40,
		REG_ENCODER = 0x42,
		REG_KEY = 0x43
	};

	TIMER_CALLBACK_MEMBER(scan);
	TIMER_CALLBACK_MEMBER(tick);

	void raise(int source);
	void present();
	void take();
	void deliver_key();
	void start_timer(int source);
	void lp_w(offs_t offset, u8 data);

	devcb_write_line m_int_cb;
	devcb_read8::array<ROWS> m_row_cb;
	devcb_read8 m_encoder_cb;
	devcb_read8::array<2> m_port_cb;
	devcb_write8 m_leds_cb;
	devcb_write8 m_lcd_cb;
	devcb_write8 m_lp_cb;
	devcb_write8 m_port_out_cb;

	bool m_lcd_bus;
	emu_timer *m_scan_timer;
	emu_timer *m_timer[TIMERS];

	u8 m_regs[0x100];
	u16 m_requests;
	u8 m_source;
	bool m_presented;
	u8 m_rows[ROWS];
	u8 m_key;
	bool m_key_waiting;
	u8 m_fifo[FIFO_SIZE];
	u8 m_fifo_head;
	u8 m_fifo_tail;
	u8 m_encoder_position;
	s32 m_encoder_delta;
	u8 m_lp;
	int m_midi_in;
};

DECLARE_DEVICE_TYPE(TC160G22AF, tc160g22af_device)

#endif // MAME_ROLAND_TC160G22AF_H
