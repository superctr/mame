// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    NEC uPD703111A (V850E/ME2)

    V850E1 core, 128 KB instruction RAM, 16 KB data RAM, 8 KB instruction
    cache, SDRAM and page-ROM controller, 4-channel DMA, timers C (6) and
    D (4), UARTB0/1, CSI30/31, 8-channel 10-bit A/D, PWM0/1, USB function
    controller.  ROMless; reset at 0100000.

***************************************************************************/

#ifndef MAME_CPU_V850_UPD703111A_H
#define MAME_CPU_V850_UPD703111A_H

#pragma once

#include "v850.h"

class upd703111a_device : public v850e1_device
{
public:
	enum
	{
		PORT_1 = 0, PORT_2, PORT_5, PORT_6, PORT_7, PORT_CS, PORT_CT, PORT_CM, PORT_CD, PORT_DH, PORT_AL, PORT_AH,
		PORT_COUNT
	};

	upd703111a_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// pins of a port where its mode register selects input; outputs are given with input bits high
	template <unsigned N> auto port_in_cb() { return m_port_in_cb[N].bind(); }
	template <unsigned N> auto port_out_cb() { return m_port_out_cb[N].bind(); }

	// ANI0-ANI7, 10 bits
	template <unsigned N> auto ani_cb() { return m_ani_cb[N].bind(); }

	// UARTB0/1
	template <unsigned N> auto txd_cb() { return m_txd_cb[N].bind(); }
	template <unsigned N> void rxd_w(int state) { uart_rxd(N, state); }

	// INTP21-INTP25 pin levels
	template <unsigned N> void intp2_w(int state) { intp2(N, state); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void maskable_acknowledged(u16 code) override;
	virtual void returned_from_interrupt() override;

private:
	static constexpr unsigned IC_COUNT = 90;
	static constexpr unsigned UART_FIFO = 16;

	enum : unsigned
	{
		INT_INTP21 = 2, INT_OVC0 = 31, INT_CCC00 = 37, INT_CCC40 = 45, INT_CMD0 = 49,
		INT_UBTIRE0 = 73, INT_UBTIR0 = 74, INT_UBTIT0 = 75, INT_UBTIF0 = 76, INT_UART_STRIDE = 5, INT_AD = 83
	};

	struct timer_d
	{
		emu_timer *timer;
		attotime base;
		attotime period;
		u16 cmd;
		u8 tmcd;
		bool parked;
	};

	struct timer_c
	{
		emu_timer *timer;
		attotime base;
		attotime period;
		u16 ccc[2];
		u8 tmcc0;
		u8 tmcc1;
		bool overflowed;
	};

	struct uart
	{
		emu_timer *rx_timer;
		emu_timer *tx_timer;
		u8 ctl0;
		u16 ctl2;
		u8 str;
		u8 fic0, fic1;
		u16 fic2;
		u8 rx_fifo[UART_FIFO];
		u8 rx_count;
		u8 rx_head;
		u8 tx_fifo[UART_FIFO];
		u8 tx_count;
		u8 tx_head;
		u8 rx_line;
		s8 rx_bit;
		u16 rx_shift;
		s8 tx_bit;
		u16 tx_shift;
	};

	TIMER_CALLBACK_MEMBER(timer_d_match);
	TIMER_CALLBACK_MEMBER(timer_c_event);
	TIMER_CALLBACK_MEMBER(uart_rx_tick);
	TIMER_CALLBACK_MEMBER(uart_tx_tick);
	TIMER_CALLBACK_MEMBER(ad_done);

	void internal_map(address_map &map) ATTR_COLD;

	u8 periph_r(offs_t offset);
	void periph_w(offs_t offset, u8 data);

	u8 &ic(unsigned n) { return m_regs[0x110 + 2 * n]; }
	void request(unsigned n);
	void update_irq();
	void intp2(unsigned n, int state);
	void imr_w(unsigned m, u8 data, bool high);
	u8 imr_r(unsigned m, bool high);

	attotime timer_clock(u8 select) const { return clocks_to_attotime(8 << (select & 7)); }
	u16 timer_d_count(int n) const;
	void timer_d_control(int n, u8 data);
	void timer_d_compare(int n, u16 data);
	void timer_d_schedule(int n, u16 from);
	void timer_d_unpark();
	u64 elapsed(const attotime &from, const attotime &to, const attotime &period, bool round) const;
	u32 timer_c_wrap(int n) const;
	u16 timer_c_count(int n) const;
	void timer_c_schedule(int n, const attotime &now, bool round);
	void timer_c_control(int n, u8 data);

	attotime uart_bit(int n) const;
	void uart_control(int n, u8 data);
	void uart_rxd(int n, int state);
	void uart_push_rx(int n, u8 data, u8 errors);
	u8 uart_pop_rx(int n);
	void uart_tx_w(int n, u8 data);
	void uart_tx_start(int n);

	void ad_start();

	int port_index(offs_t offset) const;
	u8 port_r(int p, bool high);
	void port_w(int p, bool high, u8 data);
	void port_mode_w(int p, bool high, u8 data);
	void port_output(int p);

	devcb_read16::array<PORT_COUNT> m_port_in_cb;
	devcb_write16::array<PORT_COUNT> m_port_out_cb;
	devcb_read16::array<8> m_ani_cb;
	devcb_write_line::array<2> m_txd_cb;

	u8 m_regs[0x1000];
	u8 m_ispr;
	u8 m_intp2_level;
	u16 m_port_latch[PORT_COUNT];
	u16 m_port_mode[PORT_COUNT];
	timer_d m_tmd[4];
	timer_c m_tmc[6];
	uart m_uart[2];
	emu_timer *m_ad_timer;
	u16 m_adcr[8];
};

DECLARE_DEVICE_TYPE(UPD703111A, upd703111a_device)

#endif // MAME_CPU_V850_UPD703111A_H
