// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    NEC uPD703111A (V850E/ME2)

    V850E1 core, 128 KB instruction RAM, 16 KB data RAM, 8 KB instruction
    cache, SDRAM and page-ROM controller, 4-channel DMA, timers, UARTB0/1,
    CSI, A/D, PWM, USB function controller.  ROMless; reset at 0100000.

***************************************************************************/

#ifndef MAME_CPU_V850_UPD703111A_H
#define MAME_CPU_V850_UPD703111A_H

#pragma once

#include "v850.h"

class upd703111a_device : public v850e1_device
{
public:
	upd703111a_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// the 8-bit ports P0-P7 (FFFFF400 + 2 n), their pins as read where the mode register selects input
	template <unsigned N> auto port_in_cb() { return m_port_in_cb[N].bind(); }

	// a maskable request line, by its control register's index (xxIC at FFFFF110 + 2 n)
	void irq_w(int n, int state);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void maskable_acknowledged(u16 code) override;
	virtual void returned_from_interrupt() override;

private:
	static constexpr unsigned IC_COUNT = 0x5a;

	TIMER_CALLBACK_MEMBER(timer_tick);
	void update_irq();
	void timer_control(int t);

	void internal_map(address_map &map) ATTR_COLD;

	u8 periph_r(offs_t offset);
	void periph_w(offs_t offset, u8 data);

	devcb_read8::array<8> m_port_in_cb;

	u8 m_regs[0x1000];
	u8 m_ispr;
	emu_timer *m_timer[2];
};

DECLARE_DEVICE_TYPE(UPD703111A, upd703111a_device)

#endif // MAME_CPU_V850_UPD703111A_H
