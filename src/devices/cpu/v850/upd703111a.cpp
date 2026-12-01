// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    NEC uPD703111A (V850E/ME2)

    Peripheral registers are held as written until each is modelled.

    Interrupt control registers xxICn at FFFFF110 + 2n: bit 7 request,
    bit 6 mask, bits 2-0 priority; request n enters at 00000080 + 10n.
    The two interval timers at FFFFF540 and FFFFF560 (compare at +2,
    control at +4) raise requests 49 and 51.  This layout is read from
    the SH-201's firmware, not from the hardware manual.  Ports P0-P7 at
    FFFFF400 + 2n read their pins where PMn (FFFFF420 + 2n) has a 1.

***************************************************************************/

#include "emu.h"
#include "upd703111a.h"

#define LOG_PERIPH (1U << 1)
#define LOG_IRQ    (1U << 2)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(UPD703111A, upd703111a_device, "upd703111a", "NEC uPD703111A (V850E/ME2)")

upd703111a_device::upd703111a_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: v850e1_device(mconfig, UPD703111A, tag, owner, clock, 28, 0x0100000,
			address_map_constructor(FUNC(upd703111a_device::internal_map), this))
	, m_port_in_cb(*this, 0xff)
{
}

void upd703111a_device::internal_map(address_map &map)
{
	map(0x0000000, 0x001ffff).ram();
	map(0xfffb000, 0xfffefff).ram();
	map(0xffff000, 0xfffffff).rw(FUNC(upd703111a_device::periph_r), FUNC(upd703111a_device::periph_w));
}

void upd703111a_device::device_start()
{
	v850e1_device::device_start();
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	m_ispr = 0;
	for (int t = 0; t < 2; t++)
		m_timer[t] = timer_alloc(FUNC(upd703111a_device::timer_tick), this);
	save_item(NAME(m_regs));
	save_item(NAME(m_ispr));
}

void upd703111a_device::device_reset()
{
	v850e1_device::device_reset();
	for (unsigned n = 0; n < IC_COUNT; n++)
		m_regs[0x110 + 2 * n] = 0x47;
	m_ispr = 0;
	for (auto *t : m_timer)
		t->adjust(attotime::never);
	update_irq();
}

void upd703111a_device::irq_w(int n, int state)
{
	if (state)
	{
		m_regs[0x110 + 2 * n] |= 0x80;
		update_irq();
	}
}

void upd703111a_device::update_irq()
{
	int best = -1, best_pr = 8;
	for (unsigned n = 0; n < IC_COUNT; n++)
	{
		const u8 ic = m_regs[0x110 + 2 * n];
		if ((ic & 0xc0) == 0x80 && (ic & 7) < best_pr)
		{
			best = n;
			best_pr = ic & 7;
		}
	}
	// a request waits while a level at or above its own is in service
	if (best >= 0 && !(m_ispr & ((2 << best_pr) - 1)))
		set_maskable(true, 0x80 + 0x10 * best);
	else
		set_maskable(false, 0);
}

void upd703111a_device::maskable_acknowledged(u16 code)
{
	const unsigned n = (code - 0x80) >> 4;
	u8 &ic = m_regs[0x110 + 2 * n];
	ic &= ~0x80;
	m_ispr |= 1 << (ic & 7);
	LOGMASKED(LOG_IRQ, "taken %u (code %03x), ISPR %02x\n", n, code, m_ispr);
	update_irq();
}

void upd703111a_device::returned_from_interrupt()
{
	if (m_ispr)
		m_ispr &= m_ispr - 1;
	update_irq();
}

TIMER_CALLBACK_MEMBER(upd703111a_device::timer_tick)
{
	irq_w(param ? 51 : 49, 1);
}

void upd703111a_device::timer_control(int t)
{
	const unsigned base = 0x540 + 0x20 * t;
	const u16 compare = m_regs[base + 2] | (m_regs[base + 3] << 8);
	if (BIT(m_regs[base + 4], 0) && compare)
	{
		const attotime period = clocks_to_attotime(u64(compare + 1) * 16);
		m_timer[t]->adjust(period, t, period);
	}
	else
		m_timer[t]->adjust(attotime::never);
}

u8 upd703111a_device::periph_r(offs_t offset)
{
	switch (offset)
	{
	case 0x824: // LOCKR: the PLL is locked
		return 0;
	case 0x4a5: // SDRAM controller: initialization done
		return m_regs[offset] | 0x01;
	case 0x400: case 0x402: case 0x404: case 0x406: case 0x408: case 0x40a: case 0x40c: case 0x40e:
	{
		const u8 pm = m_regs[offset + 0x20];
		return (m_regs[offset] & ~pm) | (m_port_in_cb[(offset - 0x400) >> 1]() & pm);
	}
	default:
		if (!machine().side_effects_disabled())
			LOGMASKED(LOG_PERIPH, "%08x: read %03x\n", m_pc, offset);
		return m_regs[offset];
	}
}

void upd703111a_device::periph_w(offs_t offset, u8 data)
{
	LOGMASKED(LOG_PERIPH, "%08x: write %03x = %02x\n", m_pc, offset, data);
	m_regs[offset] = data;
	if (offset >= 0x110 && offset < 0x110 + 2 * IC_COUNT && !(offset & 1))
		update_irq();
	else if (offset >= 0x542 && offset <= 0x544)
		timer_control(0);
	else if (offset >= 0x562 && offset <= 0x564)
		timer_control(1);
}
