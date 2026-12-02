// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    NEC uPD703111A (V850E/ME2)

    Modelled: the interrupt controller (xxICn, IMR0-5, ISPR, the INTP2n
    trigger modes), timers C and D, UARTB0/1 with their FIFOs, the A/D
    converter, the ports.  Other peripheral registers are held as written.

***************************************************************************/

#include "emu.h"
#include "upd703111a.h"

#include <bit>

#define LOG_PERIPH (1U << 1)
#define LOG_IRQ    (1U << 2)
#define LOG_UART   (1U << 3)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(UPD703111A, upd703111a_device, "upd703111a", "NEC uPD703111A (V850E/ME2)")

upd703111a_device::upd703111a_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: v850e1_device(mconfig, UPD703111A, tag, owner, clock, 28, 0x0100000,
			address_map_constructor(FUNC(upd703111a_device::internal_map), this), true)
	, m_port_in_cb(*this, 0xffff)
	, m_port_out_cb(*this)
	, m_ani_cb(*this, 0x200)
	, m_txd_cb(*this)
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
	m_intp2_level = 0x3e;
	std::fill(std::begin(m_port_latch), std::end(m_port_latch), 0);
	std::fill(std::begin(m_port_mode), std::end(m_port_mode), 0xffff);
	std::fill(std::begin(m_adcr), std::end(m_adcr), 0);

	for (int n = 0; n < 4; n++)
	{
		timer_d &t = m_tmd[n];
		t.timer = timer_alloc(FUNC(upd703111a_device::timer_d_match), this);
		t.base = attotime::zero;
		t.period = attotime::zero;
		t.cmd = 0;
		t.tmcd = 0;
		t.parked = false;
		save_item(t.base, "tmd.base", n);
		save_item(t.period, "tmd.period", n);
		save_item(t.cmd, "tmd.cmd", n);
		save_item(t.tmcd, "tmd.tmcd", n);
		save_item(t.parked, "tmd.parked", n);
	}
	for (int n = 0; n < 6; n++)
	{
		timer_c &t = m_tmc[n];
		t.timer = timer_alloc(FUNC(upd703111a_device::timer_c_event), this);
		t.base = attotime::zero;
		t.period = attotime::zero;
		t.ccc[0] = t.ccc[1] = 0;
		t.tmcc0 = 0;
		t.tmcc1 = 0x20;
		t.overflowed = false;
		save_item(t.base, "tmc.base", n);
		save_item(t.period, "tmc.period", n);
		save_item(t.ccc, "tmc.ccc", n);
		save_item(t.tmcc0, "tmc.tmcc0", n);
		save_item(t.tmcc1, "tmc.tmcc1", n);
		save_item(t.overflowed, "tmc.overflowed", n);
	}
	for (int n = 0; n < 2; n++)
	{
		uart &u = m_uart[n];
		u.rx_timer = timer_alloc(FUNC(upd703111a_device::uart_rx_tick), this);
		u.tx_timer = timer_alloc(FUNC(upd703111a_device::uart_tx_tick), this);
		u.rx_line = 1;
		save_item(NAME(u.ctl0), n);
		save_item(NAME(u.ctl2), n);
		save_item(NAME(u.str), n);
		save_item(NAME(u.fic0), n);
		save_item(NAME(u.fic1), n);
		save_item(NAME(u.fic2), n);
		save_item(NAME(u.rx_fifo), n);
		save_item(NAME(u.rx_count), n);
		save_item(NAME(u.rx_head), n);
		save_item(NAME(u.tx_fifo), n);
		save_item(NAME(u.tx_count), n);
		save_item(NAME(u.tx_head), n);
		save_item(NAME(u.rx_line), n);
		save_item(NAME(u.rx_bit), n);
		save_item(NAME(u.rx_shift), n);
		save_item(NAME(u.tx_bit), n);
		save_item(NAME(u.tx_shift), n);
	}
	m_ad_timer = timer_alloc(FUNC(upd703111a_device::ad_done), this);

	save_item(NAME(m_regs));
	save_item(NAME(m_ispr));
	save_item(NAME(m_intp2_level));
	save_item(NAME(m_port_latch));
	save_item(NAME(m_port_mode));
	save_item(NAME(m_adcr));
}

void upd703111a_device::device_reset()
{
	v850e1_device::device_reset();
	for (unsigned n = 0; n < IC_COUNT; n++)
		ic(n) = 0x47;
	m_ispr = 0;
	m_regs[0xc24] = 0x3f;
	m_regs[0xc04] = 0x00;
	std::fill(std::begin(m_port_mode), std::end(m_port_mode), 0xffff);
	for (auto &t : m_tmd)
	{
		t.timer->adjust(attotime::never);
		t.cmd = 0;
		t.tmcd = 0;
		t.parked = false;
	}
	for (auto &t : m_tmc)
	{
		t.timer->adjust(attotime::never);
		t.ccc[0] = t.ccc[1] = 0;
		t.tmcc0 = 0;
		t.tmcc1 = 0x20;
		t.overflowed = false;
	}
	for (int n = 0; n < 2; n++)
	{
		uart &u = m_uart[n];
		u.rx_timer->adjust(attotime::never);
		u.tx_timer->adjust(attotime::never);
		u.ctl0 = 0x10;
		u.ctl2 = 0xffff;
		u.str = 0;
		u.fic0 = u.fic1 = 0;
		u.fic2 = 0;
		u.rx_count = u.rx_head = 0;
		u.tx_count = u.tx_head = 0;
		u.rx_bit = -1;
		u.tx_bit = -1;
		u.rx_shift = u.tx_shift = 0;
		m_txd_cb[n](1);
	}
	m_ad_timer->adjust(attotime::never);
	update_irq();
}


// interrupt controller [hm 7.3]

void upd703111a_device::request(unsigned n)
{
	ic(n) |= 0x80;
	update_irq();
}

void upd703111a_device::update_irq()
{
	int best = -1, best_pr = 8;
	for (unsigned n = 0; n < IC_COUNT; n++)
	{
		const u8 c = ic(n);
		if ((c & 0xc0) == 0x80 && (c & 7) < best_pr)
		{
			best = n;
			best_pr = c & 7;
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
	ic(n) &= ~0x80;
	m_ispr |= 1 << (ic(n) & 7);
	LOGMASKED(LOG_IRQ, "taken %u (code %03x), ISPR %02x\n", n, code, m_ispr);
	// a low-level-detected INTP2n requests again while its pin stays low
	if (n >= INT_INTP21 && n < INT_INTP21 + 5)
	{
		const unsigned pin = n - INT_INTP21 + 1;
		if (BIT(m_regs[0xc04], pin) && !BIT(m_regs[0xc24], pin) && !BIT(m_intp2_level, pin))
			ic(n) |= 0x80;
	}
	update_irq();
}

void upd703111a_device::returned_from_interrupt()
{
	if (m_ispr)
		m_ispr &= m_ispr - 1;
	update_irq();
}

void upd703111a_device::intp2(unsigned n, int state)
{
	const bool old = BIT(m_intp2_level, n);
	if (state)
		m_intp2_level |= 1 << n;
	else
		m_intp2_level &= ~(1 << n);
	const bool f = BIT(m_regs[0xc04], n), r = BIT(m_regs[0xc24], n);
	const unsigned req = INT_INTP21 + n - 1;
	if (f && !r)
	{
		if (!state)
			request(req);
	}
	else if (old != bool(state))
	{
		if ((state && r) || (!state && !r && !f) || (!state && f && r))
			request(req);
	}
}

void upd703111a_device::imr_w(unsigned m, u8 data, bool high)
{
	for (int b = 0; b < 8; b++)
	{
		const unsigned n = 16 * m + 8 * high + b;
		if (n < IC_COUNT)
			ic(n) = (ic(n) & ~0x40) | (BIT(data, b) << 6);
	}
	update_irq();
	timer_d_unpark();
}

u8 upd703111a_device::imr_r(unsigned m, bool high)
{
	u8 data = 0xff;
	for (int b = 0; b < 8; b++)
	{
		const unsigned n = 16 * m + 8 * high + b;
		if (n < IC_COUNT && !BIT(ic(n), 6))
			data &= ~(1 << b);
	}
	return data;
}


// timer D [hm 9.2]: TMDn counts fX/(8 << CSD) while CAED and CED are set, clears after a match with CMDn

u16 upd703111a_device::timer_d_count(int n) const
{
	const timer_d &t = m_tmd[n];
	if ((t.tmcd & 3) != 3 || t.period == attotime::zero)
		return 0;
	const attotime now = local_time();
	if (now < t.base)
		return t.cmd;
	const u64 counts = elapsed(t.base, now, t.period, false);
	return u16(t.parked ? counts % (u32(t.cmd) + 1) : counts);
}

void upd703111a_device::timer_d_schedule(int n, u16 from)
{
	timer_d &t = m_tmd[n];
	const u32 counts = t.cmd >= from ? t.cmd - from : 0x10000 - from + t.cmd;
	const attotime when = t.base + t.period * (from + counts);
	const attotime now = machine().time();
	t.parked = false;
	t.timer->adjust(when > now ? when - now : attotime::zero, n);
}

// a match only sets the request flag: while it is set and masked, the timer is parked and counts by its cycle
void upd703111a_device::timer_d_unpark()
{
	for (int n = 0; n < 4; n++)
	{
		timer_d &t = m_tmd[n];
		if (!t.parked || (ic(INT_CMD0 + n) & 0xc0) == 0xc0)
			continue;
		const attotime now = local_time();
		if (now >= t.base)
		{
			const u32 cycle = u32(t.cmd) + 1;
			const u64 counts = elapsed(t.base, now, t.period, false);
			u64 laps = counts / cycle + (counts % cycle == t.cmd ? 1 : 0);
			for ( ; laps; laps -= std::min<u64>(laps, 0x1000))
				t.base += t.period * u32(cycle * std::min<u64>(laps, 0x1000));
		}
		timer_d_schedule(n, 0);
	}
}

void upd703111a_device::timer_d_control(int n, u8 data)
{
	timer_d &t = m_tmd[n];
	const bool was = (t.tmcd & 3) == 3;
	t.tmcd = data & 0x73;
	if (!BIT(data, 0))
		t.cmd = 0;
	if ((t.tmcd & 3) == 3)
	{
		if (!was)
		{
			t.period = timer_clock(t.tmcd >> 4);
			t.base = local_time();
			timer_d_schedule(n, 0);
		}
	}
	else
	{
		t.parked = false;
		t.timer->adjust(attotime::never);
	}
}

void upd703111a_device::timer_d_compare(int n, u16 data)
{
	timer_d &t = m_tmd[n];
	if (!BIT(t.tmcd, 0))
		return;
	const u16 count = timer_d_count(n);
	t.cmd = data;
	if ((t.tmcd & 3) == 3)
	{
		t.base = local_time() - t.period * count;
		timer_d_schedule(n, count);
	}
}

TIMER_CALLBACK_MEMBER(upd703111a_device::timer_d_match)
{
	timer_d &t = m_tmd[param];
	request(INT_CMD0 + param);
	t.base = machine().time() + t.period;
	if ((ic(INT_CMD0 + param) & 0xc0) == 0xc0)
	{
		t.parked = true;
		return;
	}
	timer_d_schedule(param, 0);
}


// timer C [hm 9.1]: free-running TMCn, compare registers CCCn0/CCCn1, clear on a CCCn0 match if CCLRCn

u32 upd703111a_device::timer_c_wrap(int n) const
{
	const timer_c &t = m_tmc[n];
	return BIT(t.tmcc1, 3) && BIT(t.tmcc1, 0) ? t.ccc[0] + 1 : 0x10000;
}

u64 upd703111a_device::elapsed(const attotime &from, const attotime &to, const attotime &period, bool round) const
{
	if (to < from)
		return 0;
	const u64 clocks = (to - from).as_ticks(clock()) + (round ? 1 : 0);
	return clocks / std::max<u64>(1, period.as_ticks(clock()));
}

u16 upd703111a_device::timer_c_count(int n) const
{
	const timer_c &t = m_tmc[n];
	if ((t.tmcc0 & 3) != 3)
		return 0;
	return u16(elapsed(t.base, local_time(), t.period, false) % timer_c_wrap(n));
}

void upd703111a_device::timer_c_schedule(int n, const attotime &now, bool round)
{
	timer_c &t = m_tmc[n];
	if ((t.tmcc0 & 3) != 3)
	{
		t.timer->adjust(attotime::never);
		return;
	}
	const u32 wrap = timer_c_wrap(n);
	const u64 ticks = elapsed(t.base, now, t.period, round);
	const u32 c = u32(ticks % wrap);
	t.base += t.period * u32(ticks - c);
	u32 next = wrap - c;
	for (int i = 0; i < 2; i++)
		if (BIT(t.tmcc1, i))
		{
			u32 d = (t.ccc[i] + wrap - c) % wrap;
			if (!d)
				d = wrap;
			next = std::min(next, d);
		}
	const attotime when = t.base + t.period * (c + next);
	const attotime cur = machine().time();
	t.timer->adjust(when > cur ? when - cur : attotime::zero, n);
}

void upd703111a_device::timer_c_control(int n, u8 data)
{
	timer_c &t = m_tmc[n];
	const bool was = (t.tmcc0 & 3) == 3;
	t.tmcc0 = data & 0xf3;
	t.overflowed = BIT(data, 7);
	if (!BIT(data, 0))
	{
		t.ccc[0] = t.ccc[1] = 0;
		t.tmcc1 = 0x20;
	}
	if ((t.tmcc0 & 3) == 3 && !was)
	{
		t.period = timer_clock(t.tmcc0 >> 4);
		t.base = local_time();
	}
	timer_c_schedule(n, local_time(), false);
}

TIMER_CALLBACK_MEMBER(upd703111a_device::timer_c_event)
{
	timer_c &t = m_tmc[param];
	const bool clear = BIT(t.tmcc1, 3) && BIT(t.tmcc1, 0);
	const u64 ticks = elapsed(t.base, machine().time(), t.period, true);
	const u32 c = u32(ticks % timer_c_wrap(param));
	const unsigned base = param < 4 ? INT_CCC00 + 2 * param : INT_CCC40 + 2 * (param - 4);
	for (int i = 0; i < 2; i++)
		if (BIT(t.tmcc1, i) && t.ccc[i] == c)
			request(base + i);
	if (!clear && c == 0 && ticks)
	{
		t.overflowed = true;
		request(INT_OVC0 + param);
	}
	timer_c_schedule(param, machine().time(), true);
}


// UARTB [hm 10.2]: base clock fX/4, one bit every 2 x UBnCTL2 base clocks; FIFO mode keeps 16 bytes each way

attotime upd703111a_device::uart_bit(int n) const
{
	return clocks_to_attotime(u64(8) * std::max<u16>(m_uart[n].ctl2, 4));
}

void upd703111a_device::uart_control(int n, u8 data)
{
	uart &u = m_uart[n];
	const u8 old = u.ctl0;
	u.ctl0 = data;
	if (!BIT(data, 7))
	{
		u.str = 0;
		u.rx_count = u.rx_head = 0;
		u.tx_count = u.tx_head = 0;
		u.rx_bit = -1;
		u.tx_bit = -1;
		u.rx_timer->adjust(attotime::never);
		u.tx_timer->adjust(attotime::never);
		m_txd_cb[n](1);
	}
	else if (BIT(data, 6) && !BIT(old, 6))
		uart_tx_start(n);
}

void upd703111a_device::uart_rxd(int n, int state)
{
	uart &u = m_uart[n];
	const u8 old = u.rx_line;
	u.rx_line = state ? 1 : 0;
	if (old && !state && u.rx_bit < 0 && (u.ctl0 & 0xa0) == 0xa0)
	{
		u.rx_bit = 0;
		u.rx_shift = 0;
		u.rx_timer->adjust(uart_bit(n) * 3 / 2, n);
	}
}

TIMER_CALLBACK_MEMBER(upd703111a_device::uart_rx_tick)
{
	uart &u = m_uart[param];
	const int data_bits = BIT(u.ctl0, 1) ? 8 : 7;
	const int parity = BIT(u.ctl0, 3) ? 1 : 0;
	const int total = data_bits + parity;
	if (u.rx_bit < total)
	{
		u.rx_shift |= u.rx_line << u.rx_bit;
		u.rx_bit++;
		u.rx_timer->adjust(uart_bit(param), param);
		return;
	}
	u8 data = u.rx_shift & ((1 << data_bits) - 1);
	if (!BIT(u.ctl0, 4))
		data = bitswap<8>(data, 0, 1, 2, 3, 4, 5, 6, 7) >> (8 - data_bits);
	u8 errors = u.rx_line ? 0 : 0x02;
	if (parity && BIT(u.ctl0, 3))
	{
		const int p = BIT(u.rx_shift, data_bits);
		const int ones = std::popcount(data) & 1;
		const bool even = BIT(u.ctl0, 2);
		if ((even && (ones ^ p)) || (!even && !(ones ^ p)))
			errors |= 0x04;
	}
	u.rx_bit = -1;
	LOGMASKED(LOG_UART, "uart %d rx %02x\n", param, data);
	uart_push_rx(param, data, errors);
}

void upd703111a_device::uart_push_rx(int n, u8 data, u8 errors)
{
	uart &u = m_uart[n];
	const unsigned depth = BIT(u.fic0, 7) ? UART_FIFO : 1;
	if (u.rx_count >= depth)
	{
		u.str |= BIT(u.fic0, 7) ? 0x08 : 0x01;
		request(INT_UBTIRE0 + INT_UART_STRIDE * n);
		return;
	}
	if (errors)
	{
		u.str |= errors;
		request(INT_UBTIRE0 + INT_UART_STRIDE * n);
	}
	u.rx_fifo[(u.rx_head + u.rx_count) % UART_FIFO] = data;
	u.rx_count++;
	const unsigned trigger = BIT(u.fic0, 7) ? (u.fic2 & 0xf) + 1 : 1;
	if (u.rx_count >= trigger)
		request(INT_UBTIR0 + INT_UART_STRIDE * n);
}

u8 upd703111a_device::uart_pop_rx(int n)
{
	uart &u = m_uart[n];
	if (!u.rx_count)
		return BIT(u.fic0, 7) ? 0 : u.rx_fifo[(u.rx_head + UART_FIFO - 1) % UART_FIFO];
	const u8 data = u.rx_fifo[u.rx_head];
	if (!machine().side_effects_disabled())
	{
		u.rx_head = (u.rx_head + 1) % UART_FIFO;
		u.rx_count--;
	}
	return data;
}

void upd703111a_device::uart_tx_w(int n, u8 data)
{
	uart &u = m_uart[n];
	if ((u.ctl0 & 0xc0) != 0xc0)
		return;
	const unsigned depth = BIT(u.fic0, 7) ? UART_FIFO : 1;
	if (u.tx_count >= depth)
		return;
	u.tx_fifo[(u.tx_head + u.tx_count) % UART_FIFO] = data;
	u.tx_count++;
	u.str |= 0x80;
	uart_tx_start(n);
}

void upd703111a_device::uart_tx_start(int n)
{
	uart &u = m_uart[n];
	if (u.tx_bit >= 0 || !u.tx_count || (u.ctl0 & 0xc0) != 0xc0)
		return;
	const int data_bits = BIT(u.ctl0, 1) ? 8 : 7;
	u8 data = u.tx_fifo[u.tx_head];
	u.tx_head = (u.tx_head + 1) % UART_FIFO;
	u.tx_count--;
	if (!BIT(u.ctl0, 4))
		data = bitswap<8>(data, 0, 1, 2, 3, 4, 5, 6, 7) >> (8 - data_bits);
	data &= (1 << data_bits) - 1;
	u32 frame = u32(data) << 1;
	int bits = 1 + data_bits;
	switch ((u.ctl0 >> 2) & 3)
	{
	case 1: bits++; break;
	case 2: frame |= u32(!(std::popcount(data) & 1)) << bits; bits++; break;
	case 3: frame |= u32(std::popcount(data) & 1) << bits; bits++; break;
	default: break;
	}
	const int stops = BIT(u.ctl0, 0) ? 2 : 1;
	frame |= ((1 << stops) - 1) << bits;
	u.tx_shift = frame;
	u.tx_bit = bits + stops;
	LOGMASKED(LOG_UART, "uart %d tx %02x\n", n, data);
	m_txd_cb[n](0);
	u.tx_shift >>= 1;
	u.tx_bit--;
	u.tx_timer->adjust(uart_bit(n), n);
	if (!u.tx_count)
		request(INT_UBTIT0 + INT_UART_STRIDE * n);
}

TIMER_CALLBACK_MEMBER(upd703111a_device::uart_tx_tick)
{
	uart &u = m_uart[param];
	if (u.tx_bit > 0)
	{
		m_txd_cb[param](u.tx_shift & 1);
		u.tx_shift >>= 1;
		u.tx_bit--;
		u.tx_timer->adjust(uart_bit(param), param);
		return;
	}
	u.tx_bit = -1;
	if (u.tx_count)
		uart_tx_start(param);
	else
	{
		u.str &= ~0x80;
		if (BIT(u.fic0, 7))
			request(INT_UBTIF0 + INT_UART_STRIDE * param);
	}
}


// A/D converter [hm 12]: A/D trigger mode, (FR + 1) x 128 fX clocks a conversion, repeated while ADCE

void upd703111a_device::ad_start()
{
	const u8 adm0 = m_regs[0x200], adm1 = m_regs[0x201], adm2 = m_regs[0x202];
	if (!BIT(adm0, 7) || (adm1 & 0x30))
	{
		m_ad_timer->adjust(attotime::never);
		return;
	}
	const unsigned conversions = !BIT(adm0, 4) ? (adm2 & 7) + 1 : BIT(adm0, 5) ? 4 : 1;
	m_ad_timer->adjust(clocks_to_attotime(u64(conversions) * ((adm1 & 0xf) + 1) * 128));
}

TIMER_CALLBACK_MEMBER(upd703111a_device::ad_done)
{
	const u8 adm0 = m_regs[0x200], adm2 = m_regs[0x202];
	const unsigned ch = adm2 & 7;
	if (!BIT(adm0, 4))
		for (unsigned i = 0; i <= ch; i++)
			m_adcr[i] = (m_ani_cb[i]() & 0x3ff) << 6;
	else if (BIT(adm0, 5))
		for (unsigned i = 0; i < 4; i++)
			m_adcr[(ch & 4) + i] = (m_ani_cb[ch]() & 0x3ff) << 6;
	else
		m_adcr[ch] = (m_ani_cb[ch]() & 0x3ff) << 6;
	request(INT_AD);
	ad_start();
}


// ports [hm 14]: Pn reads the pins where PMn is 1 and the latch elsewhere

int upd703111a_device::port_index(offs_t offset) const
{
	switch (offset & ~1)
	{
	case 0x000: return PORT_AL;
	case 0x002: return PORT_AH;
	case 0x006: return PORT_DH;
	case 0x008: return PORT_CS;
	case 0x00a: return PORT_CT;
	case 0x00c: return PORT_CM;
	case 0x00e: return PORT_CD;
	case 0x402: return PORT_1;
	case 0x404: return PORT_2;
	case 0x40a: return PORT_5;
	case 0x40c: return PORT_6;
	case 0x40e: return PORT_7;
	default: return -1;
	}
}

static bool port_wide(int p) { return p == upd703111a_device::PORT_DH || p == upd703111a_device::PORT_AL || p == upd703111a_device::PORT_AH; }

u8 upd703111a_device::port_r(int p, bool high)
{
	if (high && !port_wide(p))
		return 0;
	const u16 pm = m_port_mode[p];
	const u16 value = (m_port_latch[p] & ~pm) | (m_port_in_cb[p]() & pm);
	return high ? value >> 8 : value;
}

void upd703111a_device::port_output(int p)
{
	m_port_out_cb[p]((m_port_latch[p] & ~m_port_mode[p]) | m_port_mode[p]);
}

void upd703111a_device::port_w(int p, bool high, u8 data)
{
	if (high && !port_wide(p))
		return;
	u16 &l = m_port_latch[p];
	l = high ? (l & 0x00ff) | (data << 8) : (l & 0xff00) | data;
	port_output(p);
}

void upd703111a_device::port_mode_w(int p, bool high, u8 data)
{
	if (high && !port_wide(p))
		return;
	u16 &m = m_port_mode[p];
	m = high ? (m & 0x00ff) | (data << 8) : (m & 0xff00) | data;
	if (!port_wide(p))
		m |= 0xff00;
	port_output(p);
}


u8 upd703111a_device::periph_r(offs_t offset)
{
	if (offset < 0x010 || (offset >= 0x400 && offset < 0x410))
	{
		const int p = port_index(offset);
		if (p >= 0)
			return port_r(p, offset & 1);
	}
	if ((offset < 0x030 && offset >= 0x020) || (offset >= 0x420 && offset < 0x430))
	{
		const int p = port_index(offset - 0x20);
		if (p >= 0)
			return (offset & 1) && !port_wide(p) ? 0 : m_port_mode[p] >> (8 * (offset & 1));
	}
	if (offset >= 0x100 && offset < 0x10c)
		return imr_r((offset - 0x100) >> 1, offset & 1);
	if (offset >= 0x540 && offset < 0x580)
	{
		const int n = (offset - 0x540) >> 4;
		switch (offset & 0xf)
		{
		case 0x0: return timer_d_count(n);
		case 0x1: return timer_d_count(n) >> 8;
		case 0x2: return m_tmd[n].cmd;
		case 0x3: return m_tmd[n].cmd >> 8;
		case 0x4: return m_tmd[n].tmcd;
		default: return 0;
		}
	}
	if (offset >= 0x600 && offset < 0x6c0)
	{
		const int n = (offset - 0x600) >> 5;
		switch (offset & 0x1f)
		{
		case 0x0: return timer_c_count(n);
		case 0x1: return timer_c_count(n) >> 8;
		case 0x2: return m_tmc[n].ccc[0];
		case 0x3: return m_tmc[n].ccc[0] >> 8;
		case 0x4: return m_tmc[n].ccc[1];
		case 0x5: return m_tmc[n].ccc[1] >> 8;
		case 0x6: return m_tmc[n].tmcc0 | (m_tmc[n].overflowed ? 0x80 : 0);
		case 0x8: return m_tmc[n].tmcc1;
		default: return m_regs[offset];
		}
	}
	if (offset >= 0xa00 && offset < 0xa40)
	{
		const int n = (offset - 0xa00) >> 5;
		uart &u = m_uart[n];
		switch (offset & 0x1f)
		{
		case 0x00: return u.ctl0;
		case 0x02: return u.ctl2;
		case 0x03: return u.ctl2 >> 8;
		case 0x04: return u.str;
		case 0x06: return uart_pop_rx(n);
		case 0x07: return 0;
		case 0x0a: return u.fic0;
		case 0x0b: return u.fic1;
		case 0x0c: return u.fic2;
		case 0x0d: return u.fic2 >> 8;
		case 0x0e: return u.rx_count;
		case 0x0f: return BIT(u.ctl0, 7) ? UART_FIFO - u.tx_count : 0;
		default: return 0xff;
		}
	}
	switch (offset)
	{
	case 0x1fa: return m_ispr;
	case 0x200: return m_regs[0x200] | (BIT(m_regs[0x200], 7) && !(m_regs[0x201] & 0x30) ? 0x40 : 0);
	case 0x210: case 0x212: case 0x214: case 0x216: case 0x218: case 0x21a: case 0x21c: case 0x21e:
		return m_adcr[(offset - 0x210) >> 1];
	case 0x211: case 0x213: case 0x215: case 0x217: case 0x219: case 0x21b: case 0x21d: case 0x21f:
		return m_adcr[(offset - 0x210) >> 1] >> 8;
	case 0x824: // LOCKR: the SSCG is locked
		return 0;
	case 0x4a5: // SCR1: SDRAM initialized
		return m_regs[offset] | 0x01;
	default:
		if (!machine().side_effects_disabled())
			LOGMASKED(LOG_PERIPH, "%08x: read %03x\n", m_pc, offset);
		return m_regs[offset];
	}
}

void upd703111a_device::periph_w(offs_t offset, u8 data)
{
	LOGMASKED(LOG_PERIPH, "%08x: write %03x = %02x\n", m_pc, offset, data);
	if (offset < 0x010 || (offset >= 0x400 && offset < 0x410))
	{
		const int p = port_index(offset);
		if (p >= 0)
		{
			port_w(p, offset & 1, data);
			return;
		}
	}
	if ((offset < 0x030 && offset >= 0x020) || (offset >= 0x420 && offset < 0x430))
	{
		const int p = port_index(offset - 0x20);
		if (p >= 0)
		{
			port_mode_w(p, offset & 1, data);
			return;
		}
	}
	if (offset >= 0x100 && offset < 0x10c)
	{
		imr_w((offset - 0x100) >> 1, data, offset & 1);
		return;
	}
	if (offset >= 0x110 && offset < 0x110 + 2 * IC_COUNT)
	{
		if (!(offset & 1))
		{
			m_regs[offset] = data & 0xc7;
			update_irq();
			timer_d_unpark();
		}
		return;
	}
	if (offset >= 0x540 && offset < 0x580)
	{
		const int n = (offset - 0x540) >> 4;
		timer_d &t = m_tmd[n];
		switch (offset & 0xf)
		{
		case 0x2: timer_d_compare(n, (t.cmd & 0xff00) | data); break;
		case 0x3: timer_d_compare(n, (t.cmd & 0x00ff) | (data << 8)); break;
		case 0x4: timer_d_control(n, data); break;
		default: break;
		}
		return;
	}
	if (offset >= 0x600 && offset < 0x6c0)
	{
		const int n = (offset - 0x600) >> 5;
		timer_c &t = m_tmc[n];
		switch (offset & 0x1f)
		{
		case 0x2: t.ccc[0] = (t.ccc[0] & 0xff00) | data; timer_c_schedule(n, local_time(), false); break;
		case 0x3: t.ccc[0] = (t.ccc[0] & 0x00ff) | (data << 8); timer_c_schedule(n, local_time(), false); break;
		case 0x4: t.ccc[1] = (t.ccc[1] & 0xff00) | data; timer_c_schedule(n, local_time(), false); break;
		case 0x5: t.ccc[1] = (t.ccc[1] & 0x00ff) | (data << 8); timer_c_schedule(n, local_time(), false); break;
		case 0x6: timer_c_control(n, data); break;
		case 0x8: if (BIT(t.tmcc0, 0)) { t.tmcc1 = data; timer_c_schedule(n, local_time(), false); } break;
		default: m_regs[offset] = data; break;
		}
		return;
	}
	if (offset >= 0xa00 && offset < 0xa40)
	{
		const int n = (offset - 0xa00) >> 5;
		uart &u = m_uart[n];
		switch (offset & 0x1f)
		{
		case 0x00: uart_control(n, data); break;
		case 0x02: u.ctl2 = (u.ctl2 & 0xff00) | data; break;
		case 0x03: u.ctl2 = (u.ctl2 & 0x00ff) | (data << 8); break;
		case 0x04: u.str = (u.str & ~0x0f) | (u.str & data & 0x0f); break;
		case 0x08: uart_tx_w(n, data); break;
		case 0x0a:
			u.fic0 = data & 0x83;
			if (BIT(data, 3))
				u.tx_count = 0;
			if (BIT(data, 2))
				u.rx_count = 0;
			break;
		case 0x0b: u.fic1 = data & 0x9f; break;
		case 0x0c: u.fic2 = (u.fic2 & 0xff00) | (data & 0x0f); break;
		case 0x0d: u.fic2 = (u.fic2 & 0x00ff) | ((data & 0x0f) << 8); break;
		default: break;
		}
		return;
	}
	m_regs[offset] = data;
	switch (offset)
	{
	case 0x200: case 0x201: case 0x202:
		ad_start();
		break;
	default:
		break;
	}
}
