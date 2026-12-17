// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    r8a02021.cpp

    Roland SSC (R8A02021): SH2A-FPU core and on-chip peripherals

***************************************************************************/

#include "emu.h"
#include "r8a02021.h"

#define LOG_UNMAPPED (1U << 1)
#define LOG_INTC     (1U << 2)

#define VERBOSE 0
#include "logmacro.h"

DEFINE_DEVICE_TYPE(R8A02021, r8a02021_device, "r8a02021", "Roland R8A02021 SSC CPU")

r8a02021_device::r8a02021_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: sh2a_device(mconfig, R8A02021, tag, owner, clock, address_map_constructor(FUNC(r8a02021_device::map), this), 15)
	, m_scif(*this, "scif%u", 0U)
	, m_scif_txd(*this)
	, m_pclk_div(8)
{
}

void r8a02021_device::device_add_mconfig(machine_config &config)
{
	for (int i = 0; i < 2; i++)
	{
		SH7709_SCIF(config, m_scif[i], 0);
		m_scif[i]->write_txd().set([this, i](int state) { m_scif_txd[i](state); });
		m_scif[i]->write_bri().set([this, i](int state) { scif_irq_w(i, 0, state); });
		m_scif[i]->write_eri().set([this, i](int state) { scif_irq_w(i, 1, state); });
		m_scif[i]->write_rxi().set([this, i](int state) { scif_irq_w(i, 2, state); });
		m_scif[i]->write_txi().set([this, i](int state) { scif_irq_w(i, 3, state); });
	}
}

void r8a02021_device::map(address_map &map)
{
	map(0xfff80000, 0xfff8ffff).ram();
	map(0xfffc0000, 0xffffffff).rw(FUNC(r8a02021_device::regs_r), FUNC(r8a02021_device::regs_w));
	map(0xfffe080c, 0xfffe080d).rw(FUNC(r8a02021_device::ibcr_r), FUNC(r8a02021_device::ibcr_w));
	map(0xfffe080e, 0xfffe080f).rw(FUNC(r8a02021_device::ibnr_r), FUNC(r8a02021_device::ibnr_w));
	map(0xfffe8000, 0xfffe802f).m(m_scif[0], FUNC(sh7709_scif_device::map_sh7203));
	map(0xfffe8800, 0xfffe882f).m(m_scif[1], FUNC(sh7709_scif_device::map_sh7203));
}

void r8a02021_device::device_start()
{
	sh2a_device::device_start();
	for (auto &scif : m_scif)
		scif->set_unscaled_clock(clock() / m_pclk_div);
	m_regs = std::make_unique<u16[]>(0x40000 / 2);
	save_pointer(NAME(m_regs), 0x40000 / 2);

	save_item(NAME(m_icr));
	save_item(NAME(m_irqrr));
	save_item(NAME(m_ipr));
	save_item(NAME(m_irq_pins));
	save_item(NAME(m_tg_irq));
	save_item(NAME(m_scif_irq));
	save_item(STRUCT_MEMBER(m_mtu, tcr));
	save_item(STRUCT_MEMBER(m_mtu, tmdr));
	save_item(STRUCT_MEMBER(m_mtu, tier));
	save_item(STRUCT_MEMBER(m_mtu, tsr));
	save_item(STRUCT_MEMBER(m_mtu, tcnt));
	save_item(STRUCT_MEMBER(m_mtu, tgr));
	save_item(STRUCT_MEMBER(m_mtu, base));
	save_item(NAME(m_tstr));
	save_item(STRUCT_MEMBER(m_cmt, csr));
	save_item(STRUCT_MEMBER(m_cmt, cnt));
	save_item(STRUCT_MEMBER(m_cmt, cor));
	save_item(STRUCT_MEMBER(m_cmt, base));
	save_item(NAME(m_cmstr));
	save_item(NAME(m_wtcsr));
	save_item(NAME(m_wtcnt));
	save_item(NAME(m_wdt_base));

	m_irq_pins = 0xff;
	m_tg_irq = false;
	m_scif_irq[0] = m_scif_irq[1] = 0;
}

void r8a02021_device::device_reset()
{
	sh2a_device::device_reset();
	std::fill_n(m_regs.get(), 0x40000 / 2, 0);

	std::fill(std::begin(m_icr), std::end(m_icr), 0);
	std::fill(std::begin(m_ipr), std::end(m_ipr), 0);
	m_irqrr = 0;

	for (auto &c : m_mtu)
	{
		c.tcr = c.tmdr = c.tier = 0;
		c.tsr = 0xc0;
		c.tcnt = 0;
		std::fill(std::begin(c.tgr), std::end(c.tgr), 0xffff);
		c.base = 0;
	}
	m_tstr = 0;

	for (auto &c : m_cmt)
	{
		c.csr = c.cnt = 0;
		c.cor = 0xffff;
		c.base = 0;
	}
	m_cmstr = 0;

	m_wtcsr = 0x18;
	m_wtcnt = 0;
	m_wdt_base = 0;
}

// INTC

void r8a02021_device::irq_w(int line, int state)
{
	const bool old = BIT(m_irq_pins, line);
	const bool now = state != CLEAR_LINE;
	if (old == now)
		return;
	m_irq_pins = (m_irq_pins & ~(1 << line)) | (now << line);

	switch ((m_icr[1] >> (2 * line)) & 3)
	{
	case 1: if (!now) m_irqrr |= 1 << line; break;
	case 2: if (now) m_irqrr |= 1 << line; break;
	case 3: m_irqrr |= 1 << line; break;
	}
	intc_update();
}

void r8a02021_device::scif_irq_w(int ch, int bit, int state)
{
	if (state)
		m_scif_irq[ch] |= 1 << bit;
	else
		m_scif_irq[ch] &= ~(1 << bit);
	intc_update();
}

void r8a02021_device::tg_irq_w(int state)
{
	m_tg_irq = state != CLEAR_LINE;
	intc_update();
}

void r8a02021_device::intc_update()
{
	int best_level = 0, best_vector = 0;
	auto consider = [&](bool pending, int vector, int level)
	{
		if (pending && level > best_level)
		{
			best_level = level;
			best_vector = vector;
		}
	};

	for (int i = 0; i < 8; i++)
	{
		const bool level_mode = ((m_icr[1] >> (2 * i)) & 3) == 0;
		const bool pending = level_mode ? !BIT(m_irq_pins, i) : BIT(m_irqrr, i);
		consider(pending, 64 + i, ipr_level(1 + i / 4, 12 - 4 * (i & 3)));
	}

	consider(m_tg_irq, 79, ipr_level(4, 0));
	consider((m_cmt[0].csr & 0xc0) == 0xc0, 140, ipr_level(8, 12));
	consider((m_cmt[1].csr & 0xc0) == 0xc0, 141, ipr_level(8, 8));
	consider((m_wtcsr & 0xc0) == 0x80, 152, ipr_level(8, 0));
	consider((m_mtu[0].tsr & m_mtu[0].tier & 1) != 0, 156, ipr_level(9, 12));
	consider((m_mtu[1].tsr & m_mtu[1].tier & 1) != 0, 164, ipr_level(9, 4));
	for (int ch = 0; ch < 2; ch++)
		for (int bit = 0; bit < 4; bit++)
			consider(BIT(m_scif_irq[ch], bit), 240 + 4 * ch + bit, ipr_level(14, 12 - 4 * ch));

	if (best_level)
	{
		LOGMASKED(LOG_INTC, "irq level %d vector %d\n", best_level, best_vector);
		set_internal_interrupt(best_level, best_vector);
	}
	else
		m_sh2_state->internal_irq_level = -1;
}

u16 r8a02021_device::intc_r(u32 addr)
{
	switch (addr)
	{
	case 0xfffe0800: return m_icr[0] | (m_irq_pins << 8);
	case 0xfffe0802: return m_icr[1];
	case 0xfffe0804: return m_icr[2];
	case 0xfffe0806: return m_irqrr;
	}
	if (addr >= 0xfffe0818 && addr < 0xfffe0822)
		return m_ipr[1 + (addr - 0xfffe0818) / 2];
	if (addr >= 0xfffe0c00 && addr < 0xfffe0c18)
		return m_ipr[6 + (addr - 0xfffe0c00) / 2];
	return m_regs[(addr - 0xfffc0000) / 2];
}

void r8a02021_device::intc_w(u32 addr, u16 data, u16 mem_mask)
{
	switch (addr)
	{
	case 0xfffe0800: COMBINE_DATA(&m_icr[0]); m_icr[0] &= 0x00ff; break;
	case 0xfffe0802: COMBINE_DATA(&m_icr[1]); break;
	case 0xfffe0804: COMBINE_DATA(&m_icr[2]); break;
	case 0xfffe0806: m_irqrr &= data | ~mem_mask; break;
	default:
		if (addr >= 0xfffe0818 && addr < 0xfffe0822)
			COMBINE_DATA(&m_ipr[1 + (addr - 0xfffe0818) / 2]);
		else if (addr >= 0xfffe0c00 && addr < 0xfffe0c18)
			COMBINE_DATA(&m_ipr[6 + (addr - 0xfffe0c00) / 2]);
		else
			COMBINE_DATA(&m_regs[(addr - 0xfffc0000) / 2]);
		break;
	}
	intc_update();
}

// MTU2

enum { MTU_TCR, MTU_TMDR, MTU_TIER, MTU_TSR, MTU_TCNT, MTU_TGRA, MTU_TGRB, MTU_TGRC, MTU_TGRD, MTU_OTHER };

int r8a02021_device::mtu_channel_of(u32 addr, u32 &reg) const
{
	static const struct { u32 base; int ch; } blocks[3] = { { 0xfffe4300, 0 }, { 0xfffe4380, 1 }, { 0xfffe4000, 2 } };
	for (const auto &b : blocks)
		if (addr >= b.base && addr < b.base + 0x10)
		{
			static const int fields[16] = {
				MTU_TCR, MTU_TMDR, MTU_OTHER, MTU_OTHER, MTU_TIER, MTU_TSR, MTU_TCNT, MTU_TCNT,
				MTU_TGRA, MTU_TGRA, MTU_TGRB, MTU_TGRB, MTU_TGRC, MTU_TGRC, MTU_TGRD, MTU_TGRD };
			reg = fields[addr - b.base];
			return b.ch;
		}

	static const struct { u32 addr; int ch; int field; } regs34[] = {
		{ 0xfffe4200, 3, MTU_TCR }, { 0xfffe4201, 4, MTU_TCR }, { 0xfffe4202, 3, MTU_TMDR }, { 0xfffe4203, 4, MTU_TMDR },
		{ 0xfffe4208, 3, MTU_TIER }, { 0xfffe4209, 4, MTU_TIER }, { 0xfffe422c, 3, MTU_TSR }, { 0xfffe422d, 4, MTU_TSR },
		{ 0xfffe4210, 3, MTU_TCNT }, { 0xfffe4211, 3, MTU_TCNT }, { 0xfffe4212, 4, MTU_TCNT }, { 0xfffe4213, 4, MTU_TCNT },
		{ 0xfffe4218, 3, MTU_TGRA }, { 0xfffe4219, 3, MTU_TGRA }, { 0xfffe421a, 3, MTU_TGRB }, { 0xfffe421b, 3, MTU_TGRB },
		{ 0xfffe4224, 3, MTU_TGRC }, { 0xfffe4225, 3, MTU_TGRC }, { 0xfffe4226, 3, MTU_TGRD }, { 0xfffe4227, 3, MTU_TGRD },
		{ 0xfffe421c, 4, MTU_TGRA }, { 0xfffe421d, 4, MTU_TGRA }, { 0xfffe421e, 4, MTU_TGRB }, { 0xfffe421f, 4, MTU_TGRB },
		{ 0xfffe4228, 4, MTU_TGRC }, { 0xfffe4229, 4, MTU_TGRC }, { 0xfffe422a, 4, MTU_TGRD }, { 0xfffe422b, 4, MTU_TGRD } };
	for (const auto &r : regs34)
		if (r.addr == addr)
		{
			reg = r.field;
			return r.ch;
		}
	reg = MTU_OTHER;
	return -1;
}

u32 r8a02021_device::mtu_divider(int ch) const
{
	static const u32 div[5][8] = {
		{ 1, 4, 16, 64, 0, 0, 0, 0 },
		{ 1, 4, 16, 64, 0, 0, 256, 0 },
		{ 1, 4, 16, 64, 0, 0, 0, 1024 },
		{ 1, 4, 16, 64, 256, 1024, 0, 0 },
		{ 1, 4, 16, 64, 256, 1024, 0, 0 } };
	return div[ch][m_mtu[ch].tcr & 7] * m_pclk_div;
}

static int mtu_clear_reg(int ch, u8 tcr)
{
	if (ch == 1 || ch == 2)
	{
		switch ((tcr >> 5) & 3)
		{
		case 1: return 0;
		case 2: return 1;
		default: return -1;
		}
	}
	switch (tcr >> 5)
	{
	case 1: return 0;
	case 2: return 1;
	case 5: return 2;
	case 6: return 3;
	default: return -1;
	}
}

void r8a02021_device::mtu_sync(int ch, u64 now)
{
	mtu_channel &c = m_mtu[ch];
	const bool running = BIT(m_tstr, ch < 3 ? ch : ch + 3);
	const u32 div = mtu_divider(ch);
	if (!running || !div)
	{
		c.base = now;
		return;
	}
	if (now <= c.base)
		return;

	u64 ticks = (now - c.base) / div;
	c.base += ticks * div;

	const int clr = mtu_clear_reg(ch, c.tcr);
	const int nregs = (ch == 1 || ch == 2) ? 2 : 4;
	const u32 top = clr >= 0 ? c.tgr[clr] : 0xffff;

	while (ticks)
	{
		const u32 run_top = c.tcnt <= top ? top : 0xffff;
		const u64 step = std::min<u64>(ticks, run_top - c.tcnt);
		for (int k = 0; k < nregs; k++)
			if (c.tgr[k] > c.tcnt && c.tgr[k] <= c.tcnt + step)
				c.tsr |= 1 << k;
		c.tcnt += step;
		ticks -= step;
		if (!ticks)
			break;

		ticks--;
		if (run_top == 0xffff)
			c.tsr |= 0x10;
		c.tcnt = 0;
		for (int k = 0; k < nregs; k++)
			if (c.tgr[k] == 0)
				c.tsr |= 1 << k;

		if (clr >= 0 && ticks > top)
		{
			for (int k = 0; k < nregs; k++)
				if (c.tgr[k] <= top)
					c.tsr |= 1 << k;
			ticks %= u64(top) + 1;
		}
	}
}

u64 r8a02021_device::mtu_next_event(int ch) const
{
	const mtu_channel &c = m_mtu[ch];
	const bool running = BIT(m_tstr, ch < 3 ? ch : ch + 3);
	const u32 div = mtu_divider(ch);
	if (!running || !div)
		return 0;

	const int clr = mtu_clear_reg(ch, c.tcr);
	const int nregs = (ch == 1 || ch == 2) ? 2 : 4;
	const u32 top = clr >= 0 ? c.tgr[clr] : 0xffff;
	const u32 run_top = c.tcnt <= top ? top : 0xffff;

	u64 best = 0;
	for (int k = 0; k < nregs; k++)
	{
		if (!BIT(c.tier, k) || BIT(c.tsr, k))
			continue;
		u64 d;
		if (c.tgr[k] > c.tcnt && c.tgr[k] <= run_top)
			d = c.tgr[k] - c.tcnt;
		else if (c.tgr[k] <= top)
			d = u64(run_top - c.tcnt) + 1 + c.tgr[k];
		else
			continue;
		if (!best || d < best)
			best = d;
	}
	return best ? c.base + best * div : 0;
}

u8 r8a02021_device::mtu_r8(u32 addr)
{
	u32 reg;
	const int ch = mtu_channel_of(addr, reg);
	if (addr == 0xfffe4280)
		return m_tstr;
	if (ch < 0)
	{
		const u16 w = m_regs[(addr - 0xfffc0000) / 2];
		return (addr & 1) ? w : w >> 8;
	}
	mtu_sync(ch, current_cycles());
	mtu_channel &c = m_mtu[ch];
	switch (reg)
	{
	case MTU_TCR: return c.tcr;
	case MTU_TMDR: return c.tmdr;
	case MTU_TIER: return c.tier;
	case MTU_TSR: return c.tsr;
	case MTU_TCNT: return (addr & 1) ? c.tcnt : c.tcnt >> 8;
	case MTU_TGRA: case MTU_TGRB: case MTU_TGRC: case MTU_TGRD:
		return (addr & 1) ? c.tgr[reg - MTU_TGRA] : c.tgr[reg - MTU_TGRA] >> 8;
	}
	return 0;
}

void r8a02021_device::mtu_w8(u32 addr, u8 data)
{
	const u64 now = current_cycles();
	for (int ch = 0; ch < 5; ch++)
		mtu_sync(ch, now);

	if (addr == 0xfffe4280)
	{
		m_tstr = data & 0xc7;
		for (int ch = 0; ch < 5; ch++)
			m_mtu[ch].base = now;
	}
	else
	{
		u32 reg;
		const int ch = mtu_channel_of(addr, reg);
		if (ch < 0)
		{
			u16 &w = m_regs[(addr - 0xfffc0000) / 2];
			w = (addr & 1) ? ((w & 0xff00) | data) : ((w & 0x00ff) | (data << 8));
			return;
		}
		mtu_channel &c = m_mtu[ch];
		switch (reg)
		{
		case MTU_TCR: c.tcr = data; break;
		case MTU_TMDR: c.tmdr = data; break;
		case MTU_TIER: c.tier = data; break;
		case MTU_TSR: c.tsr &= data | 0xe0; break;
		case MTU_TCNT: c.tcnt = (addr & 1) ? ((c.tcnt & 0xff00) | data) : ((c.tcnt & 0x00ff) | (data << 8)); break;
		case MTU_TGRA: case MTU_TGRB: case MTU_TGRC: case MTU_TGRD:
		{
			u16 &g = c.tgr[reg - MTU_TGRA];
			g = (addr & 1) ? ((g & 0xff00) | data) : ((g & 0x00ff) | (data << 8));
			break;
		}
		}
	}
	intc_update();
	internal_update(now);
}

u16 r8a02021_device::mtu_r16(u32 addr)
{
	return (mtu_r8(addr) << 8) | mtu_r8(addr + 1);
}

void r8a02021_device::mtu_w16(u32 addr, u16 data, u16 mem_mask)
{
	if (ACCESSING_BITS_8_15)
		mtu_w8(addr, data >> 8);
	if (ACCESSING_BITS_0_7)
		mtu_w8(addr + 1, data);
}

// WDT

u32 r8a02021_device::wdt_divider() const
{
	static const u32 div[8] = { 1, 64, 128, 256, 512, 1024, 4096, 16384 };
	return div[m_wtcsr & 7] * m_pclk_div;
}

void r8a02021_device::wdt_sync(u64 now)
{
	if (!BIT(m_wtcsr, 5) || now <= m_wdt_base)
	{
		m_wdt_base = std::max(m_wdt_base, now);
		return;
	}
	const u64 ticks = (now - m_wdt_base) / wdt_divider();
	m_wdt_base += ticks * wdt_divider();
	if (m_wtcnt + ticks > 0xff && !BIT(m_wtcsr, 6))
		m_wtcsr |= 0x80;
	m_wtcnt = u8(m_wtcnt + ticks);
}

u64 r8a02021_device::wdt_next_event() const
{
	if (!BIT(m_wtcsr, 5) || BIT(m_wtcsr, 6) || BIT(m_wtcsr, 7))
		return 0;
	return m_wdt_base + u64(0x100 - m_wtcnt) * wdt_divider();
}

u8 r8a02021_device::wdt_r(u32 addr)
{
	wdt_sync(current_cycles());
	switch (addr)
	{
	case 0xfffe0000: return m_wtcsr;
	case 0xfffe0002: return m_wtcnt;
	}
	return 0;
}

void r8a02021_device::wdt_w(u32 addr, u16 data, u16 mem_mask)
{
	const u64 now = current_cycles();
	wdt_sync(now);
	if (mem_mask != 0xffff)
		return;
	if (addr == 0xfffe0000 && (data >> 8) == 0xa5)
	{
		const bool start = !BIT(m_wtcsr, 5) && BIT(data, 5);
		m_wtcsr = (m_wtcsr & 0x80 & (data | 0x7f)) | (data & 0x67) | 0x18;
		if (start)
			m_wdt_base = now;
	}
	else if (addr == 0xfffe0002 && (data >> 8) == 0x5a)
	{
		m_wtcnt = data;
		m_wdt_base = now;
	}
	internal_update(now);
}

// CMT

void r8a02021_device::cmt_sync(int ch, u64 now)
{
	cmt_channel &c = m_cmt[ch];
	const u32 div = (8 << (2 * (c.csr & 3))) * m_pclk_div;
	if (!BIT(m_cmstr, ch))
	{
		c.base = now;
		return;
	}
	if (now <= c.base)
		return;
	u64 ticks = (now - c.base) / div;
	c.base += ticks * div;
	if (!ticks)
		return;

	const u64 to_match = c.cnt <= c.cor ? u64(c.cor - c.cnt) : u64(0x10000 - c.cnt) + c.cor;
	if (ticks < to_match)
		c.cnt += ticks;
	else
	{
		c.csr |= 0x80;
		ticks -= to_match;
		c.cnt = ticks % (u64(c.cor) + 1);
	}
}

u64 r8a02021_device::cmt_next_event(int ch) const
{
	const cmt_channel &c = m_cmt[ch];
	if (!BIT(m_cmstr, ch) || (c.csr & 0xc0) != 0x40)
		return 0;
	const u32 div = (8 << (2 * (c.csr & 3))) * m_pclk_div;
	const u64 to_match = c.cnt <= c.cor ? u64(c.cor - c.cnt) : u64(0x10000 - c.cnt) + c.cor;
	return c.base + std::max<u64>(to_match, 1) * div;
}

u16 r8a02021_device::cmt_r(u32 addr)
{
	const u64 now = current_cycles();
	cmt_sync(0, now);
	cmt_sync(1, now);
	switch (addr)
	{
	case 0xfffec000: return m_cmstr;
	case 0xfffec002: return m_cmt[0].csr;
	case 0xfffec004: return m_cmt[0].cnt;
	case 0xfffec006: return m_cmt[0].cor;
	case 0xfffec008: return m_cmt[1].csr;
	case 0xfffec00a: return m_cmt[1].cnt;
	case 0xfffec00c: return m_cmt[1].cor;
	}
	return 0;
}

void r8a02021_device::cmt_w(u32 addr, u16 data, u16 mem_mask)
{
	const u64 now = current_cycles();
	cmt_sync(0, now);
	cmt_sync(1, now);
	switch (addr)
	{
	case 0xfffec000:
		COMBINE_DATA(&m_cmstr);
		m_cmstr &= 3;
		m_cmt[0].base = m_cmt[1].base = now;
		break;
	case 0xfffec002: m_cmt[0].csr = (m_cmt[0].csr & 0x80 & (data | 0x7f)) | (data & 0x43); break;
	case 0xfffec004: COMBINE_DATA(&m_cmt[0].cnt); break;
	case 0xfffec006: COMBINE_DATA(&m_cmt[0].cor); break;
	case 0xfffec008: m_cmt[1].csr = (m_cmt[1].csr & 0x80 & (data | 0x7f)) | (data & 0x43); break;
	case 0xfffec00a: COMBINE_DATA(&m_cmt[1].cnt); break;
	case 0xfffec00c: COMBINE_DATA(&m_cmt[1].cor); break;
	}
	internal_update(now);
}

// event scheduling

void r8a02021_device::internal_update(u64 current_time)
{
	u64 event = 0;
	for (int ch = 0; ch < 5; ch++)
	{
		mtu_sync(ch, current_time);
		add_event(event, mtu_next_event(ch));
	}
	wdt_sync(current_time);
	add_event(event, wdt_next_event());
	for (int ch = 0; ch < 2; ch++)
	{
		cmt_sync(ch, current_time);
		add_event(event, cmt_next_event(ch));
	}
	intc_update();
	recompute_timer(event);
}

// register window

u16 r8a02021_device::regs_r(offs_t offset, u16 mem_mask)
{
	const u32 addr = 0xfffc0000 + offset * 2;

	if (addr >= 0xfffe4000 && addr < 0xfffe4400)
		return mtu_r16(addr);
	if (addr == 0xfffe0000 || addr == 0xfffe0002)
		return wdt_r(addr) << 8;
	if (addr >= 0xfffec000 && addr < 0xfffec010)
		return cmt_r(addr);
	if ((addr >= 0xfffe0800 && addr < 0xfffe0830) || (addr >= 0xfffe0c00 && addr < 0xfffe0c20))
		return intc_r(addr);

	const u16 v = m_regs[offset & 0x1ffff];
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_UNMAPPED, "%08x: read  %08x = %04x & %04x\n", ppc(), addr, v, mem_mask);
	return v;
}

void r8a02021_device::regs_w(offs_t offset, u16 data, u16 mem_mask)
{
	const u32 addr = 0xfffc0000 + offset * 2;

	if (addr >= 0xfffe4000 && addr < 0xfffe4400)
		return mtu_w16(addr, data, mem_mask);
	if (addr == 0xfffe0000 || addr == 0xfffe0002)
		return wdt_w(addr, data, mem_mask);
	if (addr >= 0xfffec000 && addr < 0xfffec010)
		return cmt_w(addr, data, mem_mask);
	if ((addr >= 0xfffe0800 && addr < 0xfffe0830) || (addr >= 0xfffe0c00 && addr < 0xfffe0c20))
		return intc_w(addr, data, mem_mask);

	LOGMASKED(LOG_UNMAPPED, "%08x: write %08x = %04x & %04x\n", ppc(), addr, data, mem_mask);
	COMBINE_DATA(&m_regs[offset & 0x1ffff]);
}
