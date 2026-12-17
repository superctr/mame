// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    r8a02021.h

    Roland SSC (R8A02021): SH2A-FPU core and on-chip peripherals

    - 15 register banks
    - 64 KB on-chip RAM at FFF80000
    - peripheral map follows the SH7203: INTC (with IPR03/IPR04 added),
      MTU2, CMT, WDT, SCIF; vector numbers and priority fields differ
    - peripheral clock a fraction of the CPU clock, set per board

***************************************************************************/

#ifndef MAME_CPU_SH_R8A02021_H
#define MAME_CPU_SH_R8A02021_H

#pragma once

#include "sh2a.h"
#include "sh7709_scif.h"

class r8a02021_device : public sh2a_device
{
public:
	r8a02021_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_peripheral_divider(int div) { m_pclk_div = div; }

	template<int N> void irq_w(int state) { irq_w(N, state); }
	void tg_irq_w(int state);

	template<int N> void scif_rxd_w(int state) { m_scif[N]->rxd_w(state); }
	template<int N> auto write_scif_txd() { return m_scif_txd[N].bind(); }

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void internal_update(u64 current_time) override;

private:

	struct mtu_channel
	{
		u8 tcr, tmdr, tier, tsr;
		u16 tcnt;
		u16 tgr[4];
		u64 base;
	};

	struct cmt_channel
	{
		u16 csr, cnt, cor;
		u64 base;
	};

	required_device_array<sh7709_scif_device, 2> m_scif;
	devcb_write_line::array<2> m_scif_txd;

	std::unique_ptr<u16[]> m_regs;
	int m_pclk_div;

	u16 m_icr[3];
	u16 m_irqrr;
	u16 m_ipr[32];
	u8 m_irq_pins;
	bool m_tg_irq;
	u8 m_scif_irq[2];

	mtu_channel m_mtu[5];
	u8 m_tstr;
	cmt_channel m_cmt[2];
	u16 m_cmstr;

	u8 m_wtcsr, m_wtcnt;
	u64 m_wdt_base;

	void map(address_map &map) ATTR_COLD;

	u16 regs_r(offs_t offset, u16 mem_mask);
	void regs_w(offs_t offset, u16 data, u16 mem_mask);

	void irq_w(int line, int state);
	void scif_irq_w(int ch, int bit, int state);
	int ipr_level(int reg, int shift) const { return (m_ipr[reg] >> shift) & 15; }
	void intc_update();
	u16 intc_r(u32 addr);
	void intc_w(u32 addr, u16 data, u16 mem_mask);

	int mtu_channel_of(u32 addr, u32 &reg) const;
	u32 mtu_divider(int ch) const;
	void mtu_sync(int ch, u64 now);
	u64 mtu_next_event(int ch) const;
	u8 mtu_r8(u32 addr);
	void mtu_w8(u32 addr, u8 data);
	u16 mtu_r16(u32 addr);
	void mtu_w16(u32 addr, u16 data, u16 mem_mask);

	u32 wdt_divider() const;
	void wdt_sync(u64 now);
	u64 wdt_next_event() const;
	u8 wdt_r(u32 addr);
	void wdt_w(u32 addr, u16 data, u16 mem_mask);

	void cmt_sync(int ch, u64 now);
	u64 cmt_next_event(int ch) const;
	u16 cmt_r(u32 addr);
	void cmt_w(u32 addr, u16 data, u16 mem_mask);
};

DECLARE_DEVICE_TYPE(R8A02021, r8a02021_device)

#endif // MAME_CPU_SH_R8A02021_H
