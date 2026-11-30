// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay, superctr

#ifndef MAME_CPU_DSP56000_DSP56000_H
#define MAME_CPU_DSP56000_DSP56000_H

#pragma once

#include "cpu/dsp563xx/dsp563xx.h"

class dsp56000_device_base : public dsp563xx_device
{
public:
	enum
	{
		IRQA_LINE = 0,
		IRQB_LINE = 1,
		NMI_LINE  = 2,
	};

	void set_mode(u8 mode) { m_mode = mode & 3; }

	auto portb_r() { return m_portb_r.bind(); }
	auto portb_w() { return m_portb_w.bind(); }
	auto portc_r() { return m_portc_r.bind(); }
	auto portc_w() { return m_portc_w.bind(); }
	auto hreq_w() { return m_hreq_w.bind(); }

	u8 host_r(offs_t offset);
	void host_w(offs_t offset, u8 data);

protected:
	dsp56000_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual u64 execute_clocks_to_cycles(u64 clocks) const noexcept override { return (clocks + 2 - 1) / 2; }
	virtual u64 execute_cycles_to_clocks(u64 cycles) const noexcept override { return (cycles * 2); }
	virtual u32 execute_max_cycles() const noexcept override { return 4; }
	virtual void execute_run() override;
	virtual void execute_set_input(int inputnum, int state) override;

	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	virtual u32 get_reset_vector() const override;

	virtual void exec_illegal() override;
	virtual void exec_trap() override;
	virtual void exec_wait() override;
	virtual void exec_stop() override;
	virtual void exec_reset() override;

	void p_map(address_map &map) ATTR_COLD;
	void x_map(address_map &map) ATTR_COLD;
	void y_map(address_map &map) ATTR_COLD;

	u32 boot_p_r(offs_t offset);
	void boot_p_w(offs_t offset, u32 data, u32 mem_mask);
	u32 periph_r(offs_t offset);
	void periph_w(offs_t offset, u32 data);

	void reset_peripherals();
	void update_omr();
	void update_hi();
	bool take_interrupt();
	void enter_interrupt(u8 vector, u8 level);
	u8 ipl(int shift) const;
	u16 portc_in();
	u16 portb_in();

	memory_share_creator<u32> m_pram;
	memory_view m_p_view;
	memory_view m_xrom_view;
	memory_view m_yrom_view;

	devcb_read16 m_portb_r;
	devcb_write16 m_portb_w;
	devcb_read16 m_portc_r;
	devcb_write16 m_portc_w;
	devcb_write_line m_hreq_w;

	std::array<u32, 0x100> m_xrom;
	std::array<u32, 0x100> m_yrom;

	u8 m_mode;
	u32 m_cur_omr;
	u8 m_omr_delay;

	u16 m_pbc, m_pcc, m_pbddr, m_pcddr, m_pbd, m_pcd;
	u16 m_bcr, m_ipr;
	u16 m_cra, m_crb, m_ssisr, m_ssi_tx;
	u8 m_scr_l, m_scr_h, m_ssr;
	u16 m_sccr;

	u8 m_hcr, m_hsr;
	u8 m_icr, m_cvr, m_isr, m_ivr;
	u32 m_hrx, m_htx;
	u8 m_txh, m_txm, m_txl, m_rxh, m_rxm, m_rxl;
	bool m_host_tx_full, m_dsp_tx_full;
	int m_hreq;

	int m_irqa, m_irqb, m_nmi;
	bool m_irqa_edge, m_irqb_edge, m_nmi_edge;
	bool m_swi, m_illegal, m_stack_error;
	bool m_wait, m_stop;
	bool m_fast;
	u8 m_fast_vector;
	u32 m_fast_return;
	u8 m_fast_sp;
	u8 m_fast_level;
	u8 m_prev_sp;
};

class dsp56000_device : public dsp56000_device_base
{
public:
	dsp56000_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);
};

class dsp56001_device : public dsp56000_device_base
{
public:
	dsp56001_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock);
};

DECLARE_DEVICE_TYPE(DSP56000, dsp56000_device)
DECLARE_DEVICE_TYPE(DSP56001, dsp56001_device)

#endif // MAME_CPU_DSP56000_DSP56000_H
