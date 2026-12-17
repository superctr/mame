// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    sh2a.h

    SH-2A / SH2A-FPU core

    - SH-2 instruction set plus the SH-2A additions (32-bit instructions,
      bit manipulation, no-delay-slot branches, TBR, division, saturation)
    - SH2A-FPU: 16 single-precision registers, paired as 8 double-precision
    - register banks for interrupts, controlled through IBCR/IBNR in the INTC
    - interpreter only

***************************************************************************/

#ifndef MAME_CPU_SH_SH2A_H
#define MAME_CPU_SH_SH2A_H

#pragma once

#include "sh_mcu.h"

class sh2a_device : public sh_mcu_device
{
public:
	u16 ibcr_r() { return m_ibcr; }
	void ibcr_w(offs_t offset, u16 data, u16 mem_mask = ~0);
	u16 ibnr_r() { return m_ibnr | m_bn; }
	void ibnr_w(offs_t offset, u16 data, u16 mem_mask = ~0);

protected:
	enum
	{
		SH2A_TBR = SH4_SP + 1,
		SH2A_FPSCR, SH2A_FPUL,
		SH2A_FR0
	};

	sh2a_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, address_map_constructor internal_map, int banks);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void execute_run() override;
	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	virtual void sh2_exception_internal(const char *message, int irqline, int vector) override;

	u32 ppc() const { return m_ppc; }

private:
	static constexpr u32 SR_MASK = 0x63f3;
	static constexpr u32 SR_BO = 0x4000;
	static constexpr u32 SR_CS = 0x2000;
	static constexpr u32 FPSCR_MASK = 0x005fffff;
	static constexpr u32 FPSCR_DN = 0x00040000;
	static constexpr u32 FPSCR_PR = 0x00080000;
	static constexpr u32 FPSCR_SZ = 0x00100000;

	struct bank
	{
		u32 r[15];
		u32 gbr, mach, macl, pr, vto;
	};

	int m_banks;
	std::unique_ptr<bank[]> m_bank;
	u16 m_ibcr, m_ibnr;
	u16 m_bn;

	u32 m_tbr;
	u32 m_fpscr, m_fpul;
	u32 m_fr[16];

	u32 m_ppc;
	bool m_slot;

	u8 rb(u32 a) { return static_cast<sh_common_execution *>(this)->read_byte(a); }
	u16 rw(u32 a) { return static_cast<sh_common_execution *>(this)->read_word(a); }
	u32 rl(u32 a) { return static_cast<sh_common_execution *>(this)->read_long(a); }
	void wb(u32 a, u8 d) { static_cast<sh_common_execution *>(this)->write_byte(a, d); }
	void ww(u32 a, u16 d) { static_cast<sh_common_execution *>(this)->write_word(a, d); }
	void wl(u32 a, u32 d) { static_cast<sh_common_execution *>(this)->write_long(a, d); }

	u16 fetch_ext();
	void push(u32 v);
	u32 pop();
	void instruction_exception(int vector, u32 pc);
	void general_illegal();
	bool bank_allowed(int level) const;

	void execute_a(u16 op);
	void op0000_a(u16 op);
	void op0011_a(u16 op);
	void op0100_a(u16 op);
	void op1000_a(u16 op);
	void op1111_a(u16 op);

	void mov_disp12(u16 op);
	void bit_disp12(u16 op);
	void bit_reg(u16 op);
	void jsrn_tbr(u16 op);
	void divs(int n);
	void divu(int n);
	void movml_push(int m);
	void movml_pop(int n);
	void movmu_push(int m);
	void movmu_pop(int n);
	void resbank();
	u32 &bank_entry(u32 addr);
	void ldcsr(u32 v);
	void rte();

	bool fpu_double() const { return m_fpscr & FPSCR_PR; }
	bool fpu_pair() const { return m_fpscr & FPSCR_SZ; }
	float frf(int n) const;
	void set_frf(int n, float v);
	double drf(int n) const;
	void set_drf(int n, double v);
	u64 dr_bits(int n) const { return u64(m_fr[n & 14]) << 32 | m_fr[(n & 14) | 1]; }
	void set_dr_bits(int n, u64 v) { m_fr[n & 14] = u32(v >> 32); m_fr[(n & 14) | 1] = u32(v); }
	void fmov_load(int n, u32 a);
	void fmov_store(int m, u32 a);
	void lds_fpscr(u32 v);
	void fpu_arith(u16 op);
	void fpu_misc(u16 op);
};

#endif // MAME_CPU_SH_SH2A_H
