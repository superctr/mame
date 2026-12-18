// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    sh2a.h

    SH-2A / SH2A-FPU core

    - SH-2 instruction set plus the SH-2A additions (32-bit instructions,
      bit manipulation, no-delay-slot branches, TBR, division, saturation)
    - SH2A-FPU: 16 single-precision registers, paired as 8 double-precision
    - register banks for interrupts, controlled through IBCR/IBNR in the INTC
    - recompiled through the SH-2 front end; bank, FPU and illegal
      instructions go to the interpreter one at a time

***************************************************************************/

#ifndef MAME_CPU_SH_SH2A_H
#define MAME_CPU_SH_SH2A_H

#pragma once

#include "sh_mcu.h"

#include <map>
#include <unordered_map>
#include <vector>

class sh2a_device : public sh_mcu_device
{
public:
	u16 ibcr_r() { return m_ibcr; }
	void ibcr_w(offs_t offset, u16 data, u16 mem_mask = ~0);
	u16 ibnr_r() { return m_ibnr | m_bn; }
	void ibnr_w(offs_t offset, u16 data, u16 mem_mask = ~0);

	void set_internal_interrupt(int level, u32 vector);

	void drc_interp(const void *rec);
	void drc_check_irq();
	void drc_verify_start(const void *seq);
	void drc_mem_read(int size);
	void drc_mem_write(int size);

protected:
	enum
	{
		SH2A_TBR = SH4_SP + 1,
		SH2A_FPSCR, SH2A_FPUL,
		SH2A_FR0
	};

	sh2a_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, address_map_constructor internal_map, int banks);
	virtual ~sh2a_device();

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_stop() override ATTR_COLD;

	virtual void execute_run() override;
	virtual void execute_set_input(int inputnum, int state) override;
	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	virtual void sh2_exception_internal(const char *message, int irqline, int vector) override;

	u32 ppc() const { return m_ppc; }

private:
	class sh2a_frontend;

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
		bool operator==(const bank &) const = default;
	};

	int m_banks;
	std::unique_ptr<bank[]> m_bank;
	u16 m_ibcr, m_ibnr;
	u16 m_bn;

	struct near_state
	{
		u32 tbr;
		u32 fpscr, fpul;
		u32 fr[16];
		u32 test_irq, irq_taken;
		u32 maddr, mdata;
	};

	struct vstate
	{
		u32 r[16];
		u32 pc, pr, sr, gbr, vbr, mach, macl, delay;
		u32 tbr, fpscr, fpul, fr[16];
		u32 bn, sleep;
		s32 icount;
		u32 test_irq, ns_test_irq, ppc;
		bool slot;
		std::vector<bank> banks;
	};

	struct vaccess
	{
		u32 addr, data;
		int size;
		bool operator==(const vaccess &) const = default;
	};

	near_state *m_ns;

	u32 m_ppc;
	bool m_slot;

	std::unique_ptr<sh2a_frontend> m_drcfe_a;
	std::vector<std::unique_ptr<u8[]>> m_drc_records;
	bool m_stats;
	std::map<u16, u64> m_interp_counts;

	enum { V_OFF, V_INTERP, V_DRC };
	bool m_verify;
	attotime m_vfrom;
	int m_vmode;
	bool m_vpending;
	vstate m_vstart;
	u32 m_vcount;
	std::vector<vaccess> m_vreads_d, m_vwrites_i, m_vwrites_d;
	size_t m_vread_pos;
	std::unordered_map<u32, u8> m_voverlay;
	u64 m_vseqs, m_vfails;
	const opcode_desc *m_vhead, *m_vprev;

	virtual u8 read_byte(offs_t a) override;
	virtual u16 read_word(offs_t a) override;
	virtual u32 read_long(offs_t a) override;
	virtual void write_byte(offs_t a, u8 d) override;
	virtual void write_word(offs_t a, u16 d) override;
	virtual void write_long(offs_t a, u32 d) override;
	u32 vread(offs_t a, int size);
	void vwrite(offs_t a, u32 d, int size);

	vstate vcapture() const;
	void vrestore(const vstate &s);
	void vstep();
	void verify_check();

	virtual void init_drc_frontend() override;
	virtual const opcode_desc *get_desclist(offs_t pc) override;
	virtual void static_generate_entry_point() override;
	virtual void static_generate_memory_accessor(int size, int iswrite, const char *name, uml::code_handle *&handleptr) override;
	virtual void generate_update_cycles(drcuml_block &block, compiler_state &compiler, uml::parameter param, bool allow_exception) override;
	virtual bool generate_opcode(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint32_t ovrpc) override;
	virtual bool generate_group_0_RTE(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t opcode, int in_delay_slot, uint32_t ovrpc) override;
	virtual bool generate_group_4_LDCSR(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t opcode, int in_delay_slot, uint32_t ovrpc) override;
	virtual bool generate_group_4_LDCMSR(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t opcode, int in_delay_slot, uint32_t ovrpc) override;
	void generate_interp(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint32_t ovrpc, bool jump);
	void generate_native(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t ext);
	void generate_verify(drcuml_block &block, const opcode_desc *desc);
	void generate_branch(drcuml_block &block, compiler_state &compiler);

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

	bool fpu_double() const { return m_ns->fpscr & FPSCR_PR; }
	bool fpu_pair() const { return m_ns->fpscr & FPSCR_SZ; }
	float frf(int n) const;
	void set_frf(int n, float v);
	double drf(int n) const;
	void set_drf(int n, double v);
	u64 dr_bits(int n) const { return u64(m_ns->fr[n & 14]) << 32 | m_ns->fr[(n & 14) | 1]; }
	void set_dr_bits(int n, u64 v) { m_ns->fr[n & 14] = u32(v >> 32); m_ns->fr[(n & 14) | 1] = u32(v); }
	void fmov_load(int n, u32 a);
	void fmov_store(int m, u32 a);
	void lds_fpscr(u32 v);
	void fpu_arith(u16 op);
	void fpu_misc(u16 op);
};

#endif // MAME_CPU_SH_SH2A_H
