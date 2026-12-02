// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    NEC V850E1 CPU core

***************************************************************************/

#ifndef MAME_CPU_V850_V850_H
#define MAME_CPU_V850_V850_H

#pragma once

class v850e1_device : public cpu_device
{
public:
	enum
	{
		V850_PC = 1,
		V850_R0, V850_R1, V850_R2, V850_SP, V850_GP, V850_TP, V850_R6, V850_R7,
		V850_R8, V850_R9, V850_R10, V850_R11, V850_R12, V850_R13, V850_R14, V850_R15,
		V850_R16, V850_R17, V850_R18, V850_R19, V850_R20, V850_R21, V850_R22, V850_R23,
		V850_R24, V850_R25, V850_R26, V850_R27, V850_R28, V850_R29, V850_EP, V850_LP,
		V850_EIPC, V850_EIPSW, V850_FEPC, V850_FEPSW, V850_ECR, V850_PSW,
		V850_CTPC, V850_CTPSW, V850_DBPC, V850_DBPSW, V850_CTBP
	};

	enum : u32
	{
		PSW_Z = 1 << 0,
		PSW_S = 1 << 1,
		PSW_OV = 1 << 2,
		PSW_CY = 1 << 3,
		PSW_SAT = 1 << 4,
		PSW_ID = 1 << 5,
		PSW_EP = 1 << 6,
		PSW_NP = 1 << 7
	};

protected:
	v850e1_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock,
			int addrbits, u32 reset_pc, address_map_constructor internal_map, bool misaligned);

	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_execute_interface implementation
	virtual u32 execute_min_cycles() const noexcept override { return 1; }
	virtual u32 execute_max_cycles() const noexcept override { return 40; }
	virtual void execute_run() override;

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override ATTR_COLD;

	// device_disasm_interface implementation
	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	// the interrupt controller's request: a maskable interrupt with its exception code, or none
	void set_maskable(bool active, u16 code);
	// a non-maskable request on NMI input n (0-2)
	void set_nmi(int n, bool active);
	// called when a maskable interrupt is taken, so the controller can track what is in service
	virtual void maskable_acknowledged(u16 code) { }
	// called by RETI from a maskable interrupt, so the controller can release the level in service
	virtual void returned_from_interrupt() { }

	address_space_config m_program_config;
	memory_access<32, 2, 0, ENDIANNESS_LITTLE>::cache m_cache;
	memory_access<32, 2, 0, ENDIANNESS_LITTLE>::specific m_program;

	u32 m_r[32];
	u32 m_pc;
	u32 m_psw;
	u32 m_eipc, m_eipsw, m_fepc, m_fepsw, m_ecr;
	u32 m_ctpc, m_ctpsw, m_dbpc, m_dbpsw, m_ctbp, m_dir;
	int m_icount;
	bool m_halted;

private:
	u32 m_addrmask;
	u32 m_reset_pc;
	bool m_misaligned;
	bool m_int_active;
	u16 m_int_code;
	u8 m_nmi_active;

	u16 fetch16(u32 address) { return m_cache.read_word(address & m_addrmask & ~1); }
	u8 rd8(u32 address) { return m_program.read_byte(address & m_addrmask); }
	u16 rd16_aligned(u32 address) { return m_program.read_word(address & m_addrmask & ~1); }
	u32 rd32_aligned(u32 address) { return m_program.read_dword(address & m_addrmask & ~3); }
	void wr8(u32 address, u8 data) { m_program.write_byte(address & m_addrmask, data); }
	void wr16_aligned(u32 address, u16 data) { m_program.write_word(address & m_addrmask & ~1, data); }
	void wr32_aligned(u32 address, u32 data) { m_program.write_dword(address & m_addrmask & ~3, data); }
	u16 rd16(u32 address);
	u32 rd32(u32 address);
	void wr16(u32 address, u16 data);
	void wr32(u32 address, u32 data);

	void set_reg(int n, u32 value) { if (n) m_r[n] = value; }
	void set_zs(u32 result);
	u32 add_flags(u32 a, u32 b);
	u32 sub_flags(u32 a, u32 b);
	u32 sat_add(u32 a, u32 b);
	u32 sat_sub(u32 a, u32 b);
	u32 shift_right(u32 value, unsigned n, bool arith);
	u32 shift_left(u32 value, unsigned n);
	bool condition(unsigned cccc) const;
	u32 sysreg_r(unsigned id) const;
	void sysreg_w(unsigned id, u32 value);
	void bit_op(unsigned op, unsigned bit, u32 address);
	void exception(u16 code, u32 handler, u32 return_pc, bool nmi);
	void check_interrupts();
	void illegal(u32 return_pc);
	void debug_trap(u32 return_pc);
	void execute_one();
	void execute_ext(u16 op, u16 op2);
};

#endif // MAME_CPU_V850_V850_H
