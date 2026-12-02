// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    NEC V850E1 CPU core

    32 general registers, 26-bit program counter, 16/32/48/64-bit
    instructions, little-endian.  The SoC (interrupt controller, internal
    memories, peripherals) is the derived device's.

***************************************************************************/

#include "emu.h"
#include "v850.h"
#include "v850dasm.h"

#define LOG_UNHANDLED (1U << 1)

#define VERBOSE (LOG_UNHANDLED)
#include "logmacro.h"


v850e1_device::v850e1_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock,
		int addrbits, u32 reset_pc, address_map_constructor internal_map, bool misaligned)
	: cpu_device(mconfig, type, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_LITTLE, 32, 32, 0, internal_map)
	, m_addrmask(addrbits >= 32 ? 0xffffffffU : (1U << addrbits) - 1)
	, m_reset_pc(reset_pc)
	, m_misaligned(misaligned)
{
}

device_memory_interface::space_config_vector v850e1_device::memory_space_config() const
{
	return space_config_vector {
		std::make_pair(AS_PROGRAM, &m_program_config)
	};
}

std::unique_ptr<util::disasm_interface> v850e1_device::create_disassembler()
{
	return std::make_unique<v850es_disassembler>();
}

void v850e1_device::device_start()
{
	space(AS_PROGRAM).cache(m_cache);
	space(AS_PROGRAM).specific(m_program);

	std::fill(std::begin(m_r), std::end(m_r), 0);
	m_pc = m_psw = 0;
	m_eipc = m_eipsw = m_fepc = m_fepsw = m_ecr = 0;
	m_ctpc = m_ctpsw = m_dbpc = m_dbpsw = m_ctbp = m_dir = 0;
	m_halted = false;
	m_int_active = false;
	m_int_code = 0;
	m_nmi_active = 0;

	state_add(V850_PC, "PC", m_pc).mask(0x03fffffe);
	state_add(STATE_GENPC, "GENPC", m_pc).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_pc).noshow();
	state_add(STATE_GENFLAGS, "GENFLAGS", m_psw).noshow().formatstr("%8s");
	static const char *const names[32] = {
		"r0", "r1", "r2", "sp", "gp", "tp", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "r13", "r14", "r15",
		"r16", "r17", "r18", "r19", "r20", "r21", "r22", "r23", "r24", "r25", "r26", "r27", "r28", "r29", "ep", "lp" };
	for (int i = 0; i < 32; i++)
		state_add(V850_R0 + i, names[i], m_r[i]);
	state_add(V850_EIPC, "EIPC", m_eipc);
	state_add(V850_EIPSW, "EIPSW", m_eipsw);
	state_add(V850_FEPC, "FEPC", m_fepc);
	state_add(V850_FEPSW, "FEPSW", m_fepsw);
	state_add(V850_ECR, "ECR", m_ecr);
	state_add(V850_PSW, "PSW", m_psw);
	state_add(V850_CTPC, "CTPC", m_ctpc);
	state_add(V850_CTPSW, "CTPSW", m_ctpsw);
	state_add(V850_DBPC, "DBPC", m_dbpc);
	state_add(V850_DBPSW, "DBPSW", m_dbpsw);
	state_add(V850_CTBP, "CTBP", m_ctbp);

	save_item(NAME(m_r));
	save_item(NAME(m_pc));
	save_item(NAME(m_psw));
	save_item(NAME(m_eipc));
	save_item(NAME(m_eipsw));
	save_item(NAME(m_fepc));
	save_item(NAME(m_fepsw));
	save_item(NAME(m_ecr));
	save_item(NAME(m_ctpc));
	save_item(NAME(m_ctpsw));
	save_item(NAME(m_dbpc));
	save_item(NAME(m_dbpsw));
	save_item(NAME(m_ctbp));
	save_item(NAME(m_dir));
	save_item(NAME(m_halted));
	save_item(NAME(m_int_active));
	save_item(NAME(m_int_code));
	save_item(NAME(m_nmi_active));

	set_icountptr(m_icount);
}

void v850e1_device::device_reset()
{
	m_pc = m_reset_pc;
	m_psw = PSW_ID;
	m_ecr = 0;
	m_halted = false;
}

void v850e1_device::set_maskable(bool active, u16 code)
{
	m_int_active = active;
	m_int_code = code;
	if (active)
		m_halted = false;
}

void v850e1_device::set_nmi(int n, bool active)
{
	if (active)
	{
		m_nmi_active |= 1 << n;
		m_halted = false;
	}
	else
		m_nmi_active &= ~(1 << n);
}

u16 v850e1_device::rd16(u32 address)
{
	if (!(address & 1) || !m_misaligned)
		return rd16_aligned(address);
	return rd8(address) | (rd8(address + 1) << 8);
}

u32 v850e1_device::rd32(u32 address)
{
	if (!(address & 3) || !m_misaligned)
		return rd32_aligned(address);
	if (!(address & 1))
		return rd16_aligned(address) | (u32(rd16_aligned(address + 2)) << 16);
	return rd8(address) | (u32(rd16_aligned(address + 1)) << 8) | (u32(rd8(address + 3)) << 24);
}

void v850e1_device::wr16(u32 address, u16 data)
{
	if (!(address & 1) || !m_misaligned)
		return wr16_aligned(address, data);
	wr8(address, data);
	wr8(address + 1, data >> 8);
}

void v850e1_device::wr32(u32 address, u32 data)
{
	if (!(address & 3) || !m_misaligned)
		return wr32_aligned(address, data);
	if (!(address & 1))
	{
		wr16_aligned(address, data);
		wr16_aligned(address + 2, data >> 16);
		return;
	}
	wr8(address, data);
	wr16_aligned(address + 1, data >> 8);
	wr8(address + 3, data >> 24);
}

void v850e1_device::set_zs(u32 result)
{
	m_psw &= ~(PSW_Z | PSW_S);
	if (!result)
		m_psw |= PSW_Z;
	if (BIT(result, 31))
		m_psw |= PSW_S;
}

u32 v850e1_device::add_flags(u32 a, u32 b)
{
	const u32 r = a + b;
	m_psw &= ~(PSW_CY | PSW_OV);
	if (r < a)
		m_psw |= PSW_CY;
	if (BIT(~(a ^ b) & (a ^ r), 31))
		m_psw |= PSW_OV;
	set_zs(r);
	return r;
}

u32 v850e1_device::sub_flags(u32 a, u32 b)
{
	const u32 r = a - b;
	m_psw &= ~(PSW_CY | PSW_OV);
	if (b > a)
		m_psw |= PSW_CY;
	if (BIT((a ^ b) & (a ^ r), 31))
		m_psw |= PSW_OV;
	set_zs(r);
	return r;
}

u32 v850e1_device::sat_add(u32 a, u32 b)
{
	u32 r = add_flags(a, b);
	if (m_psw & PSW_OV)
	{
		r = BIT(a, 31) ? 0x80000000U : 0x7fffffffU;
		m_psw |= PSW_SAT;
		set_zs(r);
	}
	return r;
}

u32 v850e1_device::sat_sub(u32 a, u32 b)
{
	u32 r = sub_flags(a, b);
	if (m_psw & PSW_OV)
	{
		r = BIT(a, 31) ? 0x80000000U : 0x7fffffffU;
		m_psw |= PSW_SAT;
		set_zs(r);
	}
	return r;
}

u32 v850e1_device::shift_right(u32 value, unsigned n, bool arith)
{
	n &= 31;
	m_psw &= ~(PSW_CY | PSW_OV);
	if (n)
	{
		if (BIT(value, n - 1))
			m_psw |= PSW_CY;
		value = arith ? u32(s32(value) >> n) : value >> n;
	}
	set_zs(value);
	return value;
}

u32 v850e1_device::shift_left(u32 value, unsigned n)
{
	n &= 31;
	m_psw &= ~(PSW_CY | PSW_OV);
	if (n)
	{
		if (BIT(value, 32 - n))
			m_psw |= PSW_CY;
		value <<= n;
	}
	set_zs(value);
	return value;
}

bool v850e1_device::condition(unsigned cccc) const
{
	const bool z = m_psw & PSW_Z, s = m_psw & PSW_S, ov = m_psw & PSW_OV, cy = m_psw & PSW_CY;
	bool r;
	switch (cccc & 7)
	{
	case 0: r = ov; break;
	case 1: r = cy; break;
	case 2: r = z; break;
	case 3: r = cy || z; break;
	case 4: r = s; break;
	case 5: r = true; break;
	case 6: r = s != ov; break;
	default: r = (s != ov) || z; break;
	}
	if (cccc == 0xd)
		return m_psw & PSW_SAT;
	return BIT(cccc, 3) ? !r : r;
}

u32 v850e1_device::sysreg_r(unsigned id) const
{
	switch (id)
	{
	case 0: return m_eipc;
	case 1: return m_eipsw;
	case 2: return m_fepc;
	case 3: return m_fepsw;
	case 4: return m_ecr;
	case 5: return m_psw;
	case 16: return m_ctpc;
	case 17: return m_ctpsw;
	case 18: return m_dbpc;
	case 19: return m_dbpsw;
	case 20: return m_ctbp;
	case 21: return m_dir;
	default: return 0;
	}
}

void v850e1_device::sysreg_w(unsigned id, u32 value)
{
	switch (id)
	{
	case 0: m_eipc = value & 0x03ffffff; break;
	case 1: m_eipsw = value & 0xff; break;
	case 2: m_fepc = value & 0x03ffffff; break;
	case 3: m_fepsw = value & 0xff; break;
	case 5: m_psw = value & 0xff; break;
	case 16: m_ctpc = value & 0x03ffffff; break;
	case 17: m_ctpsw = value & 0xff; break;
	case 18: m_dbpc = value & 0x03ffffff; break;
	case 19: m_dbpsw = value & 0xff; break;
	case 20: m_ctbp = value & 0x03fffffe; break;
	default:
		LOGMASKED(LOG_UNHANDLED, "%08x: ldsr to system register %u = %08x\n", m_pc, id, value);
		break;
	}
}

void v850e1_device::bit_op(unsigned op, unsigned bit, u32 address)
{
	const u8 data = rd8(address);
	m_icount -= 2;
	m_psw &= ~PSW_Z;
	if (!BIT(data, bit))
		m_psw |= PSW_Z;
	switch (op)
	{
	case 0: wr8(address, data | (1 << bit)); break;
	case 1: wr8(address, data ^ (1 << bit)); break;
	case 2: wr8(address, data & ~(1 << bit)); break;
	default: break;
	}
}

void v850e1_device::exception(u16 code, u32 handler, u32 return_pc, bool nmi)
{
	if (nmi)
	{
		m_fepc = return_pc;
		m_fepsw = m_psw;
		m_ecr = (m_ecr & 0xffff) | (u32(code) << 16);
		m_psw = (m_psw | PSW_NP | PSW_ID) & ~PSW_EP;
	}
	else
	{
		m_eipc = return_pc;
		m_eipsw = m_psw;
		m_ecr = (m_ecr & 0xffff0000) | code;
		m_psw |= PSW_EP | PSW_ID;
	}
	m_pc = handler;
}

void v850e1_device::illegal(u32 return_pc)
{
	LOGMASKED(LOG_UNHANDLED, "%08x: illegal instruction %04x\n", m_pc, fetch16(m_pc));
	debug_trap(return_pc);
}

void v850e1_device::debug_trap(u32 return_pc)
{
	m_dbpc = return_pc;
	m_dbpsw = m_psw;
	m_psw |= PSW_NP | PSW_EP | PSW_ID;
	m_pc = 0x60;
	m_icount -= 2;
}

void v850e1_device::check_interrupts()
{
	if (m_nmi_active && !(m_psw & PSW_NP))
	{
		const int n = m_nmi_active & 1 ? 0 : m_nmi_active & 2 ? 1 : 2;
		m_nmi_active &= ~(1 << n);
		exception(0x10 * (n + 1), 0x10 * (n + 1), m_pc, true);
		m_halted = false;
		return;
	}
	if (m_int_active && !(m_psw & (PSW_NP | PSW_ID)))
	{
		const u16 code = m_int_code;
		m_eipc = m_pc;
		m_eipsw = m_psw;
		m_ecr = (m_ecr & 0xffff0000) | code;
		m_psw = (m_psw | PSW_ID) & ~PSW_EP;
		m_pc = code;
		m_halted = false;
		maskable_acknowledged(code);
	}
}

void v850e1_device::execute_run()
{
	while (m_icount > 0)
	{
		check_interrupts();
		if (m_halted)
		{
			debugger_wait_hook();
			m_icount = 0;
			break;
		}
		debugger_instruction_hook(m_pc);
		execute_one();
		m_pc &= 0x03fffffe;
		m_icount--;
	}
}

void v850e1_device::execute_one()
{
	const u32 pc = m_pc;
	const u16 op = fetch16(pc);
	const unsigned reg1 = op & 31, reg2 = op >> 11;
	const u32 r1 = m_r[reg1], r2 = m_r[reg2];

	switch ((op >> 5) & 0x3f)
	{
	case 0x00: // MOV reg1, reg2 / NOP
		set_reg(reg2, r1);
		m_pc = pc + 2;
		break;

	case 0x01: // NOT
		set_reg(reg2, ~r1);
		m_psw &= ~PSW_OV;
		set_zs(~r1);
		m_pc = pc + 2;
		break;

	case 0x02:
		if (!reg2 && reg1)
		{
			// SWITCH reg1
			const u32 base = pc + 2;
			const s16 entry = rd16_aligned(base + (r1 << 1));
			m_pc = base + (s32(entry) << 1);
			m_icount -= 4;
		}
		else if (op == 0xf840)
			debug_trap(pc + 2); // DBTRAP
		else if (!reg2 || !reg1)
			illegal(pc + 2);
		else
		{
			// DIVH reg1, reg2
			const s32 a = r2;
			const s32 b = s16(r1);
			m_psw &= ~(PSW_OV | PSW_S | PSW_Z);
			if (!b || (a == s32(0x80000000) && b == -1))
			{
				m_psw |= PSW_OV;
				if (b)
				{
					set_reg(reg2, 0x80000000U);
					set_zs(0x80000000U);
				}
			}
			else
			{
				const u32 q = a / b;
				set_reg(reg2, q);
				set_zs(q);
			}
			m_icount -= 34;
			m_pc = pc + 2;
		}
		break;

	case 0x03:
		if (!reg2)
		{
			m_pc = r1; // JMP [reg1]
			m_icount -= 2;
		}
		else if (!BIT(op, 4))
		{
			set_reg(reg2, rd8(m_r[30] + (op & 0xf))); // SLD.BU
			m_pc = pc + 2;
		}
		else
		{
			set_reg(reg2, rd16(m_r[30] + ((op & 0xf) << 1))); // SLD.HU
			m_pc = pc + 2;
		}
		break;

	case 0x04:
		if (!reg2)
			set_reg(reg1, r1 & 0xff); // ZXB
		else
			set_reg(reg2, sat_sub(r1, r2)); // SATSUBR
		m_pc = pc + 2;
		break;

	case 0x05:
		if (!reg2)
			set_reg(reg1, s32(s8(r1))); // SXB
		else
			set_reg(reg2, sat_sub(r2, r1)); // SATSUB
		m_pc = pc + 2;
		break;

	case 0x06:
		if (!reg2)
			set_reg(reg1, r1 & 0xffff); // ZXH
		else
			set_reg(reg2, sat_add(r2, r1)); // SATADD
		m_pc = pc + 2;
		break;

	case 0x07:
		if (!reg2)
			set_reg(reg1, s32(s16(r1))); // SXH
		else
			set_reg(reg2, s32(s16(r2)) * s32(s16(r1))); // MULH
		m_pc = pc + 2;
		break;

	case 0x08: // OR
	{
		const u32 r = r2 | r1;
		set_reg(reg2, r);
		m_psw &= ~PSW_OV;
		set_zs(r);
		m_pc = pc + 2;
		break;
	}

	case 0x09: // XOR
	{
		const u32 r = r2 ^ r1;
		set_reg(reg2, r);
		m_psw &= ~PSW_OV;
		set_zs(r);
		m_pc = pc + 2;
		break;
	}

	case 0x0a: // AND
	{
		const u32 r = r2 & r1;
		set_reg(reg2, r);
		m_psw &= ~PSW_OV;
		set_zs(r);
		m_pc = pc + 2;
		break;
	}

	case 0x0b: // TST
		m_psw &= ~PSW_OV;
		set_zs(r2 & r1);
		m_pc = pc + 2;
		break;

	case 0x0c: // SUBR
		set_reg(reg2, sub_flags(r1, r2));
		m_pc = pc + 2;
		break;

	case 0x0d: // SUB
		set_reg(reg2, sub_flags(r2, r1));
		m_pc = pc + 2;
		break;

	case 0x0e: // ADD
		set_reg(reg2, add_flags(r2, r1));
		m_pc = pc + 2;
		break;

	case 0x0f: // CMP
		sub_flags(r2, r1);
		m_pc = pc + 2;
		break;

	case 0x10:
	case 0x11:
		if (!reg2)
		{
			// CALLT imm6
			m_ctpc = pc + 2;
			m_ctpsw = m_psw;
			const u16 entry = rd16_aligned(m_ctbp + ((op & 0x3f) << 1));
			m_pc = m_ctbp + entry;
			m_icount -= 3;
		}
		else
		{
			const u32 imm = util::sext(reg1, 5);
			if (BIT(op, 5))
				set_reg(reg2, sat_add(r2, imm)); // SATADD imm5
			else
				set_reg(reg2, imm); // MOV imm5
			m_pc = pc + 2;
		}
		break;

	case 0x12: // ADD imm5
		set_reg(reg2, add_flags(r2, util::sext(reg1, 5)));
		m_pc = pc + 2;
		break;

	case 0x13: // CMP imm5
		sub_flags(r2, util::sext(reg1, 5));
		m_pc = pc + 2;
		break;

	case 0x14: // SHR imm5
		set_reg(reg2, shift_right(r2, reg1, false));
		m_pc = pc + 2;
		break;

	case 0x15: // SAR imm5
		set_reg(reg2, shift_right(r2, reg1, true));
		m_pc = pc + 2;
		break;

	case 0x16: // SHL imm5
		set_reg(reg2, shift_left(r2, reg1));
		m_pc = pc + 2;
		break;

	case 0x17: // MULH imm5
		if (!reg2)
			illegal(pc + 2);
		else
		{
			set_reg(reg2, s32(s16(r2)) * s32(util::sext(reg1, 5)));
			m_pc = pc + 2;
		}
		break;

	case 0x18: case 0x19: case 0x1a: case 0x1b: // SLD.B
		set_reg(reg2, s32(s8(rd8(m_r[30] + (op & 0x7f)))));
		m_pc = pc + 2;
		break;

	case 0x1c: case 0x1d: case 0x1e: case 0x1f: // SST.B
		wr8(m_r[30] + (op & 0x7f), r2);
		m_pc = pc + 2;
		break;

	case 0x20: case 0x21: case 0x22: case 0x23: // SLD.H
		set_reg(reg2, s32(s16(rd16(m_r[30] + ((op & 0x7f) << 1)))));
		m_pc = pc + 2;
		break;

	case 0x24: case 0x25: case 0x26: case 0x27: // SST.H
		wr16(m_r[30] + ((op & 0x7f) << 1), r2);
		m_pc = pc + 2;
		break;

	case 0x28: case 0x29: case 0x2a: case 0x2b:
		if (BIT(op, 0))
			wr32(m_r[30] + ((op & 0x7e) << 1), r2); // SST.W
		else
			set_reg(reg2, rd32(m_r[30] + ((op & 0x7e) << 1))); // SLD.W
		m_pc = pc + 2;
		break;

	case 0x2c: case 0x2d: case 0x2e: case 0x2f: // Bcond disp9
		if (condition(op & 15))
		{
			const u32 disp = util::sext(((op >> 11) << 4) | (((op >> 4) & 7) << 1), 9);
			m_pc = pc + disp;
			m_icount -= 1;
		}
		else
			m_pc = pc + 2;
		break;

	default:
		execute_ext(op, fetch16(pc + 2));
		break;
	}
}

void v850e1_device::execute_ext(u16 op, u16 op2)
{
	const u32 pc = m_pc;
	const unsigned reg1 = op & 31, reg2 = op >> 11, reg3 = op2 >> 11;
	const u32 r1 = m_r[reg1], r2 = m_r[reg2];
	const u32 simm = s32(s16(op2));

	switch ((op >> 5) & 0x3f)
	{
	case 0x30: // ADDI
		set_reg(reg2, add_flags(r1, simm));
		m_pc = pc + 4;
		break;

	case 0x31:
		if (!reg2)
		{
			set_reg(reg1, op2 | (u32(fetch16(pc + 4)) << 16)); // MOV imm32, reg1
			m_pc = pc + 6;
			m_icount -= 1;
		}
		else
		{
			set_reg(reg2, r1 + simm); // MOVEA
			m_pc = pc + 4;
		}
		break;

	case 0x32:
	case 0x33:
		if (!reg2)
		{
			// DISPOSE imm5, list12 [, reg1]
			const u32 list = (u32(op2 & 0xffe0) << 16) | (op & 1);
			static const u8 regs[12] = { 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, 20 };
			static const u8 bits[12] = { 21, 0, 22, 23, 28, 29, 30, 31, 24, 25, 26, 27 };
			u32 sp = m_r[3] + (((op >> 1) & 0x1f) << 2);
			int n = 0;
			for (int i = 0; i < 12; i++)
				if (BIT(list, bits[i]))
				{
					m_r[regs[i]] = rd32_aligned(sp);
					sp += 4;
					n++;
				}
			m_r[3] = sp;
			const unsigned target = op2 & 0x1f;
			m_pc = target ? m_r[target] : pc + 4;
			m_icount -= std::max(n, 1) + (target ? 2 : 0);
		}
		else if (BIT(op, 5))
		{
			set_reg(reg2, sat_sub(r1, simm)); // SATSUBI
			m_pc = pc + 4;
		}
		else
		{
			set_reg(reg2, r1 + (u32(op2) << 16)); // MOVHI
			m_pc = pc + 4;
		}
		break;

	case 0x34: // ORI
	{
		const u32 r = r1 | op2;
		set_reg(reg2, r);
		m_psw &= ~PSW_OV;
		set_zs(r);
		m_pc = pc + 4;
		break;
	}

	case 0x35: // XORI
	{
		const u32 r = r1 ^ op2;
		set_reg(reg2, r);
		m_psw &= ~PSW_OV;
		set_zs(r);
		m_pc = pc + 4;
		break;
	}

	case 0x36: // ANDI
	{
		const u32 r = r1 & op2;
		set_reg(reg2, r);
		m_psw &= ~PSW_OV;
		set_zs(r);
		m_pc = pc + 4;
		break;
	}

	case 0x37: // MULHI
		if (!reg2)
			illegal(pc + 4);
		else
		{
			set_reg(reg2, s32(s16(r1)) * s32(s16(op2)));
			m_pc = pc + 4;
		}
		break;

	case 0x38: // LD.B
		set_reg(reg2, s32(s8(rd8(r1 + simm))));
		m_pc = pc + 4;
		break;

	case 0x39: // LD.H / LD.W
		if (BIT(op2, 0))
			set_reg(reg2, rd32(r1 + (simm & ~1U)));
		else
			set_reg(reg2, s32(s16(rd16(r1 + simm))));
		m_pc = pc + 4;
		break;

	case 0x3a: // ST.B
		wr8(r1 + simm, r2);
		m_pc = pc + 4;
		break;

	case 0x3b: // ST.H / ST.W
		if (BIT(op2, 0))
			wr32(r1 + (simm & ~1U), r2);
		else
			wr16(r1 + simm, r2);
		m_pc = pc + 4;
		break;

	case 0x3c:
	case 0x3d:
		if (!BIT(op2, 0))
		{
			// JR / JARL disp22
			const u32 disp = util::sext((u32(op & 0x3f) << 16) | op2, 22);
			set_reg(reg2, pc + 4);
			m_pc = pc + disp;
			m_icount -= 1;
		}
		else if (reg2)
		{
			// LD.BU disp16 [reg1], reg2
			const u32 disp = s32(s16((op2 & ~1) | BIT(op, 5)));
			set_reg(reg2, rd8(r1 + disp));
			m_pc = pc + 4;
		}
		else
		{
			// PREPARE list12, imm5 [, sp/imm]
			const u32 list = (u32(op2 & 0xffe0) << 16) | (op & 1);
			static const u8 regs[12] = { 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31 };
			static const u8 bits[12] = { 27, 26, 25, 24, 31, 30, 29, 28, 23, 22, 0, 21 };
			if ((op2 & 7) != 3 && (op2 & 7) != 1)
			{
				illegal(pc + 4);
				break;
			}
			u32 sp = m_r[3];
			int n = 0;
			for (int i = 0; i < 12; i++)
				if (BIT(list, bits[i]))
				{
					sp -= 4;
					wr32_aligned(sp, m_r[regs[i]]);
					n++;
				}
			sp -= ((op >> 1) & 0x1f) << 2;
			m_r[3] = sp;
			m_icount -= std::max(n, 1);
			u32 next = pc + 4;
			if ((op2 & 7) == 3)
			{
				switch ((op2 >> 3) & 3)
				{
				case 0: m_r[30] = sp; break;
				case 1: m_r[30] = s32(s16(fetch16(pc + 4))); next += 2; break;
				case 2: m_r[30] = u32(fetch16(pc + 4)) << 16; next += 2; break;
				default: m_r[30] = fetch16(pc + 4) | (u32(fetch16(pc + 6)) << 16); next += 4; m_icount--; break;
				}
				m_icount--;
			}
			m_pc = next;
		}
		break;

	case 0x3e: // SET1 / NOT1 / CLR1 / TST1 bit#3, disp16 [reg1]
		bit_op(op >> 14, (op >> 11) & 7, r1 + simm);
		m_pc = pc + 4;
		break;

	case 0x3f:
		if (BIT(op2, 0))
		{
			if (reg2)
			{
				set_reg(reg2, rd16(r1 + (simm & ~1U))); // LD.HU
				m_pc = pc + 4;
			}
			else
				illegal(pc + 4);
			break;
		}
		switch ((op2 >> 5) & 0x3f)
		{
		case 0x00: // SETF cccc, reg2
			set_reg(reg2, condition(op & 15) ? 1 : 0);
			m_pc = pc + 4;
			break;

		case 0x01: // LDSR reg (reg1 field), regID (reg2 field)
			sysreg_w(reg2, r1);
			m_pc = pc + 4;
			break;

		case 0x02: // STSR regID (reg1 field), reg2
			set_reg(reg2, sysreg_r(reg1));
			m_pc = pc + 4;
			break;

		case 0x04: // SHR reg1, reg2
			set_reg(reg2, shift_right(r2, r1, false));
			m_pc = pc + 4;
			break;

		case 0x05: // SAR reg1, reg2
			set_reg(reg2, shift_right(r2, r1, true));
			m_pc = pc + 4;
			break;

		case 0x06: // SHL reg1, reg2
			set_reg(reg2, shift_left(r2, r1));
			m_pc = pc + 4;
			break;

		case 0x07: // SET1 / NOT1 / CLR1 / TST1 reg2, [reg1]
			bit_op((op2 >> 1) & 3, r2 & 7, r1);
			m_pc = pc + 4;
			break;

		case 0x08: // TRAP vector
			if (reg2)
			{
				illegal(pc + 4);
				break;
			}
			m_eipc = pc + 4;
			m_eipsw = m_psw;
			m_ecr = (m_ecr & 0xffff0000) | (0x40 + reg1);
			m_psw |= PSW_EP | PSW_ID;
			m_pc = reg1 < 0x10 ? 0x40 : 0x50;
			m_icount -= 2;
			break;

		case 0x09: // HALT
			m_halted = true;
			m_pc = pc + 4;
			break;

		case 0x0a:
			if (op2 == 0x0140)
			{
				// RETI
				const bool maskable = !(m_psw & (PSW_EP | PSW_NP));
				if ((m_psw & PSW_EP) || !(m_psw & PSW_NP))
				{
					m_pc = m_eipc;
					m_psw = m_eipsw;
				}
				else
				{
					m_pc = m_fepc;
					m_psw = m_fepsw;
				}
				m_icount -= 2;
				if (maskable)
					returned_from_interrupt();
			}
			else if (op2 == 0x0144)
			{
				// CTRET
				m_pc = m_ctpc;
				m_psw = m_ctpsw;
				m_icount -= 2;
			}
			else if (op2 == 0x0146)
			{
				// DBRET
				m_pc = m_dbpc;
				m_psw = m_dbpsw;
				m_icount -= 2;
			}
			else
				illegal(pc + 4);
			break;

		case 0x0b: // DI / EI
			if (BIT(op, 15))
				m_psw &= ~PSW_ID;
			else
				m_psw |= PSW_ID;
			m_pc = pc + 4;
			break;

		case 0x10: // SASF cccc, reg2
			set_reg(reg2, (r2 << 1) | (condition(op & 15) ? 1 : 0));
			m_pc = pc + 4;
			break;

		case 0x11: // MUL / MULU reg1, reg2, reg3
		case 0x12: case 0x13: // MUL / MULU imm9, reg2, reg3
		{
			const bool is_unsigned = BIT(op2, 1);
			u64 product;
			if (((op2 >> 5) & 0x3f) == 0x11)
				product = is_unsigned ? u64(r2) * r1 : u64(s64(s32(r2)) * s32(r1));
			else
			{
				const u32 imm9 = reg1 | (((op2 >> 2) & 0xf) << 5);
				product = is_unsigned ? u64(r2) * imm9 : u64(s64(s32(r2)) * s32(util::sext(imm9, 9)));
			}
			set_reg(reg2, u32(product));
			set_reg(reg3, u32(product >> 32));
			m_pc = pc + 4;
			break;
		}

		case 0x14: // DIVH / DIVHU reg1, reg2, reg3
		case 0x16: // DIV / DIVU reg1, reg2, reg3
		{
			const bool word = ((op2 >> 5) & 0x3f) == 0x16;
			const bool is_unsigned = BIT(op2, 1);
			m_psw &= ~(PSW_OV | PSW_S | PSW_Z);
			m_icount -= is_unsigned ? 33 : 34;
			u32 q, r;
			if (is_unsigned)
			{
				const u32 b = word ? r1 : (r1 & 0xffff);
				if (!b)
				{
					m_psw |= PSW_OV;
					m_pc = pc + 4;
					break;
				}
				q = r2 / b;
				r = r2 % b;
			}
			else
			{
				const s32 a = r2;
				const s32 b = word ? s32(r1) : s32(s16(r1));
				if (!b)
				{
					m_psw |= PSW_OV;
					m_pc = pc + 4;
					break;
				}
				if (a == s32(0x80000000) && b == -1)
				{
					m_psw |= PSW_OV;
					q = 0x80000000U;
					r = 0;
				}
				else
				{
					q = a / b;
					r = a % b;
				}
			}
			set_reg(reg2, q);
			set_reg(reg3, r);
			set_zs(q);
			m_pc = pc + 4;
			break;
		}

		case 0x18: // CMOV cccc, imm5, reg2, reg3
			set_reg(reg3, condition((op2 >> 1) & 15) ? util::sext(reg1, 5) : r2);
			m_pc = pc + 4;
			break;

		case 0x19: // CMOV cccc, reg1, reg2, reg3
			set_reg(reg3, condition((op2 >> 1) & 15) ? r1 : r2);
			m_pc = pc + 4;
			break;

		case 0x1a:
		{
			u32 r;
			switch ((op2 >> 1) & 3)
			{
			case 0: // BSW
				r = swapendian_int32(r2);
				m_psw &= ~(PSW_CY | PSW_OV | PSW_S | PSW_Z);
				if (!(r & 0xff) || !(r & 0xff00) || !(r & 0xff0000) || !(r & 0xff000000))
					m_psw |= PSW_CY;
				if (!r)
					m_psw |= PSW_Z;
				break;
			case 1: // BSH
				r = ((r2 & 0x00ff00ff) << 8) | ((r2 >> 8) & 0x00ff00ff);
				m_psw &= ~(PSW_CY | PSW_OV | PSW_S | PSW_Z);
				if (!(r & 0xff) || !(r & 0xff00))
					m_psw |= PSW_CY;
				if (!(r & 0xffff))
					m_psw |= PSW_Z;
				break;
			case 2: // HSW
				r = (r2 << 16) | (r2 >> 16);
				m_psw &= ~(PSW_CY | PSW_OV | PSW_S | PSW_Z);
				if (!(r & 0xffff) || !(r & 0xffff0000))
					m_psw |= PSW_CY;
				if (!r)
					m_psw |= PSW_Z;
				break;
			default:
				illegal(pc + 4);
				return;
			}
			if (BIT(r, 31))
				m_psw |= PSW_S;
			set_reg(reg3, r);
			m_pc = pc + 4;
			break;
		}

		default:
			illegal(pc + 4);
			break;
		}
		break;

	default:
		illegal(pc + 4);
		break;
	}
}
