// license:BSD-3-Clause
// copyright-holders:superctr

#include "emu.h"
#include "sh2a_dasm.h"

namespace {

constexpr int rn(u16 op) { return (op >> 8) & 15; }
constexpr int rm(u16 op) { return (op >> 4) & 15; }

constexpr u32 sext20(u32 v) { return (v & 0x80000) ? (v | 0xfff00000) : v; }

}

sh2a_disassembler::sh2a_disassembler() : m_sh2(false)
{
}

u32 sh2a_disassembler::opcode_alignment() const
{
	return 2;
}

offs_t sh2a_disassembler::disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params)
{
	const u16 op = opcodes.r16(pc);
	offs_t r = 0;

	switch (op >> 12)
	{
	case 0x0: r = op0000(stream, pc, op, opcodes.r16(pc + 2)); break;
	case 0x3: r = op0011(stream, pc, op, opcodes.r16(pc + 2)); break;
	case 0x4: r = op0100(stream, pc, op); break;
	case 0x8: r = op1000(stream, pc, op); break;
	case 0xf: r = op1111(stream, pc, op); break;
	}

	if (r)
		return r | SUPPORTED;
	return m_sh2.dasm_one(stream, pc, op);
}

offs_t sh2a_disassembler::op0000(std::ostream &stream, offs_t pc, u16 op, u16 ext)
{
	switch (op & 0xf)
	{
	case 0x0:
	case 0x1:
	{
		const s32 v = s32(sext20(((op >> 4) & 0xf) << 16 | ext) << ((op & 1) ? 8 : 0));
		util::stream_format(stream, "%-8s#%s$%X,R%d", (op & 1) ? "MOVI20S" : "MOVI20", v < 0 ? "-" : "", v < 0 ? -u32(v) : u32(v), rn(op));
		return 4;
	}
	}

	switch (op & 0xff)
	{
	case 0x39: util::stream_format(stream, "MOVRT   R%d", rn(op)); return 2;
	case 0x4a: util::stream_format(stream, "STC     TBR,R%d", rn(op)); return 2;
	case 0x5a: util::stream_format(stream, "STS     FPUL,R%d", rn(op)); return 2;
	case 0x6a: util::stream_format(stream, "STS     FPSCR,R%d", rn(op)); return 2;
	case 0x83: util::stream_format(stream, "PREF    @R%d", rn(op)); return 2;
	}

	switch (op)
	{
	case 0x0068: stream << "NOTT"; return 2;
	case 0x005b: stream << "RESBANK"; return 2;
	case 0x006b: stream << "RTS/N"; return 2 | STEP_OUT;
	}

	if ((op & 0xff) == 0x7b)
	{
		util::stream_format(stream, "RTV/N   R%d", rn(op));
		return 2 | STEP_OUT;
	}
	return 0;
}

offs_t sh2a_disassembler::op0011(std::ostream &stream, offs_t pc, u16 op, u16 ext)
{
	const u32 d = ext & 0xfff;
	const int n = rn(op), m = rm(op);

	if ((op & 0xf) == 0x1)
	{
		switch (ext >> 12)
		{
		case 0x0: util::stream_format(stream, "MOV.B   R%d,@($%X,R%d)", m, d, n); return 4;
		case 0x1: util::stream_format(stream, "MOV.W   R%d,@($%X,R%d)", m, d * 2, n); return 4;
		case 0x2: util::stream_format(stream, "MOV.L   R%d,@($%X,R%d)", m, d * 4, n); return 4;
		case 0x3: util::stream_format(stream, "FMOV.S  FR%d,@($%X,R%d)", m, d * 4, n); return 4;
		case 0x4: util::stream_format(stream, "MOV.B   @($%X,R%d),R%d", d, m, n); return 4;
		case 0x5: util::stream_format(stream, "MOV.W   @($%X,R%d),R%d", d * 2, m, n); return 4;
		case 0x6: util::stream_format(stream, "MOV.L   @($%X,R%d),R%d", d * 4, m, n); return 4;
		case 0x7: util::stream_format(stream, "FMOV.S  @($%X,R%d),FR%d", d * 4, m, n); return 4;
		case 0x8: util::stream_format(stream, "MOVU.B  @($%X,R%d),R%d", d, m, n); return 4;
		case 0x9: util::stream_format(stream, "MOVU.W  @($%X,R%d),R%d", d * 2, m, n); return 4;
		}
		return 0;
	}

	if ((op & 0x8f) == 0x09)
	{
		static const char *const names[16] = {
			"BCLR.B", "BSET.B", "BST.B", "BLD.B", "BAND.B", "BOR.B", "BXOR.B", nullptr,
			nullptr, nullptr, nullptr, "BLDNOT.B", "BANDNOT.B", "BORNOT.B", nullptr, nullptr };
		const char *name = names[ext >> 12];
		if (!name)
			return 0;
		util::stream_format(stream, "%-*s#%d,@($%X,R%d)", std::max<int>(8, strlen(name) + 1), name, (op >> 4) & 7, d, n);
		return 4;
	}
	return 0;
}

offs_t sh2a_disassembler::op0100(std::ostream &stream, offs_t pc, u16 op)
{
	const int n = rn(op), m = rm(op);

	switch (op & 0xf)
	{
	case 0xc: util::stream_format(stream, "SHAD    R%d,R%d", m, n); return 2;
	case 0xd: util::stream_format(stream, "SHLD    R%d,R%d", m, n); return 2;
	}

	switch (op & 0xff)
	{
	case 0x4a: util::stream_format(stream, "LDC     R%d,TBR", n); return 2;
	case 0x4b: util::stream_format(stream, "JSR/N   @R%d", n); return 2 | STEP_OVER;
	case 0x52: util::stream_format(stream, "STS.L   FPUL,@-R%d", n); return 2;
	case 0x56: util::stream_format(stream, "LDS.L   @R%d+,FPUL", n); return 2;
	case 0x5a: util::stream_format(stream, "LDS     R%d,FPUL", n); return 2;
	case 0x62: util::stream_format(stream, "STS.L   FPSCR,@-R%d", n); return 2;
	case 0x66: util::stream_format(stream, "LDS.L   @R%d+,FPSCR", n); return 2;
	case 0x6a: util::stream_format(stream, "LDS     R%d,FPSCR", n); return 2;
	case 0x80: util::stream_format(stream, "MULR    R0,R%d", n); return 2;
	case 0x81: util::stream_format(stream, "CLIPU.B R%d", n); return 2;
	case 0x84: util::stream_format(stream, "DIVU    R0,R%d", n); return 2;
	case 0x85: util::stream_format(stream, "CLIPU.W R%d", n); return 2;
	case 0x8b: util::stream_format(stream, "MOV.B   R0,@R%d+", n); return 2;
	case 0x91: util::stream_format(stream, "CLIPS.B R%d", n); return 2;
	case 0x94: util::stream_format(stream, "DIVS    R0,R%d", n); return 2;
	case 0x95: util::stream_format(stream, "CLIPS.W R%d", n); return 2;
	case 0x9b: util::stream_format(stream, "MOV.W   R0,@R%d+", n); return 2;
	case 0xab: util::stream_format(stream, "MOV.L   R0,@R%d+", n); return 2;
	case 0xcb: util::stream_format(stream, "MOV.B   @-R%d,R0", n); return 2;
	case 0xdb: util::stream_format(stream, "MOV.W   @-R%d,R0", n); return 2;
	case 0xeb: util::stream_format(stream, "MOV.L   @-R%d,R0", n); return 2;
	case 0xe1: util::stream_format(stream, "STBANK  R0,@R%d", n); return 2;
	case 0xe5: util::stream_format(stream, "LDBANK  @R%d,R0", n); return 2;
	case 0xf0: util::stream_format(stream, "MOVMU.L R%d,@-R15", n); return 2;
	case 0xf1: util::stream_format(stream, "MOVML.L R%d,@-R15", n); return 2;
	case 0xf4: util::stream_format(stream, "MOVMU.L @R15+,R%d", n); return 2;
	case 0xf5: util::stream_format(stream, "MOVML.L @R15+,R%d", n); return 2;
	}
	return 0;
}

offs_t sh2a_disassembler::op1000(std::ostream &stream, offs_t pc, u16 op)
{
	switch ((op >> 8) & 0xf)
	{
	case 0x3:
		util::stream_format(stream, "JSR/N   @@($%X,TBR)", (op & 0xff) * 4);
		return 2 | STEP_OVER;
	case 0x6:
		util::stream_format(stream, "%-8s#%d,R%d", BIT(op, 3) ? "BSET" : "BCLR", op & 7, rm(op));
		return 2;
	case 0x7:
		util::stream_format(stream, "%-8s#%d,R%d", BIT(op, 3) ? "BLD" : "BST", op & 7, rm(op));
		return 2;
	}
	return 0;
}

offs_t sh2a_disassembler::op1111(std::ostream &stream, offs_t pc, u16 op)
{
	const int n = rn(op), m = rm(op);

	switch (op & 0xf)
	{
	case 0x0: util::stream_format(stream, "FADD    FR%d,FR%d", m, n); return 2;
	case 0x1: util::stream_format(stream, "FSUB    FR%d,FR%d", m, n); return 2;
	case 0x2: util::stream_format(stream, "FMUL    FR%d,FR%d", m, n); return 2;
	case 0x3: util::stream_format(stream, "FDIV    FR%d,FR%d", m, n); return 2;
	case 0x4: util::stream_format(stream, "FCMP/EQ FR%d,FR%d", m, n); return 2;
	case 0x5: util::stream_format(stream, "FCMP/GT FR%d,FR%d", m, n); return 2;
	case 0x6: util::stream_format(stream, "FMOV.S  @(R0,R%d),FR%d", m, n); return 2;
	case 0x7: util::stream_format(stream, "FMOV.S  FR%d,@(R0,R%d)", m, n); return 2;
	case 0x8: util::stream_format(stream, "FMOV.S  @R%d,FR%d", m, n); return 2;
	case 0x9: util::stream_format(stream, "FMOV.S  @R%d+,FR%d", m, n); return 2;
	case 0xa: util::stream_format(stream, "FMOV.S  FR%d,@R%d", m, n); return 2;
	case 0xb: util::stream_format(stream, "FMOV.S  FR%d,@-R%d", m, n); return 2;
	case 0xc: util::stream_format(stream, "FMOV    FR%d,FR%d", m, n); return 2;
	case 0xe: util::stream_format(stream, "FMAC    FR0,FR%d,FR%d", m, n); return 2;
	case 0xd:
		switch (m)
		{
		case 0x0: util::stream_format(stream, "FSTS    FPUL,FR%d", n); return 2;
		case 0x1: util::stream_format(stream, "FLDS    FR%d,FPUL", n); return 2;
		case 0x2: util::stream_format(stream, "FLOAT   FPUL,FR%d", n); return 2;
		case 0x3: util::stream_format(stream, "FTRC    FR%d,FPUL", n); return 2;
		case 0x4: util::stream_format(stream, "FNEG    FR%d", n); return 2;
		case 0x5: util::stream_format(stream, "FABS    FR%d", n); return 2;
		case 0x6: util::stream_format(stream, "FSQRT   FR%d", n); return 2;
		case 0x8: util::stream_format(stream, "FLDI0   FR%d", n); return 2;
		case 0x9: util::stream_format(stream, "FLDI1   FR%d", n); return 2;
		case 0xa: util::stream_format(stream, "FCNVSD  FPUL,DR%d", n); return 2;
		case 0xb: util::stream_format(stream, "FCNVDS  DR%d,FPUL", n); return 2;
		case 0xf:
			if (op == 0xf3fd)
			{
				stream << "FSCHG";
				return 2;
			}
			break;
		}
		break;
	}
	return 0;
}
