// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
/* Roland CSP (TC6088AF) disassembler */

#include "emu.h"
#include "roland_cspd.h"

roland_csp_disassembler::instruction roland_csp_disassembler::decode(u32 word)
{
	return { u16(word & 0x1ff), u8((word >> 9) & 7), u8((word >> 12) & 15),
		u8((word >> 16) & 3), u8(BIT(word, 18)), u8(BIT(word, 19)), u8((word >> 20) & 15) };
}

offs_t roland_csp_disassembler::disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params)
{
	const u64 raw = opcodes.r64(pc);
	const instruction s = decode(raw);
	const u16 coefficient = raw >> 32;
	static constexpr char const *const OPS[] = { "maca", "macb", "lda", "ldb", "absa.g", "absa.g.acc", "nega", "nega.acc",
		"absa2", "absa2.acc", "maca.lo", "macb.lo", "mula", "mulb", "mula.acc", "mulb.acc" };
	static constexpr char const *const STORES[] = { "", "sc", "spec", "spec.sat", "iram.a", "iram.b", "iram.a.sat", "iram.b.sat" };
	static constexpr u8 SHIFTS[] = { 15, 14, 13, 11 };
	util::stream_format(stream, "%s $%03x, #%04x >>%u", OPS[s.opcode], s.offset, coefficient, SHIFTS[s.scale]);
	if (s.store)
		util::stream_format(stream, ", %s[$%03x]", STORES[s.store], s.offset);
	u32 flags = 0;
	if (s.jump())
	{
		static constexpr char const *const CONDITIONS[] = { "> 0", "overflows", "< 0", "== 0", ">= 0" };
		util::stream_format(stream, ", jump $%03x", coefficient & 0x3ff);
		if ((s.offset & 7) != 2)
		{
			util::stream_format(stream, " if %s %s", s.offset >= 0x178 ? "accb" : "acca", CONDITIONS[(s.offset & 7) - 3]);
			flags = STEP_COND | step_over_extra(DELAY_SLOTS);
		}
	}
	if (s.eram_start)
		util::stream_format(stream, " ; eram %x", s.eram_nib);
	else if (s.eram_nib)
		util::stream_format(stream, " ; +%x", s.eram_nib);
	if (s.bit18)
		stream << " ; b18";
	for (u32 k = 1; k <= DELAY_SLOTS && k <= pc; k++)
	{
		if (decode(opcodes.r64(pc - k)).jump())
		{
			stream << " ; delay slot";
			break;
		}
	}
	return 1 | flags | SUPPORTED;
}
