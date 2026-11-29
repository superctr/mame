// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
/* Roland ESP (TC170C140AF) disassembler: core 0 at 000, core 1 at 400 */

#include "emu.h"
#include "roland_espd.h"

roland_esp_disassembler::instruction roland_esp_disassembler::decode(u32 word)
{
	return { u8(word), u8((word >> 8) & 3), u8(word >> 10), u8((word >> 16) & 0x7c), u8((word >> 23) & 0x1f) };
}

offs_t roland_esp_disassembler::disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params)
{
	static constexpr char const *const OPS[] = {
		"maca", "lda", "sta.lda", "stb.lda", "macb", "ldb", "sta.ldb", "stb.ldb",
		"gmac", "gld", "gsta", "gstb", "mulk", "maca", "gsta.maca", "gstb.maca",
		"raw.maca", "raw.lda", "rect.maca", "rect.lda", "cmp", "maca.54", "sta.maca", "stb.macb",
		"inv.maca", "inv.lda", "fold.maca", "fold.lda", "inv.maca", "inv.lda", "abs.maca", "abs.lda" };
	static constexpr char const *const SPECIALS[] = { "jz", "jn", "jp", "jmp", "dint", "irq1", "fine", "var",
		"sp8", "sp9", "mailbox", "wlatch", "rlatch", "rlatch", "rlatch", "rlatch" };
	static constexpr u8 SHIFTS[] = { 7, 6, 5, 3 };
	const u32 raw = opcodes.r32(pc);
	const instruction s = decode(raw);
	u32 flags = 0;
	if (!raw)
		stream << "nop";
	else if (s.op == 0x30)
	{
		static constexpr char const *const TRANSFORMS[] = { "", "~", "1-|", "" };
		const unsigned reg = s.coefficient >> 5;
		util::stream_format(stream, "mulk %c%s $%02x, %s%s%s >>%u", BIT(s.coefficient, 1) ? 'b' : 'a', BIT(s.coefficient, 0) ? "+" : "",
				s.m, TRANSFORMS[(s.coefficient >> 3) & 3], reg == 6 ? "var" : util::string_format("k%u", reg == 7 ? 5 : reg),
				((s.coefficient >> 3) & 3) == 2 ? "|" : "", SHIFTS[s.scale]);
		if (BIT(s.coefficient, 2))
			stream << ((s.coefficient & 0x1c) == 0x1c ? ", st.sign" : ", st");
	}
	else if (s.control())
	{
		const unsigned sub = s.m & 15;
		const char path = BIT(s.m, 5) ? 'b' : 'a';
		if (s.jump())
		{
			util::stream_format(stream, "%s $%03x", SPECIALS[sub], raw & 0x3ff);
			if (sub != 3)
			{
				util::stream_format(stream, ", %c", path);
				flags = STEP_COND | step_over_extra(2);
			}
		}
		else
			util::stream_format(stream, "%s %c%s, #%02x >>%u", SPECIALS[sub], path, BIT(s.m, 4) ? "=" : "+", s.coefficient, SHIFTS[s.scale]);
	}
	else
	{
		const bool shared = s.op >= 0x20 && s.op < 0x40 && s.op != 0x34;
		util::stream_format(stream, "%s %s$%02x, #%02x >>%u", OPS[s.op >> 2], shared ? "g" : "", s.m, s.coefficient,
				(s.op & 0x78) == 0x20 ? (BIT(s.scale, 0) ? 6 : 7) : SHIFTS[s.scale]);
		if ((s.op & 0x78) == 0x20 || (s.op & 0x78) == 0x28)
			stream << (BIT(s.scale, 1) ? ", b" : ", a");
		if (s.op == 0x34 && s.m >= 0xa0 && s.m < 0xb0)
			util::stream_format(stream, ", k%u = %c", (s.m >> 1) & 7, BIT(s.m, 0) ? 'b' : 'a');
	}
	if (BIT(pc, 10) && s.field)
	{
		static constexpr char const *const STARTS[] = { "+", "read", "write", "read.var" };
		util::stream_format(stream, " ; %s %02x", STARTS[s.field >> 3], s.field & (s.field >> 3 ? 7 : 31));
	}
	for (u32 k = 1; k <= 2 && k <= (pc & 0x3ff); k++)
	{
		if (decode(opcodes.r32(pc - k)).jump())
		{
			stream << " ; delay slot";
			break;
		}
	}
	return 1 | flags | SUPPORTED;
}
