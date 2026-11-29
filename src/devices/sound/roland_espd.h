// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
#ifndef MAME_SOUND_ROLAND_ESPD_H
#define MAME_SOUND_ROLAND_ESPD_H

#pragma once

class roland_esp_disassembler : public util::disasm_interface
{
public:
	struct instruction
	{
		u8 coefficient, scale, m, op, field;
		bool control() const { return op == 0x34 && (m >= 0xc0 || (m & 0xcf) == 0x45); }
		bool jump() const { return control() && (m & 15) < 4; }
	};
	static instruction decode(u32 word);
	virtual u32 opcode_alignment() const override { return 1; }
	virtual offs_t disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params) override;
};

#endif // MAME_SOUND_ROLAND_ESPD_H
