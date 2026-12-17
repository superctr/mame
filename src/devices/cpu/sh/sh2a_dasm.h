// license:BSD-3-Clause
// copyright-holders:superctr

#ifndef MAME_CPU_SH_SH2A_DASM_H
#define MAME_CPU_SH_SH2A_DASM_H

#pragma once

#include "sh_dasm.h"

class sh2a_disassembler : public util::disasm_interface
{
public:
	sh2a_disassembler();
	virtual ~sh2a_disassembler() = default;

	virtual u32 opcode_alignment() const override;
	virtual offs_t disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params) override;

private:
	sh_disassembler m_sh2;

	offs_t op0000(std::ostream &stream, offs_t pc, u16 op, u16 ext);
	offs_t op0011(std::ostream &stream, offs_t pc, u16 op, u16 ext);
	offs_t op0100(std::ostream &stream, offs_t pc, u16 op);
	offs_t op1000(std::ostream &stream, offs_t pc, u16 op);
	offs_t op1111(std::ostream &stream, offs_t pc, u16 op);
};

#endif // MAME_CPU_SH_SH2A_DASM_H
