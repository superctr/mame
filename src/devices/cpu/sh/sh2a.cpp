// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    sh2a.cpp

    SH-2A / SH2A-FPU core

***************************************************************************/

#include "emu.h"
#include "sh2a.h"
#include "sh2a_dasm.h"

#include <bit>
#include <cfenv>
#include <cmath>

namespace {

class fpu_rounding
{
public:
	fpu_rounding(u32 fpscr) : m_zero(fpscr & 1) { if (m_zero) std::fesetround(FE_TOWARDZERO); }
	~fpu_rounding() { if (m_zero) std::fesetround(FE_TONEAREST); }
private:
	bool m_zero;
};

constexpr u32 sext20(u32 v) { return (v & 0x80000) ? (v | 0xfff00000) : v; }

}

sh2a_device::sh2a_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, address_map_constructor internal_map, int banks)
	: sh_mcu_device(mconfig, type, tag, owner, clock, CPU_TYPE_SH2, internal_map, 32, 0x1fffffff)
	, m_banks(banks)
{
	m_isdrc = false;
}

void sh2a_device::device_start()
{
	sh_mcu_device::device_start();

	m_bank = std::make_unique<bank[]>(m_banks);
	std::fill_n(m_bank.get(), m_banks, bank());
	std::fill(std::begin(m_fr), std::end(m_fr), 0);
	m_tbr = m_fpscr = m_fpul = 0;
	m_ibcr = m_ibnr = m_bn = 0;
	m_ppc = 0;
	m_slot = false;

	state_add(SH2A_TBR, "TBR", m_tbr).formatstr("%08X");
	state_add(SH2A_FPSCR, "FPSCR", m_fpscr).formatstr("%08X");
	state_add(SH2A_FPUL, "FPUL", m_fpul).formatstr("%08X");
	for (int i = 0; i < 16; i++)
		state_add(SH2A_FR0 + i, util::string_format("FR%d", i).c_str(), m_fr[i]).formatstr("%08X");

	save_pointer(reinterpret_cast<u32 *>(m_bank.get()), "bank", m_banks * sizeof(bank) / sizeof(u32));
	save_item(NAME(m_ibcr));
	save_item(NAME(m_ibnr));
	save_item(NAME(m_bn));
	save_item(NAME(m_tbr));
	save_item(NAME(m_fpscr));
	save_item(NAME(m_fpul));
	save_item(NAME(m_fr));
	save_item(NAME(m_ppc));
	save_item(NAME(m_slot));
}

void sh2a_device::device_reset()
{
	sh_mcu_device::device_reset();
	m_ppc = m_sh2_state->pc;
	m_fpscr = 0x00040001;
	m_ibcr = m_ibnr = m_bn = 0;
	m_slot = false;
}

std::unique_ptr<util::disasm_interface> sh2a_device::create_disassembler()
{
	return std::make_unique<sh2a_disassembler>();
}

void sh2a_device::ibcr_w(offs_t offset, u16 data, u16 mem_mask)
{
	COMBINE_DATA(&m_ibcr);
	m_ibcr &= 0xfffe;
}

void sh2a_device::ibnr_w(offs_t offset, u16 data, u16 mem_mask)
{
	COMBINE_DATA(&m_ibnr);
	m_ibnr &= 0xe000;
}

bool sh2a_device::bank_allowed(int level) const
{
	switch (m_ibnr >> 14)
	{
	case 1: return true;
	case 3: return BIT(m_ibcr, level);
	default: return false;
	}
}

void sh2a_device::push(u32 v)
{
	m_sh2_state->r[15] -= 4;
	wl(m_sh2_state->r[15], v);
}

u32 sh2a_device::pop()
{
	const u32 v = rl(m_sh2_state->r[15]);
	m_sh2_state->r[15] += 4;
	return v;
}

u16 sh2a_device::fetch_ext()
{
	const u32 pc = m_sh2_state->pc;
	m_sh2_state->pc += 2;
	return m_cache32.read_word(pc >= 0x40000000 ? pc : pc & m_am);
}

void sh2a_device::instruction_exception(int vector, u32 pc)
{
	debugger_exception_hook(vector);
	push(m_sh2_state->sr);
	push(pc);
	m_sh2_state->m_delay = 0;
	m_sh2_state->pc = rl(m_sh2_state->vbr + vector * 4);
	m_sh2_state->icount -= 5;
}

void sh2a_device::general_illegal()
{
	if (m_slot)
		instruction_exception(6, m_sh2_state->pc);
	else
		instruction_exception(4, m_ppc);
}

void sh2a_device::sh2_exception_internal(const char *message, int irqline, int vector)
{
	debugger_exception_hook(vector);

	if (m_sh2_state->sleep_mode == 1)
	{
		m_sh2_state->pc += 2;
		m_sh2_state->sleep_mode = 0;
	}

	bool use_bank = vector >= 64 && irqline <= 15 && bank_allowed(irqline);
	if (use_bank && m_bn >= m_banks && BIT(m_ibnr, 13))
	{
		vector = 15;
		use_bank = false;
	}

	push(m_sh2_state->sr);
	push(m_sh2_state->pc);

	if (irqline > 15)
		m_sh2_state->sr |= SH_I;
	else
		m_sh2_state->sr = (m_sh2_state->sr & ~SH_I) | (irqline << 4);

	if (use_bank)
	{
		if (m_bn < m_banks)
		{
			bank &b = m_bank[m_bn++];
			std::copy_n(m_sh2_state->r, 15, b.r);
			b.gbr = m_sh2_state->gbr;
			b.mach = m_sh2_state->mach;
			b.macl = m_sh2_state->macl;
			b.pr = m_sh2_state->pr;
			b.vto = vector * 4;
		}
		else
		{
			push(m_sh2_state->macl);
			push(m_sh2_state->mach);
			push(m_sh2_state->gbr);
			push(m_sh2_state->pr);
			for (int i = 14; i >= 0; i--)
				push(m_sh2_state->r[i]);
			m_sh2_state->sr |= SR_BO;
		}
	}

	m_sh2_state->pc = rl(m_sh2_state->vbr + vector * 4);
}

void sh2a_device::execute_run()
{
	if (m_test_irq && !m_sh2_state->m_delay)
	{
		check_pending_irq("sh2a_execute");
		m_test_irq = 0;
	}

	do
	{
		const u32 pc = m_sh2_state->pc;
		m_ppc = pc;
		debugger_instruction_hook(pc);

		const u16 op = m_cache32.read_word(pc >= 0x40000000 ? pc : pc & m_am);

		m_slot = m_sh2_state->m_delay != 0;
		if (m_slot)
		{
			m_sh2_state->pc = m_sh2_state->m_delay;
			m_sh2_state->m_delay = 0;
		}
		else
			m_sh2_state->pc += 2;

		execute_a(op);
		if (op == 0xaffe && !m_slot && m_cache32.read_word(m_sh2_state->pc >= 0x40000000 ? m_sh2_state->pc : m_sh2_state->pc & m_am) == 0x0009)
			m_sh2_state->icount = 0;

		if (m_test_irq && !m_sh2_state->m_delay)
		{
			check_pending_irq("sh2a_execute");
			m_test_irq = 0;
		}

		if (m_sh2_state->sleep_mode == 1)
		{
			debugger_wait_hook();
			m_sh2_state->icount = 0;
		}
		m_sh2_state->icount--;
	} while (m_sh2_state->icount > 0);
}

void sh2a_device::execute_a(u16 op)
{
	switch (op >> 12)
	{
	case 0x0: op0000_a(op); break;
	case 0x3: op0011_a(op); break;
	case 0x4: op0100_a(op); break;
	case 0x8: op1000_a(op); break;
	case 0xf: op1111_a(op); break;
	default: execute_one(op); break;
	}
}

void sh2a_device::op0000_a(u16 op)
{
	const int n = ((op >> 8) & 15);
	auto &st = *m_sh2_state;

	switch (op & 0xf)
	{
	case 0x0:
	case 0x1:
	{
		if (m_slot)
		{
			general_illegal();
			return;
		}
		const u32 imm = sext20(((op >> 4) & 0xf) << 16 | fetch_ext());
		st.r[n] = (op & 1) ? imm << 8 : imm;
		return;
	}

	case 0x2: case 0x3: case 0x8: case 0x9: case 0xa: case 0xb:
		break;

	default:
		execute_one(op);
		return;
	}

	switch (op & 0xff)
	{
	case 0x02: STCSR(n); break;
	case 0x12: STCGBR(n); break;
	case 0x22: STCVBR(n); break;
	case 0x03: BSRF(n); break;
	case 0x23: BRAF(n); break;
	case 0x83: break;
	case 0x08: CLRT(); break;
	case 0x18: SETT(); break;
	case 0x28: CLRMAC(); break;
	case 0x68: st.sr ^= SH_T; break;
	case 0x09: break;
	case 0x19: DIV0U(); break;
	case 0x29: MOVT(n); break;
	case 0x39: st.r[n] = (st.sr & SH_T) ? 0 : 1; break;
	case 0x0a: STSMACH(n); break;
	case 0x1a: STSMACL(n); break;
	case 0x2a: STSPR(n); break;
	case 0x4a: st.r[n] = m_tbr; break;
	case 0x5a: st.r[n] = m_fpul; break;
	case 0x6a: st.r[n] = m_fpscr; break;
	case 0x0b: RTS(); break;
	case 0x1b: SLEEP(); break;
	case 0x2b: rte(); break;
	case 0x5b:
		if (m_slot) general_illegal(); else resbank();
		break;
	case 0x6b:
		if (m_slot) general_illegal(); else { st.pc = st.pr; st.icount -= 2; }
		break;
	case 0x7b:
		if (m_slot) general_illegal(); else { st.r[0] = st.r[n]; st.pc = st.pr; st.icount -= 2; }
		break;
	default:
		general_illegal();
		break;
	}
}

void sh2a_device::op0011_a(u16 op)
{
	switch (op & 0xf)
	{
	case 0x1:
		if (m_slot) general_illegal(); else mov_disp12(op);
		break;
	case 0x9:
		if (m_slot || BIT(op, 7)) general_illegal(); else bit_disp12(op);
		break;
	default:
		execute_one(op);
		break;
	}
}

void sh2a_device::mov_disp12(u16 op)
{
	const int n = ((op >> 8) & 15), m = ((op >> 4) & 15);
	const u16 ext = fetch_ext();
	const u32 d = ext & 0xfff;
	auto &r = m_sh2_state->r;

	switch (ext >> 12)
	{
	case 0x0: wb(r[n] + d, r[m]); break;
	case 0x1: ww(r[n] + d * 2, r[m]); break;
	case 0x2: wl(r[n] + d * 4, r[m]); break;
	case 0x3: fmov_store(m, r[n] + d * (fpu_pair() ? 8 : 4)); break;
	case 0x4: r[n] = s8(rb(r[m] + d)); break;
	case 0x5: r[n] = s16(rw(r[m] + d * 2)); break;
	case 0x6: r[n] = rl(r[m] + d * 4); break;
	case 0x7: fmov_load(n, r[m] + d * (fpu_pair() ? 8 : 4)); break;
	case 0x8: r[n] = rb(r[m] + d); break;
	case 0x9: r[n] = rw(r[m] + d * 2); break;
	default: general_illegal(); break;
	}
}

void sh2a_device::bit_disp12(u16 op)
{
	const int n = ((op >> 8) & 15);
	const int bit = (op >> 4) & 7;
	const u16 ext = fetch_ext();
	const u32 a = m_sh2_state->r[n] + (ext & 0xfff);
	u32 &sr = m_sh2_state->sr;
	const bool t = sr & SH_T;
	const int sub = ext >> 12;

	if (sub > 0xd || (sub > 6 && sub < 0xb))
	{
		general_illegal();
		return;
	}

	const u8 v = rb(a);
	const bool b = BIT(v, bit);
	bool nt = t;

	switch (sub)
	{
	case 0x0: wb(a, v & ~(1 << bit)); break;
	case 0x1: wb(a, v | (1 << bit)); break;
	case 0x2: wb(a, t ? (v | (1 << bit)) : (v & ~(1 << bit))); break;
	case 0x3: nt = b; break;
	case 0x4: nt = t && b; break;
	case 0x5: nt = t || b; break;
	case 0x6: nt = t != b; break;
	case 0xb: nt = !b; break;
	case 0xc: nt = t && !b; break;
	case 0xd: nt = t || !b; break;
	}
	sr = nt ? (sr | SH_T) : (sr & ~SH_T);
	m_sh2_state->icount -= 2;
}

void sh2a_device::op1000_a(u16 op)
{
	switch ((op >> 8) & 0xf)
	{
	case 0x3:
		if (m_slot) general_illegal(); else jsrn_tbr(op);
		break;
	case 0x6:
	case 0x7:
		bit_reg(op);
		break;
	default:
		execute_one(op);
		break;
	}
}

void sh2a_device::bit_reg(u16 op)
{
	u32 &rn = m_sh2_state->r[((op >> 4) & 15)];
	u32 &sr = m_sh2_state->sr;
	const u32 mask = 1 << (op & 7);

	switch (((op >> 7) & 0x1e) | ((op >> 3) & 1))
	{
	case 0x0c: rn &= ~mask; break;
	case 0x0d: rn |= mask; break;
	case 0x0e: rn = (sr & SH_T) ? (rn | mask) : (rn & ~mask); break;
	case 0x0f: sr = (rn & mask) ? (sr | SH_T) : (sr & ~SH_T); break;
	}
}

void sh2a_device::jsrn_tbr(u16 op)
{
	auto &st = *m_sh2_state;
	const u32 target = rl(m_tbr + (op & 0xff) * 4);
	st.pr = st.pc;
	st.pc = target;
	st.icount -= 4;
}

void sh2a_device::op0100_a(u16 op)
{
	const int n = ((op >> 8) & 15), m = ((op >> 4) & 15);
	auto &st = *m_sh2_state;
	auto &r = st.r;

	switch (op & 0xf)
	{
	case 0xc:
	{
		const u32 s = r[m];
		if (!BIT(s, 31))
			r[n] <<= s & 0x1f;
		else if (!(s & 0x1f))
			r[n] = BIT(r[n], 31) ? 0xffffffff : 0;
		else
			r[n] = s32(r[n]) >> ((~s & 0x1f) + 1);
		return;
	}
	case 0xd:
	{
		const u32 s = r[m];
		if (!BIT(s, 31))
			r[n] <<= s & 0x1f;
		else if (!(s & 0x1f))
			r[n] = 0;
		else
			r[n] >>= (~s & 0x1f) + 1;
		return;
	}
	case 0xf:
		execute_one(op);
		return;
	}

	switch (op & 0xff)
	{
	case 0x07: { const u32 v = rl(r[n]); r[n] += 4; ldcsr(v); st.icount -= 2; break; }
	case 0x0e: ldcsr(r[n]); break;
	case 0x4a: m_tbr = r[n]; break;
	case 0x4b:
		if (m_slot) general_illegal(); else { st.pr = st.pc; st.pc = r[n]; st.icount -= 2; }
		break;
	case 0x52: r[n] -= 4; wl(r[n], m_fpul); break;
	case 0x56: m_fpul = rl(r[n]); r[n] += 4; break;
	case 0x5a: m_fpul = r[n]; break;
	case 0x62: r[n] -= 4; wl(r[n], m_fpscr); break;
	case 0x66: lds_fpscr(rl(r[n])); r[n] += 4; break;
	case 0x6a: lds_fpscr(r[n]); break;
	case 0x80: r[n] = r[0] * r[n]; st.icount--; break;
	case 0x81: if (r[n] > 0xff) { r[n] = 0xff; st.sr |= SR_CS; } break;
	case 0x85: if (r[n] > 0xffff) { r[n] = 0xffff; st.sr |= SR_CS; } break;
	case 0x91:
		if (s32(r[n]) > 0x7f) { r[n] = 0x7f; st.sr |= SR_CS; }
		else if (s32(r[n]) < -0x80) { r[n] = 0xffffff80; st.sr |= SR_CS; }
		break;
	case 0x95:
		if (s32(r[n]) > 0x7fff) { r[n] = 0x7fff; st.sr |= SR_CS; }
		else if (s32(r[n]) < -0x8000) { r[n] = 0xffff8000; st.sr |= SR_CS; }
		break;
	case 0x84: if (m_slot) general_illegal(); else divu(n); break;
	case 0x94: if (m_slot) general_illegal(); else divs(n); break;
	case 0x8b: wb(r[n], r[0]); r[n] += 1; break;
	case 0x9b: ww(r[n], r[0]); r[n] += 2; break;
	case 0xab: wl(r[n], r[0]); r[n] += 4; break;
	case 0xcb: r[n] -= 1; r[0] = s8(rb(r[n])); break;
	case 0xdb: r[n] -= 2; r[0] = s16(rw(r[n])); break;
	case 0xeb: r[n] -= 4; r[0] = rl(r[n]); break;
	case 0xe1: bank_entry(r[n]) = r[0]; st.icount -= 6; break;
	case 0xe5: r[0] = bank_entry(r[n]); st.icount -= 5; break;
	case 0xf0: movmu_push(n); break;
	case 0xf1: movml_push(n); break;
	case 0xf4: movmu_pop(n); break;
	case 0xf5: movml_pop(n); break;
	default:
		if ((op & 0xff) < 0x30)
			execute_one(op);
		else
			general_illegal();
		break;
	}
}

void sh2a_device::ldcsr(u32 v)
{
	m_sh2_state->sr = v & SR_MASK;
	m_test_irq = 1;
}

void sh2a_device::rte()
{
	auto &st = *m_sh2_state;
	st.m_delay = pop();
	st.sr = pop() & SR_MASK;
	st.icount -= 3;
	m_test_irq = 1;
}

void sh2a_device::divs(int n)
{
	auto &st = *m_sh2_state;
	if (!st.r[0])
		instruction_exception(17, m_ppc);
	else if (st.r[n] == 0x80000000 && st.r[0] == 0xffffffff)
		instruction_exception(18, m_ppc);
	else
	{
		st.r[n] = s32(st.r[n]) / s32(st.r[0]);
		st.icount -= 35;
	}
}

void sh2a_device::divu(int n)
{
	auto &st = *m_sh2_state;
	if (!st.r[0])
		instruction_exception(17, m_ppc);
	else
	{
		st.r[n] /= st.r[0];
		st.icount -= 33;
	}
}

void sh2a_device::movml_push(int m)
{
	auto &st = *m_sh2_state;
	for (int i = m; i >= 0; i--)
		push(i == 15 ? st.pr : st.r[i]);
	st.icount -= m;
}

void sh2a_device::movml_pop(int n)
{
	auto &st = *m_sh2_state;
	for (int i = 0; i <= n; i++)
	{
		const u32 v = pop();
		if (i == 15)
			st.pr = v;
		else
			st.r[i] = v;
	}
	st.icount -= n;
}

void sh2a_device::movmu_push(int m)
{
	auto &st = *m_sh2_state;
	push(st.pr);
	for (int i = 14; i >= m; i--)
		push(st.r[i]);
	st.icount -= 15 - m;
}

void sh2a_device::movmu_pop(int n)
{
	auto &st = *m_sh2_state;
	for (int i = n; i <= 14; i++)
		st.r[i] = pop();
	st.pr = pop();
	st.icount -= 15 - n;
}

u32 &sh2a_device::bank_entry(u32 addr)
{
	static u32 dummy;
	const u32 bn = (addr >> 7) & 0x1ff;
	const u32 en = (addr >> 2) & 0x1f;
	if (bn >= u32(m_banks))
		return dummy = 0;

	bank &b = m_bank[bn];
	if (en < 15)
		return b.r[en];
	switch (en)
	{
	case 15: return b.mach;
	case 16: return b.vto;
	case 17: return b.pr;
	case 18: return b.gbr;
	case 19: return b.macl;
	default: return dummy = 0;
	}
}

void sh2a_device::resbank()
{
	auto &st = *m_sh2_state;
	if (st.sr & SR_BO)
	{
		for (int i = 0; i <= 14; i++)
			st.r[i] = pop();
		st.pr = pop();
		st.gbr = pop();
		st.mach = pop();
		st.macl = pop();
		st.icount -= 18;
	}
	else if (!m_bn)
		instruction_exception(16, m_ppc);
	else
	{
		const bank &b = m_bank[--m_bn];
		std::copy_n(b.r, 15, st.r);
		st.gbr = b.gbr;
		st.mach = b.mach;
		st.macl = b.macl;
		st.pr = b.pr;
		st.icount -= 8;
	}
}

float sh2a_device::frf(int n) const
{
	u32 v = m_fr[n];
	if (!(v & 0x7f800000))
		v &= 0x80000000;
	return std::bit_cast<float>(v);
}

void sh2a_device::set_frf(int n, float f)
{
	u32 v = std::bit_cast<u32>(f);
	if (std::isnan(f))
		v = 0x7fbfffff;
	else if (!(v & 0x7f800000))
		v &= 0x80000000;
	m_fr[n] = v;
}

double sh2a_device::drf(int n) const
{
	u64 v = dr_bits(n);
	if (!(v & 0x7ff0000000000000U))
		v &= 0x8000000000000000U;
	return std::bit_cast<double>(v);
}

void sh2a_device::set_drf(int n, double d)
{
	u64 v = std::bit_cast<u64>(d);
	if (std::isnan(d))
		v = 0x7ff7ffffffffffffU;
	else if (!(v & 0x7ff0000000000000U))
		v &= 0x8000000000000000U;
	set_dr_bits(n, v);
}

void sh2a_device::fmov_load(int n, u32 a)
{
	if (fpu_pair())
	{
		m_fr[n & 14] = rl(a);
		m_fr[(n & 14) | 1] = rl(a + 4);
	}
	else
		m_fr[n] = rl(a);
}

void sh2a_device::fmov_store(int m, u32 a)
{
	if (fpu_pair())
	{
		wl(a, m_fr[m & 14]);
		wl(a + 4, m_fr[(m & 14) | 1]);
	}
	else
		wl(a, m_fr[m]);
}

void sh2a_device::lds_fpscr(u32 v)
{
	m_fpscr = (v & FPSCR_MASK) | FPSCR_DN;
}

void sh2a_device::op1111_a(u16 op)
{
	const int n = ((op >> 8) & 15), m = ((op >> 4) & 15);
	auto &r = m_sh2_state->r;
	const u32 size = fpu_pair() ? 8 : 4;

	switch (op & 0xf)
	{
	case 0x0: case 0x1: case 0x2: case 0x3: case 0x4: case 0x5:
		fpu_arith(op);
		break;
	case 0x6: fmov_load(n, r[0] + r[m]); break;
	case 0x7: fmov_store(m, r[0] + r[n]); break;
	case 0x8: fmov_load(n, r[m]); break;
	case 0x9: fmov_load(n, r[m]); r[m] += size; break;
	case 0xa: fmov_store(m, r[n]); break;
	case 0xb: r[n] -= size; fmov_store(m, r[n]); break;
	case 0xc:
		if (fpu_pair())
			set_dr_bits(n, dr_bits(m));
		else
			m_fr[n] = m_fr[m];
		break;
	case 0xd:
		fpu_misc(op);
		break;
	case 0xe:
	{
		if (fpu_double())
		{
			general_illegal();
			break;
		}
		fpu_rounding rnd(m_fpscr);
		volatile float a = frf(0), b = frf(m), c = frf(n);
		volatile float p = a * b;
		volatile float s = p + c;
		set_frf(n, s);
		break;
	}
	default:
		general_illegal();
		break;
	}
}

void sh2a_device::fpu_arith(u16 op)
{
	const int n = ((op >> 8) & 15), m = ((op >> 4) & 15);
	u32 &sr = m_sh2_state->sr;
	const int sub = op & 0xf;

	if (fpu_double())
	{
		volatile double a = drf(n), b = drf(m);
		if (sub >= 4)
		{
			const bool t = sub == 4 ? (a == b) : (a > b);
			sr = t ? (sr | SH_T) : (sr & ~SH_T);
			return;
		}
		volatile double res;
		{
			fpu_rounding rnd(m_fpscr);
			switch (sub)
			{
			case 0: res = a + b; break;
			case 1: res = a - b; break;
			case 2: res = a * b; break;
			default: res = a / b; break;
			}
		}
		set_drf(n, res);
		m_sh2_state->icount -= sub == 3 ? 22 : 5;
	}
	else
	{
		volatile float a = frf(n), b = frf(m);
		if (sub >= 4)
		{
			const bool t = sub == 4 ? (a == b) : (a > b);
			sr = t ? (sr | SH_T) : (sr & ~SH_T);
			return;
		}
		volatile float res;
		{
			fpu_rounding rnd(m_fpscr);
			switch (sub)
			{
			case 0: res = a + b; break;
			case 1: res = a - b; break;
			case 2: res = a * b; break;
			default: res = a / b; break;
			}
		}
		set_frf(n, res);
		if (sub == 3)
			m_sh2_state->icount -= 9;
	}
}

void sh2a_device::fpu_misc(u16 op)
{
	const int n = ((op >> 8) & 15);
	const bool dbl = fpu_double();

	switch ((op >> 4) & 0xf)
	{
	case 0x0: m_fr[n] = m_fpul; break;
	case 0x1: m_fpul = m_fr[n]; break;
	case 0x2:
	{
		fpu_rounding rnd(m_fpscr);
		if (dbl)
			set_drf(n, double(s32(m_fpul)));
		else
		{
			volatile s32 i = s32(m_fpul);
			volatile float f = float(i);
			set_frf(n, f);
		}
		break;
	}
	case 0x3:
		if (dbl)
		{
			const u64 v = dr_bits(n);
			if (!BIT(v, 63))
			{
				if (v > 0x7ff0000000000000U)
					m_fpul = 0x80000000;
				else if (v >= 0x41e0000000000000U)
					m_fpul = 0x7fffffff;
				else
					m_fpul = u32(s32(drf(n)));
			}
			else
			{
				if ((v & 0x7fffffffffffffffU) >= 0x41e0000000200000U)
					m_fpul = 0x80000000;
				else
					m_fpul = u32(s32(drf(n)));
			}
		}
		else
		{
			const u32 v = m_fr[n];
			if (!BIT(v, 31))
			{
				if (v > 0x7f800000)
					m_fpul = 0x80000000;
				else if (v > 0x4effffff)
					m_fpul = 0x7fffffff;
				else
					m_fpul = u32(s32(frf(n)));
			}
			else
			{
				if ((v & 0x7fffffff) > 0x4f000000)
					m_fpul = 0x80000000;
				else
					m_fpul = u32(s32(frf(n)));
			}
		}
		break;
	case 0x4:
		m_fr[dbl ? (n & 14) : n] ^= 0x80000000;
		break;
	case 0x5:
		m_fr[dbl ? (n & 14) : n] &= 0x7fffffff;
		break;
	case 0x6:
	{
		fpu_rounding rnd(m_fpscr);
		if (dbl)
		{
			volatile double d = drf(n);
			volatile double s = std::sqrt(d);
			set_drf(n, s);
			m_sh2_state->icount -= 21;
		}
		else
		{
			volatile float f = frf(n);
			volatile float s = std::sqrt(f);
			set_frf(n, s);
			m_sh2_state->icount -= 8;
		}
		break;
	}
	case 0x8:
		if (dbl) general_illegal(); else m_fr[n] = 0;
		break;
	case 0x9:
		if (dbl) general_illegal(); else m_fr[n] = 0x3f800000;
		break;
	case 0xa:
		if (!dbl)
			general_illegal();
		else
		{
			u32 v = m_fpul;
			if (!(v & 0x7f800000))
				v &= 0x80000000;
			set_drf(n, double(std::bit_cast<float>(v)));
		}
		break;
	case 0xb:
		if (!dbl)
			general_illegal();
		else
		{
			const double d = drf(n);
			if (std::isnan(d))
				m_fpul = 0x7fbfffff;
			else
			{
				fpu_rounding rnd(m_fpscr);
				volatile double vd = d;
				volatile float f = float(vd);
				u32 v = std::bit_cast<u32>(float(f));
				if (!(v & 0x7f800000))
					v &= 0x80000000;
				m_fpul = v;
			}
		}
		break;
	case 0xf:
		if (op == 0xf3fd)
			m_fpscr ^= FPSCR_SZ;
		else
			general_illegal();
		break;
	default:
		general_illegal();
		break;
	}
}
