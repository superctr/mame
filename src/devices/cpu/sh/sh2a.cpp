// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    sh2a.cpp

    SH-2A / SH2A-FPU core

***************************************************************************/

#include "emu.h"
#include "sh2a.h"
#include "sh2a_dasm.h"
#include "sh2fe.h"

#include "cpu/drcumlsh.h"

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
	, m_ns(nullptr)
	, m_stats(false)
	, m_verify(false)
	, m_vmode(V_OFF)
	, m_vpending(false)
	, m_vcount(0)
	, m_vread_pos(0)
	, m_vseqs(0)
	, m_vfails(0)
	, m_vhead(nullptr)
	, m_vprev(nullptr)
{
}

sh2a_device::~sh2a_device()
{
}

void sh2a_device::device_start()
{
	sh_mcu_device::device_start();

	m_ns = m_drcuml->cache_alloc_near<near_state>();
	*m_ns = near_state();
	const char *drc = getenv("SH2A_DRC");
	if (drc && !atoi(drc))
		m_isdrc = false;
	m_stats = m_isdrc && getenv("SH2A_DRC_STATS");
	const char *verify = getenv("SH2A_DRC_VERIFY");
	m_verify = m_isdrc && verify;
	m_vfrom = attotime::from_double(verify ? atof(verify) : 0);

	m_bank = std::make_unique<bank[]>(m_banks);
	std::fill_n(m_bank.get(), m_banks, bank());
	std::fill(std::begin(m_ns->fr), std::end(m_ns->fr), 0);
	m_ns->tbr = m_ns->fpscr = m_ns->fpul = 0;
	m_ibcr = m_ibnr = m_bn = 0;
	m_ppc = 0;
	m_slot = false;

	state_add(SH2A_TBR, "TBR", m_ns->tbr).formatstr("%08X");
	state_add(SH2A_FPSCR, "FPSCR", m_ns->fpscr).formatstr("%08X");
	state_add(SH2A_FPUL, "FPUL", m_ns->fpul).formatstr("%08X");
	for (int i = 0; i < 16; i++)
		state_add(SH2A_FR0 + i, util::string_format("FR%d", i).c_str(), m_ns->fr[i]).formatstr("%08X");

	save_pointer(reinterpret_cast<u32 *>(m_bank.get()), "bank", m_banks * sizeof(bank) / sizeof(u32));
	save_item(NAME(m_ibcr));
	save_item(NAME(m_ibnr));
	save_item(NAME(m_bn));
	save_item(NAME(m_ns->tbr));
	save_item(NAME(m_ns->fpscr));
	save_item(NAME(m_ns->fpul));
	save_item(NAME(m_ns->fr));
	save_item(NAME(m_ppc));
	save_item(NAME(m_slot));
}

void sh2a_device::device_reset()
{
	sh_mcu_device::device_reset();
	m_ppc = m_sh2_state->pc;
	m_ns->fpscr = 0x00040001;
	m_ibcr = m_ibnr = m_bn = 0;
	m_slot = false;
	m_ns->test_irq = 0;
	m_vpending = false;
	m_vmode = V_OFF;
}

void sh2a_device::device_stop()
{
	if (m_stats)
		for (const auto &[op, count] : m_interp_counts)
			osd_printf_info("%s: interpreted %04x x %d\n", tag(), op, count);
	if (m_verify)
		osd_printf_info("%s: verified %d sequences, %d mismatches\n", tag(), m_vseqs, m_vfails);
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

void sh2a_device::set_internal_interrupt(int level, u32 vector)
{
	sh_mcu_device::set_internal_interrupt(level, vector);
	m_ns->test_irq = 1;
}

void sh2a_device::execute_set_input(int inputnum, int state)
{
	sh2_device::execute_set_input(inputnum, state);
	if (m_isdrc && inputnum == INPUT_LINE_NMI)
		m_sh2_state->pending_nmi = 0;
	if (m_test_irq)
		m_ns->test_irq = 1;
}

void sh2a_device::execute_run()
{
	if (m_isdrc)
	{
		if (m_test_irq)
			m_ns->test_irq = 1;
		execute_run_drc();
		verify_check();
		return;
	}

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
	case 0x4a: st.r[n] = m_ns->tbr; break;
	case 0x5a: st.r[n] = m_ns->fpul; break;
	case 0x6a: st.r[n] = m_ns->fpscr; break;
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
	const u32 target = rl(m_ns->tbr + (op & 0xff) * 4);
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
	case 0x4a: m_ns->tbr = r[n]; break;
	case 0x4b:
		if (m_slot) general_illegal(); else { st.pr = st.pc; st.pc = r[n]; st.icount -= 2; }
		break;
	case 0x52: r[n] -= 4; wl(r[n], m_ns->fpul); break;
	case 0x56: m_ns->fpul = rl(r[n]); r[n] += 4; break;
	case 0x5a: m_ns->fpul = r[n]; break;
	case 0x62: r[n] -= 4; wl(r[n], m_ns->fpscr); break;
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
	m_ns->test_irq = 1;
}

void sh2a_device::rte()
{
	auto &st = *m_sh2_state;
	st.m_delay = pop();
	st.sr = pop() & SR_MASK;
	st.icount -= 3;
	m_test_irq = 1;
	m_ns->test_irq = 1;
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
	u32 v = m_ns->fr[n];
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
	m_ns->fr[n] = v;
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
		m_ns->fr[n & 14] = rl(a);
		m_ns->fr[(n & 14) | 1] = rl(a + 4);
	}
	else
		m_ns->fr[n] = rl(a);
}

void sh2a_device::fmov_store(int m, u32 a)
{
	if (fpu_pair())
	{
		wl(a, m_ns->fr[m & 14]);
		wl(a + 4, m_ns->fr[(m & 14) | 1]);
	}
	else
		wl(a, m_ns->fr[m]);
}

void sh2a_device::lds_fpscr(u32 v)
{
	m_ns->fpscr = (v & FPSCR_MASK) | FPSCR_DN;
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
			m_ns->fr[n] = m_ns->fr[m];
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
		fpu_rounding rnd(m_ns->fpscr);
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
			fpu_rounding rnd(m_ns->fpscr);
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
			fpu_rounding rnd(m_ns->fpscr);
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
	case 0x0: m_ns->fr[n] = m_ns->fpul; break;
	case 0x1: m_ns->fpul = m_ns->fr[n]; break;
	case 0x2:
	{
		fpu_rounding rnd(m_ns->fpscr);
		if (dbl)
			set_drf(n, double(s32(m_ns->fpul)));
		else
		{
			volatile s32 i = s32(m_ns->fpul);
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
					m_ns->fpul = 0x80000000;
				else if (v >= 0x41e0000000000000U)
					m_ns->fpul = 0x7fffffff;
				else
					m_ns->fpul = u32(s32(drf(n)));
			}
			else
			{
				if ((v & 0x7fffffffffffffffU) >= 0x41e0000000200000U)
					m_ns->fpul = 0x80000000;
				else
					m_ns->fpul = u32(s32(drf(n)));
			}
		}
		else
		{
			const u32 v = m_ns->fr[n];
			if (!BIT(v, 31))
			{
				if (v > 0x7f800000)
					m_ns->fpul = 0x80000000;
				else if (v > 0x4effffff)
					m_ns->fpul = 0x7fffffff;
				else
					m_ns->fpul = u32(s32(frf(n)));
			}
			else
			{
				if ((v & 0x7fffffff) > 0x4f000000)
					m_ns->fpul = 0x80000000;
				else
					m_ns->fpul = u32(s32(frf(n)));
			}
		}
		break;
	case 0x4:
		m_ns->fr[dbl ? (n & 14) : n] ^= 0x80000000;
		break;
	case 0x5:
		m_ns->fr[dbl ? (n & 14) : n] &= 0x7fffffff;
		break;
	case 0x6:
	{
		fpu_rounding rnd(m_ns->fpscr);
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
		if (dbl) general_illegal(); else m_ns->fr[n] = 0;
		break;
	case 0x9:
		if (dbl) general_illegal(); else m_ns->fr[n] = 0x3f800000;
		break;
	case 0xa:
		if (!dbl)
			general_illegal();
		else
		{
			u32 v = m_ns->fpul;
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
				m_ns->fpul = 0x7fbfffff;
			else
			{
				fpu_rounding rnd(m_ns->fpscr);
				volatile double vd = d;
				volatile float f = float(vd);
				u32 v = std::bit_cast<u32>(float(f));
				if (!(v & 0x7f800000))
					v &= 0x80000000;
				m_ns->fpul = v;
			}
		}
		break;
	case 0xf:
		if (op == 0xf3fd)
			m_ns->fpscr ^= FPSCR_SZ;
		else
			general_illegal();
		break;
	default:
		general_illegal();
		break;
	}
}

namespace {

enum : u8 { OP_BASE, OP_NATIVE, OP_INTERP };

struct op_info
{
	u8 length, mode, cycles;
	bool branch, noslot, ext;
};

constexpr op_info BASE_OP { 2, OP_BASE, 1, false, false, false };
constexpr op_info ILLEGAL_OP { 2, OP_INTERP, 1, true, false, false };

op_info classify(u16 op, u16 ext)
{
	switch (op >> 12)
	{
	case 0x0:
		switch (op & 0xf)
		{
		case 0x0: case 0x1: return { 4, OP_NATIVE, 1, false, true, true };
		case 0x2: case 0x3: case 0x8: case 0x9: case 0xa: case 0xb: break;
		default: return BASE_OP;
		}
		switch (op & 0xff)
		{
		case 0x02: case 0x12: case 0x22: case 0x03: case 0x23: case 0x08: case 0x18: case 0x28:
		case 0x09: case 0x19: case 0x29: case 0x0a: case 0x1a: case 0x2a: case 0x0b: case 0x1b: case 0x2b:
			return BASE_OP;
		case 0x83: case 0x68: case 0x39: case 0x4a: case 0x5a: case 0x6a:
			return { 2, OP_NATIVE, 1, false, false, false };
		case 0x5b: return { 2, OP_INTERP, 1, true, true, false };
		case 0x6b: case 0x7b: return { 2, OP_NATIVE, 3, true, true, false };
		default: return ILLEGAL_OP;
		}

	case 0x3:
		if ((op & 0xf) == 0x1)
		{
			const int sub = ext >> 12;
			if (sub == 0x3 || sub == 0x7)
				return { 4, OP_INTERP, 1, false, true, true };
			if (sub >= 0xa)
				return { 4, OP_INTERP, 1, true, true, true };
			return { 4, OP_NATIVE, 1, false, true, true };
		}
		if ((op & 0xf) == 0x9)
		{
			const int sub = ext >> 12;
			if (BIT(op, 7))
				return ILLEGAL_OP;
			if (sub > 0xd || (sub > 6 && sub < 0xb))
				return { 4, OP_INTERP, 1, true, true, true };
			return { 4, OP_NATIVE, 3, false, true, true };
		}
		return BASE_OP;

	case 0x4:
		switch (op & 0xf)
		{
		case 0xc: case 0xd: return { 2, OP_NATIVE, 1, false, false, false };
		case 0xf: return BASE_OP;
		}
		switch (op & 0xff)
		{
		case 0x07: case 0x0e: return BASE_OP;
		case 0x4b: return { 2, OP_NATIVE, 3, true, true, false };
		case 0x4a: case 0x52: case 0x56: case 0x5a: case 0x62: case 0x66: case 0x6a:
		case 0x81: case 0x85: case 0x91: case 0x95:
		case 0x8b: case 0x9b: case 0xab: case 0xcb: case 0xdb: case 0xeb:
			return { 2, OP_NATIVE, 1, false, false, false };
		case 0x80: return { 2, OP_NATIVE, 2, false, false, false };
		case 0x84: return { 2, OP_NATIVE, 34, false, true, false };
		case 0x94: return { 2, OP_NATIVE, 36, false, true, false };
		case 0xe1: case 0xe5: return { 2, OP_INTERP, 1, false, false, false };
		case 0xf1: case 0xf5: return { 2, OP_NATIVE, u8(1 + ((op >> 8) & 15)), false, false, false };
		case 0xf0: case 0xf4: return { 2, OP_NATIVE, u8(16 - ((op >> 8) & 15)), false, false, false };
		default: return (op & 0xff) < 0x30 ? BASE_OP : ILLEGAL_OP;
		}

	case 0x8:
		switch ((op >> 8) & 0xf)
		{
		case 0x3: return { 2, OP_NATIVE, 5, true, true, false };
		case 0x6: case 0x7: return { 2, OP_NATIVE, 1, false, false, false };
		default: return BASE_OP;
		}

	case 0xf:
		return { 2, OP_INTERP, 1, false, false, false };

	default:
		return BASE_OP;
	}
}

u16 stats_key(u16 op)
{
	switch (op >> 12)
	{
	case 0x0: case 0x4: return op & 0xf0ff;
	case 0x8: return op & 0xff00;
	default: return op & 0xf00f;
	}
}

struct interp_record
{
	sh2a_device *cpu;
	u32 pc, target;
	u16 op;
	u8 mode;
};

struct verify_record
{
	sh2a_device *cpu;
	u32 count;
};

void cfunc_interp(void *param) { auto &r = *static_cast<const interp_record *>(param); r.cpu->drc_interp(param); }
void cfunc_check_irq(void *param) { static_cast<sh2a_device *>(param)->drc_check_irq(); }
void cfunc_verify(void *param) { static_cast<const verify_record *>(param)->cpu->drc_verify_start(param); }
template <int Size> void cfunc_read(void *param) { static_cast<sh2a_device *>(param)->drc_mem_read(Size); }
template <int Size> void cfunc_write(void *param) { static_cast<sh2a_device *>(param)->drc_mem_write(Size); }

}

class sh2a_device::sh2a_frontend : public sh2_device::sh2_frontend
{
public:
	sh2a_frontend(sh_common_execution *device, uint32_t window_start, uint32_t window_end, uint32_t max_sequence)
		: sh2_frontend(device, window_start, window_end, max_sequence)
	{
	}

protected:
	virtual bool describe(opcode_desc &desc, const opcode_desc *prev) override
	{
		const u16 op = read_word(desc);
		const u16 ext = m_sh->m_pr16(desc.physpc + 2);
		const op_info info = classify(op, ext);
		if (info.mode == OP_BASE || (desc.in_delay_slot() && is_slot_illegal(op)))
			return frontend::describe(desc, prev);

		desc.opptr = op;
		desc.length = info.length;
		desc.cycles = info.cycles;

		if (desc.in_delay_slot() && (info.noslot || info.mode == OP_INTERP))
		{
			desc.set_will_cause_exception();
			desc.set_end_sequence();
			return true;
		}

		if (info.branch)
		{
			desc.targetpc = BRANCH_TARGET_DYNAMIC;
			desc.set_is_unconditional_branch();
			desc.set_end_sequence();
		}
		if (info.mode == OP_INTERP)
			desc.set_can_cause_exception();
		desc.set_reads_memory();
		desc.set_writes_memory();
		return true;
	}
};

void sh2a_device::init_drc_frontend()
{
	m_drcfe_a = std::make_unique<sh2a_frontend>(this, COMPILE_BACKWARDS_BYTES, COMPILE_FORWARDS_BYTES, SINGLE_INSTRUCTION_MODE ? 1 : COMPILE_MAX_SEQUENCE);
}

const sh2a_device::opcode_desc *sh2a_device::get_desclist(offs_t pc)
{
	m_vmode = V_OFF;
	m_vhead = m_drcfe_a->describe_code(pc);
	m_vprev = nullptr;
	return m_vhead;
}

void sh2a_device::drc_interp(const void *param)
{
	auto &r = *static_cast<const interp_record *>(param);
	auto &st = *m_sh2_state;
	m_ppc = r.pc;
	m_slot = r.mode != 0;
	st.m_delay = 0;
	switch (r.mode)
	{
	case 0: st.pc = r.pc + 2; break;
	case 1: st.pc = r.target; break;
	default: st.pc = st.target; break;
	}
	execute_a(r.op);
	if (m_test_irq)
		m_ns->test_irq = 1;
	if (m_stats)
		m_interp_counts[stats_key(r.op)]++;
}

void sh2a_device::drc_check_irq()
{
	verify_check();
	const u32 pc = m_sh2_state->pc;
	m_test_irq = 0;
	m_ns->test_irq = 0;
	check_pending_irq("sh2a_drc");
	m_ns->irq_taken = m_sh2_state->pc != pc;
}

void sh2a_device::drc_mem_read(int size)
{
	switch (size)
	{
	case 1: m_ns->mdata = read_byte(m_ns->maddr); break;
	case 2: m_ns->mdata = read_word(m_ns->maddr); break;
	default: m_ns->mdata = read_long(m_ns->maddr); break;
	}
}

void sh2a_device::drc_mem_write(int size)
{
	switch (size)
	{
	case 1: write_byte(m_ns->maddr, m_ns->mdata); break;
	case 2: write_word(m_ns->maddr, m_ns->mdata); break;
	default: write_long(m_ns->maddr, m_ns->mdata); break;
	}
}

void sh2a_device::static_generate_entry_point()
{
	const uml::code_label skip = 1;
	drcuml_block &block(m_drcuml->begin_block(64));

	alloc_handle(m_nocode, "nocode");
	alloc_handle(m_write32, "write32");
	alloc_handle(m_entry, "entry");
	UML_HANDLE(block, *m_entry);

	load_fast_iregs(block);
	UML_CMP(block, mem(&m_ns->test_irq), 0);
	UML_JMPc(block, COND_Z, skip);
	save_fast_iregs(block);
	UML_CALLC(block, cfunc_check_irq, this);
	load_fast_iregs(block);
	UML_LABEL(block, skip);
	UML_HASHJMP(block, 0, mem(&m_sh2_state->pc), *m_nocode);

	block.end();
}

void sh2a_device::static_generate_memory_accessor(int size, int iswrite, const char *name, uml::code_handle *&handleptr)
{
	if (!m_verify)
	{
		sh2_device::static_generate_memory_accessor(size, iswrite, name, handleptr);
		return;
	}

	drcuml_block &block(m_drcuml->begin_block(16));
	alloc_handle(handleptr, name);
	UML_HANDLE(block, *handleptr);
	UML_MOV(block, mem(&m_ns->maddr), I0);
	if (iswrite)
	{
		UML_MOV(block, mem(&m_ns->mdata), I1);
		UML_CALLC(block, size == 1 ? cfunc_write<1> : size == 2 ? cfunc_write<2> : cfunc_write<4>, this);
	}
	else
	{
		UML_CALLC(block, size == 1 ? cfunc_read<1> : size == 2 ? cfunc_read<2> : cfunc_read<4>, this);
		UML_MOV(block, I0, mem(&m_ns->mdata));
	}
	UML_RET(block);
	block.end();
}

void sh2a_device::generate_update_cycles(drcuml_block &block, compiler_state &compiler, uml::parameter param, bool allow_exception)
{
	if (compiler.checkints)
	{
		compiler.checkints = false;
		UML_MOV(block, mem(&m_ns->test_irq), 1);
	}

	if (allow_exception)
	{
		const uml::code_label skip = compiler.labelnum++;
		UML_CMP(block, mem(&m_ns->test_irq), 0);
		UML_JMPc(block, COND_Z, skip);
		UML_MOV(block, mem(&m_sh2_state->pc), param);
		save_fast_iregs(block);
		UML_CALLC(block, cfunc_check_irq, this);
		load_fast_iregs(block);
		UML_CMP(block, mem(&m_ns->irq_taken), 0);
		UML_JMPc(block, COND_Z, skip);
		if (compiler.cycles > 0)
			UML_SUB(block, mem(&m_sh2_state->icount), mem(&m_sh2_state->icount), MAPVAR_CYCLES);
		UML_HASHJMP(block, 0, mem(&m_sh2_state->pc), *m_nocode);
		UML_LABEL(block, skip);
	}

	if (compiler.cycles > 0)
	{
		UML_SUB(block, mem(&m_sh2_state->icount), mem(&m_sh2_state->icount), MAPVAR_CYCLES);
		UML_MAPVAR(block, MAPVAR_CYCLES, 0);
		if (allow_exception)
			UML_EXHc(block, COND_S, *m_out_of_cycles, param);
	}
	compiler.cycles = 0;
}

void sh2a_device::generate_branch(drcuml_block &block, compiler_state &compiler)
{
	generate_update_cycles(block, compiler, uml::mem(&m_sh2_state->target), true);
	UML_HASHJMP(block, 0, mem(&m_sh2_state->target), *m_nocode);
}

void sh2a_device::generate_interp(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint32_t ovrpc, bool jump)
{
	auto buf = std::make_unique<u8[]>(sizeof(interp_record));
	auto &r = *new (buf.get()) interp_record;
	r.cpu = this;
	r.pc = desc->pc;
	r.op = desc->opptr;
	r.target = ovrpc + 2;
	r.mode = !desc->in_delay_slot() ? 0 : ovrpc == SH_OVRPC_DYNAMIC ? 2 : 1;
	m_drc_records.emplace_back(std::move(buf));

	save_fast_iregs(block);
	UML_CALLC(block, cfunc_interp, &r);
	load_fast_iregs(block);

	if (jump || desc->in_delay_slot())
	{
		generate_update_cycles(block, compiler, uml::mem(&m_sh2_state->pc), true);
		UML_HASHJMP(block, 0, mem(&m_sh2_state->pc), *m_nocode);
		return;
	}

	const uml::code_label cont = compiler.labelnum++;
	UML_CMP(block, mem(&m_sh2_state->pc), desc->pc + desc->length);
	UML_JMPc(block, COND_E, cont);
	compiler_state side(compiler);
	generate_update_cycles(block, side, uml::mem(&m_sh2_state->pc), true);
	UML_HASHJMP(block, 0, mem(&m_sh2_state->pc), *m_nocode);
	compiler.labelnum = side.labelnum;
	UML_LABEL(block, cont);
	UML_MAPVAR(block, MAPVAR_CYCLES, compiler.cycles);
}

void sh2a_device::generate_verify(drcuml_block &block, const opcode_desc *desc)
{
	auto buf = std::make_unique<u8[]>(sizeof(verify_record));
	auto &r = *new (buf.get()) verify_record;
	r.cpu = this;
	r.count = 0;
	for (const opcode_desc *d = desc; d; d = d->next())
	{
		r.count++;
		if (d->end_sequence())
			break;
	}
	m_drc_records.emplace_back(std::move(buf));

	UML_MOV(block, mem(&m_sh2_state->pc), desc->pc);
	save_fast_iregs(block);
	UML_CALLC(block, cfunc_verify, &r);
	load_fast_iregs(block);
}

bool sh2a_device::generate_opcode(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint32_t ovrpc)
{
	if (!desc->in_delay_slot())
	{
		if (m_verify && (!m_vprev || m_vprev->end_sequence() || m_vprev->next() != desc || desc == m_vhead))
			generate_verify(block, desc);
		m_vprev = desc;
	}

	const u16 op = desc->opptr;
	const u16 ext = m_pr16(desc->physpc + 2);
	const op_info info = classify(op, ext);

	if (info.mode == OP_BASE)
	{
		if (op == 0xaffe && !desc->in_delay_slot() && ext == 0x0009)
			UML_MOV(block, mem(&m_sh2_state->icount), 0);
		return sh_common_execution::generate_opcode(block, compiler, desc, ovrpc);
	}

	if (info.mode == OP_INTERP || (desc->in_delay_slot() && info.noslot))
		generate_interp(block, compiler, desc, ovrpc, info.branch);
	else
		generate_native(block, compiler, desc, ext);
	return true;
}

void sh2a_device::generate_native(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t ext)
{
	const u16 op = desc->opptr;
	const int n = (op >> 8) & 15, m = (op >> 4) & 15;
	const bool slot = desc->in_delay_slot();
	const u32 next = desc->pc + desc->length;
	auto &sr = m_sh2_state->sr;

	const auto update = [&] () { if (!slot) generate_update_cycles(block, compiler, next, true); };
	const auto set_t = [&] (uml::parameter bit) {
		UML_AND(block, mem(&sr), mem(&sr), ~SH_T);
		UML_OR(block, mem(&sr), mem(&sr), bit);
	};

	switch (op >> 12)
	{
	case 0x0:
		switch (op & 0xff)
		{
		case 0x83:
			return;
		case 0x68:
			UML_XOR(block, mem(&sr), mem(&sr), SH_T);
			return;
		case 0x39:
			UML_AND(block, I0, mem(&sr), SH_T);
			UML_XOR(block, R32(n), I0, 1);
			return;
		case 0x4a: UML_MOV(block, R32(n), mem(&m_ns->tbr)); return;
		case 0x5a: UML_MOV(block, R32(n), mem(&m_ns->fpul)); return;
		case 0x6a: UML_MOV(block, R32(n), mem(&m_ns->fpscr)); return;
		case 0x6b:
			UML_MOV(block, mem(&m_sh2_state->target), mem(&m_sh2_state->pr));
			generate_branch(block, compiler);
			return;
		case 0x7b:
			UML_MOV(block, R32(0), R32(n));
			UML_MOV(block, mem(&m_sh2_state->target), mem(&m_sh2_state->pr));
			generate_branch(block, compiler);
			return;
		}
		{
			const u32 imm = sext20(((op >> 4) & 0xf) << 16 | ext);
			UML_MOV(block, R32(n), (op & 1) ? imm << 8 : imm);
		}
		return;

	case 0x3:
		if ((op & 0xf) == 0x1)
		{
			const u32 d = ext & 0xfff;
			switch (ext >> 12)
			{
			case 0x0: UML_ADD(block, I0, R32(n), d); UML_MOV(block, I1, R32(m)); UML_CALLH(block, *m_write8); break;
			case 0x1: UML_ADD(block, I0, R32(n), d * 2); UML_MOV(block, I1, R32(m)); UML_CALLH(block, *m_write16); break;
			case 0x2: UML_ADD(block, I0, R32(n), d * 4); UML_MOV(block, I1, R32(m)); UML_CALLH(block, *m_write32); break;
			case 0x4: UML_ADD(block, I0, R32(m), d); UML_CALLH(block, *m_read8); UML_SEXT(block, R32(n), I0, SIZE_BYTE); break;
			case 0x5: UML_ADD(block, I0, R32(m), d * 2); UML_CALLH(block, *m_read16); UML_SEXT(block, R32(n), I0, SIZE_WORD); break;
			case 0x6: UML_ADD(block, I0, R32(m), d * 4); UML_CALLH(block, *m_read32); UML_MOV(block, R32(n), I0); break;
			case 0x8: UML_ADD(block, I0, R32(m), d); UML_CALLH(block, *m_read8); UML_AND(block, R32(n), I0, 0xff); break;
			case 0x9: UML_ADD(block, I0, R32(m), d * 2); UML_CALLH(block, *m_read16); UML_AND(block, R32(n), I0, 0xffff); break;
			}
			update();
			return;
		}
		else
		{
			const int bit = (op >> 4) & 7;
			const u32 mask = 1 << bit;
			const int sub = ext >> 12;
			UML_ADD(block, I2, R32(n), ext & 0xfff);
			UML_MOV(block, I0, I2);
			UML_CALLH(block, *m_read8);
			switch (sub)
			{
			case 0x0:
			case 0x1:
			case 0x2:
				if (sub == 0)
					UML_AND(block, I1, I0, ~mask);
				else if (sub == 1)
					UML_OR(block, I1, I0, mask);
				else
				{
					UML_AND(block, I3, mem(&sr), SH_T);
					UML_SHL(block, I3, I3, bit);
					UML_AND(block, I1, I0, ~mask);
					UML_OR(block, I1, I1, I3);
				}
				UML_MOV(block, I0, I2);
				UML_CALLH(block, *m_write8);
				break;
			default:
				UML_SHR(block, I0, I0, bit);
				UML_AND(block, I0, I0, 1);
				if (sub >= 0xb)
					UML_XOR(block, I0, I0, 1);
				switch (sub)
				{
				case 0x3: case 0xb: set_t(uml::I0); break;
				case 0x4: case 0xc: UML_OR(block, I0, I0, ~SH_T); UML_AND(block, mem(&sr), mem(&sr), I0); break;
				case 0x5: case 0xd: UML_OR(block, mem(&sr), mem(&sr), I0); break;
				case 0x6: UML_XOR(block, mem(&sr), mem(&sr), I0); break;
				}
				break;
			}
			update();
			return;
		}

	case 0x4:
		switch (op & 0xf)
		{
		case 0xc:
		case 0xd:
		{
			const uml::code_label neg = compiler.labelnum++, zero = compiler.labelnum++, done = compiler.labelnum++;
			UML_MOV(block, I0, R32(m));
			UML_AND(block, I1, I0, 0x1f);
			UML_TEST(block, I0, 0x80000000);
			UML_JMPc(block, COND_NZ, neg);
			UML_SHL(block, R32(n), R32(n), I1);
			UML_JMP(block, done);
			UML_LABEL(block, neg);
			UML_CMP(block, I1, 0);
			UML_JMPc(block, COND_E, zero);
			UML_SUB(block, I1, 32, I1);
			if ((op & 0xf) == 0xc)
				UML_SAR(block, R32(n), R32(n), I1);
			else
				UML_SHR(block, R32(n), R32(n), I1);
			UML_JMP(block, done);
			UML_LABEL(block, zero);
			if ((op & 0xf) == 0xc)
				UML_SAR(block, R32(n), R32(n), 31);
			else
				UML_MOV(block, R32(n), 0);
			UML_LABEL(block, done);
			return;
		}
		}
		switch (op & 0xff)
		{
		case 0x4a: UML_MOV(block, mem(&m_ns->tbr), R32(n)); return;
		case 0x4b:
			UML_MOV(block, mem(&m_sh2_state->target), R32(n));
			UML_MOV(block, mem(&m_sh2_state->pr), next);
			generate_branch(block, compiler);
			return;
		case 0x5a: UML_MOV(block, mem(&m_ns->fpul), R32(n)); return;
		case 0x6a:
			UML_AND(block, I0, R32(n), FPSCR_MASK);
			UML_OR(block, mem(&m_ns->fpscr), I0, FPSCR_DN);
			return;
		case 0x52:
		case 0x62:
			UML_SUB(block, R32(n), R32(n), 4);
			UML_MOV(block, I0, R32(n));
			UML_MOV(block, I1, mem((op & 0xff) == 0x52 ? &m_ns->fpul : &m_ns->fpscr));
			UML_CALLH(block, *m_write32);
			update();
			return;
		case 0x56:
		case 0x66:
			UML_MOV(block, I0, R32(n));
			UML_CALLH(block, *m_read32);
			if ((op & 0xff) == 0x56)
				UML_MOV(block, mem(&m_ns->fpul), I0);
			else
			{
				UML_AND(block, I0, I0, FPSCR_MASK);
				UML_OR(block, mem(&m_ns->fpscr), I0, FPSCR_DN);
			}
			UML_ADD(block, R32(n), R32(n), 4);
			update();
			return;
		case 0x80:
			UML_MULULW(block, R32(n), R32(0), R32(n));
			return;
		case 0x81:
		case 0x85:
		{
			const u32 lim = (op & 0xff) == 0x81 ? 0xff : 0xffff;
			const uml::code_label skip = compiler.labelnum++;
			UML_CMP(block, R32(n), lim);
			UML_JMPc(block, COND_BE, skip);
			UML_MOV(block, R32(n), lim);
			UML_OR(block, mem(&sr), mem(&sr), SR_CS);
			UML_LABEL(block, skip);
			return;
		}
		case 0x91:
		case 0x95:
		{
			const u32 hi = (op & 0xff) == 0x91 ? 0x7f : 0x7fff;
			const uml::code_label low = compiler.labelnum++, done = compiler.labelnum++;
			UML_CMP(block, R32(n), hi);
			UML_JMPc(block, COND_LE, low);
			UML_MOV(block, R32(n), hi);
			UML_OR(block, mem(&sr), mem(&sr), SR_CS);
			UML_JMP(block, done);
			UML_LABEL(block, low);
			UML_CMP(block, R32(n), ~hi);
			UML_JMPc(block, COND_GE, done);
			UML_MOV(block, R32(n), ~hi);
			UML_OR(block, mem(&sr), mem(&sr), SR_CS);
			UML_LABEL(block, done);
			return;
		}
		case 0x84:
		case 0x94:
		{
			const uml::code_label fast = compiler.labelnum++, done = compiler.labelnum++;
			const uml::code_label slow = compiler.labelnum++;
			UML_CMP(block, R32(0), 0);
			UML_JMPc(block, COND_E, slow);
			if ((op & 0xff) == 0x94)
			{
				UML_CMP(block, R32(0), 0xffffffff);
				UML_JMPc(block, COND_NE, fast);
				UML_CMP(block, R32(n), 0x80000000);
				UML_JMPc(block, COND_E, slow);
				UML_LABEL(block, fast);
				UML_DIVS(block, R32(n), I0, R32(n), R32(0));
			}
			else
			{
				UML_LABEL(block, fast);
				UML_DIVU(block, R32(n), I0, R32(n), R32(0));
			}
			UML_JMP(block, done);
			UML_LABEL(block, slow);
			compiler_state side(compiler);
			generate_interp(block, side, desc, SH_OVRPC_NONE, true);
			compiler.labelnum = side.labelnum;
			UML_LABEL(block, done);
			UML_MAPVAR(block, MAPVAR_CYCLES, compiler.cycles);
			return;
		}
		case 0x8b: case 0x9b: case 0xab:
		{
			const int size = 1 << ((op >> 4) & 3);
			UML_MOV(block, I0, R32(n));
			UML_MOV(block, I1, R32(0));
			UML_CALLH(block, size == 1 ? *m_write8 : size == 2 ? *m_write16 : *m_write32);
			UML_ADD(block, R32(n), R32(n), size);
			update();
			return;
		}
		case 0xcb: case 0xdb: case 0xeb:
		{
			const int sz = 1 << ((op >> 4) & 3);
			UML_SUB(block, R32(n), R32(n), sz);
			UML_MOV(block, I0, R32(n));
			UML_CALLH(block, sz == 1 ? *m_read8 : sz == 2 ? *m_read16 : *m_read32);
			if (sz == 4)
				UML_MOV(block, R32(0), I0);
			else
				UML_SEXT(block, R32(0), I0, sz == 1 ? SIZE_BYTE : SIZE_WORD);
			update();
			return;
		}
		case 0xf0: case 0xf1: case 0xf4: case 0xf5:
		{
			const auto reg = [&] (int i) { return i == 15 ? uml::mem(&m_sh2_state->pr) : R32(i); };
			const auto push = [&] (int i) {
				UML_SUB(block, R32(15), R32(15), 4);
				UML_MOV(block, I0, R32(15));
				UML_MOV(block, I1, reg(i));
				UML_CALLH(block, *m_write32);
			};
			const auto pop = [&] (int i) {
				UML_MOV(block, I0, R32(15));
				UML_CALLH(block, *m_read32);
				UML_ADD(block, R32(15), R32(15), 4);
				UML_MOV(block, reg(i), I0);
			};
			switch (op & 0xff)
			{
			case 0xf1: for (int i = n; i >= 0; i--) push(i); break;
			case 0xf5: for (int i = 0; i <= n; i++) pop(i); break;
			case 0xf0: push(15); for (int i = 14; i >= n; i--) push(i); break;
			case 0xf4: for (int i = n; i <= 14; i++) pop(i); pop(15); break;
			}
			update();
			return;
		}
		}
		return;

	case 0x8:
		if (((op >> 8) & 0xf) == 0x3)
		{
			UML_ADD(block, I0, mem(&m_ns->tbr), (op & 0xff) * 4);
			UML_CALLH(block, *m_read32);
			UML_MOV(block, mem(&m_sh2_state->target), I0);
			UML_MOV(block, mem(&m_sh2_state->pr), next);
			generate_branch(block, compiler);
			return;
		}
		else
		{
			const int r = (op >> 4) & 15;
			const int bit = op & 7;
			const u32 mask = 1 << bit;
			switch ((BIT(op, 8) << 1) | BIT(op, 3))
			{
			case 0: UML_AND(block, R32(r), R32(r), ~mask); break;
			case 1: UML_OR(block, R32(r), R32(r), mask); break;
			case 2:
				UML_AND(block, I0, mem(&sr), SH_T);
				UML_SHL(block, I0, I0, bit);
				UML_AND(block, R32(r), R32(r), ~mask);
				UML_OR(block, R32(r), R32(r), I0);
				break;
			case 3:
				UML_SHR(block, I0, R32(r), bit);
				UML_AND(block, I0, I0, 1);
				set_t(uml::I0);
				break;
			}
			return;
		}
	}
}

bool sh2a_device::generate_group_0_RTE(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t opcode, int in_delay_slot, uint32_t ovrpc)
{
	UML_MOV(block, I0, R32(15));
	UML_CALLH(block, *m_read32);
	UML_MOV(block, mem(&m_sh2_state->target), I0);
	UML_ADD(block, R32(15), R32(15), 4);

	UML_MOV(block, I0, R32(15));
	UML_CALLH(block, *m_read32);
	UML_AND(block, mem(&m_sh2_state->sr), I0, SR_MASK);
	UML_ADD(block, R32(15), R32(15), 4);
	UML_MOV(block, mem(&m_ns->test_irq), 1);

	generate_delay_slot(block, compiler, desc, SH_OVRPC_DYNAMIC);

	generate_branch(block, compiler);
	return true;
}

bool sh2a_device::generate_group_4_LDCSR(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t opcode, int in_delay_slot, uint32_t ovrpc)
{
	UML_AND(block, mem(&m_sh2_state->sr), R32(REG_N), SR_MASK);
	UML_MOV(block, mem(&m_ns->test_irq), 1);
	if (!in_delay_slot)
		generate_update_cycles(block, compiler, desc->pc + 2, true);
	return true;
}

bool sh2a_device::generate_group_4_LDCMSR(drcuml_block &block, compiler_state &compiler, const opcode_desc *desc, uint16_t opcode, int in_delay_slot, uint32_t ovrpc)
{
	UML_MOV(block, I0, R32(REG_N));
	UML_CALLH(block, *m_read32);
	UML_ADD(block, R32(REG_N), R32(REG_N), 4);
	UML_AND(block, mem(&m_sh2_state->sr), I0, SR_MASK);
	UML_MOV(block, mem(&m_ns->test_irq), 1);
	if (!in_delay_slot)
		generate_update_cycles(block, compiler, desc->pc + 2, true);
	return true;
}

u32 sh2a_device::vread(offs_t a, int size)
{
	if (m_vread_pos < m_vreads_d.size() && m_vreads_d[m_vread_pos].addr == a && m_vreads_d[m_vread_pos].size == size)
		return m_vreads_d[m_vread_pos++].data;

	u32 v;
	{
		auto dis = machine().disable_side_effects();
		v = size == 1 ? m_program->read_byte(a) : size == 2 ? m_program->read_word(a) : m_program->read_dword(a);
	}
	for (int i = 0; i < size && !m_voverlay.empty(); i++)
	{
		const auto it = m_voverlay.find(a + i);
		if (it != m_voverlay.end())
		{
			const int shift = (size - 1 - i) * 8;
			v = (v & ~(0xffU << shift)) | (u32(it->second) << shift);
		}
	}
	return v;
}

void sh2a_device::vwrite(offs_t a, u32 d, int size)
{
	if (m_vmode == V_INTERP)
	{
		m_vwrites_i.push_back({ a, d, size });
		for (int i = 0; i < size; i++)
			m_voverlay[a + i] = u8(d >> ((size - 1 - i) * 8));
		return;
	}

	m_vwrites_d.push_back({ a, d, size });
	switch (size)
	{
	case 1: m_program->write_byte(a, d); break;
	case 2: m_program->write_word(a, d); break;
	default: m_program->write_dword(a, d); break;
	}
}

u8 sh2a_device::read_byte(offs_t a)
{
	if (a < 0x40000000)
		a &= m_am;
	if (m_vmode == V_OFF)
		return m_program->read_byte(a);
	if (m_vmode == V_INTERP)
		return vread(a, 1);
	const u8 v = m_program->read_byte(a);
	m_vreads_d.push_back({ a, v, 1 });
	return v;
}

u16 sh2a_device::read_word(offs_t a)
{
	if (a < 0x40000000)
		a &= m_am;
	if (m_vmode == V_OFF)
		return m_program->read_word(a);
	if (m_vmode == V_INTERP)
		return vread(a, 2);
	const u16 v = m_program->read_word(a);
	m_vreads_d.push_back({ a, v, 2 });
	return v;
}

u32 sh2a_device::read_long(offs_t a)
{
	if (a < 0x40000000)
		a &= m_am;
	if (m_vmode == V_OFF)
		return m_program->read_dword(a);
	if (m_vmode == V_INTERP)
		return vread(a, 4);
	const u32 v = m_program->read_dword(a);
	m_vreads_d.push_back({ a, v, 4 });
	return v;
}

void sh2a_device::write_byte(offs_t a, u8 d)
{
	if (a < 0x40000000)
		a &= m_am;
	if (m_vmode != V_OFF)
		vwrite(a, d, 1);
	else
		m_program->write_byte(a, d);
}

void sh2a_device::write_word(offs_t a, u16 d)
{
	if (a < 0x40000000)
		a &= m_am;
	if (m_vmode != V_OFF)
		vwrite(a, d, 2);
	else
		m_program->write_word(a, d);
}

void sh2a_device::write_long(offs_t a, u32 d)
{
	if (a < 0x40000000)
		a &= m_am;
	if (m_vmode != V_OFF)
		vwrite(a, d, 4);
	else
		m_program->write_dword(a, d);
}

sh2a_device::vstate sh2a_device::vcapture() const
{
	const auto &st = *m_sh2_state;
	vstate s;
	std::copy_n(st.r, 16, s.r);
	s.pc = st.pc;
	s.pr = st.pr;
	s.sr = st.sr;
	s.gbr = st.gbr;
	s.vbr = st.vbr;
	s.mach = st.mach;
	s.macl = st.macl;
	s.delay = st.m_delay;
	s.tbr = m_ns->tbr;
	s.fpscr = m_ns->fpscr;
	s.fpul = m_ns->fpul;
	std::copy_n(m_ns->fr, 16, s.fr);
	s.bn = m_bn;
	s.sleep = st.sleep_mode;
	s.icount = st.icount;
	s.test_irq = m_test_irq;
	s.ns_test_irq = m_ns->test_irq;
	s.ppc = m_ppc;
	s.slot = m_slot;
	s.banks.assign(m_bank.get(), m_bank.get() + m_banks);
	return s;
}

void sh2a_device::vrestore(const vstate &s)
{
	auto &st = *m_sh2_state;
	std::copy_n(s.r, 16, st.r);
	st.pc = s.pc;
	st.pr = s.pr;
	st.sr = s.sr;
	st.gbr = s.gbr;
	st.vbr = s.vbr;
	st.mach = s.mach;
	st.macl = s.macl;
	st.m_delay = s.delay;
	m_ns->tbr = s.tbr;
	m_ns->fpscr = s.fpscr;
	m_ns->fpul = s.fpul;
	std::copy_n(s.fr, 16, m_ns->fr);
	m_bn = s.bn;
	st.sleep_mode = s.sleep;
	st.icount = s.icount;
	m_test_irq = s.test_irq;
	m_ns->test_irq = s.ns_test_irq;
	m_ppc = s.ppc;
	m_slot = s.slot;
	std::copy(s.banks.begin(), s.banks.end(), m_bank.get());
}

void sh2a_device::vstep()
{
	auto &st = *m_sh2_state;
	const u32 pc = st.pc;
	m_ppc = pc;
	const u16 op = m_cache32.read_word(pc >= 0x40000000 ? pc : pc & m_am);
	m_slot = st.m_delay != 0;
	if (m_slot)
	{
		st.pc = st.m_delay;
		st.m_delay = 0;
	}
	else
		st.pc += 2;
	execute_a(op);
}

void sh2a_device::drc_verify_start(const void *param)
{
	verify_check();
	if (machine().time() < m_vfrom)
		return;

	m_vreads_d.clear();
	m_vwrites_d.clear();
	m_vstart = vcapture();
	m_vcount = static_cast<const verify_record *>(param)->count;
	m_vmode = V_DRC;
	m_vpending = true;
	m_vseqs++;
}

void sh2a_device::verify_check()
{
	if (!m_vpending)
		return;
	m_vpending = false;
	m_vmode = V_OFF;

	const vstate drc = vcapture();
	auto &st = *m_sh2_state;

	vrestore(m_vstart);
	m_vwrites_i.clear();
	m_voverlay.clear();
	m_vread_pos = 0;
	m_vmode = V_INTERP;
	for (u32 i = 0; i < m_vcount; i++)
	{
		do
			vstep();
		while (st.m_delay);
		if (st.pc == drc.pc || st.sleep_mode == 1)
			break;
	}
	m_vmode = V_OFF;
	const vstate ref = vcapture();
	vrestore(drc);

	std::string diff;
	const auto cmp = [&diff] (const char *name, u32 d, u32 i) { if (d != i) diff += util::string_format(" %s %08x/%08x", name, d, i); };
	cmp("pc", drc.pc, ref.pc);
	for (int i = 0; i < 16; i++)
		cmp(util::string_format("r%d", i).c_str(), drc.r[i], ref.r[i]);
	cmp("pr", drc.pr, ref.pr);
	cmp("sr", drc.sr, ref.sr);
	cmp("gbr", drc.gbr, ref.gbr);
	cmp("vbr", drc.vbr, ref.vbr);
	cmp("mach", drc.mach, ref.mach);
	cmp("macl", drc.macl, ref.macl);
	cmp("tbr", drc.tbr, ref.tbr);
	cmp("fpscr", drc.fpscr, ref.fpscr);
	cmp("fpul", drc.fpul, ref.fpul);
	for (int i = 0; i < 16; i++)
		cmp(util::string_format("fr%d", i).c_str(), drc.fr[i], ref.fr[i]);
	cmp("bn", drc.bn, ref.bn);
	cmp("sleep", drc.sleep, ref.sleep);
	if (drc.banks != ref.banks)
		diff += " banks";
	if (m_vread_pos != m_vreads_d.size())
		diff += util::string_format(" reads %d/%d", m_vreads_d.size(), m_vread_pos);
	if (m_vwrites_d != m_vwrites_i)
	{
		diff += util::string_format(" writes %d/%d", m_vwrites_d.size(), m_vwrites_i.size());
		const auto show = [] (const std::vector<vaccess> &v, size_t i) {
			return i < v.size() ? util::string_format("%08x:%d=%x", v[i].addr, v[i].size, v[i].data) : std::string("-");
		};
		for (size_t i = 0; i < std::max(m_vwrites_d.size(), m_vwrites_i.size()) && i < 8; i++)
			diff += util::string_format(" [%s %s]", show(m_vwrites_d, i), show(m_vwrites_i, i));
	}

	if (!diff.empty())
	{
		if (m_vfails < 200)
			osd_printf_info("%s: sequence %08x (drc/interp):%s\n", tag(), m_vstart.pc, diff);
		m_vfails++;
	}
}
