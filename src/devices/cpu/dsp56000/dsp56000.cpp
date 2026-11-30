// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay, superctr

/*
 * An emulation of the Motorola DSP56000/DSP56001.
 *
 * The instruction engine is the DSP563xx one, run with 16-bit addresses
 * and the 56000's instruction set.
 *
 * Sources:
 *   - http://www.bitsavers.org/components/motorola/56000/1990_DSP56000_DSP56001_Users_Manual.pdf
 *   - DSP56000 Digital Signal Processor Family Manual (DSP56KFAMUM/AD)
 *
 * TODO:
 *   - DSP56000 mask-programmed P ROM (modelled as the DSP56001's P RAM)
 *   - instruction timing (one instruction cycle a word plus one for a change of flow)
 *   - wait states from BCR
 *   - SSI and SCI (registers only)
 *   - trace mode, STOP recovery timing
 *   - mode 3 internal program RAM disable is modelled, the pipeline is not
 */

#include "emu.h"
#include "dsp56000.h"
#include "dsp56000d.h"

#include <cmath>

//#define VERBOSE (LOG_GENERAL)

#include "logmacro.h"

DEFINE_DEVICE_TYPE(DSP56000, dsp56000_device, "dsp56000", "Motorola DSP56000")
DEFINE_DEVICE_TYPE(DSP56001, dsp56001_device, "dsp56001", "Motorola DSP56001")

static const u32 bootrom[0x20] = {
	0x62f400, 0x00ffe9, 0x61f400, 0x00c000, 0x300000, 0x07e18c, 0x200037, 0x0e0009,
	0x0040f9, 0x060082, 0x00001b, 0x0e6012, 0x060380, 0x000010, 0x07d98a, 0x0608a0,
	0x200022, 0x0c001b, 0x0aa020, 0x0aa983, 0x000017, 0x00008c, 0x0c001c, 0x0a6280,
	0x000013, 0x54f000, 0x00ffeb, 0x07588c, 0x0502ba, 0x0000b9, 0x0c0000, 0x000000,
};

enum : u8
{
	SR_LF = 0x80,
	SR_T  = 0x20,
};

enum : u8
{
	HCR_HRIE = 0x01,
	HCR_HTIE = 0x02,
	HCR_HCIE = 0x04,
	HCR_HF2  = 0x08,
	HCR_HF3  = 0x10,

	HSR_HRDF = 0x01,
	HSR_HTDE = 0x02,
	HSR_HCP  = 0x04,
	HSR_HF0  = 0x08,
	HSR_HF1  = 0x10,
	HSR_DMA  = 0x80,

	ICR_RREQ = 0x01,
	ICR_TREQ = 0x02,
	ICR_HF0  = 0x08,
	ICR_HF1  = 0x10,
	ICR_HM   = 0x60,
	ICR_INIT = 0x80,

	CVR_HC   = 0x80,

	ISR_RXDF = 0x01,
	ISR_TXDE = 0x02,
	ISR_TRDY = 0x04,
	ISR_HF2  = 0x08,
	ISR_HF3  = 0x10,
	ISR_DMA  = 0x40,
	ISR_HREQ = 0x80,
};

dsp56000_device_base::dsp56000_device_base(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock)
	: dsp563xx_device(mconfig, type, tag, owner, clock,
					  address_map_constructor(FUNC(dsp56000_device_base::p_map), this),
					  address_map_constructor(FUNC(dsp56000_device_base::x_map), this),
					  address_map_constructor(FUNC(dsp56000_device_base::y_map), this))
	, m_pram(*this, "pram", 0x200 * 4, ENDIANNESS_LITTLE)
	, m_p_view(*this, "p_view")
	, m_xrom_view(*this, "xrom_view")
	, m_yrom_view(*this, "yrom_view")
	, m_portb_r(*this, 0)
	, m_portb_w(*this)
	, m_portc_r(*this, 0)
	, m_portc_w(*this)
	, m_hreq_w(*this)
	, m_mode(0)
{
	m_dsp56000 = true;
	m_amask = 0xffff;
}

dsp56000_device::dsp56000_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: dsp56000_device_base(mconfig, DSP56000, tag, owner, clock)
{
}

dsp56001_device::dsp56001_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: dsp56000_device_base(mconfig, DSP56001, tag, owner, clock)
{
}

void dsp56000_device_base::p_map(address_map &map)
{
	map.global_mask(0xffff);
	map(0x0000, 0x01ff).view(m_p_view);
	m_p_view[0](0x0000, 0x01ff).ram().share(m_pram);
	m_p_view[1](0x0000, 0x01ff).rw(FUNC(dsp56000_device_base::boot_p_r), FUNC(dsp56000_device_base::boot_p_w));
}

void dsp56000_device_base::x_map(address_map &map)
{
	map.global_mask(0xffff);
	map(0x0000, 0x00ff).ram();
	map(0x0100, 0x01ff).view(m_xrom_view);
	m_xrom_view[0](0x0100, 0x01ff).lr32(NAME([this] (offs_t offset) { return m_xrom[offset]; }));
	map(0xffc0, 0xffff).rw(FUNC(dsp56000_device_base::periph_r), FUNC(dsp56000_device_base::periph_w));
}

void dsp56000_device_base::y_map(address_map &map)
{
	map.global_mask(0xffff);
	map(0x0000, 0x00ff).ram();
	map(0x0100, 0x01ff).view(m_yrom_view);
	m_yrom_view[0](0x0100, 0x01ff).lr32(NAME([this] (offs_t offset) { return m_yrom[offset]; }));
}

void dsp56000_device_base::device_start()
{
	dsp563xx_device::device_start();

	for(int i = 0; i < 0x80; i++) {
		u8 u = ~(0x80 | i);
		int e = BIT(u, 4, 3);
		int m = BIT(u, 0, 4);
		int mag = (((m << 3) + 0x84) << e) - 0x84;
		m_xrom[i] = (mag >> 2) << 10;
	}
	for(int i = 0x80; i < 0x100; i++) {
		u8 a = i ^ 0x55;
		int e = BIT(a, 4, 3);
		int m = BIT(a, 0, 4);
		int mag = e ? ((m << 4) + 0x108) << (e - 1) : (m << 4) + 8;
		m_xrom[i] = (mag >> 3) << 11;
	}
	for(int i = 0; i < 0x100; i++) {
		s32 v = s32(std::lround(std::sin(2 * M_PI * i / 256) * 0x800000));
		m_yrom[i] = std::min(v, 0x7fffff) & 0xffffff;
	}

	save_item(NAME(m_cur_omr));
	save_item(NAME(m_omr_delay));
	save_item(NAME(m_pbc));
	save_item(NAME(m_pcc));
	save_item(NAME(m_pbddr));
	save_item(NAME(m_pcddr));
	save_item(NAME(m_pbd));
	save_item(NAME(m_pcd));
	save_item(NAME(m_bcr));
	save_item(NAME(m_ipr));
	save_item(NAME(m_cra));
	save_item(NAME(m_crb));
	save_item(NAME(m_ssisr));
	save_item(NAME(m_ssi_tx));
	save_item(NAME(m_scr_l));
	save_item(NAME(m_scr_h));
	save_item(NAME(m_ssr));
	save_item(NAME(m_sccr));
	save_item(NAME(m_hcr));
	save_item(NAME(m_hsr));
	save_item(NAME(m_icr));
	save_item(NAME(m_cvr));
	save_item(NAME(m_isr));
	save_item(NAME(m_ivr));
	save_item(NAME(m_hrx));
	save_item(NAME(m_htx));
	save_item(NAME(m_txh));
	save_item(NAME(m_txm));
	save_item(NAME(m_txl));
	save_item(NAME(m_rxh));
	save_item(NAME(m_rxm));
	save_item(NAME(m_rxl));
	save_item(NAME(m_host_tx_full));
	save_item(NAME(m_dsp_tx_full));
	save_item(NAME(m_hreq));
	save_item(NAME(m_irqa));
	save_item(NAME(m_irqb));
	save_item(NAME(m_nmi));
	save_item(NAME(m_irqa_edge));
	save_item(NAME(m_irqb_edge));
	save_item(NAME(m_nmi_edge));
	save_item(NAME(m_swi));
	save_item(NAME(m_illegal));
	save_item(NAME(m_stack_error));
	save_item(NAME(m_wait));
	save_item(NAME(m_stop));
	save_item(NAME(m_fast));
	save_item(NAME(m_fast_vector));
	save_item(NAME(m_fast_return));
	save_item(NAME(m_fast_sp));
	save_item(NAME(m_fast_level));

	m_irqa = m_irqb = m_nmi = CLEAR_LINE;
	m_hreq = -1;
}

void dsp56000_device_base::device_reset()
{
	dsp563xx_device::device_reset();

	std::fill(m_m.begin(), m_m.end(), 0xffff);
	m_omr = m_mode;
	m_emr = 0;
	m_mr = 0x03;
	m_ccr = 0;
	m_sp = 0;
	m_pc = get_reset_vector();

	m_irqa_edge = m_irqb_edge = m_nmi_edge = false;
	m_swi = m_illegal = m_stack_error = false;
	m_wait = m_stop = false;
	m_fast = false;
	m_fast_vector = 0;
	m_fast_return = 0;
	m_fast_sp = 0;
	m_fast_level = 0;
	m_prev_sp = 0;

	m_icr = 0x00;
	m_cvr = 0x12;
	m_ivr = 0x0f;
	m_hcr = 0;
	m_hsr = HSR_HTDE;
	m_isr = ISR_TXDE | ISR_TRDY;
	m_hrx = m_htx = 0;
	m_txh = m_txm = m_txl = 0;
	m_rxh = m_rxm = m_rxl = 0;
	m_host_tx_full = m_dsp_tx_full = false;

	reset_peripherals();
	m_omr_delay = 0;
	update_omr();
}

void dsp56000_device_base::reset_peripherals()
{
	m_pbc = m_pcc = 0;
	m_pbddr = m_pcddr = 0;
	m_pbd = m_pcd = 0;
	m_bcr = 0xffff;
	m_ipr = 0;
	m_cra = m_crb = 0;
	m_ssisr = 0;
	m_ssi_tx = 0;
	m_scr_l = m_scr_h = 0;
	m_ssr = 0x03;
	m_sccr = 0;
	m_hcr = 0;
	m_hsr = (m_hsr & (HSR_HF0 | HSR_HF1)) | (m_dsp_tx_full ? 0 : HSR_HTDE);
	update_hi();
}

u32 dsp56000_device_base::get_reset_vector() const
{
	return (m_omr & 3) == 2 ? 0xe000 : 0x0000;
}

void dsp56000_device_base::update_omr()
{
	m_cur_omr = m_omr;
	switch(m_omr & 3) {
	case 0: case 2: m_p_view.select(0); break;
	case 1: m_p_view.select(1); break;
	case 3: m_p_view.disable(); break;
	}
	if(BIT(m_omr, 2)) {
		m_xrom_view.select(0);
		m_yrom_view.select(0);
	} else {
		m_xrom_view.disable();
		m_yrom_view.disable();
	}
}

u32 dsp56000_device_base::boot_p_r(offs_t offset)
{
	return bootrom[offset & 0x1f];
}

void dsp56000_device_base::boot_p_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_pram[offset]);
	m_pram[offset] &= 0xffffff;
}

std::unique_ptr<util::disasm_interface> dsp56000_device_base::create_disassembler()
{
	return std::make_unique<dsp56000_disassembler>();
}

void dsp56000_device_base::exec_illegal()
{
	m_illegal = true;
}

void dsp56000_device_base::exec_trap()
{
	m_swi = true;
}

void dsp56000_device_base::exec_wait()
{
	m_wait = true;
}

void dsp56000_device_base::exec_stop()
{
	m_stop = true;
}

void dsp56000_device_base::exec_reset()
{
	reset_peripherals();
}

void dsp56000_device_base::execute_set_input(int inputnum, int state)
{
	switch(inputnum) {
	case IRQA_LINE:
		if(state != CLEAR_LINE && m_irqa == CLEAR_LINE)
			m_irqa_edge = true;
		m_irqa = state;
		break;
	case IRQB_LINE:
		if(state != CLEAR_LINE && m_irqb == CLEAR_LINE)
			m_irqb_edge = true;
		m_irqb = state;
		break;
	case NMI_LINE:
		if(state != CLEAR_LINE && m_nmi == CLEAR_LINE)
			m_nmi_edge = true;
		m_nmi = state;
		break;
	}
}

u8 dsp56000_device_base::ipl(int shift) const
{
	return BIT(m_ipr, shift, 2);
}

void dsp56000_device_base::enter_interrupt(u8 vector, u8 level)
{
	m_wait = false;
	m_stop = false;
	m_fast = true;
	m_fast_vector = vector;
	m_fast_level = level;
	m_fast_return = m_pc;
	m_fast_sp = m_sp;
	m_pc = vector;
}

bool dsp56000_device_base::take_interrupt()
{
	if(m_illegal) {
		m_illegal = false;
		enter_interrupt(0x3e, 3);
		return true;
	}
	if(m_nmi_edge) {
		m_nmi_edge = false;
		enter_interrupt(0x1e, 3);
		return true;
	}
	if(m_stack_error) {
		m_stack_error = false;
		enter_interrupt(0x02, 3);
		return true;
	}
	if(m_swi) {
		m_swi = false;
		enter_interrupt(0x06, 3);
		return true;
	}

	int mask = m_mr & 3;
	int best_level = -1;
	u8 best_vector = 0;
	auto consider = [&] (int ipl_bits, u8 vector) {
		int level = ipl_bits - 1;
		if(ipl_bits && level >= mask && level > best_level) {
			best_level = level;
			best_vector = vector;
		}
	};

	if(BIT(m_ipr, 2) ? m_irqa_edge : m_irqa != CLEAR_LINE)
		consider(ipl(0), 0x08);
	if(BIT(m_ipr, 5) ? m_irqb_edge : m_irqb != CLEAR_LINE)
		consider(ipl(3), 0x0a);
	if((m_hcr & HCR_HCIE) && (m_hsr & HSR_HCP))
		consider(ipl(10), (m_cvr & 0x1f) << 1);
	if((m_hcr & HCR_HRIE) && (m_hsr & HSR_HRDF))
		consider(ipl(10), 0x20);
	if((m_hcr & HCR_HTIE) && (m_hsr & HSR_HTDE))
		consider(ipl(10), 0x22);

	if(best_level < 0)
		return false;

	if(best_vector == 0x08)
		m_irqa_edge = false;
	else if(best_vector == 0x0a)
		m_irqb_edge = false;
	else if(best_vector != 0x20 && best_vector != 0x22) {
		m_cvr &= ~CVR_HC;
		update_hi();
	}
	enter_interrupt(best_vector, best_level);
	return true;
}

void dsp56000_device_base::execute_run()
{
	while(m_icount > 0) {
		if(!m_fast && !m_rep && !take_interrupt() && (m_wait || m_stop)) {
			debugger_wait_hook();
			m_icount = 0;
			return;
		}

		debugger_instruction_hook(m_pc);
		u32 pc = m_pc;
		m_prev_sp = m_sp & 0x3f;
		bool ex = execute_one();
		int cycles = ex ? 2 : 1;
		if(m_npc != ((pc + cycles) & 0xffff))
			cycles++;

		m_emr = 0;
		m_mr &= 0x8f;
		m_ccr &= 0x7f;
		m_sp &= 0x3f;

		if(m_fast) {
			if(m_sp == ((m_fast_sp + 1) & 0x3f)) {
				set_ssh(m_fast_return);
				m_mr = (m_mr & ~(SR_LF | SR_T | MR_S0 | MR_S1 | 3)) | std::min(3, m_fast_level + 1);
				m_fast = false;
			} else if(m_npc == m_fast_vector + 2u) {
				m_npc = m_fast_return;
				m_fast = false;
			} else if(m_npc != m_fast_vector + 1u)
				m_fast = false;
		}

		if((m_sp & 0x10) && !(m_prev_sp & 0x10))
			m_stack_error = true;

		if(m_omr_delay && !--m_omr_delay)
			update_omr();
		if(m_omr != m_cur_omr && !m_omr_delay)
			m_omr_delay = 2;

		m_pc = m_npc;
		m_icount -= cycles;
	}
}

u16 dsp56000_device_base::portb_in()
{
	return ((m_portb_r() & ~m_pbddr) | (m_pbd & m_pbddr)) & 0x7fff;
}

u16 dsp56000_device_base::portc_in()
{
	return ((m_portc_r() & ~m_pcddr) | (m_pcd & m_pcddr)) & 0x01ff;
}

u32 dsp56000_device_base::periph_r(offs_t offset)
{
	switch(offset + 0xffc0) {
	case 0xffe0: return m_pbc;
	case 0xffe1: return m_pcc;
	case 0xffe2: return m_pbddr;
	case 0xffe3: return m_pcddr;
	case 0xffe4: return portb_in();
	case 0xffe5: return portc_in();
	case 0xffe8: return m_hcr;
	case 0xffe9: return m_hsr;
	case 0xffeb:
		if(!machine().side_effects_disabled() && (m_hsr & HSR_HRDF)) {
			m_hsr &= ~HSR_HRDF;
			update_hi();
		}
		return m_hrx;
	case 0xffec: return m_cra;
	case 0xffed: return m_crb;
	case 0xffee: return m_ssisr;
	case 0xffef: return 0;
	case 0xfff0: return m_scr_l | (m_scr_h << 8);
	case 0xfff1: return m_ssr;
	case 0xfff2: return m_sccr;
	case 0xfffe: return m_bcr;
	case 0xffff: return m_ipr;
	default:
		if(!machine().side_effects_disabled())
			LOG("read unknown peripheral %04x (%s)\n", offset + 0xffc0, machine().describe_context());
		return 0;
	}
}

void dsp56000_device_base::periph_w(offs_t offset, u32 data)
{
	switch(offset + 0xffc0) {
	case 0xffe0: m_pbc = data & 3; break;
	case 0xffe1: m_pcc = data & 0x1ff; break;
	case 0xffe2: m_pbddr = data & 0x7fff; m_portb_w(0, m_pbd & m_pbddr, m_pbddr); break;
	case 0xffe3: m_pcddr = data & 0x1ff; m_portc_w(0, m_pcd & m_pcddr, m_pcddr); break;
	case 0xffe4: m_pbd = data & 0x7fff; m_portb_w(0, m_pbd & m_pbddr, m_pbddr); break;
	case 0xffe5: m_pcd = data & 0x1ff; m_portc_w(0, m_pcd & m_pcddr, m_pcddr); break;
	case 0xffe8:
		m_hcr = data & 0x1f;
		update_hi();
		break;
	case 0xffeb:
		m_htx = data & 0xffffff;
		m_hsr &= ~HSR_HTDE;
		m_dsp_tx_full = true;
		update_hi();
		break;
	case 0xffec: m_cra = data; break;
	case 0xffed: m_crb = data; break;
	case 0xffef: m_ssi_tx = data; break;
	case 0xfff0: m_scr_l = data; m_scr_h = data >> 8; break;
	case 0xfff2: m_sccr = data & 0xfff; break;
	case 0xfffe: m_bcr = data; break;
	case 0xffff: m_ipr = data & 0xfc3f; break;
	default:
		LOG("write unknown peripheral %04x = %06x (%s)\n", offset + 0xffc0, data, machine().describe_context());
		break;
	}
}

void dsp56000_device_base::update_hi()
{
	if(m_host_tx_full && !(m_hsr & HSR_HRDF)) {
		m_hrx = (m_txh << 16) | (m_txm << 8) | m_txl;
		m_hsr |= HSR_HRDF;
		m_host_tx_full = false;
	}
	if(m_dsp_tx_full && !(m_isr & ISR_RXDF)) {
		m_rxh = m_htx >> 16;
		m_rxm = m_htx >> 8;
		m_rxl = m_htx;
		m_isr |= ISR_RXDF;
		m_hsr |= HSR_HTDE;
		m_dsp_tx_full = false;
	}

	m_isr &= ~(ISR_TXDE | ISR_TRDY | ISR_HF2 | ISR_HF3 | ISR_HREQ);
	if(!m_host_tx_full)
		m_isr |= ISR_TXDE;
	if(!m_host_tx_full && !(m_hsr & HSR_HRDF))
		m_isr |= ISR_TRDY;
	m_isr |= (m_hcr & (HCR_HF2 | HCR_HF3));
	if(((m_icr & ICR_RREQ) && (m_isr & ISR_RXDF)) || ((m_icr & ICR_TREQ) && (m_isr & ISR_TXDE)))
		m_isr |= ISR_HREQ;

	m_hsr = (m_hsr & ~(HSR_HF0 | HSR_HF1)) | (m_icr & (ICR_HF0 | ICR_HF1));
	if(m_cvr & CVR_HC)
		m_hsr |= HSR_HCP;
	else
		m_hsr &= ~HSR_HCP;

	int hreq = (m_isr & ISR_HREQ) ? 0 : 1;
	if(hreq != m_hreq) {
		m_hreq = hreq;
		m_hreq_w(hreq);
	}
}

u8 dsp56000_device_base::host_r(offs_t offset)
{
	if(!(m_pbc & 1))
		return 0xff;

	switch(offset & 7) {
	case 0: return m_icr;
	case 1: return m_cvr;
	case 2: return m_isr;
	case 3: return m_ivr;
	case 5: return m_rxh;
	case 6: return m_rxm;
	case 7:
		if(!machine().side_effects_disabled() && (m_isr & ISR_RXDF)) {
			m_isr &= ~ISR_RXDF;
			update_hi();
		}
		return m_rxl;
	default:
		return 0;
	}
}

void dsp56000_device_base::host_w(offs_t offset, u8 data)
{
	if(!(m_pbc & 1))
		return;

	switch(offset & 7) {
	case 0:
		m_icr = data & 0x7b;
		if(BIT(data, 7)) {
			if(m_icr & ICR_TREQ) {
				m_host_tx_full = false;
				m_hsr &= ~HSR_HRDF;
			}
			if(m_icr & ICR_RREQ) {
				m_isr &= ~ISR_RXDF;
				m_dsp_tx_full = false;
				m_hsr |= HSR_HTDE;
			}
		}
		break;
	case 1: m_cvr = data & 0x9f; break;
	case 3: m_ivr = data; break;
	case 5: m_txh = data; break;
	case 6: m_txm = data; break;
	case 7:
		m_txl = data;
		m_host_tx_full = true;
		break;
	default:
		break;
	}
	update_hi();
}
