// license:BSD-3-Clause
// copyright-holders:AJR, superctr
/***************************************************************************

    Hitachi HD641016 16-bit MPU (H16)

    On chip: 1 KB RAM (register banks), 4-channel DMAC, 2 16-bit timers,
    2-channel ASCI, interrupt, chip select, wait state, refresh and
    peripheral controllers.

    TODO:
    - bus errors, bus retry and the chip select controller's access checks
    - instruction prefetch queue; cycle counts are approximate
    - DMA single address mode with external DREQ/DACK, DONE input
    - timer external clock and trigger inputs, two-phase outputs
    - ASCI external clocks, multiprocessor search
    - E clock synchronisation of MOVTPE/MOVFPE, DRAM refresh, system stop

***************************************************************************/

#include "emu.h"
#include "hd641016.h"
#include "h16dasm.h"

#include <bit>

#define LOG_UNKNOWN (1U << 1)
#define LOG_EXCEPTION (1U << 2)

#define VERBOSE (LOG_UNKNOWN)
#include "logmacro.h"

#define LOGUNKNOWN(...) LOGMASKED(LOG_UNKNOWN, __VA_ARGS__)
#define LOGEXCEPTION(...) LOGMASKED(LOG_EXCEPTION, __VA_ARGS__)

// device type definition
DEFINE_DEVICE_TYPE(HD641016, hd641016_device, "hd641016", "Hitachi HD641016")

hd641016_device::hd641016_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: cpu_device(mconfig, HD641016, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_BIG, 16, 24, 0)
	, m_data_config("data", ENDIANNESS_BIG, 32, 10, 0, address_map_constructor(FUNC(hd641016_device::ram_map), this))
	, m_io_config("io", ENDIANNESS_BIG, 32, 9, 0, address_map_constructor(FUNC(hd641016_device::io_map), this))
	, m_txd_cb(*this)
	, m_rts_cb(*this)
	, m_tout_cb(*this)
	, m_iack_cb(*this, 0x0f)
	, m_ram(nullptr)
	, m_pc(0)
	, m_ppc(0)
	, m_ssp(0)
	, m_bsp(0)
	, m_ebr(0)
	, m_rbr(0)
	, m_ibr(0)
	, m_cbnr(0)
	, m_sr(0)
	, m_bmr(0)
	, m_gbnr(0)
	, m_vbnr(0)
	, m_icount(0)
	, m_sleep(false)
	, m_reset_pending(false)
	, m_trace_pending(false)
	, m_last_access(0)
	, m_in_dma(false)
	, m_icr(0)
	, m_irq_pins(3)
	, m_irq_latch(0)
	, m_nmi_pending(false)
	, m_int_level(0)
	, m_int_vector(0)
	, m_pcr0(0)
	, m_mcr(0)
	, m_opcr(0)
	, m_dma_requests(0)
{
}

void hd641016_device::ram_map(address_map &map)
{
	map(0x000, 0x3ff).ram().share("ram"); // 1K on-chip high-speed RAM
}

void hd641016_device::io_map(address_map &map)
{
	map.unmap_value_low();
	map(0x000, 0x1ff).rw(FUNC(hd641016_device::io_r), FUNC(hd641016_device::io_w));
}

device_memory_interface::space_config_vector hd641016_device::memory_space_config() const
{
	return space_config_vector {
		std::make_pair(AS_PROGRAM, &m_program_config),
		std::make_pair(AS_DATA, &m_data_config),
		std::make_pair(AS_IO, &m_io_config)
	};
}

std::unique_ptr<util::disasm_interface> hd641016_device::create_disassembler()
{
	return std::make_unique<h16_disassembler>();
}

void hd641016_device::device_start()
{
	space(AS_PROGRAM).specific(m_program);
	space(AS_PROGRAM).cache(m_cache);
	space(AS_DATA).cache(m_data);
	space(AS_IO).specific(m_io);

	m_ram = static_cast<u32 *>(memshare("ram")->ptr());

	set_icountptr(m_icount);

	// register state
	state_add(H16_PC, "PC", m_pc).mask(0xffffff);
	state_add(STATE_GENPC, "GENPC", m_pc).mask(0xffffff).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_ppc).mask(0xffffff).noshow();
	state_add(H16_SSP, "SSP", m_ssp);
	state_add(H16_BSP, "BSP", m_bsp);
	state_add(H16_EBR, "EBR", m_ebr);
	state_add(H16_RBR, "RBR", m_rbr);
	state_add(H16_IBR, "IBR", m_ibr);
	state_add(H16_CBNR, "CBNR", m_cbnr);
	state_add(H16_SR, "SR", m_sr).mask(0xb71f);
	state_add<u16>(H16_CCR, "CCR",
		[this]() { return m_sr & 0x001f; },
		[this](u16 data) { m_sr = (m_sr & 0xb700) | (data & 0x001f); }
	).mask(0x001f).noshow();
	state_add(STATE_GENFLAGS, "FLAGS", m_sr).mask(0xb71f).formatstr("%14s").noshow();
	state_add(H16_BMR, "BMR", m_bmr);
	state_add(H16_GBNR, "GBNR", m_gbnr);
	state_add(H16_VBNR, "VBNR", m_vbnr);
	for (int n = 0; n < 16; n++)
	{
		std::string rname = (n == 15) ? "USP" : string_format("R%d", n);
		state_add<u32>(H16_R0 + n, std::move(rname),
			[this, n]() { return m_ram[global_base() + n]; },
			[this, n](u32 data) { m_ram[global_base() + n] = data; }
		);
	}
	for (int n = 0; n < 16; n++)
	{
		state_add<u32>(H16_CR0 + n, string_format("CR%d", n),
			[this, n]() { return m_ram[ring_base(m_cbnr) + n]; },
			[this, n](u32 data) { m_ram[ring_base(m_cbnr) + n] = data; }
		).noshow();
	}
	for (int n = 0; n < 16; n++)
	{
		state_add<u32>(H16_PR0 + n, string_format("PR%d", n),
			[this, n]() { return m_ram[ring_base(m_cbnr - 1) + n]; },
			[this, n](u32 data) { m_ram[ring_base(m_cbnr - 1) + n] = data; }
		).noshow();
	}

	// save state
	save_item(NAME(m_pc));
	save_item(NAME(m_ppc));
	save_item(NAME(m_ssp));
	save_item(NAME(m_bsp));
	save_item(NAME(m_ebr));
	save_item(NAME(m_rbr));
	save_item(NAME(m_ibr));
	save_item(NAME(m_cbnr));
	save_item(NAME(m_sr));
	save_item(NAME(m_bmr));
	save_item(NAME(m_gbnr));
	save_item(NAME(m_vbnr));
	save_item(NAME(m_sleep));
	save_item(NAME(m_reset_pending));
	save_item(NAME(m_trace_pending));
	save_item(NAME(m_ipr));
	save_item(NAME(m_icr));
	save_item(NAME(m_irq_pins));
	save_item(NAME(m_irq_latch));
	save_item(NAME(m_nmi_pending));
	save_item(NAME(m_abr));
	save_item(NAME(m_pcr0));
	save_item(NAME(m_mcr));
	save_item(STRUCT_MEMBER(m_timer, ucr));
	save_item(STRUCT_MEMBER(m_timer, ccra));
	save_item(STRUCT_MEMBER(m_timer, ccrb));
	save_item(STRUCT_MEMBER(m_timer, cntr));
	save_item(STRUCT_MEMBER(m_timer, str));
	save_item(STRUCT_MEMBER(m_timer, str_read));
	save_item(STRUCT_MEMBER(m_timer, prescale));
	save_item(STRUCT_MEMBER(m_timer, output));
	save_item(STRUCT_MEMBER(m_timer, matches));
	save_item(STRUCT_MEMBER(m_asci, st));
	save_item(STRUCT_MEMBER(m_asci, ie));
	save_item(STRUCT_MEMBER(m_asci, md));
	save_item(STRUCT_MEMBER(m_asci, ctl));
	save_item(STRUCT_MEMBER(m_asci, tmc));
	save_item(STRUCT_MEMBER(m_asci, rxs));
	save_item(STRUCT_MEMBER(m_asci, txs));
	save_item(STRUCT_MEMBER(m_asci, rx_buffer));
	save_item(STRUCT_MEMBER(m_asci, tx_buffer));
	save_item(STRUCT_MEMBER(m_asci, tx_full));
	save_item(STRUCT_MEMBER(m_asci, tx_enabled));
	save_item(STRUCT_MEMBER(m_asci, rx_enabled));
	save_item(STRUCT_MEMBER(m_asci, tx_shift));
	save_item(STRUCT_MEMBER(m_asci, tx_bits));
	save_item(STRUCT_MEMBER(m_asci, tx_active));
	save_item(STRUCT_MEMBER(m_asci, tx_mp));
	save_item(STRUCT_MEMBER(m_asci, tx_clock));
	save_item(STRUCT_MEMBER(m_asci, rx_shift));
	save_item(STRUCT_MEMBER(m_asci, rx_bits));
	save_item(STRUCT_MEMBER(m_asci, rx_state));
	save_item(STRUCT_MEMBER(m_asci, rx_clock));
	save_item(STRUCT_MEMBER(m_asci, rxd));
	save_item(STRUCT_MEMBER(m_asci, cts));
	save_item(STRUCT_MEMBER(m_asci, dcd));
	save_item(STRUCT_MEMBER(m_asci, mp_search));
	save_item(STRUCT_MEMBER(m_dmac, madr));
	save_item(STRUCT_MEMBER(m_dmac, dadr));
	save_item(STRUCT_MEMBER(m_dmac, etcr));
	save_item(STRUCT_MEMBER(m_dmac, ntcr));
	save_item(STRUCT_MEMBER(m_dmac, chcra));
	save_item(STRUCT_MEMBER(m_dmac, chcrb));
	save_item(STRUCT_MEMBER(m_dmac, request));
	save_item(STRUCT_MEMBER(m_dmac, chcra_read));
	save_item(STRUCT_MEMBER(m_dmac, end_flag));
	save_item(NAME(m_opcr));
	save_item(NAME(m_dma_requests));

	for (auto &a : m_asci)
	{
		a.rxd = true;
		a.cts = false;
		a.dcd = false;
	}
	m_ipr[0] = m_ipr[1] = m_ipr[2] = 0;
	std::fill(std::begin(m_abr), std::end(m_abr), 0);
}

void hd641016_device::device_reset()
{
	m_ebr &= 0xff000000;
	m_rbr = 0x00fff800 | (m_rbr & 0xff0003ff);
	m_ibr = 0x00ff0000 | (m_ibr & 0xff00ffff);
	m_cbnr = 0x00000000;
	m_sr = 0x2700 | (m_sr & 0x001f);
	m_bmr = 0xa4;
	m_gbnr &= 0xf0;
	m_vbnr &= 0xf8;
	m_sleep = false;
	m_trace_pending = false;
	m_nmi_pending = false;
	m_irq_latch = 0;

	peripherals_reset();
	m_reset_pending = true;
}


//**************************************************************************
//  REGISTERS
//**************************************************************************

u32 &hd641016_device::bank_reg(int bank, int n)
{
	switch (bank)
	{
	case 1:
		return m_ram[ring_base(m_cbnr) + n];
	case 2:
		return m_ram[ring_base(m_cbnr - 1) + n];
	default:
		return greg(n);
	}
}

void hd641016_device::set_sr(u16 data)
{
	m_sr = data & 0xb71f;
	update_interrupts();
}

void hd641016_device::set_gbnr(u8 data)
{
	m_gbnr = data;
}

int hd641016_device::cr_size(u8 cr) const
{
	return BIT(cr, 5, 2) == 3 ? 2 : BIT(cr, 5, 2);
}

u32 hd641016_device::read_cr(u8 cr)
{
	switch (cr)
	{
	case 0x01: return m_vbnr;
	case 0x20: return m_sr & 0x001f;
	case 0x40: return m_cbnr;
	case 0x41: return m_bsp;
	case 0x80: return m_bmr;
	case 0x81: return m_gbnr;
	case 0xa0: return m_sr;
	case 0xc0: return m_ebr;
	case 0xc1: return m_rbr;
	case 0xc2: return usp();
	case 0xc3: return m_ibr;
	default: return 0;
	}
}

void hd641016_device::write_cr(u8 cr, u32 data)
{
	switch (cr)
	{
	case 0x01: m_vbnr = data & 0xff; break;
	case 0x20: m_sr = (m_sr & 0xb700) | (data & 0x001f); break;
	case 0x40: m_cbnr = data; break;
	case 0x41: m_bsp = data; break;
	case 0x80: m_bmr = data & 0xff; break;
	case 0x81: set_gbnr(data & 0xff); break;
	case 0xa0: set_sr(data); break;
	case 0xc0: m_ebr = data; break;
	case 0xc1: m_rbr = data; break;
	case 0xc2: usp() = data; break;
	case 0xc3: m_ibr = data; break;
	default: break;
	}
}


//**************************************************************************
//  MEMORY
//**************************************************************************

// 0 = external, 1 = internal RAM, 2 = internal I/O
int hd641016_device::area_of(u32 addr) const
{
	if (((addr ^ m_ibr) & 0xff0000) == 0 && (addr & 0xfe00) == 0xfe00)
		return 2;
	if (BIT(m_bmr, 7) && ((addr ^ m_rbr) & 0xfffc00) == 0)
		return 1;
	return 0;
}

bool hd641016_device::ram_bank_area(u32 offs) const
{
	if (ring_mode())
		return true;
	return offs >= 0x400 - ((global_bank_mask() + 1) << 6);
}

u8 hd641016_device::ram_read8(u32 offs)
{
	offs &= 0x3ff;
	if (!BIT(m_bmr, 6) && ram_bank_area(offs))
		return 0xff;
	return m_ram[offs >> 2] >> (24 - 8 * (offs & 3));
}

void hd641016_device::ram_write8(u32 offs, u8 data)
{
	offs &= 0x3ff;
	if (!BIT(m_bmr, 6) && ram_bank_area(offs))
		return;
	const int shift = 24 - 8 * (offs & 3);
	m_ram[offs >> 2] = (m_ram[offs >> 2] & ~(0xffU << shift)) | (u32(data) << shift);
}

void hd641016_device::access_violation(bool read)
{
	// access information: RE, RR for internal RAM; ME, MR for internal I/O
	u8 info = m_last_access;
	if (read)
		info |= BIT(info, 4) ? 0x08 : 0x01;
	throw exception_abort{ VEC_ACCESS_LEVEL, info, m_pc };
}

u8 hd641016_device::read8(u32 addr)
{
	addr &= 0xffffff;
	switch (area_of(addr))
	{
	case 2:
	{
		u8 data = m_io.read_byte(addr & 0x1ff);
		if (!privileged_access())
		{
			m_last_access = 0x04;
			access_violation(true);
		}
		return data;
	}
	case 1:
	{
		u8 data = ram_read8(addr);
		if (!privileged_access() && BIT(m_bmr, 5))
		{
			m_last_access = 0x10;
			access_violation(true);
		}
		return data;
	}
	default:
		return m_program.read_byte(addr);
	}
}

u16 hd641016_device::read16(u32 addr)
{
	addr &= 0xffffff;
	const int area = area_of(addr);
	if (area == 1)
		return (read8(addr) << 8) | read8((addr & ~0x3ff) | ((addr + 1) & 0x3ff));
	if (BIT(addr, 0))
		return (read8(addr) << 8) | read8(addr + 1);
	if (area == 2)
	{
		u16 data = m_io.read_word(addr & 0x1ff);
		if (!privileged_access())
		{
			m_last_access = 0x04;
			access_violation(true);
		}
		return data;
	}
	return m_program.read_word(addr);
}

u32 hd641016_device::read32(u32 addr)
{
	addr &= 0xffffff;
	if (area_of(addr) == 1)
	{
		u32 data = 0;
		for (int i = 0; i < 4; i++)
			data = (data << 8) | read8((addr & ~0x3ff) | ((addr + i) & 0x3ff));
		return data;
	}
	if (BIT(addr, 0))
	{
		u32 data = read8(addr) << 24;
		data |= read16(addr + 1) << 8;
		return data | read8(addr + 3);
	}
	u32 data = read16(addr) << 16;
	return data | read16(addr + 2);
}

void hd641016_device::write8(u32 addr, u8 data)
{
	addr &= 0xffffff;
	switch (area_of(addr))
	{
	case 2:
		m_io.write_byte(addr & 0x1ff, data);
		if (!privileged_access())
		{
			m_last_access = 0x04;
			access_violation(false);
		}
		break;
	case 1:
		ram_write8(addr, data);
		if (!privileged_access() && BIT(m_bmr, 5))
		{
			m_last_access = 0x10;
			access_violation(false);
		}
		break;
	default:
		m_program.write_byte(addr, data);
		break;
	}
}

void hd641016_device::write16(u32 addr, u16 data)
{
	addr &= 0xffffff;
	const int area = area_of(addr);
	if (area == 1)
	{
		write8(addr, data >> 8);
		write8((addr & ~0x3ff) | ((addr + 1) & 0x3ff), data & 0xff);
	}
	else if (BIT(addr, 0))
	{
		write8(addr, data >> 8);
		write8(addr + 1, data & 0xff);
	}
	else if (area == 2)
	{
		m_io.write_word(addr & 0x1ff, data);
		if (!privileged_access())
		{
			m_last_access = 0x04;
			access_violation(false);
		}
	}
	else
		m_program.write_word(addr, data);
}

void hd641016_device::write32(u32 addr, u32 data)
{
	addr &= 0xffffff;
	if (area_of(addr) == 1)
	{
		for (int i = 0; i < 4; i++)
			write8((addr & ~0x3ff) | ((addr + i) & 0x3ff), data >> (24 - 8 * i));
	}
	else if (BIT(addr, 0))
	{
		write8(addr, data >> 24);
		write16(addr + 1, (data >> 8) & 0xffff);
		write8(addr + 3, data & 0xff);
	}
	else
	{
		write16(addr, data >> 16);
		write16(addr + 2, data & 0xffff);
	}
}

u32 hd641016_device::read_sz(int sz, u32 addr)
{
	switch (sz)
	{
	case 0: return read8(addr);
	case 1: return read16(addr);
	default: return read32(addr);
	}
}

void hd641016_device::write_sz(int sz, u32 addr, u32 data)
{
	switch (sz)
	{
	case 0: write8(addr, data); break;
	case 1: write16(addr, data); break;
	default: write32(addr, data); break;
	}
}

u32 hd641016_device::fetch_sz(int sz)
{
	switch (sz)
	{
	case 0: return u32(s32(s8(fetch8())));
	case 1: return u32(s32(s16(fetch16())));
	default: return fetch32();
	}
}

void hd641016_device::push16(u16 data)
{
	u32 &sp = greg(15);
	sp -= 2;
	write16(sp, data);
}

void hd641016_device::push32(u32 data)
{
	u32 &sp = greg(15);
	sp -= 4;
	write32(sp, data);
}

u16 hd641016_device::pop16()
{
	u32 &sp = greg(15);
	u16 data = read16(sp);
	sp += 2;
	return data;
}

u32 hd641016_device::pop32()
{
	u32 &sp = greg(15);
	u32 data = read32(sp);
	sp += 4;
	return data;
}


//**************************************************************************
//  EFFECTIVE ADDRESSES
//**************************************************************************

void hd641016_device::illegal()
{
	throw exception_abort{ VEC_ILLEGAL, 0, m_pc };
}

void hd641016_device::illegal_at(u32 pc)
{
	throw exception_abort{ VEC_ILLEGAL, 0, pc };
}

void hd641016_device::privilege()
{
	throw exception_abort{ VEC_PRIVILEGE, 0, m_ppc };
}

void hd641016_device::bank_mode_violation()
{
	throw exception_abort{ VEC_BANK_MODE, 0, m_pc };
}

hd641016_device::operand hd641016_device::decode_ea(u8 ea, int sz, int bank, bool &abit)
{
	auto disp = [this] (int sd) -> u32
	{
		switch (sd)
		{
		case 1: return u32(s32(s8(fetch8())));
		case 2: return u32(s32(s16(fetch16())));
		case 3: return fetch32();
		default: return 0;
		}
	};

	operand op;
	const int extra = sz == 2 ? 3 : 0;
	ea &= 0x7f;
	if (ea < 0x40)
	{
		op.type = operand::MEM;
		u32 base = bank_reg(bank, ea & 0x0f);
		op.value = base + disp(ea >> 4);
		static const u8 cyc[4] = { 6, 9, 12, 17 };
		m_icount -= cyc[ea >> 4] + extra;
	}
	else if (ea < 0x50)
	{
		op.type = operand::REG;
		op.reg = &bank_reg(bank, ea & 0x0f);
		m_icount -= 1;
	}
	else if (ea < 0x70)
	{
		op.type = operand::MEM;
		const int n = ea & 0x0f;
		u32 &r = bank_reg(bank, n);
		const u32 step = (sz == 0 && n == 15) ? 2 : (1 << sz);
		if (BIT(ea, 5))
		{
			r -= step;
			op.value = r;
		}
		else
		{
			op.value = r;
			r += step;
		}
		m_icount -= 6 + extra;
	}
	else switch (ea)
	{
	case 0x70: case 0x74:
	{
		if (!ring_mode())
			bank_mode_violation();
		u8 next = fetch8();
		abit = BIT(next, 7);
		m_icount -= 2;
		return decode_ea(next, sz, ea == 0x70 ? 1 : 2, abit);
	}

	case 0x71: case 0x72: case 0x73:
		op.type = operand::IMM;
		op.value = fetch_sz(ea - 0x71);
		m_icount -= ea == 0x71 ? 3 : ea == 0x72 ? 7 : 12;
		break;

	case 0x75: case 0x76: case 0x77:
		op.type = operand::MEM;
		op.value = fetch_sz(ea - 0x75);
		m_icount -= (ea == 0x75 ? 7 : ea == 0x76 ? 10 : 15) + extra;
		break;

	case 0x78: case 0x79: case 0x7a: case 0x7b:
	{
		u8 xb = fetch8();
		op.type = operand::MEM;
		u32 index = bank_reg(bank, xb & 0x0f) << BIT(xb, 4, 2);
		op.value = index + disp(ea & 3);
		static const u8 cyc[4] = { 7, 10, 13, 18 };
		m_icount -= cyc[ea & 3] + extra;
		break;
	}

	case 0x7c:
	{
		u8 xb1 = fetch8();
		if (BIT(xb1, 7))
			illegal();
		u8 xb2 = fetch8();
		op.type = operand::MEM;
		u32 base = bank_reg(bank, xb1 & 0x0f);
		u32 index = greg(xb2 & 0x0f);
		if (!BIT(xb1, 6))
			index = u32(s32(s16(index)));
		op.value = base + (index << BIT(xb2, 4, 2)) + disp(BIT(xb1, 4, 2));
		static const u8 cyc[4] = { 10, 13, 16, 21 };
		m_icount -= cyc[BIT(xb1, 4, 2)] + (BIT(xb1, 6) ? 0 : 1) + extra;
		break;
	}

	case 0x7d:
	{
		u8 xb1 = fetch8();
		op.type = operand::MEM;
		if (xb1 < 0x80)
		{
			u8 xb2 = fetch8();
			u32 index = bank_reg(bank, xb2 & 0x0f);
			if (!BIT(xb1, 6))
				index = u32(s32(s16(index)));
			u32 d = disp(BIT(xb1, 4, 2));
			op.value = m_pc + (index << BIT(xb2, 4, 2)) + d;
			static const u8 cyc[4] = { 10, 13, 16, 21 };
			m_icount -= cyc[BIT(xb1, 4, 2)] + (BIT(xb1, 6) ? 0 : 1) + extra;
		}
		else if (xb1 < 0xc0)
		{
			u32 d = disp(BIT(xb1, 4, 2));
			op.value = m_pc + d;
			static const u8 cyc[4] = { 7, 9, 12, 17 };
			m_icount -= cyc[BIT(xb1, 4, 2)] + extra;
		}
		else
			illegal();
		break;
	}

	case 0x7e:
	{
		u8 xb = fetch8();
		if ((xb & 0x50) != 0x50)
			illegal();
		u32 ds1 = BIT(xb, 5) ? fetch32() : u32(s32(s8(fetch8())));
		u32 ds2 = BIT(xb, 7) ? fetch32() : u32(s32(s8(fetch8())));
		op.type = operand::MEM;
		op.value = read32(bank_reg(bank, xb & 0x0f) + ds1) + ds2;
		m_icount -= 21 + (BIT(xb, 5) ? 8 : 0) + (BIT(xb, 7) ? 8 : 0) + extra;
		break;
	}

	default:
		illegal();
	}
	return op;
}

hd641016_device::operand hd641016_device::decode_dst(int sz, bool abit)
{
	if (abit)
	{
		operand op;
		op.type = operand::REG;
		op.reg = &greg(0);
		return op;
	}
	return decode_ea(fetch8(), sz);
}

u32 hd641016_device::get_op(const operand &op, int sz)
{
	switch (op.type)
	{
	case operand::REG:
		return *op.reg & sz_mask(sz);
	case operand::IMM:
		return op.value & sz_mask(sz);
	default:
		return read_sz(sz, op.value);
	}
}

void hd641016_device::set_op(const operand &op, int sz, u32 data)
{
	switch (op.type)
	{
	case operand::REG:
		*op.reg = (*op.reg & ~sz_mask(sz)) | (data & sz_mask(sz));
		break;
	case operand::IMM:
		illegal();
	default:
		write_sz(sz, op.value, data);
		break;
	}
}

u32 hd641016_device::ea_address(const operand &op)
{
	if (op.type != operand::MEM)
		illegal();
	return op.value;
}


//**************************************************************************
//  FLAGS
//**************************************************************************

void hd641016_device::set_nz(int sz, u32 r)
{
	r &= sz_mask(sz);
	m_sr &= ~0x000c;
	if (r == 0)
		m_sr |= 0x0004;
	if (r & sz_sign(sz))
		m_sr |= 0x0008;
}

// x: extended operation (Z only cleared, CX taken in)
u32 hd641016_device::do_add(int sz, u32 s, u32 d, u32 c, bool x)
{
	const u32 mask = sz_mask(sz), sign = sz_sign(sz);
	s &= mask;
	d &= mask;
	const u64 r64 = u64(s) + d + c;
	const u32 r = u32(r64) & mask;
	u16 f = m_sr & ~0x001b;
	if (r & sign)
		f |= 0x0008;
	if (~(s ^ d) & (s ^ r) & sign)
		f |= 0x0002;
	if ((r64 >> (8 << sz)) & 1)
		f |= 0x0011;
	if (r != 0)
		f &= ~0x0004;
	else if (!x)
		f |= 0x0004;
	m_sr = f;
	return r;
}

// d - s - c
u32 hd641016_device::do_sub(int sz, u32 s, u32 d, u32 c, bool x, bool cmp)
{
	const u32 mask = sz_mask(sz), sign = sz_sign(sz);
	s &= mask;
	d &= mask;
	const u64 r64 = u64(d) - s - c;
	const u32 r = u32(r64) & mask;
	u16 f = m_sr & (cmp ? ~0x000f : ~0x001b);
	if (r & sign)
		f |= 0x0008;
	if ((s ^ d) & (d ^ r) & sign)
		f |= 0x0002;
	if ((r64 >> (8 << sz)) & 1)
		f |= cmp ? 0x0001 : 0x0011;
	if (r != 0)
		f &= ~0x0004;
	else if (!x)
		f |= 0x0004;
	m_sr = f;
	return r;
}

bool hd641016_device::condition(int cc) const
{
	const bool c = BIT(m_sr, 0), v = BIT(m_sr, 1), z = BIT(m_sr, 2), n = BIT(m_sr, 3);
	switch (cc & 15)
	{
	case 0: return true;
	case 1: return false;
	case 2: return !c && !z;
	case 3: return c || z;
	case 4: return !c;
	case 5: return c;
	case 6: return !z;
	case 7: return z;
	case 8: return !v;
	case 9: return v;
	case 10: return !n;
	case 11: return n;
	case 12: return n == v;
	case 13: return n != v;
	case 14: return !z && n == v;
	default: return z || n != v;
	}
}


//**************************************************************************
//  EXCEPTIONS
//**************************************************************************

void hd641016_device::take_exception(u8 vector, u32 pc)
{
	LOGEXCEPTION("%06X: exception %d\n", m_ppc, vector);
	const u16 old_sr = m_sr;
	m_sr = (m_sr | 0x2000) & ~0x8000;
	m_ssp -= 4;
	write32(m_ssp, pc & 0xffffff);
	m_ssp -= 2;
	write16(m_ssp, old_sr);
	m_pc = read32(m_ebr + (vector << 2)) & 0xffffff;
	m_sleep = false;
	m_icount -= 20;
}

void hd641016_device::take_bus_exception(u8 vector, u32 pc, u8 access)
{
	LOGEXCEPTION("%06X: exception %d, access %02X\n", m_ppc, vector, access);
	const u16 old_sr = m_sr;
	m_sr = (m_sr | 0x2000) & ~0x8000;
	m_ssp -= 4;
	write32(m_ssp, pc & 0xffffff);
	m_ssp -= 2;
	write16(m_ssp, old_sr);
	m_ssp -= 4;
	write32(m_ssp, 0);
	m_ssp -= 2;
	write16(m_ssp, access & 0x1f);
	m_pc = read32(m_ebr + (vector << 2)) & 0xffffff;
	m_sleep = false;
	m_icount -= 30;
}

void hd641016_device::check_interrupts()
{
	if (m_nmi_pending)
	{
		m_nmi_pending = false;
		m_opcr &= ~0x0001;
		take_exception(VEC_NMI, m_pc);
		m_sr = (m_sr & ~0x0700) | 0x1700;
		update_interrupts();
		return;
	}

	if (m_int_level == 0 || m_int_level <= BIT(m_sr, 8, 3))
		return;

	const u8 level = m_int_level;
	u8 vector = m_int_vector;
	if (vector == VEC_IRQ0 || vector == VEC_IRQ1)
	{
		const bool irq0 = vector == VEC_IRQ0;
		if (BIT(m_icr, irq0 ? 3 : 2))
			m_irq_latch &= ~(irq0 ? 1 : 2);
		if (BIT(m_icr, irq0 ? 5 : 4) || (irq0 && BIT(m_icr, 7)))
			vector = m_iack_cb(irq0 ? 6 : 5);
	}
	take_exception(vector, m_pc);
	m_sr = (m_sr & ~0x0700) | 0x1000 | (level << 8);
	update_interrupts();
}

void hd641016_device::execute_set_input(int inputnum, int state)
{
	switch (inputnum)
	{
	case INPUT_LINE_NMI:
		if (state == ASSERT_LINE)
			m_nmi_pending = true;
		break;

	case IRQ0_LINE:
	case IRQ1_LINE:
	{
		const u8 bit = 1 << (inputnum - IRQ0_LINE);
		const bool low = state == ASSERT_LINE;
		if (low && (m_irq_pins & bit))
			m_irq_latch |= bit;
		if (low)
			m_irq_pins &= ~bit;
		else
			m_irq_pins |= bit;
		update_interrupts();
		break;
	}

	case DREQ0_LINE: case DREQ1_LINE: case DREQ2_LINE: case DREQ3_LINE:
		if (state == ASSERT_LINE)
			dma_request(inputnum - DREQ0_LINE);
		break;
	}
}


//**************************************************************************
//  EXECUTION
//**************************************************************************

void hd641016_device::execute_run()
{
	if (m_reset_pending)
	{
		m_reset_pending = false;
		m_ssp = read32(m_ebr);
		m_pc = read32(m_ebr + 4) & 0xffffff;
		m_ppc = m_pc;
		m_icount -= 43;
	}

	while (m_icount > 0)
	{
		const u64 before = total_cycles();
		if (m_dma_requests)
			dma_service();

		if (m_sleep)
		{
			check_interrupts();
			if (m_sleep)
			{
				const s32 skip = std::max<s32>(std::min<s32>(m_icount, cycles_to_next_event()), 1);
				m_icount -= skip;
				advance_peripherals(skip);
				continue;
			}
		}

		m_ppc = m_pc;
		debugger_instruction_hook(m_pc);
		const bool trace = BIT(m_sr, 15);
		bool inhibit = false;
		try
		{
			const u8 op = m_cache.read_byte(m_pc & 0xffffff);
			inhibit = op >= 0xf8 && op <= 0xfc;
			execute_one();
			if (trace)
				take_exception(VEC_TRACE, m_pc);
		}
		catch (const exception_abort &e)
		{
			if (e.vector == VEC_ACCESS_LEVEL)
				take_bus_exception(e.vector, e.pc, e.access);
			else
				take_exception(e.vector, e.pc);
		}

		if (!inhibit)
			check_interrupts();

		const u64 used = total_cycles() - before;
		if (used > 0)
			advance_peripherals(used);
	}
}

void hd641016_device::execute_one()
{
	const u8 op = fetch8();
	const int sz = op & 3;

	auto branch_disp = [this] (int s) -> u32 { return fetch_sz(s); };

	switch (op)
	{
	// ADD:G, SUB:G, CMP:G, MOV:G, ADDS, SUBS, CMPS, MOVS, ADDX, SUBX, AND, XOR, OR
	case 0x00: case 0x01: case 0x02: case 0x04: case 0x05: case 0x06:
	case 0x08: case 0x09: case 0x0a: case 0x0c: case 0x0d: case 0x0e:
	case 0x40: case 0x41: case 0x42: case 0x44: case 0x45: case 0x46:
	case 0x48: case 0x49: case 0x4a: case 0x4c: case 0x4d: case 0x4e:
	case 0x50: case 0x51: case 0x52: case 0x54: case 0x55: case 0x56:
	case 0x80: case 0x81: case 0x82: case 0x84: case 0x85: case 0x86:
	case 0x88: case 0x89: case 0x8a:
		execute_two_operand(op);
		break;

	// ADD:Q, CMP:Q, MOV:Q
	case 0x10: case 0x11: case 0x12: case 0x18: case 0x19: case 0x1a:
	case 0x1c: case 0x1d: case 0x1e:
	{
		const u32 imm = u32(s32(s8(fetch8())));
		const operand dst = decode_ea(fetch8(), sz);
		m_icount -= 5;
		switch (op >> 2)
		{
		case 0x04:
			set_op(dst, sz, do_add(sz, imm, get_op(dst, sz), 0, false));
			break;
		case 0x06:
			do_sub(sz, imm, get_op(dst, sz), 0, false, true);
			break;
		default:
			if (dst.type == operand::IMM)
				illegal();
			set_op(dst, sz, imm);
			set_nz(sz, imm);
			m_sr &= ~0x0003;
			break;
		}
		break;
	}

	// CLR
	case 0x14: case 0x15: case 0x16:
	{
		const operand dst = decode_ea(fetch8(), sz);
		if (dst.type == operand::IMM)
			illegal();
		m_icount -= 3;
		set_op(dst, sz, 0);
		m_sr = (m_sr & ~0x000f) | 0x0004;
		break;
	}

	// ADD:R, SUB:R, CMP:R, MOV:R
	case 0x20: case 0x21: case 0x22: case 0x24: case 0x25: case 0x26:
	case 0x28: case 0x29: case 0x2a: case 0x2c: case 0x2d: case 0x2e:
	{
		const u8 rr = fetch8();
		const u32 s = greg(rr >> 4) & sz_mask(sz);
		u32 &d = greg(rr & 15);
		const u32 m = sz_mask(sz);
		m_icount -= 5;
		switch (BIT(op, 2, 2))
		{
		case 0: d = (d & ~m) | do_add(sz, s, d, 0, false); break;
		case 1: d = (d & ~m) | do_sub(sz, s, d, 0, false, false); break;
		case 2: do_sub(sz, s, d, 0, false, true); break;
		default:
			d = (d & ~m) | s;
			set_nz(sz, s);
			m_sr &= ~0x0003;
			break;
		}
		break;
	}

	// ADD:RQ, SUB:RQ, CMP:RQ, MOV:RQ
	case 0x30: case 0x31: case 0x32: case 0x34: case 0x35: case 0x36:
	case 0x38: case 0x39: case 0x3a: case 0x3c: case 0x3d: case 0x3e:
	{
		const u8 xb = fetch8();
		u32 imm = xb & 15;
		if (BIT(op, 3))
			imm = u32(s32(imm << 28) >> 28);
		u32 &d = greg(xb >> 4);
		const u32 m = sz_mask(sz);
		m_icount -= 4;
		switch (BIT(op, 2, 2))
		{
		case 0: d = (d & ~m) | do_add(sz, imm, d, 0, false); break;
		case 1: d = (d & ~m) | do_sub(sz, imm, d, 0, false, false); break;
		case 2: do_sub(sz, imm, d, 0, false, true); break;
		default:
			d = (d & ~m) | (imm & m);
			set_nz(sz, imm);
			m_sr &= ~0x0003;
			break;
		}
		break;
	}

	// TST
	case 0x58: case 0x59: case 0x5a:
	{
		const operand dst = decode_ea(fetch8(), sz);
		m_icount -= 3;
		set_nz(sz, get_op(dst, sz));
		m_sr &= ~0x0003;
		break;
	}

	// MOVF
	case 0x5c: case 0x5d: case 0x5e:
	{
		const operand dst = decode_ea(fetch8(), sz);
		if (dst.type == operand::IMM)
			illegal();
		m_icount -= 5;
		const u32 r0 = greg(0) & sz_mask(sz);
		set_op(dst, sz, r0);
		set_nz(sz, r0);
		m_sr &= ~0x0003;
		break;
	}

	// SHAR, SHLR, ROTR, ROTXR, SHAL, SHLL, ROTL, ROTXL
	case 0x60: case 0x61: case 0x62: case 0x64: case 0x65: case 0x66:
	{
		const u8 xb = fetch8();
		const u32 count = BIT(op, 2) ? (xb & 0x1f) : (greg(xb & 15) & 0xff);
		const operand dst = decode_ea(fetch8(), sz);
		op_shift(sz, BIT(xb, 5, 3), count, dst);
		break;
	}

	// BSET, BNOT, BCLR, BTST
	case 0x68: case 0x69: case 0x6a: case 0x6c: case 0x6d: case 0x6e:
	{
		const u8 xb = fetch8();
		const u32 bitno = BIT(op, 2) ? (xb & 0x1f) : greg(xb & 15);
		const operand dst = decode_ea(fetch8(), sz);
		op_bit(sz, BIT(xb, 5, 2), bitno, dst);
		break;
	}

	// STM
	case 0x70: case 0x71: case 0x72:
	{
		const u8 ea = fetch8();
		int bank = 0;
		u8 code = ea & 0x7f;
		while (code == 0x70 || code == 0x74)
		{
			if (!ring_mode())
				bank_mode_violation();
			bank = code == 0x70 ? 1 : 2;
			code = fetch8() & 0x7f;
		}
		const int size = 1 << sz;
		if (code >= 0x60 && code < 0x70)
		{
			// predecrement: highest register first, downwards
			const u16 rl = fetch16();
			u32 &r = bank_reg(bank, code & 15);
			u32 addr = r;
			int n = 0;
			for (int i = 15; i >= 0; i--)
				if (BIT(rl, i))
				{
					addr -= size;
					write_sz(sz, addr, bank_reg(bank, i));
					n++;
				}
			r = addr;
			m_icount -= (sz == 2 ? 6 : 4) * n + 13;
		}
		else if (code >= 0x50 && code < 0x60)
		{
			const u16 rl = fetch16();
			u32 &r = bank_reg(bank, code & 15);
			u32 addr = r;
			int n = 0;
			for (int i = 0; i < 16; i++)
				if (BIT(rl, i))
				{
					write_sz(sz, addr, bank_reg(bank, i));
					addr += size;
					n++;
				}
			r = addr;
			m_icount -= (sz == 2 ? 6 : 4) * n + 12;
		}
		else
		{
			bool dummy;
			const operand dst = decode_ea(code, sz, bank, dummy);
			if (dst.type != operand::MEM)
				illegal();
			const u16 rl = fetch16();
			u32 addr = dst.value;
			int n = 0;
			for (int i = 0; i < 16; i++)
				if (BIT(rl, i))
				{
					write_sz(sz, addr, bank_reg(bank, i));
					addr += size;
					n++;
				}
			m_icount -= (sz == 2 ? 6 : 4) * n + 9;
		}
		break;
	}

	// LDM
	case 0x74: case 0x75: case 0x76:
	{
		const u8 ea = fetch8();
		int bank = 0;
		u8 code = ea & 0x7f;
		while (code == 0x70 || code == 0x74)
		{
			if (!ring_mode())
				bank_mode_violation();
			bank = code == 0x70 ? 1 : 2;
			code = fetch8() & 0x7f;
		}
		const int size = 1 << sz;
		const u32 m = sz_mask(sz);
		if (code >= 0x60 && code < 0x70)
		{
			const u16 rl = fetch16();
			u32 *rp = &bank_reg(bank, code & 15);
			u32 addr = *rp;
			int n = 0;
			for (int i = 15; i >= 0; i--)
				if (BIT(rl, i))
				{
					addr -= size;
					u32 &d = bank_reg(bank, i);
					d = (d & ~m) | read_sz(sz, addr);
					n++;
				}
			*rp = addr;
			m_icount -= (sz == 2 ? 8 : 6) * n + 9;
		}
		else if (code >= 0x50 && code < 0x60)
		{
			const u16 rl = fetch16();
			u32 *rp = &bank_reg(bank, code & 15);
			u32 addr = *rp;
			int n = 0;
			for (int i = 0; i < 16; i++)
				if (BIT(rl, i))
				{
					u32 &d = bank_reg(bank, i);
					d = (d & ~m) | read_sz(sz, addr);
					addr += size;
					n++;
				}
			if (!BIT(rl, code & 15))
				*rp = addr;
			m_icount -= (sz == 2 ? 8 : 6) * n + 9;
		}
		else
		{
			bool dummy;
			const operand src = decode_ea(code, sz, bank, dummy);
			if (src.type != operand::MEM)
				illegal();
			const u16 rl = fetch16();
			u32 addr = src.value;
			int n = 0;
			for (int i = 0; i < 16; i++)
				if (BIT(rl, i))
				{
					u32 &d = bank_reg(bank, i);
					d = (d & ~m) | read_sz(sz, addr);
					addr += size;
					n++;
				}
			m_icount -= (sz == 2 ? 8 : 6) * n + 8;
		}
		break;
	}

	// MOVTPE
	case 0x78: case 0x79: case 0x7a:
	{
		const u8 eas = fetch8();
		if (BIT(eas, 7))
			illegal();
		const operand src = decode_ea(eas, sz);
		const u32 data = get_op(src, sz);
		const operand dst = decode_ea(fetch8(), sz);
		if (dst.type != operand::MEM)
			illegal();
		const int n = 1 << sz;
		for (int i = n - 1; i >= 0; i--)
			write8(dst.value + 2 * i, data >> (8 * (n - 1 - i)));
		m_icount -= sz == 0 ? 12 : sz == 1 ? 25 : 43;
		break;
	}

	// MOVFPE
	case 0x7c: case 0x7d: case 0x7e:
	{
		const u8 eas = fetch8();
		bool a = BIT(eas, 7);
		const operand src = decode_ea(eas, sz, 0, a);
		if (src.type != operand::MEM)
			illegal();
		const int n = 1 << sz;
		u32 data = 0;
		for (int i = 0; i < n; i++)
			data = (data << 8) | read8(src.value + 2 * i);
		const operand dst = decode_dst(sz, a);
		set_op(dst, sz, data);
		m_icount -= sz == 0 ? 14 : sz == 1 ? 23 : 46;
		break;
	}

	// NEG, NEGX
	case 0x8c: case 0x8d: case 0x8e: case 0x9c: case 0x9d: case 0x9e:
	{
		const operand dst = decode_ea(fetch8(), sz);
		if (dst.type == operand::IMM)
			illegal();
		m_icount -= 3;
		const bool x = BIT(op, 4);
		set_op(dst, sz, do_sub(sz, get_op(dst, sz), 0, x ? BIT(m_sr, 4) : 0, x, false));
		break;
	}

	// NOT
	case 0x90: case 0x91: case 0x92:
	{
		const operand dst = decode_ea(fetch8(), sz);
		if (dst.type == operand::IMM)
			illegal();
		m_icount -= 3;
		const u32 r = ~get_op(dst, sz) & sz_mask(sz);
		set_op(dst, sz, r);
		set_nz(sz, r);
		m_sr &= ~0x0003;
		break;
	}

	// SMOV, SSTR, SCMP, SSCH
	case 0x94: case 0x95:
		op_string(op);
		break;

	// BRA
	case 0x98: case 0x99: case 0x9a:
	{
		const u32 d = branch_disp(sz);
		m_pc += d;
		m_icount -= sz == 0 ? 10 : sz == 1 ? 14 : 19;
		break;
	}

	// JMP
	case 0x9b:
		m_pc = ea_address(decode_ea(fetch8(), 2));
		m_icount -= 10;
		break;

	// BEQ, BNE
	case 0xa0: case 0xa1: case 0xa2: case 0xb0: case 0xb1: case 0xb2:
	{
		const u32 d = branch_disp(sz);
		if (BIT(m_sr, 2) != BIT(op, 4))
		{
			m_pc += d;
			m_icount -= sz == 0 ? 12 : sz == 1 ? 15 : 20;
		}
		else
			m_icount -= sz == 0 ? 4 : sz == 1 ? 5 : 7;
		break;
	}

	// DADD, DSUB, DNEG
	case 0xa3: case 0xa7: case 0xaf:
		op_decimal(op);
		break;

	// Bcc:G
	case 0xa4: case 0xa5: case 0xa6:
	{
		const u8 xb = fetch8();
		const u32 d = branch_disp(sz);
		if (condition(xb & 15))
		{
			m_pc += d;
			m_icount -= sz == 0 ? 12 : sz == 1 ? 15 : 20;
		}
		else
			m_icount -= sz == 0 ? 4 : sz == 1 ? 5 : 7;
		break;
	}

	// BSR
	case 0xa8: case 0xa9: case 0xaa:
	{
		const u32 d = branch_disp(sz);
		push32(m_pc);
		m_pc += d;
		m_icount -= sz == 0 ? 10 : sz == 1 ? 14 : 18;
		break;
	}

	// JSR
	case 0xab:
	{
		const u32 target = ea_address(decode_ea(fetch8(), 2));
		push32(m_pc);
		m_pc = target;
		m_icount -= 10;
		break;
	}

	// EXTU, EXTS
	case 0xac: case 0xad: case 0xae: case 0xbc: case 0xbd: case 0xbe:
	{
		u32 &r = greg(fetch8() & 15);
		m_icount -= 4;
		const bool sign = BIT(op, 4);
		int rsz;
		switch (sz)
		{
		case 0: r = (r & 0xffff0000) | (sign ? u16(s16(s8(r))) : (r & 0xff)); rsz = 1; break;
		case 1: r = sign ? u32(s32(s16(r))) : (r & 0xffff); rsz = 2; break;
		default: r = sign ? u32(s32(s8(r))) : (r & 0xff); rsz = 2; break;
		}
		set_nz(rsz, r);
		m_sr &= ~0x0003;
		if (!sign)
			m_sr &= ~0x0008;
		break;
	}

	// XCH
	case 0xb3:
	{
		const u8 rr = fetch8();
		std::swap(greg(rr >> 4), greg(rr & 15));
		m_icount -= 6;
		break;
	}

	// SCB
	case 0xb4: case 0xb5: case 0xb6:
	{
		const u8 xb = fetch8();
		const u32 d = branch_disp(sz);
		if (condition(xb & 15))
			m_icount -= sz == 0 ? 5 : sz == 1 ? 6 : 8;
		else
		{
			u32 &r = greg(xb >> 4);
			r = (r & 0xffff0000) | ((r - 1) & 0xffff);
			if ((r & 0xffff) != 0xffff)
			{
				m_pc += d;
				m_icount -= sz == 0 ? 11 : sz == 1 ? 13 : 17;
			}
			else
				m_icount -= sz == 0 ? 7 : sz == 1 ? 8 : 10;
		}
		break;
	}

	// SET
	case 0xb7:
	{
		const u8 xb = fetch8();
		const operand dst = decode_ea(fetch8(), 0);
		if (dst.type == operand::IMM)
			illegal();
		set_op(dst, 0, condition(xb & 15) ? 0xff : 0x00);
		m_icount -= 5;
		break;
	}

	// RTD
	case 0xb8: case 0xb9: case 0xba:
	{
		const u32 d = fetch_sz(sz);
		m_pc = pop32() & 0xffffff;
		greg(15) += d;
		m_icount -= sz == 0 ? 15 : sz == 1 ? 19 : 22;
		break;
	}

	// RTS
	case 0xbb:
		m_pc = pop32() & 0xffffff;
		m_icount -= 14;
		break;

	// MOVA
	case 0xbf:
	{
		const u8 eas = fetch8();
		bool a = BIT(eas, 7);
		const u32 addr = ea_address(decode_ea(eas, 2, 0, a));
		const operand dst = decode_dst(2, a);
		set_op(dst, 2, addr);
		m_icount -= 4;
		break;
	}

	// unimplemented instructions
	case 0xc0: case 0xc1: case 0xc2: case 0xc3: case 0xc4: case 0xc5: case 0xc6: case 0xc7:
		throw exception_abort{ VEC_UNIMPL_C0, 0, m_ppc };
	case 0xc8: case 0xc9: case 0xca: case 0xcb: case 0xcc: case 0xcd: case 0xce: case 0xcf:
		throw exception_abort{ VEC_UNIMPL_C8, 0, m_ppc };

	// LINK
	case 0xd0: case 0xd1: case 0xd2:
	{
		const int n = fetch8() & 15;
		const u32 d = fetch_sz(sz);
		push32(greg(n));
		greg(n) = greg(15);
		greg(15) += d;
		m_icount -= sz == 0 ? 10 : sz == 1 ? 12 : 18;
		break;
	}

	// UNLK
	case 0xd3:
	{
		const int n = fetch8() & 15;
		greg(15) = greg(n);
		const u32 data = pop32();
		greg(n) = data;
		m_icount -= 11;
		break;
	}

	// BFEXT, BFINS, BFSCH, BFMOV
	case 0xd4: case 0xd5: case 0xd6: case 0xd7:
		op_bitfield(op);
		break;

	// MOVTP
	case 0xe0: case 0xe1:
	{
		const int s = BIT(op, 0) ? 2 : 1;
		const u8 eas = fetch8();
		if (BIT(eas, 7))
			illegal();
		const operand src = decode_ea(eas, s);
		const u32 data = get_op(src, s);
		const operand dst = decode_ea(fetch8(), s);
		if (dst.type != operand::MEM)
			illegal();
		const int n = 1 << s;
		for (int i = n - 1; i >= 0; i--)
			write8(dst.value + 2 * i, data >> (8 * (n - 1 - i)));
		m_icount -= s == 1 ? 10 : 17;
		break;
	}

	// MOVFP
	case 0xe2: case 0xe3:
	{
		const int s = BIT(op, 0) ? 2 : 1;
		const u8 eas = fetch8();
		bool a = BIT(eas, 7);
		const operand src = decode_ea(eas, s, 0, a);
		if (src.type != operand::MEM)
			illegal();
		const int n = 1 << s;
		u32 data = 0;
		for (int i = 0; i < n; i++)
			data = (data << 8) | read8(src.value + 2 * i);
		const operand dst = decode_dst(s, a);
		set_op(dst, s, data);
		m_icount -= s == 1 ? 10 : 18;
		break;
	}

	// CGBN
	case 0xe4: case 0xe5: case 0xe6: case 0xe7:
		op_cgbn(op);
		break;

	// PGBN
	case 0xe8: case 0xe9:
		op_pgbn(op);
		break;

	// SWAP
	case 0xea: case 0xeb:
	{
		const int s = BIT(op, 0) ? 2 : 1;
		const operand dst = decode_ea(fetch8(), s);
		if (dst.type == operand::IMM)
			illegal();
		u32 v = get_op(dst, s);
		v = s == 1 ? u16((v >> 8) | (v << 8)) : ((v >> 16) | (v << 16));
		set_op(dst, s, v);
		set_nz(s, v);
		m_sr &= ~0x0003;
		m_icount -= s == 1 ? 6 : 8;
		break;
	}

	// TAS
	case 0xec:
	{
		const operand dst = decode_ea(fetch8(), 0);
		if (dst.type == operand::IMM)
			illegal();
		const u32 v = get_op(dst, 0);
		set_nz(0, v);
		m_sr &= ~0x0003;
		set_op(dst, 0, v | 0x80);
		m_icount -= 7;
		break;
	}

	// MULXS, MULXU, DIVXS, DIVXU
	case 0xee: case 0xef:
		op_muldiv(op);
		break;

	// RESET
	case 0xf0:
		require_supervisor();
		m_icount -= 265;
		break;

	// RTE
	case 0xf1:
	{
		require_supervisor();
		const u16 sr = read16(m_ssp);
		const u32 pc = read32(m_ssp + 2);
		m_ssp += 6;
		m_pc = pc & 0xffffff;
		set_sr(sr);
		m_icount -= 19;
		break;
	}

	// TRAPA
	case 0xf2:
	{
		const u8 xb = fetch8();
		m_icount -= 6;
		take_exception(VEC_TRAPA + (xb & 15), m_pc);
		break;
	}

	// TRAP/cc
	case 0xf3:
	{
		const u8 xb = fetch8();
		m_icount -= 3;
		if (condition(xb & 15))
			take_exception(VEC_TRAP, m_pc);
		break;
	}

	// RTR
	case 0xf4:
	{
		const u16 ccr = pop16();
		m_pc = pop32() & 0xffffff;
		m_sr = (m_sr & 0xb700) | (ccr & 0x001f);
		m_icount -= 17;
		break;
	}

	// SLEEP
	case 0xf5:
		require_supervisor();
		m_sleep = true;
		m_icount -= 4;
		break;

	// ANDC, ORC, XORC, LDC, STC
	case 0xf8: case 0xf9: case 0xfa: case 0xfb: case 0xfc:
		op_cr(op);
		break;

	// ICBN, DCBN
	case 0xfd:
		op_icbn();
		break;
	case 0xfe:
		op_dcbn();
		break;

	// NOP
	case 0xff:
		m_icount -= 1;
		break;

	default:
		illegal_at(m_ppc);
	}
}

void hd641016_device::execute_two_operand(u8 op)
{
	const int sz = op & 3;
	const u8 eas = fetch8();
	bool a = BIT(eas, 7);
	m_icount -= 4;

	switch (op >> 2)
	{
	case 0x00: case 0x01: case 0x15: case 0x14: // ADD:G, SUB:G, ADDX, SUBX
	{
		const operand src = decode_ea(eas, sz, 0, a);
		const u32 s = get_op(src, sz);
		const operand dst = decode_dst(sz, a);
		if (dst.type == operand::IMM)
			illegal();
		const u32 d = get_op(dst, sz);
		u32 r;
		switch (op >> 2)
		{
		case 0x00: r = do_add(sz, s, d, 0, false); break;
		case 0x01: r = do_sub(sz, s, d, 0, false, false); break;
		case 0x14: r = do_add(sz, s, d, BIT(m_sr, 4), true); break;
		default: r = do_sub(sz, s, d, BIT(m_sr, 4), true, false); break;
		}
		set_op(dst, sz, r);
		break;
	}

	case 0x02: // CMP:G
	{
		const operand src = decode_ea(eas, sz, 0, a);
		const u32 s = get_op(src, sz);
		const operand dst = decode_dst(sz, a);
		do_sub(sz, s, get_op(dst, sz), 0, false, true);
		break;
	}

	case 0x03: // MOV:G
	{
		const operand src = decode_ea(eas, sz, 0, a);
		const u32 s = get_op(src, sz);
		const operand dst = decode_dst(sz, a);
		if (dst.type == operand::IMM)
			illegal();
		set_op(dst, sz, s);
		set_nz(sz, s);
		m_sr &= ~0x0003;
		break;
	}

	case 0x10: case 0x11: case 0x12: case 0x13: // ADDS, SUBS, CMPS, MOVS
	{
		const operand src = decode_ea(eas, sz, 0, a);
		const u32 s = sext(sz, get_op(src, sz));
		const operand dst = decode_dst(2, a);
		const int kind = (op >> 2) & 3;
		if (kind != 2 && dst.type == operand::IMM)
			illegal();
		switch (kind)
		{
		case 0: set_op(dst, 2, get_op(dst, 2) + s); break;
		case 1: set_op(dst, 2, get_op(dst, 2) - s); break;
		case 2: do_sub(2, s, get_op(dst, 2), 0, false, true); break;
		default: set_op(dst, 2, s); break;
		}
		break;
	}

	default: // AND, XOR, OR
	{
		const operand src = decode_ea(eas, sz, 0, a);
		const u32 s = get_op(src, sz);
		const operand dst = decode_dst(sz, a);
		if (dst.type == operand::IMM)
			illegal();
		const u32 d = get_op(dst, sz);
		const u32 r = (op >> 2) == 0x20 ? (d & s) : (op >> 2) == 0x21 ? (d ^ s) : (d | s);
		set_op(dst, sz, r);
		set_nz(sz, r);
		m_sr &= ~0x0003;
		break;
	}
	}
}

void hd641016_device::op_shift(int sz, int kind, u32 count, const operand &dst)
{
	if (dst.type == operand::IMM)
		illegal();
	const u32 mask = sz_mask(sz), sign = sz_sign(sz);
	u32 v = get_op(dst, sz);
	bool c = false, cx = BIT(m_sr, 4), vflag = false;
	for (u32 i = 0; i < count; i++)
	{
		switch (kind)
		{
		case 0: c = v & 1; v = (v >> 1) | (v & sign); break;
		case 1: c = v & 1; v >>= 1; break;
		case 2: c = v & 1; v = (v >> 1) | (c ? sign : 0); break;
		case 3: c = v & 1; v = (v >> 1) | (cx ? sign : 0); cx = c; break;
		case 4: c = v & sign; v = (v << 1) & mask; if (bool(v & sign) != c) vflag = true; break;
		case 5: c = v & sign; v = (v << 1) & mask; break;
		case 6: c = v & sign; v = ((v << 1) & mask) | (c ? 1 : 0); break;
		default: c = v & sign; v = ((v << 1) & mask) | (cx ? 1 : 0); cx = c; break;
		}
	}
	set_op(dst, sz, v);
	set_nz(sz, v);
	m_sr &= ~0x0003;
	if (vflag)
		m_sr |= 0x0002;
	if (count == 0)
	{
		if (kind == 3 || kind == 7)
			m_sr |= BIT(m_sr, 4);
	}
	else
	{
		if (c)
			m_sr |= 0x0001;
		if (kind != 2 && kind != 6)
			m_sr = (m_sr & ~0x0010) | (c ? 0x0010 : 0);
	}
	m_icount -= 4 + std::min<u32>(count, 15);
}

void hd641016_device::op_bit(int sz, int kind, u32 bitno, const operand &dst)
{
	if (kind != 3 && dst.type == operand::IMM)
		illegal();
	const u32 bit = 1U << (bitno & ((8 << sz) - 1));
	const u32 v = get_op(dst, sz);
	m_sr = (m_sr & ~0x0004) | ((v & bit) ? 0 : 0x0004);
	switch (kind)
	{
	case 0: set_op(dst, sz, v | bit); break;
	case 1: set_op(dst, sz, v ^ bit); break;
	case 2: set_op(dst, sz, v & ~bit); break;
	default: break;
	}
	m_icount -= kind == 3 ? 7 : 8;
}

void hd641016_device::op_string(u8 op)
{
	const int sz = op & 1;
	const u32 step = 1 << sz;
	const u8 xb1 = fetch8();
	const int typ = BIT(xb1, 4, 3);
	const bool compare = BIT(xb1, 7);
	const bool move = (typ & 3) == 2 || (typ & 3) == 1;
	if (typ != 0 && typ != 4 && typ != 2 && typ != 5)
		illegal_at(m_pc - 1);
	const bool backward = BIT(typ, 2);
	const u8 xb2 = fetch8();
	const u8 xb3 = compare ? fetch8() : 0;
	u32 &rc = greg(xb1 & 15);
	u32 &rs = greg(xb2 >> 4);
	u32 &rd = greg(xb2 & 15);
	const int cc = xb3 & 15;

	if ((rc & 0xffff) == 0)
	{
		m_icount -= 12;
		return;
	}

	bool found = false;
	while ((rc & 0xffff) != 0)
	{
		rc = (rc & 0xffff0000) | ((rc - 1) & 0xffff);
		if (!compare)
		{
			if (move)
			{
				if (backward)
				{
					rs -= step;
					rd -= step;
					write_sz(sz, rd, read_sz(sz, rs));
				}
				else
				{
					write_sz(sz, rd, read_sz(sz, rs));
					rs += step;
					rd += step;
				}
				m_icount -= 8;
			}
			else
			{
				if (backward)
				{
					rd -= step;
					write_sz(sz, rd, rs);
				}
				else
				{
					write_sz(sz, rd, rs);
					rd += step;
				}
				m_icount -= 4;
			}
		}
		else
		{
			u32 s, d;
			if (backward)
			{
				if (move)
				{
					rs -= step;
					s = read_sz(sz, rs);
				}
				else
					s = rs;
				rd -= step;
				d = read_sz(sz, rd);
			}
			else
			{
				s = move ? read_sz(sz, rs) : rs;
				d = read_sz(sz, rd);
				if (move)
					rs += step;
				rd += step;
			}
			const u16 saved = m_sr;
			do_sub(sz, s, d, 0, false, true);
			found = condition(cc);
			m_sr = saved;
			m_icount -= move ? 12 : 9;
			if (found)
				break;
		}

		if ((rc & 0xffff) != 0 && (m_icount <= 0 || m_nmi_pending || (m_int_level > BIT(m_sr, 8, 3))))
		{
			m_pc = m_ppc;
			return;
		}
	}

	if (compare)
	{
		greg(xb3 >> 4) = (greg(xb3 >> 4) & 0xffff0000) | (rc & 0xffff);
		m_sr = (m_sr & ~0x0004) | (found ? 0 : 0x0004);
	}
	m_icount -= 12;
}

void hd641016_device::op_bitfield(u8 op)
{
	const u8 rr = fetch8();
	if (op == 0xd7)
	{
		// BFMOV Rnx,Rnb,Rny,Rno,Rns,Rnd
		const u8 rr2 = fetch8();
		const u8 rr3 = fetch8();
		const u32 x = greg(rr >> 4) & 0xffff;
		const u32 pos = greg(rr & 15) & 15;
		u32 &ry = greg(rr2 >> 4);
		const u32 offset = greg(rr2 & 15);
		u32 &rs = greg(rr3 >> 4);
		u32 &rd = greg(rr3 & 15);
		while ((ry & 0xffff) != 0)
		{
			for (u32 i = 0; i < x; i++)
			{
				const u8 data = read8(rs + i);
				const u32 bitpos = pos + 8 * i;
				const u32 addr = rd + (bitpos >> 3);
				const int sh = bitpos & 7;
				u16 w = (read8(addr) << 8) | (sh ? read8(addr + 1) : 0);
				w = (w & ~(0xff00 >> sh)) | ((data << 8) >> sh);
				write8(addr, w >> 8);
				if (sh)
					write8(addr + 1, w & 0xff);
			}
			rs += x;
			rd += offset;
			ry = (ry & 0xffff0000) | ((ry - 1) & 0xffff);
			m_icount -= 14 + 13 * x;
			if ((ry & 0xffff) != 0 && (m_icount <= 0 || m_nmi_pending || (m_int_level > BIT(m_sr, 8, 3))))
			{
				m_pc = m_ppc;
				return;
			}
		}
		m_icount -= 12;
		return;
	}

	const u32 pos = greg(rr >> 4) & 31;
	u32 len = greg(rr & 15) & 15;
	if (len == 0)
		len = 16;
	const u8 eas = fetch8();
	auto check = [this] (const operand &o)
	{
		if (o.type == operand::IMM)
			illegal();
	};
	const operand src = decode_ea(eas, op == 0xd5 ? 1 : 2);
	check(src);
	const u32 s = get_op(src, op == 0xd5 ? 1 : 2);
	const operand dst = decode_ea(fetch8(), op == 0xd5 ? 2 : 1);
	check(dst);

	const u32 fmask = (0xffffffffU << (32 - len)) >> pos;
	switch (op)
	{
	case 0xd4: // BFEXT
	{
		const u32 field = (s << pos) >> (32 - len);
		set_op(dst, 1, field);
		m_sr = (m_sr & ~0x000f) | (field == 0 ? 0x0004 : 0) | (BIT(field, len - 1) ? 0x0008 : 0);
		m_icount -= 14;
		break;
	}

	case 0xd5: // BFINS
	{
		const u32 d = get_op(dst, 2);
		const u32 ins = ((s << (32 - len)) >> pos) & fmask;
		set_op(dst, 2, (d & ~fmask) | ins);
		const u32 field = s & ((1U << len) - 1);
		m_sr = (m_sr & ~0x000f) | (field == 0 ? 0x0004 : 0) | (BIT(field, len - 1) ? 0x0008 : 0);
		m_icount -= 23;
		break;
	}

	default: // BFSCH
	{
		const u32 field = s & fmask;
		u32 result;
		if (field == 0)
			result = pos + len + (pos + len > 32 ? 0 : 1);
		else
			result = std::countl_zero(field);
		set_op(dst, 1, result);
		m_sr = (m_sr & ~0x000f) | (field == 0 ? 0x0004 : 0) | ((field & (0x80000000U >> pos)) ? 0x0008 : 0);
		m_icount -= 20;
		break;
	}
	}
}

void hd641016_device::op_muldiv(u8 op)
{
	const u8 xb = fetch8();
	if ((xb & 0xa0) != 0)
		illegal();
	const bool word = BIT(xb, 4);
	const bool is_unsigned = BIT(xb, 6);
	const int ssz = word ? 1 : 0;
	const int dsz = word ? 2 : 1;
	const u8 eas = fetch8();
	bool a = BIT(eas, 7);
	const operand src = decode_ea(eas, ssz, 0, a);
	const u32 s = get_op(src, ssz);
	const operand dst = decode_dst(dsz, a);
	if (dst.type == operand::IMM)
		illegal();
	const u32 d = get_op(dst, dsz);

	if (op == 0xee)
	{
		u32 r;
		if (word)
			r = is_unsigned ? u32(u16(s)) * u16(d) : u32(s32(s16(s)) * s16(d));
		else
			r = is_unsigned ? u16(u8(s) * u8(d)) : u16(s16(s8(s)) * s8(d));
		set_op(dst, dsz, r);
		set_nz(dsz, r);
		m_sr &= ~0x0003;
		m_icount -= word ? 60 : 36;
		return;
	}

	if ((s & sz_mask(ssz)) == 0)
	{
		m_sr = (m_sr & ~0x000f) | 0x0004;
		m_icount -= 38;
		take_exception(VEC_ZERO_DIVIDE, m_pc);
		return;
	}

	m_icount -= word ? 75 : 55;
	if (is_unsigned)
	{
		const u32 divisor = s & sz_mask(ssz);
		const u32 q = d / divisor, r = d % divisor;
		if (q > sz_mask(ssz))
		{
			m_sr = (m_sr & ~0x0003) | 0x0002;
			return;
		}
		set_op(dst, dsz, (r << (8 << ssz)) | q);
		set_nz(ssz, q);
		m_sr &= ~0x0003;
	}
	else
	{
		const s32 divisor = s32(sext(ssz, s));
		const s32 dividend = s32(sext(dsz, d));
		const s64 q = s64(dividend) / divisor;
		const s32 r = dividend % divisor;
		if (q < -s64(sz_sign(ssz)) || q > s64(sz_sign(ssz) - 1))
		{
			m_sr = (m_sr & ~0x0003) | 0x0002;
			return;
		}
		const u32 qm = u32(q) & sz_mask(ssz);
		set_op(dst, dsz, ((u32(r) & sz_mask(ssz)) << (8 << ssz)) | qm);
		set_nz(ssz, qm);
		m_sr &= ~0x0003;
	}
}

void hd641016_device::op_decimal(u8 op)
{
	u32 s = 0;
	operand dst;
	if (op == 0xaf)
	{
		dst = decode_ea(fetch8(), 0);
		m_icount -= 4;
	}
	else
	{
		const u8 eas = fetch8();
		bool a = BIT(eas, 7);
		const operand src = decode_ea(eas, 0, 0, a);
		s = get_op(src, 0);
		dst = decode_dst(0, a);
		m_icount -= 5;
	}
	if (dst.type == operand::IMM)
		illegal();
	const u32 d = get_op(dst, 0);
	const int x = BIT(m_sr, 4);
	int lo, hi;
	bool carry;
	if (op == 0xa3)
	{
		lo = (d & 15) + (s & 15) + x;
		hi = (d >> 4) + (s >> 4);
		if (lo > 9)
		{
			lo -= 10;
			hi++;
		}
		carry = hi > 9;
		if (carry)
			hi -= 10;
	}
	else
	{
		const u32 minuend = op == 0xaf ? 0 : d;
		const u32 sub = op == 0xaf ? d : s;
		lo = int(minuend & 15) - int(sub & 15) - x;
		hi = int(minuend >> 4) - int(sub >> 4);
		if (lo < 0)
		{
			lo += 10;
			hi--;
		}
		carry = hi < 0;
		if (carry)
			hi += 10;
	}
	const u32 r = ((hi & 15) << 4) | (lo & 15);
	set_op(dst, 0, r);
	u16 f = m_sr & ~0x001b;
	if (carry)
		f |= 0x0011;
	if (r & 0x80)
		f |= 0x0008;
	if (r != 0)
		f &= ~0x0004;
	m_sr = f;
}

void hd641016_device::op_cr(u8 op)
{
	const u8 cr = fetch8();
	if (BIT(cr, 7))
		require_supervisor();
	const int sz = cr_size(cr);
	const bool known = cr == 0x01 || cr == 0x20 || cr == 0x40 || cr == 0x41 || cr == 0x80 || cr == 0x81
			|| cr == 0xa0 || cr == 0xc0 || cr == 0xc1 || cr == 0xc2 || cr == 0xc3;
	const bool ccr = cr == 0x20 || cr == 0xa0;

	if (op == 0xfc)
	{
		const operand dst = decode_ea(fetch8(), sz);
		if (dst.type == operand::IMM)
			illegal();
		set_op(dst, sz, known ? read_cr(cr) : 0);
		m_icount -= 7;
		return;
	}

	const operand src = decode_ea(fetch8(), sz);
	const u32 s = get_op(src, sz);
	m_icount -= op == 0xfb ? 13 : 10;
	if (op == 0xfb)
	{
		if (known)
			write_cr(cr, s);
		return;
	}

	const u32 c = known ? read_cr(cr) : 0;
	u32 r;
	switch (op)
	{
	case 0xf8: r = c & s; break;
	case 0xf9: r = c | s; break;
	default: r = c ^ s; break;
	}
	r &= sz_mask(sz);
	if (known)
		write_cr(cr, r);
	if (!ccr)
	{
		set_nz(sz, r);
		m_sr &= ~0x0003;
	}
}

void hd641016_device::op_cgbn(u8 op)
{
	const u8 xb = fetch8();
	const u16 rl = BIT(op, 0) ? fetch16() : 0;
	require_supervisor();
	const u8 value = BIT(op, 1) ? xb : u8(greg(xb & 15));
	const u32 old_base = global_base();
	m_ssp -= 2;
	write8(m_ssp, m_gbnr);
	set_gbnr((m_gbnr & ~global_bank_mask()) | (value & global_bank_mask()));
	const u32 new_base = global_base();
	int n = 0;
	for (int i = 0; i < 16; i++)
		if (BIT(rl, i))
		{
			m_ram[new_base + i] = m_ram[old_base + i];
			n++;
		}
	m_icount -= rl ? 6 * n + 14 : 8;
}

void hd641016_device::op_pgbn(u8 op)
{
	const u16 rl = BIT(op, 0) ? fetch16() : 0;
	require_supervisor();
	const u32 old_base = global_base();
	const u8 value = read8(m_ssp);
	m_ssp += 2;
	set_gbnr(value);
	const u32 new_base = global_base();
	int n = 0;
	for (int i = 0; i < 16; i++)
		if (BIT(rl, i))
		{
			m_ram[new_base + i] = m_ram[old_base + i];
			n++;
		}
	m_icount -= rl ? 6 * n + 12 : 9;
}

void hd641016_device::op_icbn()
{
	if (!ring_mode())
		bank_mode_violation();
	m_cbnr++;
	if ((m_cbnr & 7) == (m_vbnr & 7))
	{
		const u32 base = ring_base(m_cbnr);
		const u32 list = m_ram[base + 15];
		int n = 0;
		for (int i = 0; i < 15; i++)
			if (BIT(list, i))
			{
				m_bsp -= 4;
				write32(m_bsp, m_ram[base + i]);
				n++;
			}
		m_bsp -= 4;
		write32(m_bsp, list);
		m_vbnr = (m_vbnr & ~7) | ((m_vbnr + 1) & 7);
		m_icount -= 4 * (n + 1) + 12;
	}
	else
		m_icount -= 3;
}

void hd641016_device::op_dcbn()
{
	if (!ring_mode())
		bank_mode_violation();
	m_cbnr--;
	if ((m_cbnr & 7) == (m_vbnr & 7) && m_cbnr != 0)
	{
		m_vbnr = (m_vbnr & ~7) | ((m_vbnr - 1) & 7);
		const u32 base = ring_base(m_vbnr);
		const u32 list = read32(m_bsp);
		m_bsp += 4;
		m_ram[base + 15] = list;
		int n = 0;
		for (int i = 14; i >= 0; i--)
			if (BIT(list, i))
			{
				m_ram[base + i] = read32(m_bsp);
				m_bsp += 4;
				n++;
			}
		m_icount -= 5 * (n + 1) + 16;
	}
	else
		m_icount -= 5;
}

void hd641016_device::state_string_export(const device_state_entry &entry, std::string &str) const
{
	switch (entry.index())
	{
	case STATE_GENFLAGS:
		str = string_format("%c-%c%c-<%d> %c%c%c%c%c",
				BIT(m_sr, 15) ? 'T' : '.',
				BIT(m_sr, 13) ? 'S' : 'U',
				BIT(m_sr, 12) ? 'I' : '.',
				BIT(m_sr, 8, 3),
				BIT(m_sr, 4) ? 'X' : '.',
				BIT(m_sr, 3) ? 'N' : '.',
				BIT(m_sr, 2) ? 'Z' : '.',
				BIT(m_sr, 1) ? 'V' : '.',
				BIT(m_sr, 0) ? 'C' : '.');
		break;
	}
}
