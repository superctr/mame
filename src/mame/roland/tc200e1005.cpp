// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Toshiba TC200E1005 (Roland BA gate array)

    Registers, through an index at +0 and the selected register at +4:
    - 1: the module's geometry: bit 31 valid, bit 28 two ranks, 27:24
      banks, 23:20 a bank's size (8 MB << n), then column and timing
      fields
    - 4: 0 no module; F000 the module after the SDRAM; FF00 the module
      across the whole window and the SDRAM off
    - 8: a byte address; writing it starts the command in register 10
    - 10: the command (1 read a block, 2 write blocks through the port,
      3 write the buffer); read, bits 5:4 are busy
    The block port at +8 moves 128 longs, after which the address steps
    by 512 bytes: reads load the next block, writes store theirs.  A long
    comes back with its 16-bit halves exchanged; the exchange is put on
    the way in.  On the WX's port each block's first read returns nothing.

    TODO:
    - registers 0 and 5, register 1's timing fields, register 4's other
      values (the MC-909 writes 11011111)
    - the wave bus side, which the XV's voices read the SDRAM through

***************************************************************************/

#include "emu.h"
#include "tc200e1005.h"

#define VERBOSE (0)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(TC200E1005, tc200e1005_device, "tc200e1005", "Toshiba TC200E1005 (Roland BA)")

tc200e1005_device::tc200e1005_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, TC200E1005, tag, owner, clock)
	, m_base(0)
	, m_bytes(0x100'0000)
	, m_latency(0)
	, m_window_base(0)
	, m_window_bytes(0)
	, m_module(nullptr)
	, m_module_bytes(0)
{
}

void tc200e1005_device::device_start()
{
	m_sdram = make_unique_clear<u32[]>(m_bytes / 4);
	save_pointer(NAME(m_sdram), m_bytes / 4);
	save_item(NAME(m_index));
	save_item(NAME(m_reg));
	save_item(NAME(m_buf));
	save_item(NAME(m_ptr));
	save_item(NAME(m_wait));
	save_item(NAME(m_latch));
}

void tc200e1005_device::device_reset()
{
	m_index = 0;
	m_ptr = 0;
	m_wait = 0;
	m_latch = 0;
	std::fill(std::begin(m_reg), std::end(m_reg), 0);
	std::fill(std::begin(m_buf), std::end(m_buf), 0);
}

void tc200e1005_device::map(address_map &map)
{
	map(0x0, 0x3).rw(FUNC(tc200e1005_device::index_r), FUNC(tc200e1005_device::index_w));
	map(0x4, 0x7).rw(FUNC(tc200e1005_device::reg_r), FUNC(tc200e1005_device::reg_w));
	map(0x8, 0xb).rw(FUNC(tc200e1005_device::port_r), FUNC(tc200e1005_device::port_w));
}

u32 tc200e1005_device::index_r()
{
	return m_index;
}

void tc200e1005_device::index_w(u32 data)
{
	m_index = data & 15;
}

u32 tc200e1005_device::reg_r()
{
	return m_index == REG_COMMAND ? 0 : m_reg[m_index];
}

void tc200e1005_device::reg_w(u32 data)
{
	if (m_index != REG_ADDRESS && m_index != REG_COMMAND)
		LOG("%s: register %x = %08x\n", machine().describe_context(), m_index, data);
	m_reg[m_index] = data;
	if (m_index == REG_ADDRESS)
		start(m_reg[REG_COMMAND]);
}

u32 tc200e1005_device::port_r()
{
	if (m_wait)
	{
		if (!machine().side_effects_disabled())
			m_wait--;
		return m_latch;
	}
	const u32 data = m_latch = m_buf[m_ptr];
	if (!machine().side_effects_disabled() && ++m_ptr == BLOCK_WORDS)
	{
		advance();
		load();
	}
	return data;
}

void tc200e1005_device::port_w(u32 data)
{
	m_buf[m_ptr] = (data << 16) | (data >> 16);
	if (++m_ptr == BLOCK_WORDS)
	{
		m_ptr = 0;
		if (m_reg[REG_COMMAND] == 2)
		{
			store();
			advance();
		}
	}
}

void tc200e1005_device::start(u32 command)
{
	m_ptr = 0;
	switch (command)
	{
	case 1: load(); break;
	case 2: break;
	case 3: store(); break;
	default:
		LOG("%s: command %x at %08x\n", machine().describe_context(), command, m_reg[REG_ADDRESS]);
		break;
	}
}

u32 tc200e1005_device::module_bytes() const
{
	const u32 geometry = m_reg[REG_GEOMETRY];
	if (!m_module || !BIT(geometry, 31))
		return 0;
	const u64 bytes = (u64(0x80'0000) << BIT(geometry, 20, 4)) * BIT(geometry, 24, 4) * (BIT(geometry, 28) ? 2 : 1);
	return u32(std::min<u64>({ bytes, m_module_bytes, m_window_bytes }));
}

u32 *tc200e1005_device::long_at(u32 address) const
{
	const u32 select = m_reg[REG_SELECT];
	const bool whole = m_module && BIT(select, 8, 4) == 15;
	const u32 offset = address - m_base;
	if (!whole && offset < m_bytes)
		return &m_sdram[offset / 4];
	if (m_module && BIT(select, 12, 4) == 15)
	{
		const u32 at = address - (whole ? m_window_base : m_base + m_bytes);
		if (at < module_bytes())
			return &m_module[at / 4];
	}
	return nullptr;
}

u32 tc200e1005_device::read_long(u32 address) const
{
	const u32 *const at = long_at(address);
	return at ? *at : 0xffff'ffff;
}

void tc200e1005_device::load()
{
	const u32 address = m_reg[REG_ADDRESS] & ~3U;
	for (unsigned n = 0; n < BLOCK_WORDS; n++)
		m_buf[n] = read_long(address + 4 * n);
	m_ptr = 0;
	m_wait = m_latency;
}

void tc200e1005_device::store()
{
	const u32 address = m_reg[REG_ADDRESS] & ~3U;
	for (unsigned n = 0; n < BLOCK_WORDS; n++)
	{
		u32 *const at = long_at(address + 4 * n);
		if (at)
			*at = m_buf[n];
	}
}

void tc200e1005_device::advance()
{
	m_reg[REG_ADDRESS] += BLOCK_WORDS * 4;
}
