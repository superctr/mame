// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Roland WSP (T6TZ3AFG-0001, T6TZ3XBG-0001)

    The host interface: the windows' words, the program rows, the ERAM
    records, the 0x4000 space, the parameter and voice writes.  The cores
    do not run yet.

***************************************************************************/

#include "emu.h"
#include "roland_wsp.h"

#define LOG_HOST  (1U << 1)
#define LOG_SPACE (1U << 2)
#define LOG_VOICE (1U << 3)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(ROLAND_WSP, roland_wsp_device, "roland_wsp", "Roland WSP")

roland_wsp_device::roland_wsp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, ROLAND_WSP, tag, owner, clock)
	, m_int_cb(*this)
	, m_pram(*this, "pram%u", 0U, size_t(ROWS * 4 * 2), ENDIANNESS_LITTLE)
	, m_records(*this, "records%u", 0U, size_t(RECORDS * 4), ENDIANNESS_LITTLE)
	, m_space4000(*this, "space4000_%u", 0U, size_t(0x400 * 2), ENDIANNESS_LITTLE)
{
}

void roland_wsp_device::device_start()
{
	for (int c = 0; c < 2; c++)
	{
		core &k = m_core[c];
		std::fill(std::begin(k.reg), std::end(k.reg), 0);
		for (auto &v : k.voice)
			std::fill(std::begin(v), std::end(v), 0);
		std::fill(std::begin(k.param), std::end(k.param), 0);
		k.addr = k.latch = k.enable = k.pending = 0;
		save_item(NAME(k.reg), c);
		save_item(NAME(k.addr), c);
		save_item(NAME(k.latch), c);
		save_item(NAME(k.enable), c);
		save_item(NAME(k.pending), c);
		save_item(NAME(k.voice), c);
		save_item(NAME(k.param), c);
	}
}

void roland_wsp_device::device_reset()
{
	for (auto &k : m_core)
		k.enable = k.pending = 0;
	update_int();
}

void roland_wsp_device::update_int()
{
	const bool active = (m_core[0].pending & m_core[0].enable) || (m_core[1].pending & m_core[1].enable);
	m_int_cb(active ? 0 : 1);
}

void roland_wsp_device::space_w(int c, u16 data)
{
	core &k = m_core[c];
	const u16 a = k.addr;
	if (a >= 0x1000 && a < 0x1000 + ROWS * 4)
		m_pram[c][a - 0x1000] = data;
	else if (a >= 0x3000 && a < 0x3000 + RECORDS)
	{
		m_records[c][a - 0x3000] = (u32(data) << 16) | k.latch;
		LOGMASKED(LOG_SPACE, "core %d record %02x = %08x\n", c, a - 0x3000, m_records[c][a - 0x3000]);
	}
	else if (a >= 0x4000 && a < 0x4400)
		m_space4000[c][a - 0x4000] = data;
	else
		LOGMASKED(LOG_SPACE, "core %d write %04x = %04x\n", c, a, data);

	// a program row takes three words at 0x1000 + 4 row; its W3 at + 3 is written alone
	if (a >= 0x1000 && a < 0x1000 + ROWS * 4 && (a & 3) == 2)
		k.addr = a + 2;
	else
		k.addr = a + 1;
}

u16 roland_wsp_device::space_r(int c)
{
	core &k = m_core[c];
	const u16 a = k.addr;
	u16 data = 0;
	if (a >= 0x1000 && a < 0x1000 + ROWS * 4)
		data = m_pram[c][a - 0x1000];
	else if (a >= 0x3000 && a < 0x3000 + RECORDS)
		data = m_records[c][a - 0x3000] >> 16;
	else if (a >= 0x4000 && a < 0x4400)
		data = m_space4000[c][a - 0x4000];
	if (!machine().side_effects_disabled())
	{
		if (a >= 0x1000 && a < 0x1000 + ROWS * 4 && (a & 3) == 2)
			k.addr = a + 2;
		else
			k.addr = a + 1;
	}
	return data;
}

u16 roland_wsp_device::host_r(offs_t offset, u16 mem_mask)
{
	const int c = BIT(offset, 8);
	const unsigned w = offset & 0xff;
	core &k = m_core[c];
	switch (w)
	{
	case 0x04:
	{
		// a 32-bit cell or record read: the low half here, the high half next at word 0x05
		const u16 a = k.addr;
		if (a >= 0x3000 && a < 0x3000 + RECORDS)
			return m_records[c][a - 0x3000] & 0xffff;
		return space_r(c);
	}
	case 0x05:
		return space_r(c);
	case 0x0f:
		return k.pending & k.enable;
	case 0x1a:
		return (c << 10);
	default:
		return k.reg[w];
	}
}

void roland_wsp_device::host_w(offs_t offset, u16 data, u16 mem_mask)
{
	const int c = BIT(offset, 8);
	const unsigned w = offset & 0xff;
	core &k = m_core[c];
	COMBINE_DATA(&k.reg[w]);
	data = k.reg[w];
	LOGMASKED(LOG_HOST, "core %d word %02x = %04x\n", c, w, data);
	switch (w)
	{
	case 0x04:
		k.latch = data;
		break;
	case 0x05:
		space_w(c, data);
		break;
	case 0x06:
		k.addr = data;
		break;
	case 0x0f:
		k.enable = data;
		update_int();
		break;
	case 0x10:
		k.pending &= ~data;
		update_int();
		break;
	case 0x97:
	{
		// the long at byte 0x12c, low half first: parameter n at word 0x02 = n - 0x380, or a voice's ramp
		const unsigned n = k.reg[0x02] & 0x3f;
		k.param[n] = (u32(data) << 16) | k.reg[0x96];
		k.voice[n][w - 0x60] = data;
		break;
	}
	default:
		if (w >= 0x60)
		{
			k.voice[k.reg[0x02] & 0x3f][w - 0x60] = data;
			LOGMASKED(LOG_VOICE, "core %d voice %02x word %02x = %04x\n", c, k.reg[0x02] & 0x3f, w, data);
		}
		break;
	}
}
