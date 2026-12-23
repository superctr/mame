// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Epson S1D13705 LCD controller

***************************************************************************/

#include "emu.h"
#include "s1d13705.h"

#include "screen.h"

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(S1D13705, s1d13705_device, "s1d13705", "Epson S1D13705 LCD controller")

s1d13705_device::s1d13705_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, S1D13705, tag, owner, clock)
	, m_lut_index(0)
	, m_lut_phase(0)
{
}

void s1d13705_device::device_start()
{
	m_vram = std::make_unique<u8[]>(VRAM_SIZE);
	std::fill_n(&m_vram[0], VRAM_SIZE, 0);
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	std::fill_n(&m_lut[0][0], 0x300, 0);
	save_pointer(NAME(m_vram), VRAM_SIZE);
	save_item(NAME(m_regs));
	save_item(NAME(m_lut));
	save_item(NAME(m_lut_index));
	save_item(NAME(m_lut_phase));
}

void s1d13705_device::device_reset()
{
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	m_lut_index = 0;
	m_lut_phase = 0;
}

u8 s1d13705_device::read(offs_t offset)
{
	if (offset < VRAM_SIZE)
		return m_vram[offset];
	if (offset < REGS)
		return 0xff;
	const u8 reg = offset & 0x1f;
	switch (reg)
	{
	case 0x00:
		return REVISION;
	case 0x15:
		return m_lut_index;
	case 0x17:
		return m_lut[m_lut_index][m_lut_phase] << 4;
	default:
		return m_regs[reg];
	}
}

void s1d13705_device::write(offs_t offset, u8 data)
{
	if (offset < VRAM_SIZE)
	{
		m_vram[offset] = data;
		return;
	}
	if (offset < REGS)
		return;
	const u8 reg = offset & 0x1f;
	LOG("%s: reg %02x = %02x\n", machine().describe_context(), reg, data);
	m_regs[reg] = data;
	switch (reg)
	{
	case 0x15:
		m_lut_index = data;
		m_lut_phase = 0;
		break;
	case 0x17:
		m_lut[m_lut_index][m_lut_phase] = data >> 4;
		if (++m_lut_phase == 3)
		{
			m_lut_phase = 0;
			m_lut_index++;
		}
		break;
	}
}

u32 s1d13705_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (BIT(m_regs[0x02], 3) || (m_regs[0x03] & 3) != 3)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}
	const int bpp = 1 << (m_regs[0x02] >> 6);
	const int width = (m_regs[0x04] + 1) * 8;
	const u32 start = (m_regs[0x0c] | m_regs[0x0d] << 8 | BIT(m_regs[0x10], 0) << 16) * 2;
	const u32 stride = width * bpp / 8 + m_regs[0x11] * 2;
	rgb_t pens[0x100];
	for (int i = 0; i < 0x100; i++)
		pens[i] = rgb_t(pal4bit(m_lut[i][0]), pal4bit(m_lut[i][1]), pal4bit(m_lut[i][2]));
	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		u32 *const dest = &bitmap.pix(y);
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
		{
			const u32 bit = x * bpp;
			const u8 byte = m_vram[(start + y * stride + bit / 8) % VRAM_SIZE];
			const u8 pixel = (byte >> (8 - bpp - bit % 8)) & ((1 << bpp) - 1);
			dest[x] = pens[pixel];
		}
	}
	return 0;
}
