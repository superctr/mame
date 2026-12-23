// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Epson S1D13705 LCD controller with 80 KB of display memory

    - display memory at 00000-13fff, the registers at 1ffe0-1ffff
    - 1, 2, 4 or 8 bits a pixel through a 256-entry look-up table of
      4-bit red, green and blue

***************************************************************************/

#ifndef MAME_VIDEO_S1D13705_H
#define MAME_VIDEO_S1D13705_H

#pragma once


class s1d13705_device : public device_t
{
public:
	s1d13705_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr u32 VRAM_SIZE = 0x14000;
	static constexpr u32 REGS = 0x1ffe0;
	static constexpr u8 REVISION = 0x24;

	std::unique_ptr<u8[]> m_vram;
	u8 m_regs[0x20];
	u8 m_lut[0x100][3];
	u8 m_lut_index;
	u8 m_lut_phase;
};

DECLARE_DEVICE_TYPE(S1D13705, s1d13705_device)

#endif // MAME_VIDEO_S1D13705_H
