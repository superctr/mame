// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Akai L7A0986 L6029 DFL ("digital filter")

    - 32 slots, one per DSP-A voice, each 8 registers of two 16-bit words
    - CPU interface: select (register, slot), word 0, word 1
    - A cutoff that glides toward its target, readable live

    TODO:
    - The filter itself and its audio links to the DSP-A (U0/U1)
    - The tone section, register 3's effect and the DRAM

***************************************************************************/

#ifndef MAME_SOUND_L6029_H
#define MAME_SOUND_L6029_H

#pragma once

class l6029_device : public device_t
{
public:
	l6029_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	u16 read(offs_t offset);
	void write(offs_t offset, u16 data);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr unsigned CLOCKS_PER_SAMPLE = 768;
	static constexpr unsigned SLOTS = 32;
	static constexpr unsigned REGS = 8;
	static constexpr double GLIDE_K = 32768.0;

	void advance();

	u16 m_regs[SLOTS][REGS][2];
	double m_cutoff[SLOTS];
	u8 m_sel_reg;
	u8 m_sel_slot;
	attotime m_last;
};

DECLARE_DEVICE_TYPE(L6029, l6029_device)

#endif // MAME_SOUND_L6029_H
