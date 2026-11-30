// license:BSD-3-Clause
// copyright-holders:superctr

#include "emu.h"
#include "l6029.h"

#include <cmath>

DEFINE_DEVICE_TYPE(L6029, l6029_device, "l6029", "Akai L6029 DFL")

l6029_device::l6029_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, L6029, tag, owner, clock)
{
}

void l6029_device::device_start()
{
	save_item(NAME(m_regs));
	save_item(NAME(m_cutoff));
	save_item(NAME(m_sel_reg));
	save_item(NAME(m_sel_slot));
	save_item(NAME(m_last));
}

void l6029_device::device_reset()
{
	std::fill(&m_regs[0][0][0], &m_regs[0][0][0] + SLOTS * REGS * 2, 0);
	std::fill(std::begin(m_cutoff), std::end(m_cutoff), 0.0);
	m_sel_reg = 0;
	m_sel_slot = 0;
	m_last = machine().time();
}

void l6029_device::advance()
{
	const attotime now = machine().time();
	const double samples = (now - m_last).as_double() * clock() / CLOCKS_PER_SAMPLE;
	m_last = now;
	if (samples <= 0)
		return;

	for (unsigned s = 0; s < SLOTS; s++)
	{
		const double target = m_regs[s][1][0];
		const s32 rate = util::sext(m_regs[s][1][1], 15);
		double &c = m_cutoff[s];
		if (rate > 0 && c < target)
			c = std::min(target, std::max(c, 1.0) * std::pow(1.0 + rate / GLIDE_K, samples));
		else if (rate < 0 && c > target)
			c = std::max(target, c * std::pow(1.0 + rate / GLIDE_K, samples));
	}
}

u16 l6029_device::read(offs_t offset)
{
	switch (offset & 7)
	{
	case 1:
		return m_regs[m_sel_slot][m_sel_reg][0];

	case 2:
		if (m_sel_reg == 4)
		{
			if (!machine().side_effects_disabled())
				advance();
			return u16(m_cutoff[m_sel_slot]);
		}
		return m_regs[m_sel_slot][m_sel_reg][1];

	default:
		return 0;
	}
}

void l6029_device::write(offs_t offset, u16 data)
{
	switch (offset & 7)
	{
	case 0:
		m_sel_reg = (data >> 8) & (REGS - 1);
		m_sel_slot = data & (SLOTS - 1);
		break;

	case 1:
	case 2:
		advance();
		m_regs[m_sel_slot][m_sel_reg][offset - 1] = data;
		if (m_sel_reg == 4 && offset == 2)
			m_cutoff[m_sel_slot] = data;
		break;

	default:
		break;
	}
}
