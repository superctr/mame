// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Toshiba TC200E1005 (Roland BA gate array)

    The sample RAM's controller: the CPU reaches the SDRAM through it a
    512-byte block at a time.  The MC-909 and the Fantom-S carry it beside
    the XV; the WX of the Fantom-X has the same block behind its CS32 pin.

***************************************************************************/

#ifndef MAME_ROLAND_TC200E1005_H
#define MAME_ROLAND_TC200E1005_H

#pragma once

class tc200e1005_device : public device_t
{
public:
	tc200e1005_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// the SDRAM's window in the BA's byte addresses; other addresses read all ones
	void set_sdram(u32 base, u32 bytes) { m_base = base; m_bytes = bytes; }

	// reads through the port that return nothing after each block is loaded (the WX's port: one)
	void set_read_latency(unsigned words) { m_latency = words; }

	// the DIMM's window: a module follows the SDRAM, or fills the window from its start with the SDRAM off
	void set_module_window(u32 base, u32 bytes) { m_window_base = base; m_window_bytes = bytes; }

	// the module's storage, which register 1 sizes and register 4 maps
	void set_module(u32 *storage, u32 bytes) { m_module = storage; m_module_bytes = bytes; }

	// host interface: index, indexed register, block port; 32 bits each
	void map(address_map &map) ATTR_COLD;

	u32 *sdram() { return m_sdram.get(); }

	// the long at a byte address as the memory holds it, all ones where nothing answers
	u32 read_long(u32 address) const;

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	static constexpr unsigned BLOCK_WORDS = 128;
	enum { REG_GEOMETRY = 1, REG_SELECT = 4, REG_ADDRESS = 8, REG_COMMAND = 10 };

	u32 index_r();
	void index_w(u32 data);
	u32 reg_r();
	void reg_w(u32 data);
	u32 port_r();
	void port_w(u32 data);

	void start(u32 command);
	void load();
	void store();
	void advance();
	u32 module_bytes() const;
	u32 *long_at(u32 address) const;

	u32 m_base;
	u32 m_bytes;
	unsigned m_latency;
	u32 m_window_base;
	u32 m_window_bytes;
	u32 *m_module;
	u32 m_module_bytes;
	std::unique_ptr<u32[]> m_sdram;
	u32 m_index;
	u32 m_reg[16];
	u32 m_buf[BLOCK_WORDS];
	u32 m_ptr;
	u32 m_wait;
	u32 m_latch;
};

DECLARE_DEVICE_TYPE(TC200E1005, tc200e1005_device)

#endif // MAME_ROLAND_TC200E1005_H
