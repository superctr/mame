// license:BSD-3-Clause
// copyright-holders:superctr
#ifndef MAME_KORG_KORG_MEMCARD_H
#define MAME_KORG_KORG_MEMCARD_H

#pragma once

#include "imagedev/memcard.h"


class korg_memcard_device : public device_t, public device_memcard_image_interface
{
public:
	korg_memcard_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// size of a new card
	korg_memcard_device &set_new_size(u32 size) { m_new_size = size; return *this; }

	auto detect_handler() { return m_detect_cb.bind(); }

	u8 read(offs_t offset) { return m_size ? m_ram[offset & (m_size - 1)] : 0xff; }
	void write(offs_t offset, u8 data);
	int detect_r() const { return m_size ? 1 : 0; }
	int protect_r() const { return (m_size && is_readonly()) ? 1 : 0; }

	virtual bool is_reset_on_load() const noexcept override { return false; }
	virtual const char *file_extensions() const noexcept override { return "bin,rom"; }

	virtual std::pair<std::error_condition, std::string> call_load() override ATTR_COLD;
	virtual void call_unload() override ATTR_COLD;
	virtual std::pair<std::error_condition, std::string> call_create(int format_type, util::option_resolution *format_options) override ATTR_COLD;

protected:
	virtual void device_start() override ATTR_COLD;

private:
	static constexpr u32 MAX_SIZE = 0x20000;

	devcb_write_line m_detect_cb;

	std::unique_ptr<u8 []> m_ram;
	u32 m_size;
	u32 m_new_size;
};

DECLARE_DEVICE_TYPE(KORG_MEMCARD, korg_memcard_device)

#endif // MAME_KORG_KORG_MEMCARD_H
