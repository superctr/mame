// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Korg memory cards

    Battery-backed RAM with a write protect switch, or ROM
    - MCR-03, 32 KB, 32-pin Bee Card (M1, M1R)
    - SRC-512, 64 KB, 38-pin Fujitsu card (01/W, 01R/W)
    - 32 KB PROG card (Wavestation)
    The 01/W's slot takes up to 128 KB

***************************************************************************/

#include "emu.h"
#include "korg_memcard.h"

#include <algorithm>

DEFINE_DEVICE_TYPE(KORG_MEMCARD, korg_memcard_device, "korg_memcard", "Korg Memory Card")

korg_memcard_device::korg_memcard_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, KORG_MEMCARD, tag, owner, clock)
	, device_memcard_image_interface(mconfig, *this)
	, m_detect_cb(*this)
	, m_size(0)
	, m_new_size(0x8000)
{
}

void korg_memcard_device::device_start()
{
	m_ram = std::make_unique<u8 []>(MAX_SIZE);
	std::fill_n(m_ram.get(), MAX_SIZE, 0xff);

	save_pointer(NAME(m_ram), MAX_SIZE);
	save_item(NAME(m_size));
}

void korg_memcard_device::write(offs_t offset, u8 data)
{
	if (m_size && !is_readonly())
		m_ram[offset & (m_size - 1)] = data;
}

std::pair<std::error_condition, std::string> korg_memcard_device::call_load()
{
	const u64 size = length();
	if (size != 0x8000 && size != 0x10000 && size != 0x20000)
		return std::make_pair(image_error::INVALIDLENGTH, "Memory cards are 32, 64 or 128 KB");

	fseek(0, SEEK_SET);
	if (fread(m_ram.get(), size) != size)
		return std::make_pair(std::errc::io_error, "Error reading file");

	m_size = size;
	m_detect_cb(1);
	return std::make_pair(std::error_condition(), std::string());
}

void korg_memcard_device::call_unload()
{
	if (m_size && !is_readonly())
	{
		fseek(0, SEEK_SET);
		fwrite(m_ram.get(), m_size);
	}
	std::fill_n(m_ram.get(), MAX_SIZE, 0xff);
	m_size = 0;
	m_detect_cb(0);
}

std::pair<std::error_condition, std::string> korg_memcard_device::call_create(int format_type, util::option_resolution *format_options)
{
	std::fill_n(m_ram.get(), m_new_size, 0);
	if (fwrite(m_ram.get(), m_new_size) != m_new_size)
		return std::make_pair(std::errc::io_error, "Error writing file");

	m_size = m_new_size;
	m_detect_cb(1);
	return std::make_pair(std::error_condition(), std::string());
}
