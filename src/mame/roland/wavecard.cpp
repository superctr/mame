// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland wave ROM boards and cards.

    A mask ROM on a board or a card that sits on the host's wave bus, one
    byte a cell, carrying its own directory and its own name.  The socket
    is the same in every machine that takes one, and so is the line swap
    the ROM wears; each host decides only where its sockets answer and
    which pin reads the sense line.

    SR-JV80 wave expansion boards are 8 MB, bar the Experience demo boards
    at 2 MB; SRX boards are 32 MB and word wide.  Roland's own compatibility
    guide names every machine that takes one and how many sockets of each
    kind it has:

        SR-JV80  SRX  machines
           1       -  JV-80, JV-90, JV-1000, JV-880, JD-990, JV-1010
           2       -  XP-30
           4       -  XP-50, XP-60, XP-80, JV-1080
           8       -  JV-2080
           1       2  Fantom FA76
           2       2  XV-88
           4       2  XV-3080
           4       4  XV-5080
           -       1  Juno G, G-70, MC-909
           -       2  RD-700, RD-700SX, E-80, XV-5050, XV-2020
           -       4  Fantom S/S88, Fantom X/6/7/8/Xa
           -       6  Fantom XR

    SO-PCM1 and SO-JD80 PCM cards are 1 or 2 MB and go in the JD-800 and
    the JD-990.

****************************************************************************/

#include "emu.h"
#include "wavecard.h"

#include <algorithm>
#include <vector>


namespace {

constexpr u8 SRJV80_LINES[19] = { 2, 0, 3, 4, 1, 9, 13, 10, 18, 17, 6, 15, 11, 16, 8, 5, 12, 7, 14 };
constexpr u8 SRX_LINES[18] = { 0, 4, 2, 3, 1, 13, 7, 12, 5, 10, 16, 9, 6, 8, 14, 17, 11, 15 };

} // anonymous namespace


DEFINE_DEVICE_TYPE(ROLAND_SRJV80_SLOT, roland_srjv80_slot_device, "roland_srjv80_slot", "Roland SR-JV80 expansion board socket")
DEFINE_DEVICE_TYPE(ROLAND_SRX_SLOT, roland_srx_slot_device, "roland_srx_slot", "Roland SRX expansion board socket")
DEFINE_DEVICE_TYPE(ROLAND_SOPCM1_SLOT, roland_sopcm1_slot_device, "roland_sopcm1_slot", "Roland PCM card slot")

roland_wavecard_device::roland_wavecard_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock,
		u32 min_size, u32 max_size, const char *size_error, const u8 *address_lines, int lines,
		const char *type_name, const char *brief_type_name)
	: device_t(mconfig, type, tag, owner, clock)
	, device_cartrom_image_interface(mconfig, *this)
	, m_min_size(min_size)
	, m_max_size(max_size)
	, m_size_error(size_error)
	, m_address_lines(address_lines)
	, m_lines(lines)
	, m_type_name(type_name)
	, m_brief_type_name(brief_type_name)
	, m_size(0)
	, m_open(0)
{
}

roland_wavecard_device &roland_wavecard_device::set_image_names(std::string type_name, std::string brief_type_name)
{
	m_type_name = std::move(type_name);
	m_brief_type_name = std::move(brief_type_name);
	return *this;
}

void roland_wavecard_device::device_start()
{
}


void roland_wavecard_device::descramble(u8 *rom, u32 size, const u8 *address_lines, int lines)
{
	constexpr u8 DATA_LINES[8] = { 2, 0, 4, 5, 7, 6, 3, 1 };

	const std::vector<u8> scrambled(rom, rom + size);
	for (u32 i = 0; i < size; i++)
	{
		u32 address = i & ~((1U << lines) - 1);
		for (int bit = 0; bit < lines; bit++)
			if (BIT(i, bit))
				address |= 1 << address_lines[bit];

		const u8 source = scrambled[address];
		u8 data = 0;
		for (int bit = 0; bit < 8; bit++)
			if (BIT(source, DATA_LINES[bit]))
				data |= 1 << bit;
		rom[i] = data;
	}
}

std::pair<std::error_condition, std::string> roland_wavecard_device::call_load()
{
	const u32 size = loaded_through_softlist() ? get_software_region_length("rom") : length();
	if (size < m_min_size || size > m_max_size || (size & 0x7ffff))
		return std::make_pair(image_error::INVALIDLENGTH, m_size_error);

	m_size = size;
	m_rom = std::make_unique<u8 []>(m_size);
	if (loaded_through_softlist())
		std::copy_n(get_software_region("rom"), m_size, m_rom.get());
	else if (fread(m_rom.get(), m_size) != m_size)
	{
		m_rom.reset();
		return std::make_pair(image_error::UNSPECIFIED, "Error reading file");
	}

	descramble(m_rom.get(), m_size, m_address_lines, m_lines);
	return std::make_pair(std::error_condition(), std::string());
}

void roland_wavecard_device::call_unload()
{
	m_rom.reset();
	m_size = 0;
}


roland_srjv80_slot_device::roland_srjv80_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: roland_wavecard_device(mconfig, ROLAND_SRJV80_SLOT, tag, owner, clock, 0x200000, 0x800000, "Expansion boards are 2 or 8 MB", SRJV80_LINES, 19, "expboard", "exp")
{
}

void roland_srjv80_slot_device::descramble_rom(u8 *rom, u32 size)
{
	descramble(rom, size, SRJV80_LINES, 19);
}

roland_srx_slot_device::roland_srx_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: roland_wavecard_device(mconfig, ROLAND_SRX_SLOT, tag, owner, clock, 0x2000000, 0x2000000, "SRX boards are 32 MB", SRX_LINES, 18, "srxboard", "srx")
{
}

void roland_srx_slot_device::descramble_rom(u8 *rom, u32 size)
{
	descramble(rom, size, SRX_LINES, 18);
}

roland_sopcm1_slot_device::roland_sopcm1_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: roland_wavecard_device(mconfig, ROLAND_SOPCM1_SLOT, tag, owner, clock, 0x100000, 0x200000, "PCM cards are 1 or 2 MB", SRJV80_LINES, 19, "pcmcard", "pcm")
	, m_sense_cb(*this)
{
}

std::pair<std::error_condition, std::string> roland_sopcm1_slot_device::call_load()
{
	auto result = roland_wavecard_device::call_load();
	if (!result.first)
		m_sense_cb(1);
	return result;
}

void roland_sopcm1_slot_device::call_unload()
{
	roland_wavecard_device::call_unload();
	m_sense_cb(0);
}
