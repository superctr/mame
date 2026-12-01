// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland MC-909 Sampling Groovebox

    Main board:
    - IC1 HD6417706F133 (SH7706), 16 MHz x 8, big-endian
    - IC19 MBM29LV160BE flash, 2 MB: the boot program (not dumped)
    - IC2/IC6 HY57V641620 SDRAM, 16 MB work RAM
    - IC53 TC58256AFT NAND flash, 32 MB: the internal disk (B:), program file
      and user data
    - IC27 TC223C660CF-503 XV tone generator; IC28 128 Mbit wave ROM (not
      dumped); IC20/IC24 SDRAM and a DIMM slot as wave RAM; IC25 effect DRAM
    - IC22 TC223C080AF-101 ESP4, effects; IC37 LC324260 DRAM, 256K x 16
    - IC4 TC200E06 "PPC", IC21 TC200E1005AF-11 "BA" gate arrays
    - IC49 M66273FP LCD controller, 320 x 240
    - IC36 M66291GP USB function controller
    - IC60 AK4527B codec, IC75 UDA1351TS DAC with receiver, IC62 TC9271FS
      transmitter

    Panel sheet:
    - IC2 HD6433061G43 (H8/3061, mask ROM, not dumped): panel, pads, sliders,
      D Beam
    - IC20 SSC1080F0B key scan gate array

    00000000-001fffff  boot flash (area 0)
    00800000-00803fff  ESP4 host port (area 0, 8 bits)
    08020000, 08040000 PPC (area 2, 32 bits)
    0c000000-0cffffff  SDRAM (area 3)
    10000000-1000000f  latch, IRQ status (area 4)
    18000000-180000ff  XV host registers (area 6, 16 bits)
    18200200-1820027f  M66291 USB controller (area 6)
    Ports C/D: the NAND; ports E/H: I2C (the DIMM's SPD)

    TODO:
    - the interrupt at INTEVT 0x320 that MAME's SH-3 raises once the
      program has set up its devices; nothing registered takes it
    - the XV, PPC, BA, NAND, LCD, USB, panel CPU, converters

    The boot program is not in Roland's updates.  It loads B:\ROLAND\GPRO.PRG,
    an LZ98L016 image, to 8c010000, enters it at 8c010040 and dispatches
    interrupts to handlers the program registers by TRAPA #35.  The driver
    unpacks the update's file into SDRAM; a stand-in boot flash, our own code,
    does the rest.

****************************************************************************/

#include "emu.h"

#include "cpu/sh/sh3comn.h"
#include "cpu/sh/sh4.h"
#include "sound/roland_esp.h"

#include "speaker.h"

#include "multibyte.h"

#define LOG_UNKNOWN (1U << 1)
#define LOG_ESP     (1U << 2)
#define LOG_PORT    (1U << 3)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

class mc909_state : public driver_device
{
public:
	mc909_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_esp(*this, "esp")
		, m_sdram(*this, "sdram")
		, m_program(*this, "program")
	{
	}

	void mc909(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_reset() override ATTR_COLD;

private:
	void main_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	u8 esp_r(offs_t offset);
	void esp_w(offs_t offset, u8 data);
	u64 unknown_r(offs_t offset, u64 mem_mask);
	void unknown_w(offs_t offset, u64 data, u64 mem_mask);
	u64 port_r(offs_t offset, u64 mem_mask);
	void port_w(offs_t offset, u64 data, u64 mem_mask);

	void load_program();

	required_device<sh7709_device> m_maincpu;
	required_device<roland_esp4_device> m_esp;
	required_shared_ptr<u64> m_sdram;
	required_region_ptr<u8> m_program;
};

void mc909_state::load_program()
{
	// HLE of the undumped boot program: unpack the program file into SDRAM
	constexpr u32 HEADER = 0x44, WINDOW = 0x1000, LOAD = 0x10040;
	const u8 *src = &m_program[0];
	const u32 size = get_u32be(src + 0x20);
	u8 window[WINDOW];
	std::fill(std::begin(window), std::end(window), 0);
	u32 wpos = WINDOW - 18, in = HEADER, out = 0;
	const u32 limit = m_program.bytes();
	auto emit = [&] (u8 b)
	{
		const u32 a = LOAD + out++;
		const int shift = (7 - (a & 7)) * 8;
		m_sdram[a >> 3] = (m_sdram[a >> 3] & ~(u64(0xff) << shift)) | (u64(b) << shift);
		window[wpos] = b;
		wpos = (wpos + 1) & (WINDOW - 1);
	};
	while (out < size && in < limit)
	{
		const u8 flags = src[in++];
		for (int bit = 0; bit < 8 && out < size && in < limit; bit++)
		{
			if (BIT(flags, bit))
				emit(src[in++]);
			else
			{
				const u8 lo = src[in], hi = src[in + 1];
				in += 2;
				const u32 start = lo | (hi & 0xf0) << 4;
				for (u32 n = 0; n < (hi & 0x0f) + 3u; n++)
					emit(window[(start + n) & (WINDOW - 1)]);
			}
		}
	}
}

void mc909_state::machine_reset()
{
	load_program();
}

u8 mc909_state::esp_r(offs_t offset)
{
	return m_esp->host_r(offset);
}

void mc909_state::esp_w(offs_t offset, u8 data)
{
	if ((offset & 0x3fff) >= 0x2000)
		LOGMASKED(LOG_ESP, "%s: esp %04x = %02x\n", machine().describe_context(), offset, data);
	m_esp->host_w(offset, data);
}

u64 mc909_state::unknown_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_UNKNOWN, "%s: read %08x & %016x\n", machine().describe_context(), offset << 3, mem_mask);
	return 0;
}

void mc909_state::unknown_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_UNKNOWN, "%s: write %08x = %016x & %016x\n", machine().describe_context(), offset << 3, data, mem_mask);
}

u64 mc909_state::port_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_PORT, "%s: port read %d & %016x\n", machine().describe_context(), offset, mem_mask);
	return 0xff;
}

void mc909_state::port_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_PORT, "%s: port write %d = %016x & %016x\n", machine().describe_context(), offset, data, mem_mask);
}

void mc909_state::main_map(address_map &map)
{
	map(0x00000000, 0x1fffffff).rw(FUNC(mc909_state::unknown_r), FUNC(mc909_state::unknown_w));
	map(0x00000000, 0x001fffff).rom().region("boot", 0);
	map(0x00800000, 0x00803fff).rw(FUNC(mc909_state::esp_r), FUNC(mc909_state::esp_w));
	map(0x0c000000, 0x0cffffff).ram().share(m_sdram);
}

void mc909_state::io_map(address_map &map)
{
	map(SH3_PORT_A, SH3_PORT_SC + 7).rw(FUNC(mc909_state::port_r), FUNC(mc909_state::port_w));
}

void mc909_state::mc909(machine_config &config)
{
	SH7709(config, m_maincpu, 16_MHz_XTAL * 8, ENDIANNESS_BIG);
	m_maincpu->set_addrmap(AS_PROGRAM, &mc909_state::main_map);
	m_maincpu->set_addrmap(AS_IO, &mc909_state::io_map);

	ROLAND_ESP4(config, m_esp, 67.7376_MHz_XTAL);
	m_esp->set_eram_size(0x40000);

	SPEAKER(config, "speaker", 2).front();
}

INPUT_PORTS_START(mc909)
INPUT_PORTS_END

ROM_START( mc909 )
	ROM_REGION64_BE( 0x200000, "boot", ROMREGION_ERASEFF )
	// stand-in for the boot program, assembled from our own source by mc909/model/mameset.py
	ROM_LOAD( "boot_standin.ic19", 0x000000, 0x200000, CRC(fcd09ecc) SHA1(635bbbe350757d16e34ed46c13451a7705473d80) )

	ROM_REGION( 0x3e0000, "program", 0 )
	ROM_LOAD( "gpro.prg", 0x000000, 0x3e0000, CRC(bf4821d9) SHA1(4a9776767ea383107088cda68571750b2aa1fa6a) )

	ROM_REGION( 0x1000000, "waverom", ROMREGION_ERASE00 )
	ROM_LOAD( "wave.ic28", 0x000000, 0x1000000, NO_DUMP )

	ROM_REGION( 0x20000, "panelcpu", 0 )
	ROM_LOAD( "hd6433061g43.ic2", 0x00000, 0x20000, NO_DUMP )
ROM_END

} // anonymous namespace


SYST( 2002, mc909, 0, 0, mc909_state::mc909, mc909, mc909_state, empty_init, "Roland", "MC-909 Sampling Groovebox", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )
