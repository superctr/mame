// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland SD-50 Mobile Studio Canvas

    SSC module (MDK 332V-0):
    - IC1 R8A02021ABG, the SSC: SH2A-FPU core and tone generator
    - IC4 M12L128168A SDRAM, 16 MB; IC7 M12L16161A SDRAM, 2 MB

    0c000000-0dffffff  SDRAM (area 3); the application runs at 0c080000

    The loader below the application is not dumped: the driver copies the
    application from the update file into SDRAM and starts it from its own
    reset vectors.  The CPU clock is not read off the board yet.

****************************************************************************/

#include "emu.h"

#include "cpu/sh/r8a02021.h"

namespace {

class sd50_state : public driver_device
{
public:
	sd50_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_sdram(*this, "sdram")
		, m_app(*this, "app")
	{
	}

	void sd50(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_reset() override ATTR_COLD;

private:
	required_device<r8a02021_device> m_maincpu;
	required_shared_ptr<u32> m_sdram;
	required_region_ptr<u32> m_app;

	void map(address_map &map) ATTR_COLD;
};

void sd50_state::map(address_map &map)
{
	map(0x00000000, 0x0000000f).lr32(NAME([this](offs_t offset) { return m_app[offset]; }));
	map(0x04000000, 0x0401ffff).lr32(NAME([this](offs_t offset) { return offset == 0x8c / 4 ? u32(m_maincpu->total_cycles() >> 12) : 0; }));
	map(0x0c000000, 0x0dffffff).ram().share(m_sdram);
}

void sd50_state::machine_reset()
{
	std::copy_n(m_app.target(), m_app.length(), &m_sdram[0x80000 / 4]);
}

void sd50_state::sd50(machine_config &config)
{
	R8A02021(config, m_maincpu, 196'608'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sd50_state::map);
}

ROM_START( sd50 )
	ROM_REGION32_BE( 0x4e3898, "app", 0 )
	ROM_LOAD( "sd50_v104.bin", 0x000000, 0x4e3898, CRC(1602cc1a) SHA1(d4c49f1aeeddf78345a5e324dbea5e53a2c8511b) )

	ROM_REGION( 0x2000000, "wave", 0 )
	ROM_LOAD( "sd50_wave.bin", 0x000000, 0x2000000, CRC(df07240f) SHA1(b74884d0941ac229bccaa18f74654401bc149f93) )
ROM_END

} // anonymous namespace

SYST( 2010, sd50, 0, 0, sd50, 0, sd50_state, empty_init, "Roland", "SD-50 Mobile Studio Canvas", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )
