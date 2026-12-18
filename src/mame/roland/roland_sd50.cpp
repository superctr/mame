// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland SD-50 Mobile Studio Canvas

    SSC module (MDK 332V-0):
    - IC1 R8A02021ABG, the SSC: SH2A-FPU core and tone generator
    - IC4 M12L128168A SDRAM, 16 MB; IC7 M12L16161A SDRAM, 2 MB

    0c000000-0dffffff  SDRAM (area 3); the application runs at 0c080000
    25080000           the LCD controller (area 1)
    26000000           port block; +0 carries the LCD's strobe, reset and busy

    Wave ROM 0 is at 64 MB in the tone generator's wave space (bank 2),
    where the application looks for it by its identity.  It also reads a
    header at 0, taken to be wave ROM 1's, which is not dumped.

    MIDI IN on SCIF0.  The application sets both SCIFs to 31250 baud,
    which puts the peripheral clock at 32 MHz; the CPU clock is taken as six
    times that.

    The loader below the application is not dumped: the driver copies the
    application from the update file into SDRAM and starts it from its own
    reset vectors.  Panel, LCD, USB and the audio inputs are not emulated.

****************************************************************************/

#include "emu.h"

#include "bus/midi/midiinport.h"
#include "bus/midi/midioutport.h"
#include "cpu/sh/r8a02021.h"
#include "sound/roland_xv.h"

#include "speaker.h"

namespace {

class sd50_state : public driver_device
{
public:
	sd50_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_tg(*this, "tg")
		, m_sdram(*this, "sdram")
		, m_app(*this, "app")
	{
	}

	void sd50(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_reset() override ATTR_COLD;

private:
	required_device<r8a02021_device> m_maincpu;
	required_device<roland_ssc_device> m_tg;
	required_shared_ptr<u32> m_sdram;
	required_region_ptr<u32> m_app;

	u32 m_port[16]{};

	void map(address_map &map) ATTR_COLD;
	void wave_map(address_map &map) ATTR_COLD;
};

void sd50_state::map(address_map &map)
{
	map(0x00000000, 0x0000000f).lr32(NAME([this](offs_t offset) { return m_app[offset]; }));
	map(0x04000000, 0x0401ffff).rw(m_tg, FUNC(roland_ssc_device::read), FUNC(roland_ssc_device::write));
	map(0x05000008, 0x0500000b).lr32(NAME([]() { return 0x00030000; }));
	map(0x06000000, 0x0600003f).lrw32(
			NAME([this](offs_t offset) { return offset ? m_port[offset] : m_port[0] | 0x00800000; }),
			NAME([this](offs_t offset, u32 data, u32 mem_mask) { COMBINE_DATA(&m_port[offset]); }));
	map(0x0c000000, 0x0dffffff).ram().share(m_sdram);
}

void sd50_state::wave_map(address_map &map)
{
	map.unmap_value_high();
	map(0x0000000, 0x0ffffff).rom().region("waverom", 0);
	map(0x4000000, 0x4ffffff).rom().region("waverom", 0x2000000);
}

void sd50_state::machine_reset()
{
	std::copy_n(m_app.target(), m_app.length(), &m_sdram[0x80000 / 4]);
}

void sd50_state::sd50(machine_config &config)
{
	R8A02021(config, m_maincpu, 192'000'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sd50_state::map);
	m_maincpu->set_peripheral_divider(6);

	ROLAND_SSC(config, m_tg, 16'934'400);
	m_tg->set_addrmap(roland_xv_device::AS_WAVE, &sd50_state::wave_map);
	m_tg->int_callback().set(m_maincpu, FUNC(r8a02021_device::tg_irq_w));
	SPEAKER(config, "sdo1", 2).front();
	SPEAKER(config, "sdo2", 2).front();
	SPEAKER(config, "sdo3", 2).front();
	for (int n = 0; n < 6; n++)
		m_tg->add_route(n, std::array<const char *, 3>{ "sdo1", "sdo2", "sdo3" }[n >> 1], 1.0, n & 1);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(r8a02021_device::scif_rxd_w<0>));
	auto &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->write_scif_txd<0>().set(mdout, FUNC(midi_port_device::write_txd));
}

ROM_START( sd50 )
	ROM_REGION32_BE( 0x4e3898, "app", 0 )
	ROM_LOAD( "sd50_v104.bin", 0x000000, 0x4e3898, CRC(1602cc1a) SHA1(d4c49f1aeeddf78345a5e324dbea5e53a2c8511b) )

	ROM_REGION16_LE( 0x4000000, "waverom", ROMREGION_ERASEFF )
	ROM_LOAD( "sd50_wave1.bin", 0x0000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sd50_wave.bin",  0x2000000, 0x2000000, CRC(df07240f) SHA1(b74884d0941ac229bccaa18f74654401bc149f93) )
ROM_END

} // anonymous namespace

SYST( 2010, sd50, 0, 0, sd50, 0, sd50_state, empty_init, "Roland", "SD-50 Mobile Studio Canvas", MACHINE_NOT_WORKING )
