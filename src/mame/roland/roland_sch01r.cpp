// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland 01-SCH-R GS sound board, as in Xing's Joysound F1

    - R8A02021, the SSC: SH2A-FPU core and tone generator
    - SDRAM; the SC-8820's waves are loaded into it at boot, descrambled,
      in 16-bit cells

    0c000000-0dffffff  SDRAM (area 3); the program runs at 0c000040

    SDO1-3 are the tone generator's cells 340-345: the main mix, a drier
    mix, and a mix the program assigns at run time.

    MIDI IN 1 on SCIF0 (30720 baud from the 24.576 MHz peripheral clock).
    SCIF1 is set to 256000 baud; what it connects to is not known.

    The program is the SC-8820's, rebuilt for the SSC, taken from the
    Joysound F1's update.  The host board that loads and starts it is not
    emulated: the driver copies the program into SDRAM and starts it at
    its entry.  The CPU clock is not read off the board yet.  What drives
    IRQ7 is not known; the program waits for one edge of it, and the driver
    pulses it at 2 Hz.

****************************************************************************/

#include "emu.h"

#include "bus/midi/midiinport.h"
#include "bus/midi/midioutport.h"
#include "cpu/sh/r8a02021.h"
#include "machine/timer.h"
#include "sound/roland_xv.h"
#include "wavecard.h"

#include "speaker.h"

namespace {

class sch01r_state : public driver_device
{
public:
	sch01r_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_tg(*this, "tg")
		, m_sdram(*this, "sdram")
		, m_program(*this, "program")
	{
	}

	void sch01r(machine_config &config) ATTR_COLD;
	void sn(machine_config &config) ATTR_COLD;
	void init_sch01r() ATTR_COLD;
	void init_sn() ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	required_device<r8a02021_device> m_maincpu;
	required_device<roland_ssc_device> m_tg;
	required_shared_ptr<u32> m_sdram;
	required_region_ptr<u32> m_program;
	u32 m_load = 0x40;
	u32 m_entry = 0x0c000040;
	u32 m_stack = 0x0e000000;

	void map(address_map &map) ATTR_COLD;
	void wave_map(address_map &map) ATTR_COLD;
	void sn_wave_map(address_map &map) ATTR_COLD;

	TIMER_DEVICE_CALLBACK_MEMBER(irq7_tick);
};

void sch01r_state::map(address_map &map)
{
	map(0x00000000, 0x00000007).lr32(NAME([this](offs_t offset) { return offset ? m_stack : m_entry; }));
	map(0x04000000, 0x0401ffff).rw(m_tg, FUNC(roland_ssc_device::read), FUNC(roland_ssc_device::write));
	map(0x05000008, 0x0500000b).lr32(NAME([]() { return 0x00030000; }));
	map(0x0c000000, 0x0dffffff).ram().share(m_sdram);
}

void sch01r_state::wave_map(address_map &map)
{
	map.unmap_value_high();
	map(0x000000, 0xbfffff).rom().region("waverom", 0);
}

void sch01r_state::sn_wave_map(address_map &map)
{
	map.unmap_value_high();
	for (int bank = 0; bank < 8; bank++)
		map(bank << 25, (bank << 25) | 0x00ffffff).rom().region("waverom", bank << 25);
}

void sch01r_state::init_sch01r()
{
	constexpr u8 ADDRESS_LINES[18] = { 0, 4, 2, 3, 1, 8, 12, 6, 13, 11, 9, 16, 7, 5, 14, 17, 10, 15 };
	roland_wavecard_device::descramble(memregion("waverom")->base(), memregion("waverom")->bytes(), ADDRESS_LINES, 18);
}

void sch01r_state::init_sn()
{
	m_load = 0;
	m_entry = m_program[0];
	m_stack = m_program[1];
}

TIMER_DEVICE_CALLBACK_MEMBER(sch01r_state::irq7_tick)
{
	m_maincpu->irq_w<7>(ASSERT_LINE);
	m_maincpu->irq_w<7>(CLEAR_LINE);
}

void sch01r_state::machine_start()
{
	m_maincpu->sh2drc_add_fastram(0x0c000000, 0x0dffffff, false, &m_sdram[0]);
}

void sch01r_state::machine_reset()
{
	std::copy_n(m_program.target(), m_program.length(), &m_sdram[m_load / 4]);
}

void sch01r_state::sn(machine_config &config)
{
	sch01r(config);
	m_maincpu->set_clock(200'000'000);
	m_maincpu->set_peripheral_divider(6);
	m_tg->set_clock(16'934'400);
	m_tg->set_addrmap(roland_xv_device::AS_WAVE, &sch01r_state::sn_wave_map);
	config.device_remove("irq7");
}

void sch01r_state::sch01r(machine_config &config)
{
	R8A02021(config, m_maincpu, 196'608'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sch01r_state::map);

	ROLAND_SSC(config, m_tg, 12'288'000);
	m_tg->set_addrmap(roland_xv_device::AS_WAVE, &sch01r_state::wave_map);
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

	TIMER(config, "irq7").configure_periodic(FUNC(sch01r_state::irq7_tick), attotime::from_hz(2));
}

ROM_START( sch01r )
	ROM_REGION32_BE( 0x26f5e4, "program", 0 )
	ROM_LOAD( "ken0000100013_sc.bin", 0x000000, 0x26f5e4, CRC(80c30dd0) SHA1(c31333944f774e483862d5311d2b3e971da056b6) )

	ROM_REGION16_LE( 0x1800000, "waverom", ROMREGION_ERASEFF )
	ROM_LOAD( "roland-r01891445-823.ic7", 0x0000000, 0x1000000, CRC(2cfe5aa2) SHA1(68655acdea37bfa73a30db64807902f525bf2215) )
	ROM_LOAD( "roland-r02121512-541.ic8", 0x1000000, 0x0800000, BAD_DUMP CRC(38908222) SHA1(c89c88bba5290b6184142da27d7b6949a0ad94b8) )
ROM_END

ROM_START( jf1sn )
	ROM_REGION32_BE( 0x324304, "program", 0 )
	ROM_LOAD( "ken0000100013_sn.bin", 0x000000, 0x324304, CRC(e2e07155) SHA1(0359e90392550b97cb00013dfc0297e1c6185822) )

	ROM_REGION16_LE( 0x10000000, "waverom", ROMREGION_ERASEFF )
	ROM_LOAD( "sn_wave0.bin", 0x00000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave1.bin", 0x02000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave2.bin", 0x04000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave3.bin", 0x06000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave4.bin", 0x08000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave5.bin", 0x0a000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave6.bin", 0x0c000000, 0x2000000, NO_DUMP )
	ROM_LOAD( "sn_wave7.bin", 0x0e000000, 0x2000000, NO_DUMP )
ROM_END

} // anonymous namespace

SYST( 2013, jf1sn,  0, 0, sn,     0, sch01r_state, init_sn,     "Roland", "Joysound F1 SuperNATURAL sound engine", MACHINE_NOT_WORKING )
SYST( 2013, sch01r, 0, 0, sch01r, 0, sch01r_state, init_sch01r, "Roland", "01-SCH-R GS sound board (Joysound F1)", MACHINE_NOT_WORKING )
