// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland 01-SCH-R GS sound board, as in Xing's Joysound F1

    - R8A02021, the SSC: SH2A-FPU core and tone generator
    - SDRAM; the SC-8820's waves are loaded into it at boot

    0c000000-0dffffff  SDRAM (area 3); the program runs at 0c000040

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

namespace {

class sch01r_state : public driver_device
{
public:
	sch01r_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_sdram(*this, "sdram")
		, m_program(*this, "program")
	{
	}

	void sch01r(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_reset() override ATTR_COLD;

private:
	required_device<r8a02021_device> m_maincpu;
	required_shared_ptr<u32> m_sdram;
	required_region_ptr<u32> m_program;

	void map(address_map &map) ATTR_COLD;

	TIMER_DEVICE_CALLBACK_MEMBER(irq7_tick);
};

void sch01r_state::map(address_map &map)
{
	map(0x00000000, 0x00000007).lr32(NAME([](offs_t offset) { return offset ? 0x0e000000 : 0x0c000040; }));
	map(0x0c000000, 0x0dffffff).ram().share(m_sdram);
}

TIMER_DEVICE_CALLBACK_MEMBER(sch01r_state::irq7_tick)
{
	m_maincpu->irq_w<7>(ASSERT_LINE);
	m_maincpu->irq_w<7>(CLEAR_LINE);
}

void sch01r_state::machine_reset()
{
	std::copy_n(m_program.target(), m_program.length(), &m_sdram[0x40 / 4]);
}

void sch01r_state::sch01r(machine_config &config)
{
	R8A02021(config, m_maincpu, 196'608'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &sch01r_state::map);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(r8a02021_device::scif_rxd_w<0>));
	auto &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->write_scif_txd<0>().set(mdout, FUNC(midi_port_device::write_txd));

	TIMER(config, "irq7").configure_periodic(FUNC(sch01r_state::irq7_tick), attotime::from_hz(2));
}

ROM_START( sch01r )
	ROM_REGION32_BE( 0x26f5e4, "program", 0 )
	ROM_LOAD( "ken0000100013_sc.bin", 0x000000, 0x26f5e4, CRC(80c30dd0) SHA1(c31333944f774e483862d5311d2b3e971da056b6) )

	ROM_REGION( 0x1800000, "waverom", ROMREGION_ERASEFF )
	ROM_LOAD( "roland-r01891445-823.ic7", 0x0000000, 0x1000000, CRC(2cfe5aa2) SHA1(68655acdea37bfa73a30db64807902f525bf2215) )
	ROM_LOAD( "roland-r02121512-541.ic8", 0x1000000, 0x0800000, BAD_DUMP CRC(38908222) SHA1(c89c88bba5290b6184142da27d7b6949a0ad94b8) )
ROM_END

} // anonymous namespace

SYST( 2013, sch01r, 0, 0, sch01r, 0, sch01r_state, empty_init, "Roland", "01-SCH-R GS sound board (Joysound F1)", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )
