// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland SH-201 Synthesizer

    Main board:
    - IC2 uPD703111AGM-10-UEU (V850E/ME2), 12.5 MHz x 8, 16-bit bus
    - IC3 S29JL032H70TFI020 flash, 4 MB (CS0)
    - IC6 K4S641632H-TC75 SDRAM, 8 MB (CS1)
    - IC7 BR24L08F-WE2 EEPROM, 1 KB, I2C on port CM
    - IC34 T6TZ3AFG-0001 WSP (CS2), IC35 K4S641632H-TC75 its SDRAM
    - IC11 S1L50282F26V000 key scan (CS3), 16 MHz
    - IC13 TUSB3200ACPAH USB audio/MIDI, IC15 HN58X2464 its program
      (not dumped); USB MIDI on UART1, USB audio on WSP SD3/SD4
    - IC22 AK4552 codec on WSP SD1/SD2

    Panel boards: buttons and LEDs scanned by CS4-CS6 and port DH,
    pots through HC4051 multiplexers to ANI0-ANI7.

    0000000-001ffff  instruction RAM
    0100000-05fffff  flash (CS0), offset = address mod 4 MB
    0600000-07fffff  WSP host windows (CS2)
    0800000-0ffffff  SDRAM (CS1)
    4000000          key scan (CS3)

    INTP24 WSP, INTP25 key scan; UART0 MIDI, UART1 USB MIDI.

    TODO:
    - the V850E/ME2's interrupt controller, timers, UARTB, A/D
    - the key scan, the panel, the EEPROM
    - the WSP's cores

****************************************************************************/

#include "emu.h"

#include "cpu/v850/upd703111a.h"
#include "sound/roland_wsp.h"


namespace {

class sh201_state : public driver_device
{
public:
	sh201_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_wsp(*this, "wsp")
	{ }

	void sh201(machine_config &config) ATTR_COLD;

private:
	void main_map(address_map &map) ATTR_COLD;

	required_device<upd703111a_device> m_maincpu;
	required_device<roland_wsp_device> m_wsp;
};

void sh201_state::main_map(address_map &map)
{
	map(0x0100000, 0x03fffff).rom().region("flash", 0x100000);
	map(0x0400000, 0x04fffff).rom().region("flash", 0x000000);
	map(0x0500000, 0x05fffff).rom().region("flash", 0x100000);
	map(0x0600000, 0x06003ff).mirror(0x1ffc00).rw(m_wsp, FUNC(roland_wsp_device::host_r), FUNC(roland_wsp_device::host_w));
	map(0x0800000, 0x0ffffff).ram();
	map(0x4000000, 0x400000f).noprw();
}

static INPUT_PORTS_START( sh201 )
INPUT_PORTS_END

void sh201_state::sh201(machine_config &config)
{
	UPD703111A(config, m_maincpu, 12.5_MHz_XTAL * 8);
	m_maincpu->set_addrmap(AS_PROGRAM, &sh201_state::main_map);
	// P53: CLK_ST from the TUSB3200, its clocks running
	m_maincpu->port_in_cb<5>().set_constant(0x08);

	ROLAND_WSP(config, m_wsp, 16.9344_MHz_XTAL);
}

ROM_START( sh201 )
	ROM_REGION32_LE( 0x400000, "flash", 0 )
	ROM_LOAD( "s29jl032h.ic3", 0x000000, 0x400000, CRC(f764cc5f) SHA1(8f9efd97c73d32694467dc42d19bc769fefcc0dd) )

	ROM_REGION( 0x2000, "tusb", 0 )
	ROM_LOAD( "hn58x2464.ic15", 0x0000, 0x2000, NO_DUMP )
ROM_END

} // anonymous namespace


SYST( 2006, sh201, 0, 0, sh201_state::sh201, sh201, sh201_state, empty_init, "Roland", "SH-201 Synthesizer", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )
