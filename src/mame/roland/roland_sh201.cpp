// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland SH-201 Synthesizer

    Main board:
    - IC2 uPD703111AGM-10-UEU (V850E/ME2), 12.5 MHz x 8, 16-bit bus
    - IC3 S29JL032H70TFI020 flash, 4 MB (CS0)
    - IC6 K4S641632H-TC75 SDRAM, 8 MB (CS1)
    - IC7 BR24L08F-WE2 EEPROM, 1 KB, I2C on PCM1 (SDA) and PCM2 (SCL)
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
    - the key scan gate array's key events (keys, velocity)
    - the panel: buttons and LEDs on port DH and CS4-CS6, the pots
      through the multiplexers on P65-P67 (read at mid-scale now)
    - USB MIDI and audio (TUSB3200, program not dumped)

****************************************************************************/

#include "emu.h"

#include "bus/midi/midi.h"
#include "cpu/v850/upd703111a.h"
#include "machine/i2cmem.h"
#include "sound/roland_wsp.h"

#include "speaker.h"


namespace {

class sh201_state : public driver_device
{
public:
	sh201_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_wsp(*this, "wsp")
		, m_eeprom(*this, "eeprom")
		, m_sdram(*this, "sdram")
	{ }

	void sh201(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	static constexpr u32 IDLE_LOOP_CYCLES = 37;

	void main_map(address_map &map) ATTR_COLD;
	void idle_poll(u32 data, u32 mem_mask);

	required_device<upd703111a_device> m_maincpu;
	required_device<roland_wsp_device> m_wsp;
	required_device<i2c_24c08_device> m_eeprom;
	required_shared_ptr<u32> m_sdram;
	u64 m_idle_last = 0;

	u16 port_cm_r();
	void port_cm_w(u16 data);
};

void sh201_state::machine_start()
{
	m_maincpu->space(AS_PROGRAM).install_read_tap(0x08831b8, 0x08831bb, "idle", [this] (offs_t offset, u32 &data, u32 mem_mask) { idle_poll(data, mem_mask); });
	save_item(NAME(m_idle_last));
}

// speedup: the main loop at 800a02 polls 8831b9 and, while it is zero, the tick count at 883134 against
// 87f3ac every 37 cycles; whole idle laps that would end inside this timeslice are skipped
void sh201_state::idle_poll(u32 data, u32 mem_mask)
{
	if (m_maincpu->pc() != 0x080082c || machine().side_effects_disabled())
		return;
	const u64 now = m_maincpu->total_cycles();
	const u32 ticks = m_sdram[(0x0883134 - 0x0800000) / 4] - m_sdram[(0x087f3ac - 0x0800000) / 4];
	if (!BIT(data, 8, 8) && ticks < 1001 && now - m_idle_last == IDLE_LOOP_CYCLES)
	{
		const s32 left = m_maincpu->cycles_remaining();
		if (left > s32(IDLE_LOOP_CYCLES))
			m_maincpu->eat_cycles((left - 1) / IDLE_LOOP_CYCLES * IDLE_LOOP_CYCLES);
	}
	m_idle_last = m_maincpu->total_cycles();
}

u16 sh201_state::port_cm_r()
{
	return 0xfd | (m_eeprom->read_sda() << 1);
}

void sh201_state::port_cm_w(u16 data)
{
	m_eeprom->write_scl(BIT(data, 2));
	m_eeprom->write_sda(BIT(data, 1));
}

void sh201_state::main_map(address_map &map)
{
	map(0x0100000, 0x03fffff).rom().region("flash", 0x100000);
	map(0x0400000, 0x04fffff).rom().region("flash", 0x000000);
	map(0x0500000, 0x05fffff).rom().region("flash", 0x100000);
	map(0x0600000, 0x06003ff).mirror(0x1ffc00).rw(m_wsp, FUNC(roland_wsp_device::host_r), FUNC(roland_wsp_device::host_w));
	map(0x0800000, 0x0ffffff).ram().share(m_sdram);
	map(0x4000000, 0x400000f).noprw();
}

static INPUT_PORTS_START( sh201 )
INPUT_PORTS_END

void sh201_state::sh201(machine_config &config)
{
	UPD703111A(config, m_maincpu, 12.5_MHz_XTAL * 8);
	m_maincpu->set_addrmap(AS_PROGRAM, &sh201_state::main_map);
	// P53: CLK_ST from the TUSB3200, its clocks running
	m_maincpu->port_in_cb<upd703111a_device::PORT_5>().set_constant(0x08);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(upd703111a_device::rxd_w<0>));
	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->txd_cb<0>().set(mdout, FUNC(midi_port_device::write_txd));

	I2C_24C08(config, m_eeprom);
	m_maincpu->port_in_cb<upd703111a_device::PORT_CM>().set(FUNC(sh201_state::port_cm_r));
	m_maincpu->port_out_cb<upd703111a_device::PORT_CM>().set(FUNC(sh201_state::port_cm_w));

	ROLAND_WSP(config, m_wsp, 16.9344_MHz_XTAL);
	m_wsp->int_callback().set(m_maincpu, FUNC(upd703111a_device::intp2_w<4>));

	SPEAKER(config, "speaker", 2).front();
	m_wsp->add_route(0, "speaker", 1.0, 0);
	m_wsp->add_route(1, "speaker", 1.0, 1);
}

ROM_START( sh201 )
	ROM_REGION32_LE( 0x400000, "flash", 0 )
	ROM_LOAD( "s29jl032h.ic3", 0x000000, 0x400000, CRC(f764cc5f) SHA1(8f9efd97c73d32694467dc42d19bc769fefcc0dd) )

	ROM_REGION( 0x2000, "tusb", 0 )
	ROM_LOAD( "hn58x2464.ic15", 0x0000, 0x2000, NO_DUMP )
ROM_END

} // anonymous namespace


SYST( 2006, sh201, 0, 0, sh201_state::sh201, sh201, sh201_state, empty_init, "Roland", "SH-201 Synthesizer", MACHINE_NOT_WORKING )
