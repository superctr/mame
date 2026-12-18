// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland SD-50 Mobile Studio Canvas

    SSC module (MDK 332V-0):
    - IC1 R8A02021ABG, the SSC: SH2A-FPU core and tone generator
    - IC4 M12L128168A SDRAM, 16 MB; IC7 M12L16161A SDRAM, 2 MB

    0c000000-0dffffff  SDRAM (area 3); the application runs at 0c080000
    25080000           the LCD's ST7565-type controller, 122 x 32: +0 selects
                       command (2) or data (6), +4 takes the byte
    26000000           port block; +0 carries the LCD's strobe, reset and busy,
                       +4 bit 1 the ENTER switch (low when pressed)

    Wave ROM 0 is at 64 MB in the tone generator's wave space (bank 2),
    where the application looks for it by its identity.  GS mode takes its
    waves from the ROM at 96 MB (bank 3), taken to be wave ROM 1, which is
    not dumped.  The application also reads a header at 0, which is unused
    by every tone tried.

    The other switches and the VALUE dial are on a panel board that talks
    to SCIF1 in four-byte packets: 91/90 row column for a key of the 4 x 4
    matrix pressed or released, 95 00 low-nibble high-nibble for a dial
    step.  The driver stands in for that board.

    MIDI IN on SCIF0.  The application sets both SCIFs to 31250 baud,
    which puts the peripheral clock at 32 MHz; the CPU clock is taken as six
    times that.

    The loader below the application is not dumped: the driver copies the
    application from the update file into SDRAM and starts it from its own
    reset vectors.  USB, the LEDs and the audio inputs are not emulated.

****************************************************************************/

#include "emu.h"

#include "bus/midi/midiinport.h"
#include "bus/midi/midioutport.h"
#include "cpu/sh/r8a02021.h"
#include "machine/timer.h"
#include "sound/roland_xv.h"
#include "video/st7565.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#include <deque>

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
		, m_glcd(*this, "glcd")
		, m_keys(*this, "KEY%u", 0U)
		, m_dial(*this, "DIAL")
	{
	}

	void sd50(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	required_device<r8a02021_device> m_maincpu;
	required_device<roland_ssc_device> m_tg;
	required_shared_ptr<u32> m_sdram;
	required_region_ptr<u32> m_app;
	required_device<st7565_device> m_glcd;
	required_ioport_array<5> m_keys;
	required_ioport m_dial;

	u32 m_port[16]{};
	u32 m_lcd_select = 0;
	u8 m_key_state[4]{};
	u8 m_dial_last = 0;
	std::deque<u8> m_panel_tx;
	int m_panel_bit = -1;
	u8 m_panel_byte = 0;

	void map(address_map &map) ATTR_COLD;
	void wave_map(address_map &map) ATTR_COLD;
	void lcd_palette(palette_device &palette) const ATTR_COLD;

	u32 port_r(offs_t offset);
	void panel_packet(u8 a, u8 b, u8 c, u8 d);
	TIMER_DEVICE_CALLBACK_MEMBER(panel_scan);
	TIMER_DEVICE_CALLBACK_MEMBER(panel_serial);
};

void sd50_state::map(address_map &map)
{
	map(0x00000000, 0x0000000f).lr32(NAME([this](offs_t offset) { return m_app[offset]; }));
	map(0x04000000, 0x0401ffff).rw(m_tg, FUNC(roland_ssc_device::read), FUNC(roland_ssc_device::write));
	map(0x05000008, 0x0500000b).lr32(NAME([]() { return 0x00030000; }));
	map(0x05080000, 0x05080003).lw32(NAME([this](u32 data) { m_lcd_select = data; }));
	map(0x05080004, 0x05080007).lw32(NAME([this](u32 data) {
		if (BIT(m_lcd_select, 2))
			m_glcd->data_write(data);
		else
			m_glcd->control_write(data);
	}));
	map(0x06000000, 0x0600003f).r(FUNC(sd50_state::port_r)).lw32(
			NAME([this](offs_t offset, u32 data, u32 mem_mask) { COMBINE_DATA(&m_port[offset]); }));
	map(0x0c000000, 0x0dffffff).ram().share(m_sdram);
}

void sd50_state::wave_map(address_map &map)
{
	map.unmap_value_high();
	map(0x4000000, 0x4ffffff).mirror(0x1000000).rom().region("waverom", 0);
	map(0x6000000, 0x6ffffff).mirror(0x1000000).rom().region("waverom", 0x2000000);
}

u32 sd50_state::port_r(offs_t offset)
{
	switch (offset)
	{
	case 0:
		return m_port[0] | 0x00800000;
	case 1:
		return BIT(m_keys[4]->read(), 0) ? 0 : 2;
	default:
		return m_port[offset];
	}
}

void sd50_state::lcd_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x10, 0x10, 0x14));
	palette.set_pen_color(1, rgb_t(0xf0, 0xf0, 0xf4));
}

void sd50_state::panel_packet(u8 a, u8 b, u8 c, u8 d)
{
	m_panel_tx.insert(m_panel_tx.end(), { a, b, c, d });
}

TIMER_DEVICE_CALLBACK_MEMBER(sd50_state::panel_scan)
{
	for (int row = 0; row < 4; row++)
	{
		const u8 keys = m_keys[row]->read();
		const u8 changed = keys ^ m_key_state[row];
		m_key_state[row] = keys;
		for (int col = 0; col < 4; col++)
			if (BIT(changed, col))
				panel_packet(BIT(keys, col) ? 0x91 : 0x90, row, col, 0);
	}

	const u8 dial = m_dial->read();
	const s8 delta = s8(dial - m_dial_last);
	m_dial_last = dial;
	if (delta)
		panel_packet(0x95, 0, u8(delta) & 0x0f, u8(delta) >> 4);
}

TIMER_DEVICE_CALLBACK_MEMBER(sd50_state::panel_serial)
{
	if (m_panel_bit < 0)
	{
		if (m_panel_tx.empty())
			return;
		m_panel_byte = m_panel_tx.front();
		m_panel_tx.pop_front();
		m_panel_bit = 0;
		m_maincpu->scif_rxd_w<1>(0);
	}
	else if (m_panel_bit < 8)
		m_maincpu->scif_rxd_w<1>(BIT(m_panel_byte, m_panel_bit++));
	else
	{
		m_maincpu->scif_rxd_w<1>(1);
		m_panel_bit = -1;
	}
}

void sd50_state::machine_start()
{
	m_maincpu->sh2drc_add_fastram(0x0c000000, 0x0dffffff, false, &m_sdram[0]);

	save_item(NAME(m_port));
	save_item(NAME(m_lcd_select));
	save_item(NAME(m_key_state));
	save_item(NAME(m_dial_last));
	save_item(NAME(m_panel_bit));
	save_item(NAME(m_panel_byte));
}

void sd50_state::machine_reset()
{
	m_maincpu->scif_rxd_w<1>(1);
	m_panel_tx.clear();
	m_panel_bit = -1;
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

	TIMER(config, "panel_scan").configure_periodic(FUNC(sd50_state::panel_scan), attotime::from_hz(200));
	TIMER(config, "panel_serial").configure_periodic(FUNC(sd50_state::panel_serial), attotime::from_hz(31250));

	PALETTE(config, "palette", FUNC(sd50_state::lcd_palette), 2);
	screen_device &screen(SCREEN(config, "screen"));
	screen.set_lcd();
	screen.set_refresh_hz(60);
	screen.set_screen_update(m_glcd, FUNC(st7565_device::screen_update));
	screen.set_size(122, 32);
	screen.set_visarea_full();
	screen.set_palette("palette");

	ST7565(config, m_glcd, 0);
	m_glcd->set_panel(122, 32);
}

static INPUT_PORTS_START( sd50 )
	PORT_START("KEY0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("V-LINK") PORT_CODE(KEYCODE_V)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("MENU") PORT_CODE(KEYCODE_M)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("EXIT") PORT_CODE(KEYCODE_BACKSPACE)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pedal")

	PORT_START("KEY1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("A-B") PORT_CODE(KEYCODE_B)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("MINUS ONE") PORT_CODE(KEYCODE_O)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("KEY CTRL") PORT_CODE(KEYCODE_K)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("TEMPO") PORT_CODE(KEYCODE_T)

	PORT_START("KEY2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Next") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Prev") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Play/Pause") PORT_CODE(KEYCODE_SPACE)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Stop") PORT_CODE(KEYCODE_S)

	PORT_START("KEY3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("PLAYER") PORT_CODE(KEYCODE_3)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("INST") PORT_CODE(KEYCODE_2)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("PART") PORT_CODE(KEYCODE_1)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("FAVORITE") PORT_CODE(KEYCODE_F)

	PORT_START("KEY4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("ENTER") PORT_CODE(KEYCODE_ENTER)

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_DIAL) PORT_NAME("VALUE") PORT_SENSITIVITY(50) PORT_KEYDELTA(1) PORT_CODE_DEC(KEYCODE_DOWN) PORT_CODE_INC(KEYCODE_UP)
INPUT_PORTS_END

ROM_START( sd50 )
	ROM_REGION32_BE( 0x4e3898, "app", 0 )
	ROM_LOAD( "sd50_v104.bin", 0x000000, 0x4e3898, CRC(1602cc1a) SHA1(d4c49f1aeeddf78345a5e324dbea5e53a2c8511b) )

	ROM_REGION16_LE( 0x4000000, "waverom", ROMREGION_ERASEFF )
	ROM_LOAD( "sd50_wave.bin",  0x0000000, 0x2000000, CRC(df07240f) SHA1(b74884d0941ac229bccaa18f74654401bc149f93) )
	ROM_LOAD( "sd50_wave1.bin", 0x2000000, 0x2000000, NO_DUMP )
ROM_END

} // anonymous namespace

SYST( 2010, sd50, 0, 0, sd50, sd50, sd50_state, empty_init, "Roland", "SD-50 Mobile Studio Canvas", ORIENTATION_FLIP_Y | MACHINE_NOT_WORKING )
