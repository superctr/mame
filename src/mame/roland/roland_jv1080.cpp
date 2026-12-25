// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland JV-1080 64 Voice Synthesizer Module.

    SH7034 (IC15) with its own 64 KB mask ROM, 1 MB program ROM, 128 KB of
    work DRAM and 64 KB of battery-backed SRAM.  An XP (IC22) with two DRAMs
    and four 2 MB wave ROMs drives three stereo DACs: MIX, OUTPUT1, OUTPUT2.
    The M60205 gate array (IC1) carries the panel and a 40x2 character LCD,
    which the CPU fills by DMA.  A second gate array (IC25) puts the DATA
    card on the CPU bus; the PCM card and the four expansion boards are on
    the XP's wave bus.

    Roland JV-2080 64 Voice Synthesizer Module.

    - IC1 HD6437034SD09F SH7034, 64 KB mask ROM, X1 20 MHz
    - IC2 LH28F016SUT-10 2 MB flash, the program
    - IC5 TC514260 512 KB work DRAM, IC7 HM62864 64 KB SRAM, BT1 CR2032
    - IC6 M60205-0601FP gate array: 38 switches in a 5 x 8 matrix, 23 lamps
      in a 4 x 6 matrix, the VALUE dial, the MIDI MESSAGE lamp
    - IC4 SED1335F0B LCD controller, IC101 HY6264 8 KB, 320 x 80 dot LCD
    - IC8 HG62E11B24FS DATA card controller
    - IC10 TC170C200AF-005 XP, IC25 TC514260 delay RAM, X4 24.613 MHz
    - IC16 LH535KNG, IC17 LH535KNH 4 MB wave ROMs, the JV-1080's waves
    - IC11 TC170C110AF-002 CSP-2 for the three EFX, X3 65.536 MHz,
      IC18 TC514260 and IC23 MB81C4256A delay RAM, 256K x 20
    - IC12-IC14 PCM69AU DACs: OUTPUT1, OUTPUT2, MIX
    - eight SR-JV80 expansion boards, A-H

    The CSP-2 times the sample: its SYO is the XP's SYI, 1024 slots of two
    clocks at 32 kHz, and the XP's own crystal only has to outrun it.  The
    XP's port A carries the three EFX sends out and their returns back, a
    stereo pair each.

****************************************************************************/

#include "emu.h"

#include "datacard.h"
#include "m60205.h"
#include "wavecard.h"

#include "bus/midi/midiinport.h"
#include "bus/midi/midioutport.h"
#include "cpu/sh/sh7034.h"
#include "machine/nvram.h"
#include "sound/roland_csp.h"
#include "sound/roland_xp.h"
#include "video/hd44780.h"
#include "video/sed1330.h"

#include "emupal.h"
#include "screen.h"
#include "softlist_dev.h"
#include "speaker.h"

#include "roland_jv1080.lh"
#include "roland_jv2080.lh"


namespace {

class roland_jv1080_state : public driver_device
{
public:
	roland_jv1080_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_xp(*this, "xp")
		, m_ga(*this, "ga")
		, m_lcd(*this, "lcd")
		, m_datacard(*this, "datacard")
		, m_pcmcard(*this, "pcmcard")
		, m_exp(*this, "exp%u", 1U)
		, m_leds(*this, "led%u", 0U)
		, m_card_battery(*this, "CARDBAT")
	{
	}

	void jv1080(machine_config &config) ATTR_COLD;
	void init_jv1080() ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	void jv1080_map(address_map &map) ATTR_COLD;
	void xp_rom_map(address_map &map) ATTR_COLD;

	void led_w(offs_t offset, u8 data);
	u16 sense_r();
	u8 card_status_r();

	void jv_palette(palette_device &palette) const ATTR_COLD;
	HD44780_PIXEL_UPDATE(lcd_pixel_update);

	required_device<sh7034_device> m_maincpu;
	required_device<roland_xp_device> m_xp;
	required_device<m60205_device> m_ga;
	required_device<hd44780_device> m_lcd;
	required_device<roland_datacard_device> m_datacard;
	required_device<roland_sopcm1_slot_device> m_pcmcard;
	required_device_array<roland_srjv80_slot_device, 4> m_exp;
	output_finder<25> m_leds;
	required_ioport m_card_battery;
};

class roland_jv2080_state : public driver_device
{
public:
	roland_jv2080_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_xp(*this, "xp")
		, m_csp(*this, "csp")
		, m_ga(*this, "ga")
		, m_lcdc(*this, "lcdc")
		, m_datacard(*this, "datacard")
		, m_exp(*this, "exp%u", 1U)
		, m_leds(*this, "led%u", 0U)
		, m_card_battery(*this, "CARDBAT")
	{
	}

	void jv2080(machine_config &config) ATTR_COLD;
	void init_jv2080() ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	static constexpr u8 SLOT_SENSE[8] = { 7, 6, 5, 4, 0, 1, 2, 3 };
	static constexpr u32 SLOT_BASE[8] = { 0x5800000, 0x5000000, 0x3800000, 0x3000000, 0x4000000, 0x4800000, 0x2000000, 0x2800000 };

	void jv2080_map(address_map &map) ATTR_COLD;
	void xp_rom_map(address_map &map) ATTR_COLD;
	void lcdc_map(address_map &map) ATTR_COLD;

	void led_w(offs_t offset, u8 data);
	u16 sense_r();
	u8 card_status_r();
	void csp_frame(int state);
	u32 csp_serial_r(offs_t strobe);

	void lcd_palette(palette_device &palette) const ATTR_COLD;

	required_device<sh7034_device> m_maincpu;
	required_device<roland_xp_device> m_xp;
	required_device<roland_csp_device> m_csp;
	required_device<m60205_device> m_ga;
	required_device<sed1330_device> m_lcdc;
	required_device<roland_datacard_device> m_datacard;
	required_device_array<roland_srjv80_slot_device, 8> m_exp;
	output_finder<25> m_leds;
	required_ioport m_card_battery;
};


u16 roland_jv1080_state::sense_r()
{
	u16 data = 0xffff;
	if (!m_pcmcard->sense_r())
		data &= ~(1 << 1);
	for (int slot = 0; slot < 4; slot++)
		if (!m_exp[slot]->sense_r())
			data &= ~(1 << (2 + slot));
	return data;
}


u8 roland_jv1080_state::card_status_r()
{
	return (m_datacard->sense_r() ? 0x02 : 0x00) | ((m_datacard->sense_r() && !m_datacard->protect_r()) ? 0x01 : 0x00);
}


void roland_jv1080_state::led_w(offs_t offset, u8 data)
{
	if (offset < 3)
		for (int bit = 0; bit < 8; bit++)
			m_leds[offset * 8 + bit] = BIT(data, bit);
}


void roland_jv1080_state::jv1080_map(address_map &map)
{
	map(0x01000000, 0x0101ffff).ram();
	map(0x02000000, 0x020fffff).rom().region("progrom", 0);
	map(0x02280000, 0x0228ffff).mirror(0x60000).rw(m_datacard, FUNC(roland_datacard_device::read), FUNC(roland_datacard_device::write));
	map(0x02290000, 0x0229ffff).mirror(0x60000).r(FUNC(roland_jv1080_state::card_status_r)).nopw();
	map(0x02380000, 0x0238ffff).ram().share("nvram");
	map(0x04000000, 0x04003fff).rw(m_xp, FUNC(roland_xp_device::read), FUNC(roland_xp_device::write));
	map(0x04380000, 0x0438003f).rw(m_ga, FUNC(m60205_device::read), FUNC(m60205_device::write));
}

void roland_jv1080_state::xp_rom_map(address_map &map)
{
	map.unmap_value_high();
	map(0x0000000, 0x07fffff).mirror(0x0800000).rom().region("waverom", 0);
	map(0x1000000, 0x17fffff).r(m_pcmcard, FUNC(roland_sopcm1_slot_device::read));
	for (int slot = 0; slot < 4; slot++)
		map(0x2000000 + slot * 0x1000000, 0x27fffff + slot * 0x1000000).r(m_exp[slot], FUNC(roland_srjv80_slot_device::read));
}


void roland_jv1080_state::init_jv1080()
{
	roland_srx_slot_device::descramble_rom(memregion("waverom")->base(), memregion("waverom")->bytes());
}


void roland_jv1080_state::machine_start()
{
	m_maincpu->dreq_w<0>(1);
}

void roland_jv1080_state::jv_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x06, 0x08, 0x3c));
	palette.set_pen_color(1, rgb_t(88, 247, 0));
}

HD44780_PIXEL_UPDATE(roland_jv1080_state::lcd_pixel_update)
{
	if (x < 5 && y < 8 && line < 2 && pos < 40)
		bitmap.pix(line * 8 + y, pos * 6 + x) = state;
}


u16 roland_jv2080_state::sense_r()
{
	u16 data = 0xff00;
	for (int slot = 0; slot < 8; slot++)
		if (m_exp[slot]->sense_r())
			data |= 1 << SLOT_SENSE[slot];
	return data;
}

u8 roland_jv2080_state::card_status_r()
{
	return (m_datacard->sense_r() ? 0x02 : 0x00) | ((m_datacard->sense_r() && !m_datacard->protect_r()) ? 0x01 : 0x00);
}

void roland_jv2080_state::led_w(offs_t offset, u8 data)
{
	if (offset < 4)
		for (int bit = 0; bit < 6; bit++)
			m_leds[offset * 6 + bit] = BIT(data, bit);
}

void roland_jv2080_state::csp_frame(int state)
{
	if (!state)
		return;
	for (int strobe = 0; strobe < 6; strobe++)
		m_csp->ser_w(18 + strobe, s32(m_xp->port_a_out_r(strobe) << 8) >> 8);
	m_csp->run_once();
}

u32 roland_jv2080_state::csp_serial_r(offs_t strobe)
{
	return (strobe < 6) ? u32(m_csp->ser_r(18 + strobe)) : 0;
}

void roland_jv2080_state::jv2080_map(address_map &map)
{
	map(0x01000000, 0x0107ffff).ram();
	map(0x02000000, 0x0200ffff).ram().share("nvram");
	map(0x04000000, 0x04003fff).rw(m_xp, FUNC(roland_xp_device::read), FUNC(roland_xp_device::write));
	map(0x04200000, 0x04203fff).rw(m_csp, FUNC(roland_csp_device::host_r), FUNC(roland_csp_device::host_w));
	map(0x04280000, 0x04280000).rw(m_lcdc, FUNC(sed1330_device::data_r), FUNC(sed1330_device::data_w));
	map(0x04280001, 0x04280001).rw(m_lcdc, FUNC(sed1330_device::status_r), FUNC(sed1330_device::command_w));
	map(0x04300000, 0x0430ffff).rw(m_datacard, FUNC(roland_datacard_device::read), FUNC(roland_datacard_device::write));
	map(0x04310000, 0x0431ffff).r(FUNC(roland_jv2080_state::card_status_r)).nopw();
	map(0x04380000, 0x0438003f).rw(m_ga, FUNC(m60205_device::read), FUNC(m60205_device::write));
	map(0x06000000, 0x061fffff).rom().region("progrom", 0);
}

void roland_jv2080_state::xp_rom_map(address_map &map)
{
	map.unmap_value_high();
	map(0x0000000, 0x07fffff).mirror(0x0800000).rom().region("waverom", 0);
	for (int slot = 0; slot < 8; slot++)
		map(SLOT_BASE[slot], SLOT_BASE[slot] + 0x7fffff).r(m_exp[slot], FUNC(roland_srjv80_slot_device::read));
}

void roland_jv2080_state::lcdc_map(address_map &map)
{
	map(0x0000, 0x1fff).mirror(0xe000).ram();
}

void roland_jv2080_state::init_jv2080()
{
	roland_srx_slot_device::descramble_rom(memregion("waverom")->base(), memregion("waverom")->bytes());
}

void roland_jv2080_state::machine_start()
{
	m_maincpu->dreq_w<0>(1);
}

void roland_jv2080_state::lcd_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x50, 0xc8, 0x60));
	palette.set_pen_color(1, rgb_t(0x00, 0x20, 0x08));
}


INPUT_PORTS_START(jv1080)
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F1")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F4")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F7")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Utility")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sound B")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Performance")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("User/Card")

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Parameter")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F2")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F5")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F8")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("EFX On/Off")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sound C")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Patch")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Preset")

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1-8/9-16")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F3")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F6")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("System")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sound A")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sound D")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Rhythm")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exp")

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit") PORT_CODE(KEYCODE_BACKSPACE)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Enter") PORT_CODE(KEYCODE_ENTER)

	PORT_START("PORTA")
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Preview (Volume push)")
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Inc")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0xf1, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("PORTB")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Value push")
	PORT_BIT(0xfe, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_DIAL) PORT_NAME("Value") PORT_SENSITIVITY(25) PORT_KEYDELTA(2)

	PORT_START("CARDBAT")
	PORT_CONFNAME(0x01, 0x01, "DATA card battery")
	PORT_CONFSETTING(0x00, "None")
	PORT_CONFSETTING(0x01, "Fitted")
INPUT_PORTS_END

INPUT_PORTS_START(jv2080)
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Rx")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1-8/9-16")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Category")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Reverb")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Inc")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("H")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exp")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Chorus")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("System")

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F6")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit") PORT_CODE(KEYCODE_BACKSPACE)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F5")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("G")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("C")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Preset")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("EFX")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Rhythm")

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F3")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F2")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F4")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("B")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Card")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Undo")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Patch")

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Utility")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F1")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("E")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("A")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("User")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Perform")

	PORT_START("PORTB")
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Preview (Volume push)")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Value push") PORT_CODE(KEYCODE_ENTER)
	PORT_BIT(0xf5, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_DIAL) PORT_NAME("Value") PORT_SENSITIVITY(25) PORT_KEYDELTA(2)

	PORT_START("CARDBAT")
	PORT_CONFNAME(0x01, 0x01, "DATA card battery")
	PORT_CONFSETTING(0x00, "None")
	PORT_CONFSETTING(0x01, "Fitted")
INPUT_PORTS_END


void roland_jv1080_state::jv1080(machine_config &config)
{
	SH7034(config, m_maincpu, 20_MHz_XTAL);
	m_maincpu->set_addrmap(AS_PROGRAM, &roland_jv1080_state::jv1080_map);
	m_maincpu->read_adc<0>().set([this] () -> u16 { return (m_datacard->sense_r() && BIT(m_card_battery->read(), 0)) ? 620 : 0; });
	m_maincpu->read_adc<1>().set_constant(620);
	m_maincpu->read_adc<2>().set_constant(0);
	m_maincpu->read_adc<3>().set_constant(0);
	m_maincpu->read_adc<4>().set_constant(0);
	m_maincpu->read_adc<5>().set_constant(0);
	m_maincpu->read_adc<6>().set_constant(0);
	m_maincpu->read_adc<7>().set_constant(0);
	m_maincpu->read_porta().set_constant(0xffff);
	m_maincpu->write_porta().set_nop();
	m_maincpu->read_portb().set(FUNC(roland_jv1080_state::sense_r));
	m_maincpu->write_portb().set_nop();
	m_maincpu->read_portc().set_constant(0xffff);

	M60205(config, m_ga, 20_MHz_XTAL);
	m_ga->int_callback().set_inputline(m_maincpu, 5);
	m_ga->write_lcd_control().set(m_lcd, FUNC(hd44780_device::control_w));
	m_ga->write_lcd_data().set(m_lcd, FUNC(hd44780_device::data_w));
	m_ga->write_led().set(FUNC(roland_jv1080_state::led_w));
	m_ga->read_scan<0>().set_ioport("SW0");
	m_ga->read_scan<1>().set_ioport("SW1");
	m_ga->read_scan<2>().set_ioport("SW2");
	m_ga->read_scan<3>().set_ioport("SW3");
	m_ga->read_port<0>().set_ioport("PORTA");
	m_ga->read_port<1>().set_ioport("PORTB");
	m_ga->write_port<0>().set([this] (u8 data) { m_leds[24] = BIT(data, 0); });
	m_ga->read_encoder().set_ioport("DIAL");

	ROLAND_DATACARD(config, m_datacard);

	ROLAND_SOPCM1_SLOT(config, m_pcmcard, 0).set_open(0xffff);
	SOFTWARE_LIST(config, "card_list").set_original("roland_sopcm1");

	for (int slot = 0; slot < 4; slot++)
		ROLAND_SRJV80_SLOT(config, m_exp[slot], 0).set_image_names(util::string_format("xp-%c", 'a' + slot), util::string_format("xp-%c", 'a' + slot)).set_open(0xffff);
	SOFTWARE_LIST(config, "exp_list").set_original("roland_srjv80");

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(sh7034_device::sci_rx_w<0>));
	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->write_sci_tx<0>().set(mdout, FUNC(midi_port_device::write_txd));

	screen_device &screen(SCREEN(config, "screen"));
	screen.set_lcd();
	screen.set_refresh_hz(80);
	screen.set_screen_update(m_lcd, FUNC(hd44780_device::screen_update));
	screen.set_size(6 * 40, 8 * 2);
	screen.set_visarea_full();
	screen.set_palette("palette");
	config.set_default_layout(layout_roland_jv1080);

	PALETTE(config, "palette", FUNC(roland_jv1080_state::jv_palette), 2);

	HD44780(config, m_lcd, 270'000);
	m_lcd->set_lcd_size(2, 40);
	m_lcd->set_pixel_update_cb(FUNC(roland_jv1080_state::lcd_pixel_update));

	SPEAKER(config, "mix", 2).front();
	SPEAKER(config, "output1", 2).front();
	SPEAKER(config, "output2", 2).front();

	ROLAND_XP(config, m_xp, 24.576_MHz_XTAL);
	m_xp->set_addrmap(roland_xp_device::AS_WAVE, &roland_jv1080_state::xp_rom_map);
	m_xp->int_callback().set_inputline(m_maincpu, 7);
	m_xp->add_route(0, "mix", 1.0, 0);
	m_xp->add_route(1, "mix", 1.0, 1);
	m_xp->add_route(2, "output1", 1.0, 0);
	m_xp->add_route(3, "output1", 1.0, 1);
	m_xp->add_route(4, "output2", 1.0, 0);
	m_xp->add_route(5, "output2", 1.0, 1);
}

void roland_jv2080_state::jv2080(machine_config &config)
{
	SH7034(config, m_maincpu, 20_MHz_XTAL);
	m_maincpu->set_addrmap(AS_PROGRAM, &roland_jv2080_state::jv2080_map);
	m_maincpu->read_adc<0>().set_constant(620);
	m_maincpu->read_adc<1>().set([this] () -> u16 { return (m_datacard->sense_r() && BIT(m_card_battery->read(), 0)) ? 440 : 0; });
	m_maincpu->read_adc<2>().set_constant(0);
	m_maincpu->read_adc<3>().set_constant(0);
	m_maincpu->read_adc<4>().set_constant(0);
	m_maincpu->read_adc<5>().set_constant(0);
	m_maincpu->read_adc<6>().set_constant(0);
	m_maincpu->read_adc<7>().set_constant(0);
	m_maincpu->read_porta().set_constant(0xffff);
	m_maincpu->write_porta().set_nop();
	m_maincpu->read_portb().set(FUNC(roland_jv2080_state::sense_r));
	m_maincpu->write_portb().set_nop();
	m_maincpu->read_portc().set_constant(0xffff);

	M60205(config, m_ga, 20_MHz_XTAL);
	m_ga->int_callback().set_inputline(m_maincpu, 7);
	m_ga->set_tx_sensing(true);
	m_ga->write_led().set(FUNC(roland_jv2080_state::led_w));
	m_ga->read_scan<0>().set_ioport("SW0");
	m_ga->read_scan<1>().set_ioport("SW1");
	m_ga->read_scan<2>().set_ioport("SW2");
	m_ga->read_scan<3>().set_ioport("SW3");
	m_ga->read_scan<4>().set_ioport("SW4");
	m_ga->read_port<1>().set_ioport("PORTB");
	m_ga->write_port<1>().set([this] (u8 data) { m_leds[24] = !BIT(data, 2); });
	m_ga->read_encoder().set_ioport("DIAL");

	ROLAND_DATACARD(config, m_datacard);

	for (int slot = 0; slot < 8; slot++)
		ROLAND_SRJV80_SLOT(config, m_exp[slot], 0).set_image_names(util::string_format("xp-%c", 'a' + slot), util::string_format("xp-%c", 'a' + slot)).set_open(0xffff);
	SOFTWARE_LIST(config, "exp_list").set_original("roland_srjv80");

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(sh7034_device::sci_rx_w<0>));
	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->write_sci_tx<0>().set(mdout, FUNC(midi_port_device::write_txd));

	screen_device &screen(SCREEN(config, "screen"));
	screen.set_lcd();
	screen.set_refresh_hz(60);
	screen.set_screen_update(m_lcdc, FUNC(sed1330_device::screen_update));
	screen.set_size(320, 80);
	screen.set_visarea_full();
	screen.set_palette("palette");

	PALETTE(config, "palette", FUNC(roland_jv2080_state::lcd_palette), 2);

	SED1330(config, m_lcdc, 10_MHz_XTAL);
	m_lcdc->set_screen("screen");
	m_lcdc->set_addrmap(0, &roland_jv2080_state::lcdc_map);

	SPEAKER(config, "mix", 2).front();
	SPEAKER(config, "output1", 2).front();
	SPEAKER(config, "output2", 2).front();

	ROLAND_CSP(config, m_csp, 65.536_MHz_XTAL);
	m_csp->set_eram_size(0x40000);
	m_csp->set_eram_bits(20);

	ROLAND_XP(config, m_xp, 65.536_MHz_XTAL * 3 / 8);
	m_xp->set_addrmap(roland_xp_device::AS_WAVE, &roland_jv2080_state::xp_rom_map);
	m_xp->int_callback().set_inputline(m_maincpu, 6);
	m_xp->port_a_in_callback().set(FUNC(roland_jv2080_state::csp_serial_r));
	m_xp->frame_callback().set(FUNC(roland_jv2080_state::csp_frame));
	m_xp->add_route(0, "mix", 1.0, 0);
	m_xp->add_route(1, "mix", 1.0, 1);
	m_xp->add_route(2, "output1", 1.0, 0);
	m_xp->add_route(3, "output1", 1.0, 1);
	m_xp->add_route(4, "output2", 1.0, 0);
	m_xp->add_route(5, "output2", 1.0, 1);

	config.set_default_layout(layout_roland_jv2080);
}


ROM_START(jv1080)
	ROM_REGION32_BE(0x10000, "maincpu", 0)
	ROM_LOAD("roland_r00677323_6437034c12f.ic15", 0x00000, 0x10000, CRC(609c8b8d) SHA1(075b4d60d14afa3ff3c825b8da5c8687aca84560))

	ROM_REGION32_BE(0x100000, "progrom", 0)
	ROM_LOAD("jv1080_1.02.ic20", 0x000000, 0x100000, CRC(0e26e075) SHA1(77f09efecf267def69b4e8f851cf124798347c03))

	ROM_REGION(0x800000, "waverom", 0)
	ROM_LOAD("roland-a_r00459923_upd23c16000jgx-391.ic29", 0x000000, 0x200000, CRC(f965d95f) SHA1(6b9a177f3ac6560e27befbcb9e907cf369f0f28a))
	ROM_LOAD("roland-b_r00459934_upd23c16000jgx-392.ic28", 0x200000, 0x200000, CRC(78c3b1d8) SHA1(0dffa4ab4b9ea86c338fe146d902810f66c36cfd))
	ROM_LOAD("roland-c_r00459945_upd23c16000jgx-393.ic27", 0x400000, 0x200000, CRC(edb5f1aa) SHA1(21eff48c6efe434ffce89c3bc61fe2b6d1584d00))
	ROM_LOAD("roland-d_r00459956_upd23c16000jgx-394.ic26", 0x600000, 0x200000, CRC(4a877d28) SHA1(a1732be64e9c86c559df9c715703bcabc2a83440))
ROM_END

ROM_START(jv2080)
	ROM_REGION32_BE(0x10000, "maincpu", 0)
	ROM_LOAD("hd6437034sd09f.ic1", 0x00000, 0x10000, CRC(f9fe58c0) SHA1(a6da880b4a7bf918e41f101ca30f43d01cdbce29))

	ROM_REGION32_BE(0x200000, "progrom", 0)
	ROM_LOAD("jv2080_1.02.ic2", 0x000000, 0x200000, CRC(8f2e7ede) SHA1(49d7674ed866caa78cd839ad2b74ce70cfd5265d))

	ROM_REGION(0x800000, "waverom", 0)
	ROM_LOAD("roland-a_r00459923_upd23c16000jgx-391.ic29", 0x000000, 0x200000, CRC(f965d95f) SHA1(6b9a177f3ac6560e27befbcb9e907cf369f0f28a))
	ROM_LOAD("roland-b_r00459934_upd23c16000jgx-392.ic28", 0x200000, 0x200000, CRC(78c3b1d8) SHA1(0dffa4ab4b9ea86c338fe146d902810f66c36cfd))
	ROM_LOAD("roland-c_r00459945_upd23c16000jgx-393.ic27", 0x400000, 0x200000, CRC(edb5f1aa) SHA1(21eff48c6efe434ffce89c3bc61fe2b6d1584d00))
	ROM_LOAD("roland-d_r00459956_upd23c16000jgx-394.ic26", 0x600000, 0x200000, CRC(4a877d28) SHA1(a1732be64e9c86c559df9c715703bcabc2a83440))
ROM_END

} // anonymous namespace


SYST(1994, jv1080, 0, 0, jv1080, jv1080, roland_jv1080_state, init_jv1080, "Roland", "JV-1080", 0)
SYST(1996, jv2080, 0, 0, jv2080, jv2080, roland_jv2080_state, init_jv2080, "Roland", "JV-2080", 0)
