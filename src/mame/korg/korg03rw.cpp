// license:BSD-3-Clause
// copyright-holders:superctr
/**************************************************************************************************

Korg 03R/W (c) 1991, 05R/W (c) 1993

03R/W (1U rack, KLM-904 main board):
- NEC uPD70325L-10 (V25+) @ 20 MHz
- 2 x 32 KB battery-backed SRAM
- Korg TG88 (Fujitsu MB87726), tone generator, 5 MB of PCM ROM
- Korg DF88 (Fujitsu MB87727), digital filter and amplifier
- Korg MDE (Fujitsu MB87405), effects processor, 64K x 20 DRAM
- Burr-Brown PCM55HP DAC, 4 outputs
- Korg MAP25 (Fujitsu MB623147), decoding and card
- 16 x 2 LCD, 6 LEDs on a M66312, 16-dot LED module
- MIDI, RE1 remote editor port, RAM card slot, PCM card slot

05R/W (half rack, KLM-924 main board):
- NEC uPD70325GJ-10 (V25+) @ 20 MHz
- 2 x 32 KB battery-backed SRAM
- Korg TGL (Fujitsu MBCS35104), tone generator, filter and effects, 6 MB of PCM ROM, 64K x 20 DRAM
- Burr-Brown PCM69AU DAC, 2 outputs
- 16 x 2 LCD, 5 LEDs
- MIDI, serial host port

TODO:
- 03R/W: PCM ROMs reconstructed from in-system reads
- 03R/W: cards, remote port
- 05R/W: no sound, the TGL is not emulated

**************************************************************************************************/

#include "emu.h"

#include "korg_mute.h"

#include "bus/midi/midi.h"
#include "cpu/nec/v25.h"
#include "machine/nvram.h"
#include "machine/rescap.h"
#include "sound/korg_df88.h"
#include "sound/korg_mde.h"
#include "sound/korg_tg88.h"
#include "video/hd44780.h"
#include "video/pwm.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#include "korg03rw.lh"
#include "korg05rw.lh"


namespace {

class korg05rw_state : public driver_device
{
public:
	korg05rw_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_lcdc(*this, "lcdc")
		, m_lamps(*this, "lamps")
		, m_switches(*this, "SW%u", 0U)
		, m_leds(*this, "led%u", 1U)
		, m_p0(0xff)
		, m_p1(0xff)
	{ }

	void korg05rw(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;

	void common(machine_config &config);

	void p0_w(u8 data);
	virtual void lamps_w(u8 data);
	void lamp_update(offs_t offset, u8 data) { m_leds[(offset & 0x3f) << 1 | (offset >> 6)] = data; }
	virtual void p1_w(u8 data);
	virtual u8 keys_r();
	u8 pt_r();

	required_device<v25_device> m_maincpu;
	required_device<hd44780_device> m_lcdc;
	optional_device<pwm_display_device> m_lamps;
	required_ioport_array<3> m_switches;
	output_finder<6> m_leds;

	u8 m_p0;
	u8 m_p1;

private:
	void mem_map(address_map &map) ATTR_COLD;
	void palette_init(palette_device &palette) const;
};

class korg03rw_state : public korg05rw_state
{
public:
	korg03rw_state(const machine_config &mconfig, device_type type, const char *tag)
		: korg05rw_state(mconfig, type, tag)
		, m_tg(*this, "tg")
		, m_df(*this, "df")
		, m_mde(*this, "mde")
		, m_mute(*this, "mute")
		, m_pcm(*this, "pcm")
		, m_dots(*this, "dot%u", 1U)
		, m_lamp_port(0xff)
		, m_lamp_shift(0)
	{ }

	void korg03rw(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;

	virtual void lamps_w(u8 data) override;
	virtual void p1_w(u8 data) override;
	virtual u8 keys_r() override;

private:
	required_device<korg_tg88_device> m_tg;
	required_device<korg_df88_device> m_df;
	required_device<korg_mde_device> m_mde;
	required_device<korg_mute_device> m_mute;
	required_region_ptr<u8> m_pcm;
	output_finder<16> m_dots;

	u8 m_lamp_port;
	u32 m_lamp_shift;

	void mem_map(address_map &map) ATTR_COLD;
	void tg_map(address_map &map) ATTR_COLD;

	template <typename T> u8 host_r(T &device, offs_t offset);
	template <typename T> void host_w(T &device, offs_t offset, u8 data);
	u8 tg_r(offs_t offset) { return host_r(*m_tg, offset); }
	void tg_w(offs_t offset, u8 data) { host_w(*m_tg, offset, data); }
	u8 df_r(offs_t offset) { return host_r(*m_df, offset); }
	void df_w(offs_t offset, u8 data) { host_w(*m_df, offset, data); }

	u16 pcm_r(offs_t offset);
};


void korg05rw_state::machine_start()
{
	save_item(NAME(m_p0));
	save_item(NAME(m_p1));
}

void korg03rw_state::machine_start()
{
	korg05rw_state::machine_start();
	save_item(NAME(m_lamp_port));
	save_item(NAME(m_lamp_shift));
}


/*
    Sound chips, 03R/W
*/

template <typename T>
u8 korg03rw_state::host_r(T &device, offs_t offset)
{
	return device.read(offset >> 1) >> (BIT(offset, 0) ? 0 : 8);
}

template <typename T>
void korg03rw_state::host_w(T &device, offs_t offset, u8 data)
{
	device.write(offset >> 1, data | (data << 8), BIT(offset, 0) ? 0x00ff : 0xff00);
}

u16 korg03rw_state::pcm_r(offs_t offset)
{
	const offs_t address = offset & 0xfffff;
	u16 data = 0xfffe;
	switch (offset >> 20)
	{
	case 0:
		data = (m_pcm[0x200000 | address] << 8) | (m_pcm[0x400000 | address] & 0xfe);
		break;
	case 1:
		data = (m_pcm[0x100000 | address] << 8) | (m_pcm[0x300000 | address] & 0xf0) | 0x0e;
		break;
	case 2:
		data = (m_pcm[0x000000 | address] << 8) | ((m_pcm[0x300000 | address] & 0x0f) << 4) | 0x0e;
		break;
	}
	return data | BIT(data, 15);
}


/*
    Ports
*/

void korg05rw_state::p0_w(u8 data)
{
	m_p0 = data;
	m_lcdc->rs_w(BIT(data, 2));
	m_lcdc->rw_w(BIT(data, 1));
	m_lcdc->e_w(BIT(data, 0));
	lamps_w(data);
}

void korg05rw_state::lamps_w(u8 data)
{
	m_lamps->matrix(BIT(data, 4, 2), bitswap<2>(data, 6, 7));
}

void korg05rw_state::p1_w(u8 data)
{
	m_p1 = data;
	m_leds[4] = BIT(~data, 4);
}

u8 korg05rw_state::pt_r()
{
	const bool battery = m_maincpu->pt_threshold() * 5.0 / 16 < 3.0;
	return (keys_r() & 0xfe) | battery;
}

u8 korg05rw_state::keys_r()
{
	const u8 selected[3] = { u8(BIT(~m_p0, 3)), u8(BIT(m_p0, 4)), u8(BIT(m_p0, 5)) };
	u8 result = 0xff;
	for (unsigned i = 0; i < 3; i++)
		if (selected[i])
			result &= m_switches[i]->read();
	return result;
}

void korg03rw_state::lamps_w(u8 data)
{
	if (BIT(data & ~m_lamp_port, 5))
		m_lamp_shift = (m_lamp_shift << 1) | BIT(data, 4);
	if (BIT(data & ~m_lamp_port, 3))
	{
		for (unsigned i = 0; i < 6; i++)
			m_leds[i] = BIT(m_lamp_shift, i);
		for (unsigned i = 0; i < 16; i++)
			m_dots[i] = BIT(m_lamp_shift, 8 + i);
	}
	m_lamp_port = data;
}

void korg03rw_state::p1_w(u8 data)
{
	m_p1 = data;
	m_mute->mute_w(BIT(~data, 6));
}

u8 korg03rw_state::keys_r()
{
	u8 result = 0xfb; // no card
	for (unsigned i = 0; i < 3; i++)
		if (BIT(~m_p0, 4 + i))
			result &= m_switches[i]->read();
	return result;
}


/*
    Address maps
*/

void korg05rw_state::mem_map(address_map &map)
{
	map(0x00000, 0x07fff).mirror(0x38000).ram().share("nvram1");
	map(0x40000, 0x47fff).mirror(0x38000).ram().share("nvram2");
	map(0x80000, 0x803ff).mirror(0x3fc00).lr8(NAME([] () -> u8 { return 0; })).nopw(); // TGL
	map(0xc0000, 0xfffff).rom().region("maincpu", 0);
}

void korg03rw_state::mem_map(address_map &map)
{
	map(0x00000, 0x07fff).ram().share("nvram1");
	map(0x10000, 0x17fff).ram().share("nvram2");
	map(0x20000, 0x203ff).rw(FUNC(korg03rw_state::tg_r), FUNC(korg03rw_state::tg_w));
	map(0x21000, 0x213ff).rw(FUNC(korg03rw_state::df_r), FUNC(korg03rw_state::df_w));
	map(0x22000, 0x22007).w(m_mde, FUNC(korg_mde_device::write));
	map(0x80000, 0xbffff).rom().region("maincpu", 0);
	map(0xc0000, 0xfffff).rom().region("maincpu", 0);
}

void korg03rw_state::tg_map(address_map &map)
{
	map(0x0000000, 0x1ffffff).r(FUNC(korg03rw_state::pcm_r));
}


/*
    Input ports
*/

static INPUT_PORTS_START( korg03rw )
	PORT_START("SW0")
	PORT_BIT(0x3f, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Edit") PORT_CODE(KEYCODE_E)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Combi") PORT_CODE(KEYCODE_C)

	PORT_START("SW1")
	PORT_BIT(0x0f, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("-1 / Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("-10 / Left") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page- / Card") PORT_CODE(KEYCODE_PGUP)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Global / Multi") PORT_CODE(KEYCODE_G)

	PORT_START("SW2")
	PORT_BIT(0x0f, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("+1 / Up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("+10 / Right") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page+ / Int") PORT_CODE(KEYCODE_PGDN)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Prog") PORT_CODE(KEYCODE_P)
INPUT_PORTS_END

static INPUT_PORTS_START( korg05rw )
	PORT_START("SW0")
	PORT_BIT(0x3f, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("-1 / Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("+1 / Up") PORT_CODE(KEYCODE_UP)

	PORT_START("SW1")
	PORT_BIT(0x0f, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Combi") PORT_CODE(KEYCODE_C)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Prog") PORT_CODE(KEYCODE_P)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page+") PORT_CODE(KEYCODE_PGDN)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("+10 / Right") PORT_CODE(KEYCODE_RIGHT)

	PORT_START("SW2")
	PORT_BIT(0x0f, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Edit") PORT_CODE(KEYCODE_E)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Global / Multi") PORT_CODE(KEYCODE_G)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page-") PORT_CODE(KEYCODE_PGUP)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("-10 / Left") PORT_CODE(KEYCODE_LEFT)
INPUT_PORTS_END


/*
    Machine configuration
*/

void korg05rw_state::palette_init(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(138, 146, 148));
	palette.set_pen_color(1, rgb_t(69, 62, 66));
}

void korg05rw_state::common(machine_config &config)
{
	V25(config, m_maincpu, 20_MHz_XTAL);
	m_maincpu->p0_in_cb().set([this] () { return m_p0; });
	m_maincpu->p0_out_cb().set(FUNC(korg05rw_state::p0_w));
	m_maincpu->p1_in_cb().set([this] () { return m_p1; });
	m_maincpu->p1_out_cb().set(FUNC(korg05rw_state::p1_w));
	m_maincpu->p2_in_cb().set(m_lcdc, FUNC(hd44780_device::db_r));
	m_maincpu->p2_out_cb().set(m_lcdc, FUNC(hd44780_device::db_w));
	m_maincpu->pt_in_cb().set(FUNC(korg05rw_state::pt_r));

	NVRAM(config, "nvram1", nvram_device::DEFAULT_ALL_0);
	NVRAM(config, "nvram2", nvram_device::DEFAULT_ALL_0);

	HD44780(config, m_lcdc, 270'000);
	m_lcdc->set_lcd_size(2, 16);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(6 * 16, 9 * 2);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(hd44780_device::screen_update));
	screen.set_palette("palette");

	PALETTE(config, "palette", FUNC(korg05rw_state::palette_init), 2);

	SPEAKER(config, "speaker", 2).front();
}

void korg05rw_state::korg05rw(machine_config &config)
{
	common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &korg05rw_state::mem_map);
	config.set_default_layout(layout_korg05rw);

	PWM_DISPLAY(config, m_lamps).set_size(2, 2);
	m_lamps->output_x().set(FUNC(korg05rw_state::lamp_update));

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(v25_device::rxd_w<1>));
	MIDI_PORT(config, "mdout", midiout_slot, "midiout");
	m_maincpu->txd_handler<1>().set("mdout", FUNC(midi_port_device::write_txd));
}

void korg03rw_state::korg03rw(machine_config &config)
{
	common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &korg03rw_state::mem_map);
	config.set_default_layout(layout_korg03rw);

	SPEAKER(config, "aux", 2).rear();

	KORG_TG88(config, m_tg, 32_MHz_XTAL);
	m_tg->set_addrmap(0, &korg03rw_state::tg_map);

	KORG_DF88(config, m_df, 32_MHz_XTAL);

	KORG_MDE(config, m_mde, 32_MHz_XTAL);
	for (unsigned i = 0; i < 4; i++)
		m_mde->add_route(i, m_mute, 1.0, i);

	KORG_MUTE(config, m_mute);
	m_mute->set_circuit(RES_K(470), CAP_U(0.047), -12.0, 5.0, 3.6);
	m_mute->set_coupling(RES_2_PARALLEL(RES_K(100), RES_K(10)), CAP_U(4.7), RES_2_PARALLEL(RES_K(100), RES_K(11)), CAP_U(10));
	m_mute->add_route(0, "speaker", -0.5, 0);
	m_mute->add_route(1, "speaker", -0.5, 1);
	m_mute->add_route(2, "aux", -0.5, 0);
	m_mute->add_route(3, "aux", -0.5, 1);

	for (unsigned i = 0; i < 32; i++)
		m_tg->add_route(i, m_df, 1.0, i);
	for (unsigned i = 0; i < 4; i++)
		m_df->add_route(i, m_mde, 1.0, i);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(v25_device::rxd_w<0>));
	MIDI_PORT(config, "mdout", midiout_slot, "midiout");
	m_maincpu->txd_handler<0>().set("mdout", FUNC(midi_port_device::write_txd));
}


/*
    ROM definitions
*/

// reconstructed from in-system reads of the three banks through the TG88; IC7's bit 0 reaches no pin and is 0 here
#define KORG03RW_PCM \
	ROM_REGION(0x500000, "pcm", ROMREGION_ERASE00) \
	ROM_LOAD("mb838000-20pf-g-2b9-ef.ic1", 0x000000, 0x100000, BAD_DUMP CRC(b6c879ff) SHA1(643649eee0939814c85e73e3eb4534e300844d49)) \
	ROM_LOAD("mb838000-20pf-g-2b8-ef.ic2", 0x100000, 0x100000, BAD_DUMP CRC(6ca535e2) SHA1(dc2ce972465946a16efeca45208ce0f773fecbb7)) \
	ROM_LOAD("mb838000-20pf-g-3b0-ef.ic3", 0x200000, 0x100000, BAD_DUMP CRC(02660088) SHA1(f46b2db0fbe58dbddeff0ea548b05eda2ef5045d)) \
	ROM_LOAD("mb838000-20pf-g-3b1-ef.ic6", 0x300000, 0x100000, BAD_DUMP CRC(b470a651) SHA1(182223e632dd0666eaec5c139032828b55243468)) \
	ROM_LOAD("mb838000-20pf-g-3b2-ef.ic7", 0x400000, 0x100000, BAD_DUMP CRC(5f71b8a5) SHA1(743221a0244575e53e3a71e5d519e266a4d5f304))

ROM_START( korg03rw )
	ROM_REGION(0x40000, "maincpu", 0)
	ROM_SYSTEM_BIOS(0, "v17", "v17")
	ROMX_LOAD("03rw_v17.ic29", 0x00000, 0x40000, CRC(1940d2eb) SHA1(89d4460a1c892908a278ac28a49d87eabe5acdec), ROM_BIOS(0))
	ROM_SYSTEM_BIOS(1, "v13", "v13")
	ROMX_LOAD("x-144.ic29", 0x00000, 0x40000, CRC(df9185f1) SHA1(c4c4292f8a950d41e6de8238cdd29b3aeeb50c26), ROM_BIOS(1))

	KORG03RW_PCM
ROM_END

ROM_START( korg03rwp )
	ROM_REGION(0x40000, "maincpu", 0)
	ROM_LOAD("x191_ver-1.4_4100.ic29", 0x00000, 0x40000, CRC(4d84944a) SHA1(ae59d0b37b0b33b62bed2744434c38b008659a64))

	KORG03RW_PCM
ROM_END

ROM_START( korg05rw )
	ROM_REGION(0x40000, "maincpu", 0)
	ROM_LOAD("930207.ic12", 0x00000, 0x40000, CRC(0caa460d) SHA1(01706a944cedc23ebe4e4a7d2fcaa4436da24946))

	ROM_REGION16_LE(0x600000, "pcm", ROMREGION_ERASE00)
	ROM_LOAD("mb8316200a-15pf-g-402.ic4", 0x000000, 0x200000, NO_DUMP)
	ROM_LOAD("upd23c16000bgx-385.ic5", 0x200000, 0x200000, NO_DUMP)
	ROM_LOAD("lh537ffs.ic6", 0x400000, 0x200000, NO_DUMP)
ROM_END

} // anonymous namespace


SYST(1991, korg03rw,  0,        0, korg03rw, korg03rw, korg03rw_state, empty_init, "Korg", "03R/W", MACHINE_NOT_WORKING | MACHINE_SUPPORTS_SAVE)
SYST(199?, korg03rwp, korg03rw, 0, korg03rw, korg03rw, korg03rw_state, empty_init, "Korg", "03R/W (prototype, X191 voice, v1.4)", MACHINE_NOT_WORKING | MACHINE_SUPPORTS_SAVE)
SYST(1993, korg05rw,  0,        0, korg05rw, korg05rw, korg05rw_state, empty_init, "Korg", "05R/W (v07.1)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING | MACHINE_SUPPORTS_SAVE)
