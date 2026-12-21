// license:BSD-3-Clause
// copyright-holders:Angelo Salese, AJR
/**************************************************************************************************

Korg M1 (c) 1988

Notes:
- Memory cards are MSX/PC-9801 Bee Card re-branded Korg MCR-*, one row of 32-pins plus
  write protect dip and a CR2016 battery slot.
  Four known RAM options:
  - MCR-02, 128 kB
  - MCR-03, 256 kB
  - MCR-04, 1024 kB x 4 banks
  - Radiusz Bee-Card, custom made multibank card with rotary knob, 16 x 32 kB/8 x 64 kB/4 x 128 kB
- "Ext. Cards" are coupled with MPC-** (Bee Card) & MSC-** (PCM data) cards, latter is a 19x2-pins
   that fits in the back of the synth.
   PCM cards hold 256 Kword; the WaveREX, a third party RAM board in place of the card slot's, 512 Kword.
   Its image files (.m1) have each byte XORed with a constant of the file.
   Numbered official releases goes from 00P (factory preset) to 16 + some third party options.

**************************************************************************************************/

#include "emu.h"

#include "korg_memcard.h"
#include "korg_mute.h"
#include "bus/generic/carts.h"
#include "bus/generic/slot.h"
#include "bus/midi/midi.h"
#include "cpu/nec/v5x.h"
#include "machine/adc0808.h"
#include "machine/cxd1095.h"
#include "machine/nvram.h"
#include "machine/rescap.h"
#include "sound/korg_mde.h"
#include "sound/korg_tg.h"
#include "sound/korg_vdf.h"
#include "video/hd44780.h"
#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#include <algorithm>

#include "korgm1.lh"
#include "korgm1r.lh"


namespace {

class korgm1_state : public driver_device
{
public:
	korgm1_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_adc(*this, "adc")
		, m_lcdc(*this, "lcdc")
		, m_tg(*this, "tg")
		, m_vdf(*this, "vdf%u", 1U)
		, m_mde(*this, "mde")
		, m_mute(*this, "mute")
		, m_card(*this, "card")
		, m_card_rom(*this, "beecard")
		, m_pcmcard(*this, "pcmcard")
		, m_panel_sw(*this, "Y%u", 0U)
		, m_keys(*this, "KEY%u", 0U)
		, m_velocity(*this, "VELOCITY")
		, m_damper(*this, "DAMPER")
		, m_leds(*this, "led%u", 1U)
	{ }

	void korgm1(machine_config &config);
	void korgm1r(machine_config &config);

protected:
	// driver_device overrides
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	virtual void video_start() override ATTR_COLD;

private:
	HD44780_PIXEL_UPDATE(lcd_pixel_update);

	void pio_pa_w(u8 data);
	u8 panel_sw_r();
	void panel_leds_w(u8 data);
	void mute_w(u8 data);

	TIMER_CALLBACK_MEMBER(scan_tick);
	u8 scan_r(offs_t offset);
	void scan_w(offs_t offset, u8 data);

	bool card_inserted();
	u8 card_r(offs_t offset);
	void card_w(offs_t offset, u8 data);
	DECLARE_DEVICE_IMAGE_LOAD_MEMBER(pcm_card_load);
	u16 pcm_card_r(offs_t offset);

	void korgm1_map(address_map &map) ATTR_COLD;
	void korgm1_io(address_map &map) ATTR_COLD;
	void tg_map(address_map &map) ATTR_COLD;

	template <unsigned N> u8 vdf_r(offs_t offset) { return m_vdf[N]->read(offset ^ 0x80); }
	template <unsigned N> void vdf_w(offs_t offset, u8 data) { m_vdf[N]->write(offset ^ 0x80, data); }

	void palette_init(palette_device &palette);

	// devices
	required_device<v50_device> m_maincpu;
	required_device<adc0808_device> m_adc;
	required_device<hd44780_device> m_lcdc;
	required_device<korg_tg_device> m_tg;
	required_device_array<korg_vdf_device, 2> m_vdf;
	required_device<korg_mde_device> m_mde;
	required_device<korg_mute_device> m_mute;
	required_device<korg_memcard_device> m_card;
	optional_region_ptr<u8> m_card_rom;
	required_device<generic_slot_device> m_pcmcard;
	optional_ioport_array<8> m_panel_sw;
	required_ioport_array<5> m_keys;
	required_ioport m_velocity;
	required_ioport m_damper;
	output_finder<15> m_leds;

	emu_timer *m_scan_timer = nullptr;

	static constexpr unsigned SCAN_EVENTS = 64;

	u8 m_selected_sw = 0;
	u16 m_key_state[5]{};
	u16 m_scan_fifo[SCAN_EVENTS]{};
	u8 m_scan_head = 0;
	u8 m_scan_tail = 0;
	u8 m_scan_control = 0;
};

void korgm1_state::video_start()
{
}

HD44780_PIXEL_UPDATE(korgm1_state::lcd_pixel_update)
{
	if (x < 5 && y < 8 && line < 2 && pos < 40)
		bitmap.pix(line * 8 + y, pos * 6 + x) = state;
}

void korgm1_state::pio_pa_w(u8 data)
{
	m_selected_sw = data & 0x07;

	m_adc->address_w((data & 0x38) >> 3);
	m_adc->start_w(BIT(data, 6));

	// PA7 controls /RESET on TG I/TG II/VDF I/VDF II/MDE
}

u8 korgm1_state::panel_sw_r()
{
	// PB6: to pin 32 of Bee Card (Card St.), 0 = card inserted
	// PB7: damper pedal jack
	return m_damper->read() | (card_inserted() ? 0x00 : 0x40) | (m_panel_sw[m_selected_sw].read_safe(0x3f) & 0x3f);
}

void korgm1_state::panel_leds_w(u8 data)
{
	for (unsigned column = 0; column < 3; column++)
		if (!BIT(data, column))
			for (unsigned row = 0; row < 5; row++)
				m_leds[column * 5 + row] = BIT(data, 3 + row);
}

TIMER_CALLBACK_MEMBER(korgm1_state::scan_tick)
{
	for (unsigned octave = 0; octave < 5; octave++)
	{
		const u16 state = m_keys[octave]->read();
		const u16 changed = state ^ m_key_state[octave];
		for (unsigned key = 0; key < 13; key++)
		{
			const u8 next = (m_scan_head + 1) % SCAN_EVENTS;
			if (!BIT(changed, key) || next == m_scan_tail)
				continue;
			m_key_state[octave] ^= 1 << key;
			m_scan_fifo[m_scan_head] = (key * 8 + octave) | (BIT(state, key) << 7) | (m_velocity->read() << 8);
			m_scan_head = next;
		}
	}
	m_maincpu->set_input_line(INPUT_LINE_IRQ3, (m_scan_head != m_scan_tail) ? ASSERT_LINE : CLEAR_LINE);
}

u8 korgm1_state::scan_r(offs_t offset)
{
	const bool empty = m_scan_head == m_scan_tail;
	const u16 data = empty ? 0 : m_scan_fifo[m_scan_tail];
	switch (offset)
	{
	case 0:
		return data & 0xff;

	case 1:
		if (!empty && !machine().side_effects_disabled())
		{
			m_scan_tail = (m_scan_tail + 1) % SCAN_EVENTS;
			if (m_scan_head == m_scan_tail)
				m_maincpu->set_input_line(INPUT_LINE_IRQ3, CLEAR_LINE);
		}
		return data >> 8;

	case 2:
		return empty ? 0 : 1;
	}
	return 0;
}

void korgm1_state::scan_w(offs_t offset, u8 data)
{
	if (offset == 4)
	{
		if (!BIT(data, 0))
		{
			std::fill(std::begin(m_key_state), std::end(m_key_state), 0);
			m_scan_head = m_scan_tail = 0;
			m_maincpu->set_input_line(INPUT_LINE_IRQ3, CLEAR_LINE);
			m_scan_timer->adjust(attotime::never);
		}
		else if (!BIT(m_scan_control, 0))
			m_scan_timer->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
		m_scan_control = data;
	}
}

bool korgm1_state::card_inserted()
{
	return m_card->detect_r() || m_card_rom.found();
}

u8 korgm1_state::card_r(offs_t offset)
{
	if (!m_card->detect_r() && m_card_rom.found())
		return m_card_rom[offset & (m_card_rom.length() - 1)];
	return m_card->read(offset);
}

void korgm1_state::card_w(offs_t offset, u8 data)
{
	m_card->write(offset, data);
}

DEVICE_IMAGE_LOAD_MEMBER(korgm1_state::pcm_card_load)
{
	const u32 size = m_pcmcard->common_get_size("rom");
	if (size < 0x40 || size > 0x100000)
		return std::make_pair(image_error::INVALIDLENGTH, "PCM cards are up to 1 MB");

	const u32 rom_size = (size > 0x80000) ? 0x100000 : 0x80000;
	m_pcmcard->rom_alloc(rom_size, GENERIC_ROM16_WIDTH, ENDIANNESS_LITTLE);
	u8 *const rom = m_pcmcard->get_rom_base();
	std::fill_n(rom, rom_size, 0xff);
	m_pcmcard->common_load_rom(rom, size, "rom");

	// WaveREX files
	const u16 *const header = reinterpret_cast<const u16 *>(rom);
	const u8 key = (header[0] & 0xff) ^ 'K';
	const u16 scramble = key << 8 | key;
	if ((header[0] ^ scramble) == 0x4f4b && (header[1] ^ scramble) == 0x4752)
		std::transform(rom, rom + size, rom, [key] (u8 data) { return data ^ key; });

	return std::make_pair(std::error_condition(), std::string());
}

u16 korgm1_state::pcm_card_r(offs_t offset)
{
	return m_pcmcard->exists() ? m_pcmcard->read16_rom(offset & (m_pcmcard->get_rom_size() / 2 - 1)) : 0xffff;
}

void korgm1_state::mute_w(u8 data)
{
	m_mute->mute_w(BIT(data, 0));
}

void korgm1_state::korgm1_map(address_map &map)
{
	map(0x00000, 0x0ffff).ram().share("nvram"); // 64 KB
	map(0x50000, 0x5ffff).rw(FUNC(korgm1_state::card_r), FUNC(korgm1_state::card_w)).umask16(0x00ff); // memory card 32 KB
	map(0xe0000, 0xfffff).rom().region("ipl", 0);
}

void korgm1_state::korgm1_io(address_map &map)
{
//  map(0x0000, 0x00ff); internal peripheral (?)
	map(0x0100, 0x02ff).rw(FUNC(korgm1_state::vdf_r<0>), FUNC(korgm1_state::vdf_w<0>)).umask16(0x00ff);
	map(0x0300, 0x04ff).rw(FUNC(korgm1_state::vdf_r<1>), FUNC(korgm1_state::vdf_w<1>)).umask16(0x00ff);
	map(0x0500, 0x050f).w(m_mde, FUNC(korg_mde_device::write)).umask16(0x00ff);
//  map(0x0600, 0x0601); OPZ 1 (8-bit port)
//  map(0x0700, 0x0701); OPZ 2 (8-bit port)
	map(0x0800, 0x080d).rw(FUNC(korgm1_state::scan_r), FUNC(korgm1_state::scan_w)).umask16(0x00ff);
	map(0x080e, 0x080e).w(FUNC(korgm1_state::mute_w));
	map(0x0900, 0x0900).r(m_adc, FUNC(adc0808_device::data_r));
	map(0x0a00, 0x0a0f).rw("pio", FUNC(cxd1095_device::read), FUNC(cxd1095_device::write)).umask16(0x00ff);
//  map(0x0b00, 0x0b01); LCDC (8-bit port)
	map(0x1000, 0x13ff).rw(m_tg, FUNC(korg_tg_device::read), FUNC(korg_tg_device::write)).umask16(0x00ff);
//  map(0x2000, 0x23ff); SCSI
//  map(0x3000, 0x33ff); FDC
}

void korgm1_state::tg_map(address_map &map)
{
	map(0x0000000, 0x03fffff).rom().region("pcm", 0);
	map(0x0700000, 0x07fffff).r(FUNC(korgm1_state::pcm_card_r));
	map(0x0800000, 0x0bfffff).rom().region("multisound", 0);
}

static INPUT_PORTS_START( korgm1 )
	PORT_START("Y0")
	PORT_BIT(0x03, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("INT Mode (SW1)")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("CARD Mode (SW5)")
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("COMBI Mode (SW2)")
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("EDIT COMBI Mode (SW6)")

	PORT_START("Y1")
	PORT_BIT(0x03, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("PROG Mode? (SW3)")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("EDIT PROG Mode (SW7)")
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("SEQ Mode? (SW4)") // tight loops waiting for an irq, if bypassed goes in "New Song" mode
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("GLOBAL Mode (SW8)")

	PORT_START("Y2")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Key Up (SW9)") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Key Down (SW10)") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor A (SW11)") PORT_CODE(KEYCODE_1)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor B (SW12)") PORT_CODE(KEYCODE_2)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor C (SW13)") PORT_CODE(KEYCODE_3)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor D (SW14)") PORT_CODE(KEYCODE_4)

	PORT_START("Y3")
	// Freezes decimal digits when editing function (stands on LEFT of 0 key)
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Bank Hold key (SW30)") PORT_CODE(KEYCODE_ENTER_PAD)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Compare (SW32)") PORT_CODE(KEYCODE_C)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Rec (SW33)") PORT_CODE(KEYCODE_R)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Start/Stop (SW34)") PORT_CODE(KEYCODE_SPACE)
	PORT_BIT(0x30, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("Y4")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 0 (SW31)") PORT_CODE(KEYCODE_0_PAD)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 1 (SW27)") PORT_CODE(KEYCODE_1_PAD)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 2 (SW28)") PORT_CODE(KEYCODE_2_PAD)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 3 (SW29)") PORT_CODE(KEYCODE_3_PAD)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 4 (SW24)") PORT_CODE(KEYCODE_4_PAD)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("Y5")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 5 (SW25)") PORT_CODE(KEYCODE_5_PAD)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 6 (SW26)") PORT_CODE(KEYCODE_6_PAD)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 7 (SW21)") PORT_CODE(KEYCODE_7_PAD)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 8 (SW22)") PORT_CODE(KEYCODE_8_PAD)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Keypad 9 (SW23)") PORT_CODE(KEYCODE_9_PAD)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("Y6")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor E (SW15)") PORT_CODE(KEYCODE_5)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor F (SW16)") PORT_CODE(KEYCODE_6)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor G (SW17)") PORT_CODE(KEYCODE_7)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Cursor H (SW18)") PORT_CODE(KEYCODE_8)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page - (SW19)") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page + (SW20)") PORT_CODE(KEYCODE_RIGHT)

	PORT_START("AN0")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_X) PORT_NAME("Joystick X (pitch)") PORT_SENSITIVITY(100) PORT_KEYDELTA(16) PORT_CENTERDELTA(32)

	PORT_START("AN1")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_Y) PORT_NAME("Joystick Y (modulation)") PORT_SENSITIVITY(100) PORT_KEYDELTA(16) PORT_CENTERDELTA(32) PORT_REVERSE

	PORT_START("AN2")
	PORT_BIT(0xff, 0x00, IPT_PEDAL) PORT_NAME("After Touch") PORT_MINMAX(0x00, 0xff) PORT_SENSITIVITY(100) PORT_KEYDELTA(16)

	PORT_START("AN3")
	PORT_BIT(0xff, 0xff, IPT_PEDAL2) PORT_NAME("Assignable Pedal 1") PORT_MINMAX(0x00, 0xff) PORT_SENSITIVITY(100) PORT_KEYDELTA(16) PORT_CENTERDELTA(0)

	PORT_START("AN4")
	PORT_BIT(0xff, 0xff, IPT_PEDAL3) PORT_NAME("Assignable Pedal 2") PORT_MINMAX(0x00, 0xff) PORT_SENSITIVITY(100) PORT_KEYDELTA(16) PORT_CENTERDELTA(0)

	PORT_START("AN5")
	PORT_BIT(0xff, 0x00, IPT_PADDLE) PORT_NAME("Value") PORT_MINMAX(0x00, 0xff) PORT_SENSITIVITY(100) PORT_KEYDELTA(8) PORT_CENTERDELTA(0)

	PORT_START("AN6")
	// enough to fix battery low level
	PORT_BIT(0x7f, IP_ACTIVE_HIGH, IPT_UNKNOWN )
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_UNKNOWN )

	PORT_START("AN7")
	PORT_BIT(0xff, 0x99, IPT_CUSTOM) // memory card battery

	PORT_START("DAMPER")
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Damper Pedal") PORT_CODE(KEYCODE_LSHIFT)

	PORT_START("VELOCITY")
	PORT_ADJUSTER(80, "Key Velocity (0 = hardest)") PORT_MINMAX(0, 255)

	PORT_START("KEY0")
	PORT_BIT(0x0001, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C2")
	PORT_BIT(0x0002, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C#2")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D2")
	PORT_BIT(0x0008, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D#2")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E2")
	PORT_BIT(0x0020, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F2")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F#2")
	PORT_BIT(0x0080, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G2")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G#2")
	PORT_BIT(0x0200, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A2")
	PORT_BIT(0x0400, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A#2")
	PORT_BIT(0x0800, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B2")
	PORT_BIT(0x1000, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C3")
	PORT_BIT(0xe000, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KEY1")
	PORT_BIT(0x0001, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x0002, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C#3")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D3")
	PORT_BIT(0x0008, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D#3")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E3")
	PORT_BIT(0x0020, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F3")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F#3")
	PORT_BIT(0x0080, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G3")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G#3")
	PORT_BIT(0x0200, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A3")
	PORT_BIT(0x0400, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A#3")
	PORT_BIT(0x0800, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B3")
	PORT_BIT(0x1000, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C4")
	PORT_BIT(0xe000, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KEY2")
	PORT_BIT(0x0001, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x0002, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C#4")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D4")
	PORT_BIT(0x0008, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D#4")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E4")
	PORT_BIT(0x0020, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F4")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F#4")
	PORT_BIT(0x0080, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G4")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G#4")
	PORT_BIT(0x0200, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A4")
	PORT_BIT(0x0400, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A#4")
	PORT_BIT(0x0800, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B4")
	PORT_BIT(0x1000, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C5")
	PORT_BIT(0xe000, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KEY3")
	PORT_BIT(0x0001, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x0002, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C#5")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D5")
	PORT_BIT(0x0008, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D#5")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E5")
	PORT_BIT(0x0020, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F5")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F#5")
	PORT_BIT(0x0080, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G5")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G#5")
	PORT_BIT(0x0200, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A5")
	PORT_BIT(0x0400, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A#5")
	PORT_BIT(0x0800, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B5")
	PORT_BIT(0x1000, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C6")
	PORT_BIT(0xe000, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("KEY4")
	PORT_BIT(0x0001, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x0002, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C#6")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D6")
	PORT_BIT(0x0008, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D#6")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E6")
	PORT_BIT(0x0020, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F6")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F#6")
	PORT_BIT(0x0080, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G6")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G#6")
	PORT_BIT(0x0200, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A6")
	PORT_BIT(0x0400, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A#6")
	PORT_BIT(0x0800, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B6")
	PORT_BIT(0x1000, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C7")
	PORT_BIT(0xe000, IP_ACTIVE_HIGH, IPT_UNUSED)
INPUT_PORTS_END

static INPUT_PORTS_START( korgm1r )
	PORT_INCLUDE( korgm1 )

	PORT_MODIFY("Y0")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Start/Stop") PORT_CODE(KEYCODE_SPACE)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Seq")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Prog")
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Combi")
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Int")

	PORT_MODIFY("Y1")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("H") PORT_CODE(KEYCODE_8)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("G") PORT_CODE(KEYCODE_7)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("F") PORT_CODE(KEYCODE_6)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("E") PORT_CODE(KEYCODE_5)

	PORT_MODIFY("Y2")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page -") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Page +") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("A") PORT_CODE(KEYCODE_1)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("B") PORT_CODE(KEYCODE_2)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("C") PORT_CODE(KEYCODE_3)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("D") PORT_CODE(KEYCODE_4)

	PORT_MODIFY("Y3")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Edit Combi")
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Edit Prog")
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 1") PORT_CODE(KEYCODE_1_PAD)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 2") PORT_CODE(KEYCODE_2_PAD)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 0") PORT_CODE(KEYCODE_0_PAD)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Card")

	PORT_MODIFY("Y4")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Global")
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Rec") PORT_CODE(KEYCODE_R)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 3") PORT_CODE(KEYCODE_3_PAD)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 4") PORT_CODE(KEYCODE_4_PAD)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Compare") PORT_CODE(KEYCODE_C)

	PORT_MODIFY("Y5")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 6") PORT_CODE(KEYCODE_6_PAD)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 5") PORT_CODE(KEYCODE_5_PAD)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 7") PORT_CODE(KEYCODE_7_PAD)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 8") PORT_CODE(KEYCODE_8_PAD)
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_KEYPAD) PORT_NAME("Keypad 9") PORT_CODE(KEYCODE_9_PAD)
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Bank Hold") PORT_CODE(KEYCODE_ENTER_PAD)

	PORT_MODIFY("Y6")
	PORT_BIT(0x3f, IP_ACTIVE_LOW, IPT_UNUSED)
INPUT_PORTS_END

void korgm1_state::machine_start()
{
	m_scan_timer = timer_alloc(FUNC(korgm1_state::scan_tick), this);

	save_item(NAME(m_selected_sw));
	save_item(NAME(m_key_state));
	save_item(NAME(m_scan_fifo));
	save_item(NAME(m_scan_head));
	save_item(NAME(m_scan_tail));
	save_item(NAME(m_scan_control));
}

void korgm1_state::machine_reset()
{
}


void korgm1_state::palette_init(palette_device &palette)
{
	palette.set_pen_color(0, rgb_t( 69,  63,  66));
	palette.set_pen_color(1, rgb_t(131, 136, 139));
}

void korgm1_state::korgm1(machine_config &config)
{
	/* basic machine hardware */
	V50(config, m_maincpu, 32_MHz_XTAL / 2); // µPD70216
	m_maincpu->set_addrmap(AS_PROGRAM, &korgm1_state::korgm1_map);
	m_maincpu->set_addrmap(AS_IO, &korgm1_state::korgm1_io);
	m_maincpu->tout2_cb().set_inputline(m_maincpu, INPUT_LINE_IRQ2);

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0); // 2x µPD43256C-15L + battery

	cxd1095_device &pio(CXD1095(config, "pio")); // CXD1095Q
	pio.out_porta_cb().set(FUNC(korgm1_state::pio_pa_w));
	pio.in_portb_cb().set(FUNC(korgm1_state::panel_sw_r));
	pio.out_portc_cb().set(FUNC(korgm1_state::panel_leds_w));
	pio.in_portd_cb().set(m_lcdc, FUNC(hd44780_device::db_r));
	pio.out_portd_cb().set(m_lcdc, FUNC(hd44780_device::db_w));
	pio.in_porte_cb().set([this] () -> u8 { return m_pcmcard->exists() ? 0x08 : 0x00; }); // PE3: Ext. Card status
	pio.out_porte_cb().set(m_lcdc, FUNC(hd44780_device::rs_w)).bit(0);
	pio.out_porte_cb().append(m_lcdc, FUNC(hd44780_device::rw_w)).bit(1);
	pio.out_porte_cb().append(m_lcdc, FUNC(hd44780_device::e_w)).bit(2);

	M58990(config, m_adc, 32_MHz_XTAL / 32); // M58990P-1 (µPD65013G-402 divides V50 CLKOUT by 8)
	m_adc->in_callback<0>().set_ioport("AN0"); // pitch joystick
	m_adc->in_callback<1>().set_ioport("AN1"); // mg. int joystick
	m_adc->in_callback<2>().set_ioport("AN2"); // after touch
	m_adc->in_callback<3>().set_ioport("AN3"); // assignable pedal 1
	m_adc->in_callback<4>().set_ioport("AN4"); // assignable pedal 2
	m_adc->in_callback<5>().set_ioport("AN5"); // value slider
	m_adc->in_callback<6>().set_ioport("AN6"); // to internal battery
	m_adc->in_callback<7>().set_ioport("AN7"); // to memory card battery

	KORG_MEMCARD(config, m_card); // MCR-03
	GENERIC_CARTSLOT(config, m_pcmcard, generic_plain_slot, nullptr, "bin,m1");
	m_pcmcard->set_width(GENERIC_ROM16_WIDTH);
	m_pcmcard->set_device_load(FUNC(korgm1_state::pcm_card_load));

	/* video hardware */
	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_color(rgb_t::green());
	screen.set_refresh_hz(60);
	screen.set_vblank_time(ATTOSECONDS_IN_USEC(2500)); /* not accurate */
	screen.set_screen_update("lcdc", FUNC(hd44780_device::screen_update));
	screen.set_size(6*40, 8*2);
	screen.set_visarea_full();
	screen.set_palette("palette");

	config.set_default_layout(layout_korgm1);

	PALETTE(config, "palette", FUNC(korgm1_state::palette_init), 2);

	HD44780(config, m_lcdc, 270'000); // TODO: clock not measured, datasheet typical clock used
	m_lcdc->set_lcd_size(2, 40);
	m_lcdc->set_pixel_update_cb(FUNC(korgm1_state::lcd_pixel_update));

	/* sound hardware */
	SPEAKER(config, "speaker", 2).front();
	SPEAKER(config, "aux", 2).rear();

	KORG_TG(config, m_tg, 32_MHz_XTAL / 2);
	m_tg->set_kernel_tag("tgrom");
	m_tg->set_addrmap(0, &korgm1_state::tg_map);

	KORG_VDF(config, m_vdf[0], 32_MHz_XTAL);
	m_vdf[0]->set_table_tag("vdf1");
	m_vdf[0]->set_osel(0);

	KORG_VDF(config, m_vdf[1], 32_MHz_XTAL);
	m_vdf[1]->set_table_tag("vdf2");
	m_vdf[1]->set_osel(1);

	KORG_MDE(config, m_mde, 32_MHz_XTAL);
	for (unsigned i = 0; i < 4; i++)
		m_mde->add_route(i, m_mute, 1.0, i);

	KORG_MUTE(config, m_mute);
	m_mute->set_circuit(RES_K(470), CAP_U(0.047), -12.0, 5.0, 3.0);
	m_mute->set_coupling(RES_2_PARALLEL(RES_K(100), RES_K(10)), CAP_U(10), RES_2_PARALLEL(RES_K(100), RES_K(11)), CAP_U(10));
	m_mute->add_route(0, "speaker", 1.0, 0);
	m_mute->add_route(1, "speaker", 1.0, 1);
	m_mute->add_route(2, "aux", 1.0, 0);
	m_mute->add_route(3, "aux", 1.0, 1);

	for (unsigned i = 0; i < 16; i++)
	{
		m_tg->add_route(i, m_vdf[0], 1.0, i);
		m_vdf[0]->add_route(i, m_vdf[1], 1.0, i);
	}
	for (unsigned i = 0; i < 4; i++)
		m_vdf[1]->add_route(i, m_mde, 1.0, i);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(v50_device::rxd_w));
	MIDI_PORT(config, "mdout", midiout_slot, "midiout");
	m_maincpu->txd_handler_cb().set("mdout", FUNC(midi_port_device::write_txd));
}

void korgm1_state::korgm1r(machine_config &config)
{
	korgm1(config);
	config.set_default_layout(layout_korgm1r);
}


/***************************************************************************

  Game driver(s)

***************************************************************************/

ROM_START( korgm1 )
	ROM_REGION16_LE( 0x20000, "ipl", 0 )
	ROM_LOAD16_BYTE( "rev19-ic23-880219.bin", 0x00001, 0x10000, CRC(397bce2d) SHA1(8df016ae172904eb94bc782a054bd783878c6f75) )
	ROM_LOAD16_BYTE( "rev19-ic32-880319.bin", 0x00000, 0x10000, CRC(4e33fc09) SHA1(2b96e054a08bf1091310d9367e35fbcf52003a80) )

	ROM_REGION( 0x8000, "tgrom", 0 )
	ROM_LOAD( "ic30.bin", 0x0000, 0x8000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_IGNORE( 0x8000 )

	ROM_REGION( 0x4000, "vdf1", 0 )
	ROM_LOAD( "ic26.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_IGNORE( 0x4000 )

	ROM_REGION( 0x4000, "vdf2", 0 )
	ROM_LOAD( "ic20.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )

	ROM_REGION16_LE( 0x400000, "pcm", 0 )
	// Signed 16-bit PCM LE, 48000 Hz
	ROM_LOAD16_BYTE( "ic36.bin", 0x000000, 0x080000, CRC(5a3adc4c) SHA1(964fd245e46b4adf63b9b03b0490117b6df5e272) )
	ROM_LOAD16_BYTE( "ic40.bin", 0x000001, 0x080000, CRC(77ac122b) SHA1(aa5a99ac697d673cf758eae323cbaeca0bb6f243) )
	ROM_LOAD16_BYTE( "ic37.bin", 0x100000, 0x080000, CRC(fe15f7ca) SHA1(aa339c0972662d38773cdb533ceb0feb30b62eda) )
	ROM_LOAD16_BYTE( "ic41.bin", 0x100001, 0x080000, CRC(e0dce6ad) SHA1(6952b5b8c2a72c3a515444f1d1841dc27fadd62a) )
	ROM_LOAD16_BYTE( "ic38.bin", 0x200000, 0x080000, CRC(14554a91) SHA1(d2ecd6e7a8fdf6b52fc083628b92233a13db8198) )
	ROM_LOAD16_BYTE( "ic42.bin", 0x200001, 0x080000, CRC(bf404899) SHA1(9bda08cf5bddb733f203ed2f6622f18d9635d575) )
	ROM_LOAD16_BYTE( "ic39.bin", 0x300000, 0x080000, CRC(ef8324c4) SHA1(6cbbd8421f777f3d39644474daac2b15f9636810) )
	ROM_LOAD16_BYTE( "ic43.bin", 0x300001, 0x080000, CRC(77c39278) SHA1(bf87f16fa6af1a3076c19c12901b02cbefac3fce) )

	ROM_REGION16_LE( 0x400000, "multisound", ROMREGION_ERASE00 )

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "m1_rev19_factory.bin", 0x0000, 0x10000, CRC(c1f7ecd2) SHA1(bc9b02b34d8ad09adee66253f83477ab33cf47fe) )
ROM_END

ROM_START( korgm1ex )
	ROM_REGION16_LE( 0x20000, "ipl", 0 )
	ROM_LOAD16_BYTE( "v. 1.29 27c512 hi ic23.bin", 0x00001, 0x10000, CRC(ff96bae7) SHA1(8e84755e0b48e47b9fa46958ff33b4111602950b) )
	ROM_LOAD16_BYTE( "v. 1.29 27c512 lo ic32.bin", 0x00000, 0x10000, CRC(730cedf1) SHA1(ae1e5aee1e296714dc518dc0184c7b9b398df11d) )

	ROM_REGION( 0x8000, "tgrom", 0 )
	ROM_LOAD( "ic30.bin", 0x0000, 0x8000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_IGNORE( 0x8000 )

	ROM_REGION( 0x4000, "vdf1", 0 )
	ROM_LOAD( "ic26.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_IGNORE( 0x4000 )

	ROM_REGION( 0x4000, "vdf2", 0 )
	ROM_LOAD( "ic20.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )

	ROM_REGION16_LE( 0x400000, "pcm", 0 )
	// Signed 16-bit PCM LE, 48000 Hz
	ROM_LOAD16_BYTE( "ic36.bin", 0x000000, 0x080000, CRC(5a3adc4c) SHA1(964fd245e46b4adf63b9b03b0490117b6df5e272) )
	ROM_LOAD16_BYTE( "ic40.bin", 0x000001, 0x080000, CRC(77ac122b) SHA1(aa5a99ac697d673cf758eae323cbaeca0bb6f243) )
	ROM_LOAD16_BYTE( "ic37.bin", 0x100000, 0x080000, CRC(fe15f7ca) SHA1(aa339c0972662d38773cdb533ceb0feb30b62eda) )
	ROM_LOAD16_BYTE( "ic41.bin", 0x100001, 0x080000, CRC(e0dce6ad) SHA1(6952b5b8c2a72c3a515444f1d1841dc27fadd62a) )
	ROM_LOAD16_BYTE( "ic38.bin", 0x200000, 0x080000, CRC(14554a91) SHA1(d2ecd6e7a8fdf6b52fc083628b92233a13db8198) )
	ROM_LOAD16_BYTE( "ic42.bin", 0x200001, 0x080000, CRC(bf404899) SHA1(9bda08cf5bddb733f203ed2f6622f18d9635d575) )
	ROM_LOAD16_BYTE( "ic39.bin", 0x300000, 0x080000, CRC(ef8324c4) SHA1(6cbbd8421f777f3d39644474daac2b15f9636810) )
	ROM_LOAD16_BYTE( "ic43.bin", 0x300001, 0x080000, CRC(77c39278) SHA1(bf87f16fa6af1a3076c19c12901b02cbefac3fce) )

	ROM_REGION16_LE( 0x400000, "multisound", 0 )
	// rebuilt from decoded wave data, not dumped
	ROM_LOAD( "m1ex_bank4.bin", 0x000000, 0x200000, BAD_DUMP CRC(67afa555) SHA1(a40fe821d0eb3c6e486f5291d4e40fc706f8f53b) )
	ROM_LOAD( "m1ex_bank5.bin", 0x200000, 0x200000, BAD_DUMP CRC(b526e9e5) SHA1(28e354dda123317809fe7b1b2794c14fe2e6efde) )

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "m1ex_1.29_factory.bin", 0x0000, 0x10000, CRC(9e1cd723) SHA1(19071ca17d50052d74c91d2c8f1f072a22a8337c) )
ROM_END

ROM_START( korgm1r )
	ROM_REGION16_LE( 0x20000, "ipl", 0 )
	ROM_LOAD16_BYTE( "880506_ic23 high _27c512_ m1r.bin", 0x00001, 0x10000, CRC(c8b09803) SHA1(30579364d224e8422941acd15b8c7cfc5ffc0e8d) )
	ROM_LOAD16_BYTE( "880606_ic32 low _27c512_ m1r.bin",  0x00000, 0x10000, CRC(ad3d3c21) SHA1(6f0e4778edc48017dcd813c2688967e362c14328) )

	ROM_REGION( 0x8000, "tgrom", 0 )
	ROM_LOAD( "ic30.bin", 0x0000, 0x8000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_IGNORE( 0x8000 )

	ROM_REGION( 0x4000, "vdf1", 0 )
	ROM_LOAD( "ic26.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_IGNORE( 0x4000 )

	ROM_REGION( 0x4000, "vdf2", 0 )
	ROM_LOAD( "ic20.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )

	ROM_REGION16_LE( 0x400000, "pcm", 0 )
	// Signed 16-bit PCM LE, 48000 Hz
	ROM_LOAD16_BYTE( "ic36.bin", 0x000000, 0x080000, CRC(5a3adc4c) SHA1(964fd245e46b4adf63b9b03b0490117b6df5e272) )
	ROM_LOAD16_BYTE( "ic40.bin", 0x000001, 0x080000, CRC(77ac122b) SHA1(aa5a99ac697d673cf758eae323cbaeca0bb6f243) )
	ROM_LOAD16_BYTE( "ic37.bin", 0x100000, 0x080000, CRC(fe15f7ca) SHA1(aa339c0972662d38773cdb533ceb0feb30b62eda) )
	ROM_LOAD16_BYTE( "ic41.bin", 0x100001, 0x080000, CRC(e0dce6ad) SHA1(6952b5b8c2a72c3a515444f1d1841dc27fadd62a) )
	ROM_LOAD16_BYTE( "ic38.bin", 0x200000, 0x080000, CRC(14554a91) SHA1(d2ecd6e7a8fdf6b52fc083628b92233a13db8198) )
	ROM_LOAD16_BYTE( "ic42.bin", 0x200001, 0x080000, CRC(bf404899) SHA1(9bda08cf5bddb733f203ed2f6622f18d9635d575) )
	ROM_LOAD16_BYTE( "ic39.bin", 0x300000, 0x080000, CRC(ef8324c4) SHA1(6cbbd8421f777f3d39644474daac2b15f9636810) )
	ROM_LOAD16_BYTE( "ic43.bin", 0x300001, 0x080000, CRC(77c39278) SHA1(bf87f16fa6af1a3076c19c12901b02cbefac3fce) )

	ROM_REGION16_LE( 0x400000, "multisound", ROMREGION_ERASE00 )

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "m1r_1.06_factory.bin", 0x0000, 0x10000, CRC(9cf3e341) SHA1(4870cb9948e31e6ea21a1ab65d33fed6818a3371) )
ROM_END

ROM_START( korgm1rex )
	ROM_REGION16_LE( 0x20000, "ipl", 0 )
	ROM_LOAD16_BYTE( "880512 _ic23 high _27c512_ m1rex.bin", 0x00001, 0x10000, CRC(67059dc6) SHA1(91c387689323f6bf9a03ba18df76f29106f87e4a) )
	ROM_LOAD16_BYTE( "880612 _ic32 low _27c512_ m1rex.bin",  0x00000, 0x10000, CRC(056112b2) SHA1(4d7b552034b1a6f09d7ff30b74f4351ddecc2e24) )

	ROM_REGION( 0x8000, "tgrom", 0 )
	ROM_LOAD( "ic30.bin", 0x0000, 0x8000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_IGNORE( 0x8000 )

	ROM_REGION( 0x4000, "vdf1", 0 )
	ROM_LOAD( "ic26.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_IGNORE( 0x4000 )

	ROM_REGION( 0x4000, "vdf2", 0 )
	ROM_LOAD( "ic20.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )

	ROM_REGION16_LE( 0x400000, "pcm", 0 )
	// Signed 16-bit PCM LE, 48000 Hz
	ROM_LOAD16_BYTE( "ic36.bin", 0x000000, 0x080000, CRC(5a3adc4c) SHA1(964fd245e46b4adf63b9b03b0490117b6df5e272) )
	ROM_LOAD16_BYTE( "ic40.bin", 0x000001, 0x080000, CRC(77ac122b) SHA1(aa5a99ac697d673cf758eae323cbaeca0bb6f243) )
	ROM_LOAD16_BYTE( "ic37.bin", 0x100000, 0x080000, CRC(fe15f7ca) SHA1(aa339c0972662d38773cdb533ceb0feb30b62eda) )
	ROM_LOAD16_BYTE( "ic41.bin", 0x100001, 0x080000, CRC(e0dce6ad) SHA1(6952b5b8c2a72c3a515444f1d1841dc27fadd62a) )
	ROM_LOAD16_BYTE( "ic38.bin", 0x200000, 0x080000, CRC(14554a91) SHA1(d2ecd6e7a8fdf6b52fc083628b92233a13db8198) )
	ROM_LOAD16_BYTE( "ic42.bin", 0x200001, 0x080000, CRC(bf404899) SHA1(9bda08cf5bddb733f203ed2f6622f18d9635d575) )
	ROM_LOAD16_BYTE( "ic39.bin", 0x300000, 0x080000, CRC(ef8324c4) SHA1(6cbbd8421f777f3d39644474daac2b15f9636810) )
	ROM_LOAD16_BYTE( "ic43.bin", 0x300001, 0x080000, CRC(77c39278) SHA1(bf87f16fa6af1a3076c19c12901b02cbefac3fce) )

	ROM_REGION16_LE( 0x400000, "multisound", 0 )
	// rebuilt from decoded wave data, not dumped
	ROM_LOAD( "m1ex_bank4.bin", 0x000000, 0x200000, BAD_DUMP CRC(67afa555) SHA1(a40fe821d0eb3c6e486f5291d4e40fc706f8f53b) )
	ROM_LOAD( "m1ex_bank5.bin", 0x200000, 0x200000, BAD_DUMP CRC(b526e9e5) SHA1(28e354dda123317809fe7b1b2794c14fe2e6efde) )

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "m1rex_1.12_factory.bin", 0x0000, 0x10000, CRC(d7983ab0) SHA1(9d6ee59af11e8fcfe97d7c9d9df91f859b2f90e6) )
ROM_END

ROM_START( korgm1p1 )
	ROM_REGION16_LE( 0x20000, "ipl", 0 )
	ROM_LOAD16_BYTE( "plus-1_lsb.bin", 0x00000, 0x10000, CRC(13a2add2) SHA1(7993ace91a10f0f523113538bb7be6fa29ad52f8) )
	ROM_LOAD16_BYTE( "plus-1_msb.bin", 0x00001, 0x10000, CRC(ce6d8473) SHA1(eb45dde07d78ed086da01bb0431c1d8d2dc9a15e) )

	ROM_REGION( 0x8000, "tgrom", 0 )
	ROM_LOAD( "ic30.bin", 0x0000, 0x8000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_IGNORE( 0x8000 )

	ROM_REGION( 0x4000, "vdf1", 0 )
	ROM_LOAD( "ic26.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_IGNORE( 0x4000 )

	ROM_REGION( 0x4000, "vdf2", 0 )
	ROM_LOAD( "ic20.bin", 0x0000, 0x4000, CRC(8b23ba0f) SHA1(4759e8918961f080f2607d8213a789c7a81228d0) )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )
	ROM_CONTINUE( 0x0000, 0x4000 )

	ROM_REGION16_LE( 0x400000, "pcm", 0 )
	// Signed 16-bit PCM LE, 48000 Hz
	ROM_LOAD16_BYTE( "ic36.bin", 0x000000, 0x080000, CRC(5a3adc4c) SHA1(964fd245e46b4adf63b9b03b0490117b6df5e272) )
	ROM_LOAD16_BYTE( "ic40.bin", 0x000001, 0x080000, CRC(77ac122b) SHA1(aa5a99ac697d673cf758eae323cbaeca0bb6f243) )
	ROM_LOAD16_BYTE( "ic37.bin", 0x100000, 0x080000, CRC(fe15f7ca) SHA1(aa339c0972662d38773cdb533ceb0feb30b62eda) )
	ROM_LOAD16_BYTE( "ic41.bin", 0x100001, 0x080000, CRC(e0dce6ad) SHA1(6952b5b8c2a72c3a515444f1d1841dc27fadd62a) )
	ROM_LOAD16_BYTE( "ic38.bin", 0x200000, 0x080000, CRC(14554a91) SHA1(d2ecd6e7a8fdf6b52fc083628b92233a13db8198) )
	ROM_LOAD16_BYTE( "ic42.bin", 0x200001, 0x080000, CRC(bf404899) SHA1(9bda08cf5bddb733f203ed2f6622f18d9635d575) )
	ROM_LOAD16_BYTE( "ic39.bin", 0x300000, 0x080000, CRC(ef8324c4) SHA1(6cbbd8421f777f3d39644474daac2b15f9636810) )
	ROM_LOAD16_BYTE( "ic43.bin", 0x300001, 0x080000, CRC(77c39278) SHA1(bf87f16fa6af1a3076c19c12901b02cbefac3fce) )

	// TODO: move to SW list
	ROM_REGION( 0x8000, "beecard", 0 )
	ROM_LOAD( "plus-1_prog_card.bin", 0x0000, 0x8000, CRC(c31b3bce) SHA1(ef341868800bc98c9677f6f9227e8a2342504391) )

	ROM_REGION16_LE( 0x400000, "multisound", 0 )
	ROM_LOAD( "u201.bin", 0x000000, 0x100000, CRC(19fc1c37) SHA1(2badf71d0f104341436f4a35b1255b2c4d3e67bf) )
	ROM_LOAD( "u202.bin", 0x100000, 0x100000, CRC(bb272f7e) SHA1(4c73c97dc313313ec2142e5b73defd38d1fcbddf) )
	ROM_LOAD( "u203.bin", 0x200000, 0x100000, CRC(65eb825d) SHA1(8289b06759cf6e4eafe04c940f11312466352e14) )
	ROM_LOAD( "u204.bin", 0x300000, 0x100000, CRC(ff8d6307) SHA1(3021fe2ce88884e57b397bc5dfb4b29afc56eec4) )

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "m1plus1_factory.bin", 0x0000, 0x10000, CRC(66d08cb4) SHA1(3ac55c3525c7b7434b7bb3ac7996575190e5bdad) )
ROM_END

} // anonymous namespace


SYST(1988, korgm1,    0,      0, korgm1, korgm1,  korgm1_state, empty_init, "Korg",                 "M1 Music Workstation (Rev 19)",    0 )
SYST(1988, korgm1ex,  korgm1, 0, korgm1, korgm1,  korgm1_state, empty_init, "Korg",                 "M1 EX Music Workstation (v1.29)",  0 )
SYST(1988, korgm1r,   korgm1, 0, korgm1r,korgm1r, korgm1_state, empty_init, "Korg",                 "M1R Music Workstation (v1.06)",    MACHINE_NOT_WORKING )
SYST(1988, korgm1rex, korgm1, 0, korgm1r,korgm1r, korgm1_state, empty_init, "Korg",                 "M1R EX Music Workstation (v1.12)", MACHINE_NOT_WORKING )
SYST(1993, korgm1p1,  korgm1, 0, korgm1, korgm1,  korgm1_state, empty_init, "InVision Interactive", "M1 Plus+1 Music Workstation",      0 )
