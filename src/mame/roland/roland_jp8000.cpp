// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland JP-8000 synthesizer

    Main board:
    - IC1 HD6413002FP16 (H8/3002), 16 MHz, mode 4
    - IC2 28F400BV flash, 256K x 16; IC3/IC4 HM628128 SRAM, battery backed
    - IC6-IC9 TC170C140AF-003 ESP in series: three for the eight voices, one
      for the effects; 67.7376 MHz, SYNC 88.2 kHz
    - IC10 TC514260 on IC6 (eight data lines used), IC12 HM514800 on IC9
    - IC20 uPD63200 DAC on IC9, left on DA5, right on DA7
    - IC19 SSC1080 gate array: the keyboard scan
    - IC28/IC27 74HC374 and 74HC74: the 16 x 2 character LCD's port

    000000-07ffff  flash
    200000-23ffff  SRAM
    400000-40ffff  ESPs, 4000 each, on D15-D8
    600000-600003  keyboard gate array
    600004-600005  LCD instruction and data, write only

    Panel: sixteen scan steps on port A (two 74HC138, panel A's four rows and
    panel B and C's eight), switches read and LED columns latched on port B;
    forty-odd pots through six 74HC4051 on AN2-AN7, selected by port 6;
    the bender on AN0, the modulation lever, pedal and battery on AN1.

    Roland JP-8080 synthesizer module

    Main board:
    - IC7 HD6413002FP16, 16 MHz; IC62 LH28F800SUT flash, 512K x 16 (written
      only by the updater in its boot block); IC11/IC13 TC551001 SRAM, battery
    - IC17-IC21 TC170C140AF-003 ESP in a ring: the external input and voice
      modulator (or two more voices), three for eight voices, the effects;
      each with an HM514800 delay memory; 67.7376 MHz, SYNC 88.2 kHz
    - IC32 PCM3001 codec at 44.1 kHz on IC17 (AD0 left, AD2 right, DA5), its
      inputs gated to one channel a frame, its left output to AN0; IC36
      uPD63200 DAC on IC21, left on DA5, right on DA7
    - IC40-IC42 SmartMedia port (5 V, 2 or 4 MB); IC3/IC4 the LCD's port
    - REMOTE KBD IN on SCI1

    000000-0fffff  flash
    200000-23ffff  SRAM
    2c0001         read: the five ESPs' DINT0, the card's write protect
    2c0003         write: flash VPP and write protect
    400000-413fff  ESPs, 4000 each, on D15-D8
    414000         card control: ALE, CLE, direction, chip enable
    418000         card data
    41c004-41c005  LCD instruction and data, write only

    Panel: sixteen scan steps on port A, eight rows of switches and LEDs and
    eight more of LEDs, columns on port B; 41 sliders and knobs through six
    74HC4051 on AN2-AN7.

    The uPD63200 takes eighteen bits, right justified against the word clock;
    both machines clamp at 24 bits and multiply by 0.25 before the output
    words, so the eighteen bits are read as 21-4.

    TODO:
    - JP-8000: the gate array is stood in for: key events at one fixed velocity;
      the ribbon and the LCD contrast
    - JP-8080: the codec's slots and timing on IC17's lines; MIC SELECT; pot
      inputs of IC8 read off a small drawing
    - the flash's programming, for the updaters

****************************************************************************/

#include "emu.h"

#include "bus/midi/midi.h"
#include "cpu/h8/h83002.h"
#include "machine/nvram.h"
#include "machine/smartmed.h"
#include "sound/roland_esp.h"
#include "video/hd44780.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#include "roland_jp8000.lh"
#include "roland_jp8080.lh"

#define LOG_ESP   (1U << 1)
#define LOG_KEY   (1U << 2)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

class jp8000_chain_device : public device_t, public device_sound_interface
{
public:
	jp8000_chain_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	template <typename T> void add_esp(T &&tag) { m_esp[m_count++].set_tag(std::forward<T>(tag)); }
	void set_ring(bool ring) { m_ring = ring; }

	void update() { m_stream->update(); }
	s32 codec_r() { m_stream->update(); return std::clamp(m_esp[0]->da_r(5, 0) >> 4, -0x8000, 0x7fff); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	optional_device_array<roland_esp_device, 5> m_esp;
	sound_stream *m_stream = nullptr;
	u32 m_count = 0;
	bool m_ring = false;
	u8 m_phase = 0;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(JP8000_CHAIN, jp8000_chain_device, jp8000_chain_device, "jp8000_chain", "Roland JP-8000 ESP chain")

namespace {

jp8000_chain_device::jp8000_chain_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, JP8000_CHAIN, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_esp(*this, std::array<char const *, 5>{ finder_base::DUMMY_TAG, finder_base::DUMMY_TAG, finder_base::DUMMY_TAG, finder_base::DUMMY_TAG, finder_base::DUMMY_TAG })
{
}

void jp8000_chain_device::device_start()
{
	m_stream = stream_alloc(m_ring ? 2 : 0, 2, 88'200);
	save_item(NAME(m_phase));
}

void jp8000_chain_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
	{
		if (m_ring)
		{
			const s32 in = s32(std::clamp(stream.get(m_phase, sample) * 32768.0f, -32768.0f, 32767.0f)) << 8;
			m_esp[0]->ad_w(0, 0, m_phase ? 0 : in);
			m_esp[0]->ad_w(2, 0, m_phase ? in : 0);
			m_phase ^= 1;
		}
		for (u32 n = m_ring ? 0 : 1; n < m_count; n++)
			for (u32 word = 0; word < 0x60; word += 2)
				m_esp[n]->tr_w(word, m_esp[(n + m_count - 1) % m_count]->tr_r(0x80 + word));
		for (u32 n = 0; n < m_count; n++)
			m_esp[n]->run_frame();
		stream.put_int_clamp(0, sample, m_esp[m_count - 1]->da_r(5, 0) >> 4, 0x20000);
		stream.put_int_clamp(1, sample, m_esp[m_count - 1]->da_r(7, 0) >> 4, 0x20000);
	}
}

class roland_jp8000_state : public driver_device
{
public:
	roland_jp8000_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_esp(*this, "esp%u", 0U)
		, m_chain(*this, "chain")
		, m_lcd(*this, "lcd")
		, m_card(*this, "card")
		, m_switches(*this, "SW%u", 0U)
		, m_pots(*this, "VR%u", 0U)
		, m_controllers(*this, "AN1.%u", 0U)
		, m_bender(*this, "BEND")
		, m_pedal(*this, "PEDAL")
		, m_keys(*this, "KEY%u", 0U)
		, m_leds(*this, "led%u.%u", 0U, 0U)
	{
	}

	void jp8000(machine_config &config);
	void jp8080(machine_config &config);

	DECLARE_INPUT_CHANGED_MEMBER(key_changed);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	static constexpr u8 KEY_VELOCITY = 0xed;

	void jp8000_map(address_map &map) ATTR_COLD;
	void jp8080_map(address_map &map) ATTR_COLD;
	void common(machine_config &config, int chips, u32 frame) ATTR_COLD;
	void lcd(machine_config &config) ATTR_COLD;
	void lcd_palette(palette_device &palette) const;
	HD44780_PIXEL_UPDATE(lcd_pixel_update);

	u8 esp_r(offs_t offset);
	void esp_w(offs_t offset, u8 data);
	u8 key_r(offs_t offset);
	void key_w(offs_t offset, u8 data);
	void key_irq_update();
	TIMER_CALLBACK_MEMBER(key_irq_next);
	u8 portb_r();
	u8 port8_r();
	u8 sense_r();
	void flash_control_w(u8 data);
	u8 card_r();
	void card_w(u8 data);
	void card_control_w(u8 data);
	TIMER_CALLBACK_MEMBER(card_poll);
	void porta_w(u8 data);
	void portb_w(u8 data);
	int scan_row() const;
	template <int Channel> u16 adc_r();

	required_device<h83002_device> m_maincpu;
	optional_device_array<roland_esp_device, 5> m_esp;
	required_device<jp8000_chain_device> m_chain;
	optional_device<hd44780_device> m_lcd;
	optional_device<smartmedia_image_device> m_card;
	optional_ioport_array<16> m_switches;
	optional_ioport_array<48> m_pots;
	optional_ioport_array<4> m_controllers;
	optional_ioport m_bender;
	optional_ioport m_pedal;
	optional_ioport_array<2> m_keys;
	output_finder<16, 8> m_leds;

	emu_timer *m_key_timer = nullptr;
	u8 m_porta = 0;
	u8 m_portb = 0;
	u8 m_mux = 0;
	u8 m_led_latch = 0;
	u8 m_flash_control = 0;
	u8 m_card_control = 0;
	u8 m_dint0 = 0;
	emu_timer *m_card_timer = nullptr;
	u8 m_key_reg[4] = { };
	u8 m_key_queue[64] = { };
	u8 m_key_head = 0;
	u8 m_key_count = 0;
	u64 m_key_state = 0;
};

void roland_jp8000_state::machine_start()
{
	m_key_timer = timer_alloc(FUNC(roland_jp8000_state::key_irq_next), this);
	if (m_card)
	{
		m_card_timer = timer_alloc(FUNC(roland_jp8000_state::card_poll), this);
		m_card_timer->adjust(attotime::zero, 0, attotime::from_msec(1));
	}
	save_item(NAME(m_porta));
	save_item(NAME(m_portb));
	save_item(NAME(m_mux));
	save_item(NAME(m_led_latch));
	save_item(NAME(m_flash_control));
	save_item(NAME(m_card_control));
	save_item(NAME(m_dint0));
	save_item(NAME(m_key_reg));
	save_item(NAME(m_key_queue));
	save_item(NAME(m_key_head));
	save_item(NAME(m_key_count));
	save_item(NAME(m_key_state));
}

void roland_jp8000_state::machine_reset()
{
	m_key_head = m_key_count = 0;
	m_key_state = 0;
	m_maincpu->set_input_line(0, CLEAR_LINE);
}

u8 roland_jp8000_state::esp_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		m_chain->update();
	return m_esp[offset >> 14]->host_r(offset);
}

void roland_jp8000_state::esp_w(offs_t offset, u8 data)
{
	m_chain->update();
	LOGMASKED(LOG_ESP, "esp %u %04x = %02x\n", offset >> 14, offset & 0x3fff, data);
	m_esp[offset >> 14]->host_w(offset, data);
}

u8 roland_jp8000_state::key_r(offs_t offset)
{
	if (!m_key_count)
		return 0;
	const u8 event = m_key_queue[m_key_head];
	if (offset == 0)
		return event;
	if (offset == 1 && !machine().side_effects_disabled())
	{
		m_key_head = (m_key_head + 1) % std::size(m_key_queue);
		m_key_count--;
		m_maincpu->set_input_line(0, CLEAR_LINE);
		if (m_key_count)
			m_key_timer->adjust(attotime::from_usec(200));
		return KEY_VELOCITY;
	}
	return offset == 1 ? KEY_VELOCITY : 0;
}

void roland_jp8000_state::key_w(offs_t offset, u8 data)
{
	LOGMASKED(LOG_KEY, "%s: key %u = %02x\n", machine().describe_context(), offset, data);
	m_key_reg[offset] = data;
	if (offset == 0)
		key_irq_update();
}

void roland_jp8000_state::key_irq_update()
{
	m_maincpu->set_input_line(0, (m_key_count && BIT(m_key_reg[0], 2)) ? ASSERT_LINE : CLEAR_LINE);
}

TIMER_CALLBACK_MEMBER(roland_jp8000_state::key_irq_next)
{
	key_irq_update();
}

INPUT_CHANGED_MEMBER(roland_jp8000_state::key_changed)
{
	const u64 state = m_keys[0]->read() | (u64(m_keys[1]->read()) << 32);
	for (unsigned key = 0; key < 49; key++)
	{
		if (BIT(state ^ m_key_state, key) && m_key_count < std::size(m_key_queue))
		{
			m_key_queue[(m_key_head + m_key_count) % std::size(m_key_queue)] = key | (BIT(state, key) ? 0x80 : 0);
			m_key_count++;
		}
	}
	m_key_state = state;
	if (!m_key_timer->enabled())
		key_irq_update();
}

int roland_jp8000_state::scan_row() const
{
	if (m_card)
		return BIT(m_porta, 3) ? (m_porta & 7) : BIT(m_porta, 4) ? 8 + (m_porta & 7) : -1;
	if (BIT(m_porta, 3))
		return m_porta & 3;
	if (BIT(m_porta, 4))
		return 4 + (m_porta & 7);
	return -1;
}

u8 roland_jp8000_state::portb_r()
{
	const int row = scan_row();
	return row < 0 ? 0xff : ~m_switches[row].read_safe(0);
}

void roland_jp8000_state::portb_w(u8 data)
{
	m_portb = data;
}

void roland_jp8000_state::porta_w(u8 data)
{
	if (BIT(data, 5) && !BIT(m_porta, 5))
		m_led_latch = m_portb;
	m_porta = data;
	const int row = scan_row();
	if (row >= 0)
		for (unsigned bit = 0; bit < 8; bit++)
			m_leds[row][bit] = BIT(m_led_latch, bit);
}

u8 roland_jp8000_state::port8_r()
{
	return 0xfc | (m_card->is_busy() ? 0 : 1) | (m_card->is_present() ? 2 : 0);
}

u8 roland_jp8000_state::sense_r()
{
	if (!machine().side_effects_disabled())
		m_chain->update();
	return 0xc0 | (m_card->is_present() && !m_card->is_protected() ? 0x20 : 0) | m_dint0;
}

void roland_jp8000_state::flash_control_w(u8 data)
{
	m_flash_control = data & 3;
}

u8 roland_jp8000_state::card_r()
{
	return (BIT(m_card_control, 4) && m_card->is_present()) ? m_card->data_r() : 0;
}

void roland_jp8000_state::card_w(u8 data)
{
	if (!BIT(m_card_control, 4) || !m_card->is_present())
		return;
	if (BIT(m_card_control, 2))
		m_card->command_w(data);
	else if (BIT(m_card_control, 1))
		m_card->address_w(data);
	else
		m_card->data_w(data);
}

void roland_jp8000_state::card_control_w(u8 data)
{
	m_card_control = m_card->is_present() ? data & 0x1e : 0;
}

TIMER_CALLBACK_MEMBER(roland_jp8000_state::card_poll)
{
	const bool present = m_card->is_present();
	if (!present)
		m_card_control = 0;
	m_maincpu->set_input_line(0, (present && m_card->is_busy()) ? ASSERT_LINE : CLEAR_LINE);
	m_maincpu->set_input_line(1, present ? CLEAR_LINE : ASSERT_LINE);
}

template <int Channel> u16 roland_jp8000_state::adc_r()
{
	if (m_card)
	{
		if (Channel == 0)
			return 512 + (m_chain->codec_r() >> 6);
		if (Channel == 1)
			return m_controllers[3].read_safe(0) * 1023 / 100;
		static constexpr u8 INPUTS[6][8] = {
				{ 0, 1, 2, 3, 4, 5, 6, 7 }, { 0, 1, 2, 3, 4, 5, 7, 7 }, { 0, 1, 2, 3, 4, 5, 6, 7 },
				{ 2, 2, 2, 4, 4, 7, 7, 7 }, { 0, 1, 2, 3, 4, 5, 6, 7 }, { 0, 1, 2, 3, 4, 5, 7, 7 } };
		const unsigned channel = std::max(Channel, 2) - 2;
		return m_pots[channel * 8 + INPUTS[channel][m_mux & 7]].read_safe(0) * 1023 / 100;
	}
	if (Channel == 0)
		return m_bender.read_safe(50) * 1023 / 100;
	if (Channel == 1)
		return m_controllers[m_mux & 3].read_safe(0) * 1023 / 100;
	unsigned pot = (Channel - 2) * 8 + (m_mux & 7);
	if (pot >= 24 && pot < 29)
		pot = 24;
	return m_pots[pot].read_safe(0) * 1023 / 100;
}

void roland_jp8000_state::jp8000_map(address_map &map)
{
	map(0x000000, 0x07ffff).rom().region("program", 0);
	map(0x200000, 0x23ffff).ram().share("nvram");
	map(0x400000, 0x40ffff).rw(FUNC(roland_jp8000_state::esp_r), FUNC(roland_jp8000_state::esp_w));
	map(0x600000, 0x600003).rw(FUNC(roland_jp8000_state::key_r), FUNC(roland_jp8000_state::key_w));
	map(0x600004, 0x600004).w(m_lcd, FUNC(hd44780_device::control_w));
	map(0x600005, 0x600005).w(m_lcd, FUNC(hd44780_device::data_w));
}

void roland_jp8000_state::jp8080_map(address_map &map)
{
	map(0x000000, 0x0fffff).rom().region("program", 0);
	map(0x200000, 0x23ffff).mirror(0x040000).ram().share("nvram");
	map(0x2c0001, 0x2c0001).mirror(0x03fffc).r(FUNC(roland_jp8000_state::sense_r));
	map(0x2c0003, 0x2c0003).mirror(0x03fffc).w(FUNC(roland_jp8000_state::flash_control_w));
	map(0x400000, 0x413fff).rw(FUNC(roland_jp8000_state::esp_r), FUNC(roland_jp8000_state::esp_w));
	map(0x414000, 0x414000).mirror(0x003fff).w(FUNC(roland_jp8000_state::card_control_w));
	map(0x418000, 0x418000).mirror(0x003fff).rw(FUNC(roland_jp8000_state::card_r), FUNC(roland_jp8000_state::card_w));
	map(0x41c004, 0x41c004).mirror(0x003ffa).w(m_lcd, FUNC(hd44780_device::control_w));
	map(0x41c005, 0x41c005).mirror(0x003ffa).w(m_lcd, FUNC(hd44780_device::data_w));
}

void roland_jp8000_state::lcd_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0xe8, 0x60, 0x10));
	palette.set_pen_color(1, rgb_t(0x20, 0x08, 0x00));
}

HD44780_PIXEL_UPDATE(roland_jp8000_state::lcd_pixel_update)
{
	if (x < 5 && y < 8 && line < 2 && pos < 16)
		bitmap.pix(line * 9 + y, pos * 6 + x) = state;
}

static INPUT_PORTS_START(jp8000)
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Osc 2 Sync")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Osc 2 Waveform")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pan / LFO 1 Depth")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Performance")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("3")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("6")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Write")

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Value Up")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("2")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("5")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("8")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Filter -12dB/-24dB")

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Value Down")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("4")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("7")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Filter Type")

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Upper")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Key Mode")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Motion Control Rec")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Hold")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Range")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio On/Off")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Mode")

	PORT_START("SW5")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Lower")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Motion Control 2")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Motion Control 1")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Osc 1 Waveform")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("LFO 1 Destination")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ring Modulation")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("LFO 1 Waveform")

	PORT_START("SW6")
	PORT_BIT(0xff, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW7")
	PORT_BIT(0xff, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW8")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Portamento")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Octave Up")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ribbon Assign")

	PORT_START("SW9")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mono")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Octave Down")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Velocity Assign")

	PORT_START("SW10")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bend Range")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ribbon Relative")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Velocity On/Off")

	PORT_START("SW11")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ribbon Hold")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Depth Select")

	PORT_START("BEND")
	PORT_ADJUSTER(50, "Pitch Bend")

	PORT_START("PEDAL")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("Hold Pedal")

	PORT_START("AN1.0")
	PORT_ADJUSTER(0, "Modulation Lever")

	PORT_START("AN1.1")
	PORT_ADJUSTER(100, "Expression Pedal")

	PORT_START("AN1.3")
	PORT_ADJUSTER(60, "Battery Voltage")

	PORT_START("VR0")
	PORT_ADJUSTER(50, "Osc 2 Range")

	PORT_START("VR1")
	PORT_ADJUSTER(50, "Osc 2 PWM Depth")

	PORT_START("VR2")
	PORT_ADJUSTER(50, "Filter Resonance")

	PORT_START("VR3")
	PORT_ADJUSTER(50, "Osc 2 Pulse Width")

	PORT_START("VR4")
	PORT_ADJUSTER(50, "Bass")

	PORT_START("VR5")
	PORT_ADJUSTER(50, "Filter Cutoff")

	PORT_START("VR6")
	PORT_ADJUSTER(50, "Treble")

	PORT_START("VR7")
	PORT_ADJUSTER(50, "Filter Envelope Attack")

	PORT_START("VR8")
	PORT_ADJUSTER(50, "Chorus Level")

	PORT_START("VR9")
	PORT_ADJUSTER(50, "Filter Envelope Sustain")

	PORT_START("VR10")
	PORT_ADJUSTER(50, "Filter Envelope Release")

	PORT_START("VR11")
	PORT_ADJUSTER(50, "Filter Envelope Decay")

	PORT_START("VR12")
	PORT_ADJUSTER(50, "Delay Time")

	PORT_START("VR13")
	PORT_ADJUSTER(50, "Amp Envelope Attack")

	PORT_START("VR14")
	PORT_ADJUSTER(50, "Delay Feedback")

	PORT_START("VR15")
	PORT_ADJUSTER(50, "Delay Level")

	PORT_START("VR16")
	PORT_ADJUSTER(50, "Filter Envelope Depth")

	PORT_START("VR17")
	PORT_ADJUSTER(50, "Filter LFO 1 Depth")

	PORT_START("VR18")
	PORT_ADJUSTER(50, "Filter Key Follow")

	PORT_START("VR19")
	PORT_ADJUSTER(50, "Amp Level")

	PORT_START("VR20")
	PORT_ADJUSTER(50, "Amp Envelope Decay")

	PORT_START("VR21")
	PORT_ADJUSTER(50, "Amp LFO 1 Depth")

	PORT_START("VR22")
	PORT_ADJUSTER(50, "Amp Envelope Sustain")

	PORT_START("VR23")
	PORT_ADJUSTER(50, "Amp Envelope Release")

	PORT_START("VR24")
	PORT_ADJUSTER(50, "Osc 1 Control 2")

	PORT_START("VR29")
	PORT_ADJUSTER(50, "Osc 1 Control 1")

	PORT_START("VR31")
	PORT_ADJUSTER(50, "Osc 2 Fine Tune")

	PORT_START("VR32")
	PORT_ADJUSTER(50, "Tempo")

	PORT_START("VR33")
	PORT_ADJUSTER(50, "Portamento Time")

	PORT_START("VR34")
	PORT_ADJUSTER(50, "LFO 2 Depth")

	PORT_START("VR35")
	PORT_ADJUSTER(50, "LFO 2 Rate")

	PORT_START("VR36")
	PORT_ADJUSTER(0, "Ribbon 1")

	PORT_START("VR37")
	PORT_ADJUSTER(0, "Ribbon 2")

	PORT_START("VR40")
	PORT_ADJUSTER(50, "LFO 1 Rate")

	PORT_START("VR41")
	PORT_ADJUSTER(50, "LFO 1 Fade")

	PORT_START("VR42")
	PORT_ADJUSTER(50, "Osc Balance")

	PORT_START("VR43")
	PORT_ADJUSTER(50, "Cross Modulation Depth")

	PORT_START("VR44")
	PORT_ADJUSTER(50, "Osc LFO 1 Depth")

	PORT_START("VR45")
	PORT_ADJUSTER(50, "Pitch Envelope Depth")

	PORT_START("VR46")
	PORT_ADJUSTER(50, "Pitch Envelope Attack")

	PORT_START("VR47")
	PORT_ADJUSTER(50, "Pitch Envelope Decay")

	PORT_START("KEY0")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B2") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00020000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00040000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00080000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00100000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00200000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00400000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00800000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B3") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x01000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x02000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x04000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x08000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x10000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x20000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x40000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x80000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)

	PORT_START("KEY1")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B4") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B5") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C6") PORT_CHANGED_MEMBER(DEVICE_SELF, FUNC(roland_jp8000_state::key_changed), 0)
INPUT_PORTS_END

static INPUT_PORTS_START(jp8080)
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Voice Modulator On")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Voice Modulator Send")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Front/Rear")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ext")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Osc 2 Waveform")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Filter -12dB/-24dB")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Filter Type")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Amp Pan")

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("LFO 1 Waveform")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Osc 1 Waveform")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ring Modulation")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Osc 2 Sync")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("LFO 2 Select")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Portamento")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Octave Down")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Octave Up")

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mono")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Legato")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Unison")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Aftertouch")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Velocity")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Velocity Assign")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Preview")

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Performance/Patch")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Group Down")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Group Up")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Lower")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Upper")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Key Mode")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("LFO 1 & Envelope Destination")

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 1")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 2")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 3")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 4")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 5")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 6")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 7")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank 8")

	PORT_START("SW5")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 1")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 2")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 3")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 4")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 5")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 6")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 7")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Number 8")

	PORT_START("SW6")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Inc")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Edit")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Write")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")

	PORT_START("SW7")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio On")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Hold")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Mode")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Motion Control 1")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Motion Control 2")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Rec")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Range")

	PORT_START("AN1.3")
	PORT_ADJUSTER(60, "Battery Voltage")

	PORT_START("VR0")
	PORT_ADJUSTER(50, "Treble")

	PORT_START("VR1")
	PORT_ADJUSTER(50, "Bass")

	PORT_START("VR2")
	PORT_ADJUSTER(50, "Delay Time")

	PORT_START("VR3")
	PORT_ADJUSTER(50, "Multi-FX Level")

	PORT_START("VR4")
	PORT_ADJUSTER(50, "Delay Level")

	PORT_START("VR5")
	PORT_ADJUSTER(50, "Delay Feedback")

	PORT_START("VR6")
	PORT_ADJUSTER(50, "Voice Modulator Control 2")

	PORT_START("VR7")
	PORT_ADJUSTER(50, "Voice Modulator Control 1")

	PORT_START("VR8")
	PORT_ADJUSTER(50, "LFO 1 Fade")

	PORT_START("VR9")
	PORT_ADJUSTER(50, "LFO 1 Rate")

	PORT_START("VR10")
	PORT_ADJUSTER(50, "Osc 1 Control 2")

	PORT_START("VR11")
	PORT_ADJUSTER(50, "Osc 1 Control 1")

	PORT_START("VR12")
	PORT_ADJUSTER(50, "LFO 2 Depth")

	PORT_START("VR13")
	PORT_ADJUSTER(50, "LFO 2 Rate")

	PORT_START("VR15")
	PORT_ADJUSTER(50, "Portamento Time")

	PORT_START("VR16")
	PORT_ADJUSTER(50, "Osc 2 Fine/Wide")

	PORT_START("VR17")
	PORT_ADJUSTER(50, "Osc 2 Range")

	PORT_START("VR18")
	PORT_ADJUSTER(50, "Osc 2 Control 2")

	PORT_START("VR19")
	PORT_ADJUSTER(50, "Osc 2 Control 1")

	PORT_START("VR20")
	PORT_ADJUSTER(50, "Filter Resonance")

	PORT_START("VR21")
	PORT_ADJUSTER(50, "Filter Cutoff")

	PORT_START("VR22")
	PORT_ADJUSTER(50, "Filter LFO 1 Depth")

	PORT_START("VR23")
	PORT_ADJUSTER(50, "Filter Key Follow")

	PORT_START("VR26")
	PORT_ADJUSTER(50, "Osc Balance")

	PORT_START("VR28")
	PORT_ADJUSTER(50, "Cross Modulation Depth")

	PORT_START("VR31")
	PORT_ADJUSTER(50, "Osc LFO 1 Depth")

	PORT_START("VR32")
	PORT_ADJUSTER(50, "Pitch Envelope Attack")

	PORT_START("VR33")
	PORT_ADJUSTER(50, "Pitch Envelope Depth")

	PORT_START("VR34")
	PORT_ADJUSTER(50, "Filter Envelope Depth")

	PORT_START("VR35")
	PORT_ADJUSTER(50, "Pitch Envelope Decay")

	PORT_START("VR36")
	PORT_ADJUSTER(50, "Filter Envelope Decay")

	PORT_START("VR37")
	PORT_ADJUSTER(50, "Filter Envelope Attack")

	PORT_START("VR38")
	PORT_ADJUSTER(50, "Filter Envelope Release")

	PORT_START("VR39")
	PORT_ADJUSTER(50, "Filter Envelope Sustain")

	PORT_START("VR40")
	PORT_ADJUSTER(50, "Amp Level")

	PORT_START("VR41")
	PORT_ADJUSTER(50, "Amp LFO 1 Depth")

	PORT_START("VR42")
	PORT_ADJUSTER(50, "Amp Envelope Decay")

	PORT_START("VR43")
	PORT_ADJUSTER(50, "Amp Envelope Attack")

	PORT_START("VR44")
	PORT_ADJUSTER(50, "Amp Envelope Release")

	PORT_START("VR45")
	PORT_ADJUSTER(50, "Amp Envelope Sustain")

	PORT_START("VR47")
	PORT_ADJUSTER(50, "Tempo")
INPUT_PORTS_END

void roland_jp8000_state::common(machine_config &config, int chips, u32 frame)
{
	H83002(config, m_maincpu, 16_MHz_XTAL);

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	SPEAKER(config, "speaker", 2).front();

	JP8000_CHAIN(config, m_chain, 0);
	for (int n = 0; n < chips; n++)
	{
		ROLAND_ESP(config, m_esp[n], 67.7376_MHz_XTAL);
		m_esp[n]->set_frame_clocks(frame);
		m_esp[n]->set_external_sync(true);
		m_chain->add_esp(m_esp[n]);
	}
	m_chain->add_route(0, "speaker", 1.0, 0);
	m_chain->add_route(1, "speaker", 1.0, 1);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(h83002_device::sci_rx_w<0>));

	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->write_sci_tx<0>().set(mdout, FUNC(midi_port_device::write_txd));
}

void roland_jp8000_state::jp8000(machine_config &config)
{
	common(config, 4, 384);
	m_esp[0]->set_eram_size(0x20000);
	m_esp[1]->set_eram_size(0);
	m_esp[2]->set_eram_size(0);
	m_esp[3]->set_eram_size(0x40000);

	m_maincpu->set_addrmap(AS_PROGRAM, &roland_jp8000_state::jp8000_map);
	m_maincpu->write_port6().set([this] (u8 data) { m_mux = data & 7; });
	m_maincpu->read_port9().set([this] () { return 0xf7 | (m_pedal.read_safe(1) << 3); });
	m_maincpu->write_porta().set(FUNC(roland_jp8000_state::porta_w));
	m_maincpu->read_portb().set(FUNC(roland_jp8000_state::portb_r));
	m_maincpu->write_portb().set(FUNC(roland_jp8000_state::portb_w));
	m_maincpu->read_adc<0>().set(FUNC(roland_jp8000_state::adc_r<0>));
	m_maincpu->read_adc<1>().set(FUNC(roland_jp8000_state::adc_r<1>));
	m_maincpu->read_adc<2>().set(FUNC(roland_jp8000_state::adc_r<2>));
	m_maincpu->read_adc<3>().set(FUNC(roland_jp8000_state::adc_r<3>));
	m_maincpu->read_adc<4>().set(FUNC(roland_jp8000_state::adc_r<4>));
	m_maincpu->read_adc<5>().set(FUNC(roland_jp8000_state::adc_r<5>));
	m_maincpu->read_adc<6>().set(FUNC(roland_jp8000_state::adc_r<6>));
	m_maincpu->read_adc<7>().set(FUNC(roland_jp8000_state::adc_r<7>));

	lcd(config);
	config.set_default_layout(layout_roland_jp8000);
}

void roland_jp8000_state::lcd(machine_config &config)
{
	screen_device &screen(SCREEN(config, "screen"));
	screen.set_lcd();
	screen.set_refresh_hz(60);
	screen.set_screen_update(m_lcd, FUNC(hd44780_device::screen_update));
	screen.set_size(6 * 16, 9 * 2);
	screen.set_visarea_full();
	screen.set_palette("palette");

	PALETTE(config, "palette", FUNC(roland_jp8000_state::lcd_palette), 2);

	HD44780(config, m_lcd, 270'000);
	m_lcd->set_lcd_size(2, 16);
	m_lcd->set_pixel_update_cb(FUNC(roland_jp8000_state::lcd_pixel_update));
}

void roland_jp8000_state::jp8080(machine_config &config)
{
	common(config, 5, 768);
	for (int n = 0; n < 5; n++)
	{
		m_esp[n]->set_eram_size(0x40000);
		m_esp[n]->set_rotation_clock(740);
	}
	m_chain->set_ring(true);

	m_maincpu->set_addrmap(AS_PROGRAM, &roland_jp8000_state::jp8080_map);
	m_maincpu->read_port8().set(FUNC(roland_jp8000_state::port8_r));
	m_maincpu->read_adc<0>().set(FUNC(roland_jp8000_state::adc_r<0>));
	m_maincpu->read_adc<1>().set(FUNC(roland_jp8000_state::adc_r<1>));
	m_maincpu->read_adc<2>().set(FUNC(roland_jp8000_state::adc_r<2>));
	m_maincpu->read_adc<3>().set(FUNC(roland_jp8000_state::adc_r<3>));
	m_maincpu->read_adc<4>().set(FUNC(roland_jp8000_state::adc_r<4>));
	m_maincpu->read_adc<5>().set(FUNC(roland_jp8000_state::adc_r<5>));
	m_maincpu->read_adc<6>().set(FUNC(roland_jp8000_state::adc_r<6>));
	m_maincpu->read_adc<7>().set(FUNC(roland_jp8000_state::adc_r<7>));
	m_maincpu->read_port9().set_constant(0xff);
	m_maincpu->read_porta().set([this] () { return m_porta; });
	m_maincpu->write_port6().set([this] (u8 data) { m_mux = data & 7; });
	m_maincpu->write_porta().set(FUNC(roland_jp8000_state::porta_w));
	m_maincpu->read_portb().set(FUNC(roland_jp8000_state::portb_r));
	m_maincpu->write_portb().set(FUNC(roland_jp8000_state::portb_w));
	for (int n = 0; n < 5; n++)
		m_esp[n]->dint0_callback().set([this, n] (int state) { m_dint0 = (m_dint0 & ~(1 << n)) | (state << n); });
	m_esp[0]->dint1_callback().set_inputline(m_maincpu, 4).invert();

	lcd(config);
	config.set_default_layout(layout_roland_jp8080);

	SMARTMEDIA(config, m_card);

	midi_port_device &remote(MIDI_PORT(config, "remote", midiin_slot, nullptr));
	remote.rxd_handler().set(m_maincpu, FUNC(h83002_device::sci_rx_w<1>));

	auto &input(MICROPHONE(config, "input", 2));
	input.front();
	input.add_route(0, m_chain, 1.0, 0);
	input.add_route(1, m_chain, 1.0, 1);
}

ROM_START(jp8000)
	ROM_REGION16_BE(0x80000, "program", 0)
	ROM_LOAD("jp-8000_1_0_5.ic2", 0x00000, 0x80000, CRC(a30ec332) SHA1(492c98abdeef078afd0f6a5e00fd5d4a858a8242))
ROM_END

ROM_START(jp8080)
	ROM_REGION16_BE(0x100000, "program", 0)
	ROM_LOAD("jp-8080_1_0_4.ic62", 0x000000, 0x100000, CRC(3b185dc2) SHA1(9d09170bfcc0ea3390599b7061181637519c020d))
ROM_END

} // anonymous namespace


SYST(1996, jp8000, 0, 0, jp8000, jp8000, roland_jp8000_state, empty_init, "Roland", "JP-8000", MACHINE_IMPERFECT_CONTROLS)
SYST(1998, jp8080, 0, 0, jp8080, jp8080, roland_jp8000_state, empty_init, "Roland", "JP-8080", 0)
