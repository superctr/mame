// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland V-Synth synthesizer

    Main board:
    - IC6 HD6417297BP267 (SH7750R), 22.1667 MHz x 12, little-endian
    - IC3/IC7 K4S561632 SDRAM, 64 MB
    - IC21 LH28F320BFE flash, 2M x 16: boot block, booter, updater, program
    - IC509 K9F5608U0B NAND flash, 32 MB: the internal disk
    - IC11 HN58X2432 EEPROM, 32 Kbit
    - IC501 M66273FP LCD controller, 320 x 240 with a touch panel
    - IC502 M66291GP USB function controller
    - IC20 TC200E06 "PPC": the audio bridge between the CPU and the ESP4
    - IC22 TC223C080AF-101 ESP4, 67.7376 MHz; IC24 LC32V4265 DRAM, 256K x 16
    - CN506 PC card slot

    Sub board:
    - IC2 HD6433061G45 (H8/3061, mask ROM, not dumped): panel, analog
      controllers and the keyboard, on the main CPU's SCIF
    - IC5 SSC1080 keyboard scan gate array

    00000000-003fffff  flash (area 0, 16 bits)
    02000000-02007fff  LCD controller; VRAM bytes swapped in each 16-bit word
    04000000-0400007f  USB controller (area 1, 16 bits), IRL0
    08000000-0800ffff  PPC: output FIFO, DMA channel 1
    08010000-0801ffff  PPC: input FIFO, DMA channel 0
    08020000-08020007  PPC: control; 08030008-0803000f reads it back
    0c000000-0fffffff  SDRAM (area 3)
    10000000-10003fff  ESP4 host port (area 4, 8 bits)
    11000000           output latch
    12000000           NAND data
    13000000           NAND control latch: ALE, chip enable, CLE, write enable
    14000000-1bffffff  PC card (areas 5 and 6), IRL2

    Port A: PC card detect (8, 12), NAND ready (14); port B: EEPROM SCL, SDA.
    SCI: MIDI.  SCIF: the sub CPU, 4-byte messages.  DMA channel 2: the LCD.

    Audio, a frame of eight 32-bit slots each way at 44.1 kHz (ESP4 SYNC):
    - DMA channel 1: CPU slots 0-7 to ESP4 chain words 20-2e
    - ESP4 chain words 90-9e to DMA channel 0
    - ESP4 a0/a2, a4/a6, a8/aa: the PPC's DA lines 0-2; a0/a2 is the speaker
    - main out AC-coupled on the panel board: C29/C36 100 uF into VR4 10 kB,
      R41/R50 5.6k wiper to ground (full volume)

    Sub CPU stand-in, 4-byte messages on the SCIF:
    - from the CPU: F0 reports on/off, FC line speed, A0/A1 version,
      A2 switch rows, 97 LEDs (off, on, blinking)
    - to the CPU: B0-B2 replies, 90/91 switches, 92/93 keys, 94 analog
      inputs, 95 the VALUE dial, CB/CC/CD touch panel and Time Trip pad

    TODO:
    - the sub CPU: its version bytes, the beeper (96), the test mode's
      requests (A3-A8); the bender's, D Beam's and pedals' resting values
    - the PPC's A/D lines (ESP4 words 10-16); which converter each DA line
      feeds
    - the touch panel, USB, PC card

****************************************************************************/

#include "emu.h"

#include "tc200e06.h"

#include "bus/midi/midi.h"
#include "cpu/sh/sh4.h"
#include "machine/i2cmem.h"
#include "machine/intelfsh.h"
#include "machine/nandflash.h"
#include "sound/flt_rc.h"
#include "sound/roland_esp.h"
#include "video/m66273.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#include <algorithm>
#include <bit>
#include <deque>

#define LOG_LATCH   (1U << 2)
#define LOG_NAND    (1U << 3)
#define LOG_UNKNOWN (1U << 4)
#define LOG_PORT    (1U << 5)
#define LOG_SUB     (1U << 6)
#define LOG_USB     (1U << 7)
#define LOG_ESP     (1U << 8)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

constexpr u32 MAIN_CLOCK = 22'166'700;

const attotime SUB_SCAN = attotime::from_msec(4);
const attotime SUB_BLINK = attotime::from_msec(250);

constexpr u64 LED_POSITIONS = 0xffffff1f'7f5f5f7f;

constexpr const char *const LED_NAMES[] =
{
	"led_d_beam_assignable", "led_oct_up", "led_palette_8", "led_palette_4", "led_arpeggio", "led_v_link", "led_d_beam_r",
	"led_d_beam_pitch", "led_oct_down", "led_palette_7", "led_palette_3", "led_pad_time_trip", "led_d_beam_l",
	"led_d_beam_time", "led_transpose", "led_palette_6", "led_palette_2", "led_pad_assignable", "led_level_2",
	"led_d_beam_time_trip", "led_arpeggio_hold", "led_palette_5", "led_palette_1", "led_pad_hold", "led_pad", "led_level_1",
	"led_mfx", "led_chorus", "led_reverb", "led_cosm2", "led_tva",
	"led_structure_3", "led_s3_osc1", "led_s3_osc2", "led_s3_cosm1", "led_s3_cosm2", "led_s3_mod", "led_s3_tva", "led_cosm1",
	"led_structure_2", "led_s2_osc1", "led_s2_osc2", "led_s2_cosm1", "led_s2_mod", "led_s2_cosm2", "led_s2_tva", "led_osc2",
	"led_structure_1", "led_s1_osc1", "led_s1_osc2", "led_s1_mod", "led_s1_cosm1", "led_s1_cosm2", "led_s1_tva", "led_osc1",
};

constexpr u8 POWERON_SWITCHES[8][8] =
{
	{ },
	{ 0x00, 0x01 },
	{ 0x00, 0x03, 0x00, 0x01 },
	{ 0x00, 0x00, 0x00, 0x02, 0x06 },
	{ 0x00, 0x80, 0x00, 0xa0 },
	{ 0x00, 0x20, 0x00, 0xa0 },
};

constexpr u8 KEY_SPEED[4][2] =
{
	{ 186, 198 },
	{ 227, 234 },
	{ 241, 243 },
	{ 247, 248 },
};

constexpr u8 KEY_RELEASE_SPEED = 203;

class vsynth_state : public driver_device
{
public:
	vsynth_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_flash(*this, "flash")
		, m_nand(*this, "nand")
		, m_eeprom(*this, "eeprom")
		, m_lcdc(*this, "lcdc")
		, m_esp(*this, "esp")
		, m_ppc(*this, "ppc")
		, m_outcap(*this, "outcap%u", 0U)
		, m_sdram(*this, "sdram")
		, m_mdout(*this, "mdout")
		, m_switches(*this, "SW%u", 0U)
		, m_keys(*this, "KEY%u", 0U)
		, m_analog(*this, "AN%u", 0U)
		, m_dial(*this, "DIAL")
		, m_touch(*this, { "TOUCH_X", "TOUCH_Y", "TOUCH" })
		, m_pad(*this, { "PAD_X", "PAD_Y", "PAD" })
		, m_config(*this, "CONFIG")
		, m_leds(*this, LED_NAMES)
	{
	}

	void vsynth(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	void main_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	void lcd_palette(palette_device &palette) const ATTR_COLD;
	u32 screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect);

	u8 lcdc_r(offs_t offset) { return m_lcdc->read(offset < 0x5000 ? offset ^ 1 : offset); }
	void lcdc_w(offs_t offset, u8 data) { m_lcdc->write(offset < 0x5000 ? offset ^ 1 : offset, data); }

	u64 flash_r(offs_t offset, u64 mem_mask);
	void flash_w(offs_t offset, u64 data, u64 mem_mask);

	u64 nand_data_r(offs_t offset, u64 mem_mask);
	void nand_data_w(offs_t offset, u64 data, u64 mem_mask);
	void nand_ctrl_w(u8 data);

	void latch_w(u8 data);

	void sub_w(u8 data);
	void sub_message(const u8 *message);
	void sub_send(u8 b0, u8 b1, u8 b2, u8 b3);
	u8 sub_switch_row(int row) const;
	u16 sub_analog(int number) const;
	void sub_snapshot();
	void sub_xy(int path, required_ioport_array<3> &port, bool &on, u16 *xy);
	void sub_led(int position);
	TIMER_CALLBACK_MEMBER(sub_tx);
	TIMER_CALLBACK_MEMBER(sub_scan);
	TIMER_CALLBACK_MEMBER(sub_blink);

	void midi_rxd_w(int state);
	void midi_tx_w(u8 data);
	TIMER_CALLBACK_MEMBER(midi_rx_bit);
	TIMER_CALLBACK_MEMBER(midi_tx_bit);

	u64 porta_r();
	void porta_w(u64 data);
	u64 portb_r();
	void portb_w(u64 data);

	required_device<sh7750r_device> m_maincpu;
	required_device<sharp_lh28f320bf_device> m_flash;
	required_device<samsung_k9f5608u0b_device> m_nand;
	required_device<i2c_24c32_device> m_eeprom;
	required_device<m66273_device> m_lcdc;
	required_device<roland_esp4_device> m_esp;
	required_device<tc200e06_device> m_ppc;
	required_device_array<filter_rc_device, 2> m_outcap;
	required_shared_ptr<u64> m_sdram;
	required_device<midi_port_device> m_mdout;
	required_ioport_array<8> m_switches;
	required_ioport_array<2> m_keys;
	optional_ioport_array<40> m_analog;
	required_ioport m_dial;
	required_ioport_array<3> m_touch;
	required_ioport_array<3> m_pad;
	required_ioport m_config;
	output_finder<std::size(LED_NAMES)> m_leds;

	emu_timer *m_midi_rx_timer;
	emu_timer *m_midi_tx_timer;
	int m_midi_rxd;
	int m_midi_rx_bit;
	u8 m_midi_rx_data;
	std::deque<u8> m_midi_tx_queue;
	int m_midi_tx_bit;

	u8 m_sub_message[4];
	u8 m_sub_count;
	emu_timer *m_sub_tx_timer;
	emu_timer *m_sub_scan_timer;
	emu_timer *m_sub_blink_timer;
	std::deque<u8> m_sub_tx_queue;
	bool m_sub_fast;
	bool m_sub_reports;
	bool m_sub_poweron;
	u8 m_sub_switches[8];
	u64 m_sub_keys;
	u16 m_sub_analog[40];
	u8 m_sub_dial;
	bool m_sub_touch_on;
	u16 m_sub_touch_xy[2];
	bool m_sub_pad_on;
	u16 m_sub_pad_xy[2];
	u8 m_sub_leds[64];
	bool m_sub_blink;

	u8 m_nand_ctrl;
	u8 m_latch;
	u16 m_porta;
	int m_lcdenb;
};

void vsynth_state::machine_start()
{
	m_midi_rx_timer = timer_alloc(FUNC(vsynth_state::midi_rx_bit), this);
	m_midi_tx_timer = timer_alloc(FUNC(vsynth_state::midi_tx_bit), this);
	m_sub_tx_timer = timer_alloc(FUNC(vsynth_state::sub_tx), this);
	m_sub_scan_timer = timer_alloc(FUNC(vsynth_state::sub_scan), this);
	m_sub_blink_timer = timer_alloc(FUNC(vsynth_state::sub_blink), this);
	m_sub_scan_timer->adjust(SUB_SCAN, 0, SUB_SCAN);
	m_sub_blink_timer->adjust(SUB_BLINK, 0, SUB_BLINK);
	m_sub_blink = false;
	std::fill(std::begin(m_sub_leds), std::end(m_sub_leds), 0);
	save_item(NAME(m_sub_message));
	save_item(NAME(m_sub_count));
	save_item(NAME(m_sub_fast));
	save_item(NAME(m_sub_reports));
	save_item(NAME(m_sub_poweron));
	save_item(NAME(m_sub_switches));
	save_item(NAME(m_sub_keys));
	save_item(NAME(m_sub_analog));
	save_item(NAME(m_sub_dial));
	save_item(NAME(m_sub_touch_on));
	save_item(NAME(m_sub_touch_xy));
	save_item(NAME(m_sub_pad_on));
	save_item(NAME(m_sub_pad_xy));
	save_item(NAME(m_sub_leds));
	save_item(NAME(m_sub_blink));
	m_midi_rxd = 1;
	m_midi_rx_bit = -1;
	m_midi_rx_data = 0;
	m_midi_tx_bit = -1;
	save_item(NAME(m_midi_rxd));
	save_item(NAME(m_midi_rx_bit));
	save_item(NAME(m_midi_rx_data));
	save_item(NAME(m_midi_tx_bit));
	save_item(NAME(m_nand_ctrl));
	save_item(NAME(m_latch));
	save_item(NAME(m_porta));
	save_item(NAME(m_lcdenb));
}

void vsynth_state::machine_reset()
{
	m_nand_ctrl = 0;
	m_sub_count = 4;
	m_sub_tx_queue.clear();
	m_sub_tx_timer->adjust(attotime::never);
	m_sub_fast = false;
	m_sub_reports = false;
	m_sub_poweron = true;
	sub_snapshot();
	for (int i = 0; i < 64; i++)
	{
		m_sub_leds[i] = 0;
		sub_led(i);
	}
	m_latch = 0;
	m_porta = 0;
}

void vsynth_state::lcd_palette(palette_device &palette) const
{
	for (int i = 0; i < m66273_device::LEVELS; i++)
	{
		const int level = 0xff * (m66273_device::LEVELS - 1 - i) / (m66273_device::LEVELS - 1);
		palette.set_pen_color(i, rgb_t(level, level, level));
	}
}

u32 vsynth_state::screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect)
{
	if (!m_lcdenb)
	{
		bitmap.fill(0, cliprect);
		return 0;
	}
	return m_lcdc->screen_update(screen, bitmap, cliprect);
}


u64 vsynth_state::flash_r(offs_t offset, u64 mem_mask)
{
	u64 data = 0;
	for (int i = 0; i < 4; i++)
		if (u16(mem_mask >> (16 * i)))
			data |= u64(m_flash->read(offset * 4 + i)) << (16 * i);
	return data;
}

void vsynth_state::flash_w(offs_t offset, u64 data, u64 mem_mask)
{
	for (int i = 0; i < 4; i++)
		if (u16(mem_mask >> (16 * i)))
			m_flash->write(offset * 4 + i, u16(data >> (16 * i)));
}


u64 vsynth_state::nand_data_r(offs_t offset, u64 mem_mask)
{
	u64 data = 0;
	for (int i = 0; i < 8; i++)
		if (u8(mem_mask >> (8 * i)))
			data |= u64(m_nand->data_r()) << (8 * i);
	return data;
}

void vsynth_state::nand_data_w(offs_t offset, u64 data, u64 mem_mask)
{
	for (int i = 0; i < 8; i++)
	{
		if (!u8(mem_mask >> (8 * i)))
			continue;
		const u8 byte = data >> (8 * i);
		LOGMASKED(LOG_NAND, "%s: nand %02x <- %02x\n", machine().describe_context(), m_nand_ctrl, byte);
		if (BIT(m_nand_ctrl, 2))
			m_nand->command_w(byte);
		else if (BIT(m_nand_ctrl, 0))
			m_nand->address_w(byte);
		else
			m_nand->data_w(byte);
	}
}

void vsynth_state::nand_ctrl_w(u8 data)
{
	LOGMASKED(LOG_NAND, "%s: nand control %02x\n", machine().describe_context(), data);
	m_nand_ctrl = data;
}


void vsynth_state::latch_w(u8 data)
{
	if (data != m_latch)
		LOGMASKED(LOG_LATCH, "%s: latch %02x\n", machine().describe_context(), data);
	m_latch = data;
}


void vsynth_state::sub_w(u8 data)
{
	if (BIT(data, 7))
		m_sub_count = 0;
	if (m_sub_count < 4)
		m_sub_message[m_sub_count++] = data;
	if (m_sub_count == 4)
		sub_message(m_sub_message);
}

void vsynth_state::sub_message(const u8 *message)
{
	LOGMASKED(LOG_SUB, "sub command %02x %02x %02x %02x\n", message[0], message[1], message[2], message[3]);
	switch (message[0])
	{
	case 0xf0:
		if (message[2] == 0x01)
		{
			for (int row = 0; row < 8; row++)
				for (int bit = 0; bit < 8; bit++)
					if (BIT(sub_switch_row(row), bit))
						sub_send(0x91, row, bit, 0x00);
		}
		m_sub_reports = message[2] == 0x1f;
		if (m_sub_reports)
			sub_snapshot();
		break;

	case 0xfc:
		m_sub_fast = true;
		break;

	case 0xa0:
		sub_send(0xb0, 0x01, 0x00, 0x00);
		break;

	case 0xa1:
		sub_send(0xb1, 0x00, 0x00, 0x00);
		break;

	case 0xa2:
		for (int row = message[1]; row <= message[2] && row < 8; row++)
		{
			const u8 lines = ~sub_switch_row(row);
			sub_send(0xb2, row, lines & 0x0f, lines >> 4);
		}
		m_sub_poweron = false;
		break;

	case 0x97:
		if (message[1] < 8 && message[2] < 8)
		{
			m_sub_leds[message[1] * 8 + message[2]] = message[3];
			sub_led(message[1] * 8 + message[2]);
		}
		break;
	}
}

void vsynth_state::sub_send(u8 b0, u8 b1, u8 b2, u8 b3)
{
	LOGMASKED(LOG_SUB, "sub report %02x %02x %02x %02x\n", b0, b1, b2, b3);
	m_sub_tx_queue.insert(m_sub_tx_queue.end(), { b0, b1, b2, b3 });
	if (m_sub_tx_timer->expire().is_never())
		m_sub_tx_timer->adjust(attotime::zero);
}

TIMER_CALLBACK_MEMBER(vsynth_state::sub_tx)
{
	if (m_sub_tx_queue.empty())
	{
		m_sub_tx_timer->adjust(attotime::never);
		return;
	}
	const attotime character = attotime::from_hz(m_sub_fast ? 208'333 : 31'250) * 10;
	address_space &space = m_maincpu->space(AS_PROGRAM);
	if (BIT(space.read_word(0xffe80008), 4) && (space.read_word(0xffe8001c) & 0x1f) < 16)
	{
		m_maincpu->scif_rx_w(m_sub_tx_queue.front());
		m_sub_tx_queue.pop_front();
	}
	m_sub_tx_timer->adjust(character);
}

u8 vsynth_state::sub_switch_row(int row) const
{
	u8 lines = m_switches[row]->read();
	if (m_sub_poweron)
		lines |= POWERON_SWITCHES[(m_config->read() >> 4) & 7][row];
	return lines;
}

u16 vsynth_state::sub_analog(int number) const
{
	if (!m_analog[number])
		return 0;
	const u32 value = m_analog[number]->read();
	switch (number)
	{
	case 7:
	case 8:
		return value & 0x3ff;
	case 9:
		return BIT(value, 0) ? 0x3ff : 0;
	default:
		return std::min<u32>(value, 100) * 0x3ff / 100;
	}
}

void vsynth_state::sub_snapshot()
{
	for (int row = 0; row < 8; row++)
		m_sub_switches[row] = m_switches[row]->read();
	m_sub_keys = m_keys[0]->read() | u64(m_keys[1]->read()) << 32;
	for (int number = 0; number < 40; number++)
		m_sub_analog[number] = sub_analog(number);
	m_sub_dial = m_dial->read();
	m_sub_touch_on = false;
	m_sub_pad_on = false;
	for (int i = 0; i < 2; i++)
	{
		m_sub_touch_xy[i] = m_touch[i]->read();
		m_sub_pad_xy[i] = m_pad[i]->read();
	}
}

void vsynth_state::sub_xy(int path, required_ioport_array<3> &port, bool &on, u16 *xy)
{
	const bool touched = BIT(port[2]->read(), 0);
	const u16 x = port[0]->read() & 0x3ff;
	const u16 y = port[1]->read() & 0x3ff;
	u8 command;
	if (touched && !on)
		command = 0xcc;
	else if (touched && (x != xy[0] || y != xy[1]))
		command = 0xcd;
	else if (!touched && on)
		command = 0xcb;
	else
		return;
	on = touched;
	xy[0] = x;
	xy[1] = y;
	sub_send(command, (x & 7) | path | (y & 7) << 4, x >> 3, y >> 3);
}

TIMER_CALLBACK_MEMBER(vsynth_state::sub_scan)
{
	if (!m_sub_reports)
		return;

	for (int row = 0; row < 8; row++)
	{
		const u8 lines = m_switches[row]->read();
		const u8 changed = lines ^ m_sub_switches[row];
		m_sub_switches[row] = lines;
		for (int bit = 0; bit < 8; bit++)
			if (BIT(changed, bit))
				sub_send(BIT(lines, bit) ? 0x91 : 0x90, row, bit, 0x00);
	}

	const u64 keys = m_keys[0]->read() | u64(m_keys[1]->read()) << 32;
	const u64 changed = keys ^ m_sub_keys;
	m_sub_keys = keys;
	const u8 *speeds = KEY_SPEED[m_config->read() & 3];
	for (int key = 0; key < 61; key++)
	{
		if (!BIT(changed, key))
			continue;
		const bool black = BIT(0x54a, key % 12);
		const u8 speed = BIT(keys, key) ? speeds[black] : KEY_RELEASE_SPEED;
		sub_send(BIT(keys, key) ? 0x93 : 0x92, key, speed & 0x0f, speed >> 4);
	}

	for (int number = 0; number < 40; number++)
	{
		const u16 value = sub_analog(number);
		if (value != m_sub_analog[number])
		{
			m_sub_analog[number] = value;
			sub_send(0x94, number, value & 0x3f, value >> 6);
		}
	}

	const u8 dial = m_dial->read();
	const s8 step = s8(dial - m_sub_dial);
	m_sub_dial = dial;
	if (step)
		sub_send(0x95, 0x00, u8(step) & 0x0f, u8(step) >> 4);

	sub_xy(0x00, m_touch, m_sub_touch_on, m_sub_touch_xy);
	sub_xy(0x08, m_pad, m_sub_pad_on, m_sub_pad_xy);
}

void vsynth_state::sub_led(int position)
{
	if (!BIT(LED_POSITIONS, position))
		return;
	const u8 state = m_sub_leds[position];
	m_leds[std::popcount(LED_POSITIONS & ((u64(1) << position) - 1))] = state == 3 ? m_sub_blink : state != 0;
}

TIMER_CALLBACK_MEMBER(vsynth_state::sub_blink)
{
	m_sub_blink = !m_sub_blink;
	for (int i = 0; i < 64; i++)
		if (m_sub_leds[i] == 3)
			sub_led(i);
}


void vsynth_state::midi_rxd_w(int state)
{
	m_midi_rxd = state;
	if (m_midi_rx_bit < 0 && !state)
	{
		m_midi_rx_bit = 0;
		m_midi_rx_data = 0;
		m_midi_rx_timer->adjust(attotime::from_hz(31250) * 3 / 2);
	}
}

TIMER_CALLBACK_MEMBER(vsynth_state::midi_rx_bit)
{
	if (m_midi_rx_bit < 8)
	{
		m_midi_rx_data |= m_midi_rxd << m_midi_rx_bit;
		m_midi_rx_bit++;
		m_midi_rx_timer->adjust(attotime::from_hz(31250));
	}
	else
	{
		if (m_midi_rxd)
		{
			LOGMASKED(LOG_SUB, "midi in %02x\n", m_midi_rx_data);
			m_maincpu->sci_rx_w(m_midi_rx_data);
		}
		m_midi_rx_bit = -1;
	}
}

void vsynth_state::midi_tx_w(u8 data)
{
	m_midi_tx_queue.push_back(data);
	if (m_midi_tx_bit < 0)
	{
		m_midi_tx_bit = 0;
		m_midi_tx_timer->adjust(attotime::zero);
	}
}

TIMER_CALLBACK_MEMBER(vsynth_state::midi_tx_bit)
{
	if (m_midi_tx_queue.empty())
	{
		m_midi_tx_bit = -1;
		return;
	}
	const u8 data = m_midi_tx_queue.front();
	if (m_midi_tx_bit == 0)
		m_mdout->write_txd(0);
	else if (m_midi_tx_bit <= 8)
		m_mdout->write_txd(BIT(data, m_midi_tx_bit - 1));
	else
		m_mdout->write_txd(1);
	if (++m_midi_tx_bit > 9)
	{
		m_midi_tx_queue.pop_front();
		m_midi_tx_bit = 0;
	}
	m_midi_tx_timer->adjust(attotime::from_hz(31250));
}


u64 vsynth_state::porta_r()
{
	return 0x4100;
}

void vsynth_state::porta_w(u64 data)
{
	if (u16(data) != m_porta)
		LOGMASKED(LOG_PORT, "%s: port A %04x (control %06x)\n", machine().describe_context(), u16(data), u32(data >> 16));
	m_porta = u16(data);
}


u64 vsynth_state::portb_r()
{
	return m_eeprom->read_sda() << 1;
}

void vsynth_state::portb_w(u64 data)
{
	const u32 control = data >> 16;
	m_eeprom->write_scl(BIT(data, 0));
	m_eeprom->write_sda(((control >> 2) & 3) == 1 ? BIT(data, 1) : 1);
}


void vsynth_state::main_map(address_map &map)
{
	map(0x00000000, 0x003fffff).rw(FUNC(vsynth_state::flash_r), FUNC(vsynth_state::flash_w));
	map(0x02000000, 0x02007fff).rw(FUNC(vsynth_state::lcdc_r), FUNC(vsynth_state::lcdc_w));
	map(0x04000000, 0x0400007f).lrw16(
			NAME([this] (offs_t offset) -> u16 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_USB, "%s: usb read %02x\n", machine().describe_context(), offset << 1); return 0; }),
			NAME([this] (offs_t offset, u16 data) { LOGMASKED(LOG_USB, "%s: usb write %02x = %04x\n", machine().describe_context(), offset << 1, data); }));
	map(0x08000000, 0x0803ffff).m(m_ppc, FUNC(tc200e06_device::map));
	map(0x0c000000, 0x0fffffff).ram().share(m_sdram);
	map(0x10000000, 0x10003fff).r(m_esp, FUNC(roland_esp4_device::host_r));
	map(0x10000000, 0x10003fff).lw8(NAME([this] (offs_t offset, u8 data) { m_ppc->update(); if ((offset & 0x3fff) >= 0x2000) LOGMASKED(LOG_ESP, "%s: esp %04x = %02x\n", machine().describe_context(), offset, data); else LOGMASKED(LOG_ESP, "esp word %04x = %02x\n", offset, data); m_esp->host_w(offset, data); }));
	map(0x11000000, 0x11000000).w(FUNC(vsynth_state::latch_w));
	map(0x12000000, 0x12000007).rw(FUNC(vsynth_state::nand_data_r), FUNC(vsynth_state::nand_data_w));
	map(0x13000000, 0x13000000).w(FUNC(vsynth_state::nand_ctrl_w));
	map(0x14000000, 0x17ffffff).lrw8(
			NAME([this] (offs_t offset) -> u8 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_UNKNOWN, "%s: card read %07x\n", machine().describe_context(), offset); return 0xff; }),
			NAME([this] (offs_t offset, u8 data) { LOGMASKED(LOG_UNKNOWN, "%s: card write %07x = %02x\n", machine().describe_context(), offset, data); }));
	map(0x18000000, 0x1bffffff).lrw8(
			NAME([this] (offs_t offset) -> u8 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_UNKNOWN, "%s: card io read %07x\n", machine().describe_context(), offset); return 0xff; }),
			NAME([this] (offs_t offset, u8 data) { LOGMASKED(LOG_UNKNOWN, "%s: card io write %07x = %02x\n", machine().describe_context(), offset, data); }));
}

void vsynth_state::io_map(address_map &map)
{
	map(SH4_IOPORT_16, SH4_IOPORT_16 + 7).rw(FUNC(vsynth_state::porta_r), FUNC(vsynth_state::porta_w));
	map(SH4_IOPORT_4, SH4_IOPORT_4 + 7).rw(FUNC(vsynth_state::portb_r), FUNC(vsynth_state::portb_w));
}


static INPUT_PORTS_START( vsynth )
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette Bank")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad Time Trip")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad Assignable")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad Hold")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 1")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio On/Off")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("V-LINK")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Patch Assign")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3 MOD")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mode")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 5")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 4")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 3")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 2")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3 COSM2")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Down")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right")

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Hold")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 8")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 7")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Palette 6")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3 COSM1")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Up")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Inc")

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Time Trip")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("+Oct")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("-Oct")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Transpose")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3 OSC2")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3 TVA")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Chorus")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Reverb")

	PORT_START("SW5")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Assignable")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Pitch")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Time")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1 COSM1")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3 OSC1")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 3")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("MFX")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2 TVA")

	PORT_START("SW6")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1 OSC2")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1 MOD")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1 TVA")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2 OSC2")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2 COSM1")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2 COSM2")

	PORT_START("SW7")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1 OSC1")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 1 COSM2")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2 OSC1")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2 MOD")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Structure 2")

	PORT_START("KEY0")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C2")
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#2")
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D2")
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#2")
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E2")
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F2")
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#2")
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G2")
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#2")
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A2")
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#2")
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B2")
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C3")
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#3")
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D3")
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#3")
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E3")
	PORT_BIT(0x00020000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F3")
	PORT_BIT(0x00040000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#3")
	PORT_BIT(0x00080000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G3")
	PORT_BIT(0x00100000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#3")
	PORT_BIT(0x00200000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A3")
	PORT_BIT(0x00400000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#3")
	PORT_BIT(0x00800000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B3")
	PORT_BIT(0x01000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C4")
	PORT_BIT(0x02000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#4")
	PORT_BIT(0x04000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D4")
	PORT_BIT(0x08000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#4")
	PORT_BIT(0x10000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E4")
	PORT_BIT(0x20000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F4")
	PORT_BIT(0x40000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#4")
	PORT_BIT(0x80000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G4")

	PORT_START("KEY1")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#4")
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A4")
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#4")
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B4")
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C5")
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#5")
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D5")
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#5")
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E5")
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F5")
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#5")
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G5")
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#5")
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A5")
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#5")
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B5")
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C6")
	PORT_BIT(0x00020000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#6")
	PORT_BIT(0x00040000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D6")
	PORT_BIT(0x00080000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#6")
	PORT_BIT(0x00100000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E6")
	PORT_BIT(0x00200000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F6")
	PORT_BIT(0x00400000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#6")
	PORT_BIT(0x00800000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G6")
	PORT_BIT(0x01000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#6")
	PORT_BIT(0x02000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A6")
	PORT_BIT(0x04000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#6")
	PORT_BIT(0x08000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B6")
	PORT_BIT(0x10000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C7")
	PORT_BIT(0xe0000000, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("AN2")
	PORT_ADJUSTER(0, "D Beam L")

	PORT_START("AN3")
	PORT_ADJUSTER(0, "D Beam R")

	PORT_START("AN6")
	PORT_ADJUSTER(0, "Modulation Lever")

	PORT_START("AN7")
	PORT_BIT(0x3ff, 0x200, IPT_PADDLE) PORT_NAME("Pitch Bender") PORT_MINMAX(0x000, 0x3ff) PORT_SENSITIVITY(50) PORT_KEYDELTA(32) PORT_CENTERDELTA(64)

	PORT_START("AN8")
	PORT_BIT(0x3ff, 0x000, IPT_PEDAL) PORT_NAME("Aftertouch") PORT_MINMAX(0x000, 0x3ff) PORT_SENSITIVITY(50) PORT_KEYDELTA(32)

	PORT_START("AN9")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Hold Pedal")

	PORT_START("AN10")
	PORT_ADJUSTER(0, "CTRL 1 Pedal")

	PORT_START("AN11")
	PORT_ADJUSTER(0, "CTRL 2 Pedal")

	PORT_START("AN12")
	PORT_ADJUSTER(50, "Arpeggio Tempo")

	PORT_START("AN13")
	PORT_ADJUSTER(50, "Assignable Control C1")

	PORT_START("AN14")
	PORT_ADJUSTER(50, "Assignable Control C2")

	PORT_START("AN16")
	PORT_ADJUSTER(50, "COSM1 P1")

	PORT_START("AN17")
	PORT_ADJUSTER(50, "COSM2 P1")

	PORT_START("AN18")
	PORT_ADJUSTER(50, "COSM1 P2")

	PORT_START("AN19")
	PORT_ADJUSTER(50, "COSM2 P2")

	PORT_START("AN20")
	PORT_ADJUSTER(0, "TVA A")

	PORT_START("AN21")
	PORT_ADJUSTER(50, "TVA D")

	PORT_START("AN22")
	PORT_ADJUSTER(100, "TVA S")

	PORT_START("AN23")
	PORT_ADJUSTER(50, "TVA R")

	PORT_START("AN24")
	PORT_ADJUSTER(50, "OSC2 Pitch")

	PORT_START("AN25")
	PORT_ADJUSTER(50, "OSC2 Time")

	PORT_START("AN26")
	PORT_ADJUSTER(50, "OSC2 Formant")

	PORT_START("AN27")
	PORT_ADJUSTER(0, "OSC2 LFO Depth 1")

	PORT_START("AN28")
	PORT_ADJUSTER(0, "OSC2 LFO Depth 2")

	PORT_START("AN29")
	PORT_ADJUSTER(0, "OSC2 LFO Depth 3")

	PORT_START("AN30")
	PORT_ADJUSTER(50, "OSC2 LFO Rate")

	PORT_START("AN31")
	PORT_ADJUSTER(100, "OSC2 Level")

	PORT_START("AN32")
	PORT_ADJUSTER(50, "OSC1 Pitch")

	PORT_START("AN33")
	PORT_ADJUSTER(50, "OSC1 Time")

	PORT_START("AN34")
	PORT_ADJUSTER(50, "OSC1 Formant")

	PORT_START("AN35")
	PORT_ADJUSTER(0, "OSC1 LFO Depth 1")

	PORT_START("AN36")
	PORT_ADJUSTER(0, "OSC1 LFO Depth 2")

	PORT_START("AN37")
	PORT_ADJUSTER(0, "OSC1 LFO Depth 3")

	PORT_START("AN38")
	PORT_ADJUSTER(50, "OSC1 LFO Rate")

	PORT_START("AN39")
	PORT_ADJUSTER(100, "OSC1 Level")

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_DIAL) PORT_NAME("Value Dial") PORT_SENSITIVITY(15) PORT_KEYDELTA(1)

	PORT_START("TOUCH_X")
	PORT_BIT(0x1ff, 160, IPT_LIGHTGUN_X) PORT_NAME("Touch Panel X") PORT_CROSSHAIR(X, 1.0, 0.0, 0) PORT_MINMAX(0, 319) PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("TOUCH_Y")
	PORT_BIT(0x0ff, 120, IPT_LIGHTGUN_Y) PORT_NAME("Touch Panel Y") PORT_CROSSHAIR(Y, 1.0, 0.0, 0) PORT_MINMAX(0, 239) PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("TOUCH")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_BUTTON1) PORT_NAME("Touch Panel")

	PORT_START("PAD_X")
	PORT_BIT(0x3ff, 0x200, IPT_AD_STICK_X) PORT_NAME("Time Trip Pad X") PORT_MINMAX(0x000, 0x3ff) PORT_SENSITIVITY(50) PORT_KEYDELTA(32)

	PORT_START("PAD_Y")
	PORT_BIT(0x3ff, 0x200, IPT_AD_STICK_Y) PORT_NAME("Time Trip Pad Y") PORT_MINMAX(0x000, 0x3ff) PORT_SENSITIVITY(50) PORT_KEYDELTA(32)

	PORT_START("PAD")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_BUTTON2) PORT_NAME("Time Trip Pad")

	PORT_START("CONFIG")
	PORT_CONFNAME(0x03, 0x02, "Key Velocity")
	PORT_CONFSETTING(0x00, "32")
	PORT_CONFSETTING(0x01, "64")
	PORT_CONFSETTING(0x02, "100")
	PORT_CONFSETTING(0x03, "127")
	PORT_CONFNAME(0x70, 0x00, "Held at Power-On")
	PORT_CONFSETTING(0x00, "Nothing")
	PORT_CONFSETTING(0x10, "[1] (Program Updater)")
	PORT_CONFSETTING(0x20, "[1] [ARP ON/OFF] [ARP HOLD]")
	PORT_CONFSETTING(0x30, "[-OCT] [+OCT] [8] (Test Mode)")
	PORT_CONFSETTING(0x40, "[INC] [DEC] [EXIT]")
	PORT_CONFSETTING(0x50, "[INC] [DEC] [MODE]")
INPUT_PORTS_END


void vsynth_state::vsynth(machine_config &config)
{
	SH7750R(config, m_maincpu, MAIN_CLOCK * 12, ENDIANNESS_LITTLE);
	m_maincpu->set_md(0, 0);
	m_maincpu->set_md(1, 0);
	m_maincpu->set_md(2, 1);
	m_maincpu->set_md(3, 0);
	m_maincpu->set_md(4, 1);
	m_maincpu->set_md(5, 0);
	m_maincpu->set_md(6, 0);
	m_maincpu->set_md(7, 1);
	m_maincpu->set_md(8, 0);
	m_maincpu->set_sh4_clock(MAIN_CLOCK * 12);
	m_maincpu->set_addrmap(AS_PROGRAM, &vsynth_state::main_map);
	m_maincpu->set_addrmap(AS_IO, &vsynth_state::io_map);
	m_maincpu->scif_tx_callback().set(FUNC(vsynth_state::sub_w));
	m_maincpu->sci_tx_callback().set(FUNC(vsynth_state::midi_tx_w));

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(FUNC(vsynth_state::midi_rxd_w));
	MIDI_PORT(config, m_mdout, midiout_slot, "midiout");

	SHARP_LH28F320BF(config, m_flash);
	SAMSUNG_K9F5608U0B(config, m_nand);
	I2C_24C32(config, m_eeprom);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(320, 240);
	screen.set_visarea_full();
	screen.set_screen_update(FUNC(vsynth_state::screen_update));
	screen.set_palette("palette");
	PALETTE(config, "palette", FUNC(vsynth_state::lcd_palette), m66273_device::LEVELS);

	M66273(config, m_lcdc, MAIN_CLOCK / 2);
	m_lcdc->set_screen("screen");
	m_lcdc->cse_callback().set([this] (int state) { m_maincpu->dreq_w<2>(!state); });
	m_lcdc->lcdenb_callback().set([this] (int state) { m_lcdenb = state; });

	ROLAND_ESP4(config, m_esp, 67.7376_MHz_XTAL);
	m_esp->set_eram_size(0x40000);

	TC200E06(config, m_ppc, 67.7376_MHz_XTAL / 1536);
	m_ppc->dreq_callback<0>().set(m_maincpu, FUNC(sh7750r_device::dreq_w<0>));
	m_ppc->dreq_callback<1>().set(m_maincpu, FUNC(sh7750r_device::dreq_w<1>));
	m_ppc->trs_callback().set([this] (offs_t offset, u32 data) { m_esp->tr_w(0x20 + 2 * offset, s32(data)); });
	m_ppc->frame_callback().set([this] (int state) { if (!state) m_esp->run_frame(); });
	m_ppc->trr_callback().set([this] (offs_t offset) { return u32(m_esp->tr_r(offset < 8 ? 0x90 + 2 * offset : 0xa0 + 2 * (offset - 8))); });
	for (int i = 0; i < 2; i++)
	{
		FILTER_RC(config, m_outcap[i]).set_rc(filter_rc_device::HIGHPASS, RES_2_PARALLEL(RES_K(10), RES_K(5.6)), 0, 0, CAP_U(100));
		m_ppc->add_route(i, m_outcap[i], 1.0);
		m_outcap[i]->add_route(ALL_OUTPUTS, "speaker", 1.0, i);
	}

	SPEAKER(config, "speaker", 2).front();
}


ROM_START( vsynth )
	ROM_REGION16_LE( 0x400000, "flash", 0 )
	ROM_LOAD( "v-synth_2.00.ic21", 0x000000, 0x400000, CRC(b7d681c7) SHA1(213eaa993809ef1fbc73f45033163d763dac759f) )

	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_LOAD( "k9f5608u0b.ic509", 0x000000, 0x2100000, CRC(25b257eb) SHA1(7ba33d5051f061f333163a38897b78f7854d4628) )

	ROM_REGION( 0x18000, "subcpu", 0 )
	ROM_LOAD( "hd6433061g45.ic2", 0x00000, 0x18000, NO_DUMP )
ROM_END

} // anonymous namespace


SYST( 2003, vsynth, 0, 0, vsynth_state::vsynth, vsynth, vsynth_state, empty_init, "Roland", "V-Synth", MACHINE_NOT_WORKING )
