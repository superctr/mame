// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland V-Synth synthesizer and V-Synth XT sound module

    V-Synth main board:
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
    - SP1 PKM22EP-2001 piezo buzzer, driven by the sub CPU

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
    14000000-17ffffff  PC card (area 5, its space by PTEA), IRL2
    18000000-1bffffff  area 6, CE1B: a second ATA interface the service menu
                       calls IDE

    Port A: PC card detect (8, clear with a card in; 12 its kind), card
    power (10), NAND ready (14); port B: EEPROM SCL, SDA.
    SCI: MIDI.  SCIF: the sub CPU, 4-byte messages.  DMA channel 2: the LCD.

    Audio, a frame of eight 32-bit slots each way at 44.1 kHz (ESP4 SYNC):
    - DMA channel 1: CPU slots 0-7 to ESP4 chain words 20-2e
    - ESP4 chain words 90-9e to DMA channel 0
    - ESP4 a0/a2, a4/a6, a8/aa: the PPC's DA lines 0-2; a0/a2 is the speaker
    - main out AC-coupled on the panel board: C29/C36 100 uF into VR4 10 kB,
      R41/R50 5.6k wiper to ground (full volume)

    Sub CPU stand-in, 4-byte messages on the SCIF:
    - from the CPU: F0 reports on/off, A0/A1 version,
      A2 switch rows, 96 beep (tone value: 2, 7 and 2 bits), 97 LEDs (off, on, blinking)
    - to the CPU: B0-B2 replies, 90/91 switches, 92/93 keys, 94 analog
      inputs (the knobs and sliders, 12-39, 00-7F; the Time Trip pad raw
      on 4 across and 5 up, both 0 when let go), 95 the VALUE dial,
      CB/CC/CD touch panel

    V-Synth XT main board:
    - IC2 HD6417297BP267 (SH7750R), 22.17 MHz x 12, little-endian
    - IC5/IC8/IC9/IC10 K4S561632E SDRAM, 128 MB
    - IC39 TC58FVM6B2A flash, 4M x 16: boot block, booter, updater, shell,
      the V-Synth, VC-1 and VC-2 applications
    - IC42 TC58DVM92A1 NAND flash, 64 MB: the internal disk
    - IC7 BR24L08 EEPROM, 8 Kbit
    - IC38 S1D13705 LCD controller, 320 x 240 colour with a touch panel
    - IC64 M66291GP USB function controller, IC68 AT43301 hub
    - IC69 TUSB3200 USB audio and MIDI, its program in IC70 HN58X2464
    - IC82 XR16L580 UART, 6 MHz
    - IC37 TC200E06 "PPC", IC40 TC223C080AF-101 ESP4, IC41 M11L416256 DRAM;
      the ESP4's clock (x6 of 256 fs) and SYNC come from the TUSB3200
    - PC card slot
    - IVB board: IC19 HD6433061G45 sub CPU (not dumped), 26 switches,
      17 LEDs, CTRL1-8, LCD contrast, SP1 PKM13EPYH4002-B0 piezo buzzer

    00000000-007fffff  flash
    02000000-0200007f  USB controller
    04000000-0403ffff  PPC (area 1, 32 bits)
    08000000-0fffffff  SDRAM (areas 2 and 3)
    10000000-10003fff  ESP4 host port
    11000000-11000007  UART, IRL2
    12000000-13000000  NAND, as the V-Synth
    13800000           output latch
    14000000-17ffffff  PC card
    18000000-18013fff  LCD controller display memory, 8 bits a pixel
    1801ffe0-1801ffff  LCD controller registers

    The XT's sub CPU also answers A5 n (analog input n now) with B5 n lo hi;
    input 11 picks the touch panel's A/D wiring.  CTRL1-8 and the contrast
    run 00-7F.

    TODO:
    - the sub CPU: its version bytes, the beep's tone value as a period
      and its length (96, measured on the touch beep only), the test mode's
      requests (A3-A8); the bender's, D Beam's and pedals' resting values;
      the XT's 9B
    - the PPC's A/D lines (ESP4 words 10-16), so the XT's VC-2 hears no
      microphone; which converter each DA line feeds
    - USB; the card's power and interrupt; port A bit 12's card kind; the
      XT's TUSB3200 (on the UART's other side)

****************************************************************************/

#include "emu.h"

#include "tc200e06.h"

#include "bus/midi/midi.h"
#include "bus/pccard/ataflash.h"
#include "bus/pccard/pccard.h"
#include "cpu/sh/sh4.h"
#include "machine/i2cmem.h"
#include "machine/ins8250.h"
#include "machine/intelfsh.h"
#include "machine/nandflash.h"
#include "sound/beep.h"
#include "sound/flt_rc.h"
#include "sound/roland_esp.h"
#include "video/hd44780.h"
#include "video/m66273.h"

#include "emupal.h"
#include "multibyte.h"
#include "screen.h"
#include "speaker.h"

#include <algorithm>
#include <bit>
#include <deque>

#include "roland_vsynth.lh"
#include "roland_vsynthxt.lh"

#define LOG_LATCH   (1U << 2)
#define LOG_NAND    (1U << 3)
#define LOG_UNKNOWN (1U << 4)
#define LOG_PORT    (1U << 5)
#define LOG_SUB     (1U << 6)
#define LOG_USB     (1U << 7)
#define LOG_ESP     (1U << 8)
#define LOG_LCD     (1U << 9)
#define LOG_CARD    (1U << 10)
#define LOG_TUSB    (1U << 11)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

constexpr u32 MAIN_CLOCK = 22'166'700;

constexpr u32 LCD_VRAM_SIZE = 0x14000;
constexpr u32 LCD_REGS = 0x1ffe0;
constexpr u8 LCD_REVISION = 0x24;

const attotime SUB_SCAN = attotime::from_msec(4);
const attotime SUB_BLINK = attotime::from_msec(250);
const attotime BEEP_LENGTH = attotime::from_msec(25);
constexpr u32 BEEP_TONE_CLOCK = 2508242;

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

constexpr u64 XT_LED_POSITIONS = 0x00000e0f'0f0e0e00;

constexpr const char *const XT_LED_NAMES[] =
{
	"led_v_card", "led_preview", "led_key_pad", "led_7", "led_8", "led_9", "led_midi", "led_4", "led_5", "led_6",
	"led_usb", "led_1", "led_2", "led_3", "led_0", "led_bank_down", "led_bank_up",
};

constexpr u8 XT_POWERON_SWITCHES[8][8] =
{
	{ },
	{ 0x00, 0x00, 0x00, 0x01 },
	{ 0x03, 0x00, 0x00, 0x01 },
	{ 0x02, 0x00, 0x00, 0x00, 0x02 },
};

constexpr u8 VARIOS_POWERON_SWITCHES[8][8] =
{
	{ },
	{ 0x01, 0x01 },
	{ 0x11, 0x01 },
	{ 0x09, 0x01 },
	{ 0x03 },
	{ 0x02, 0x02 },
};

constexpr u8 KEY_SPEED[4][2] =
{
	{ 186, 198 },
	{ 227, 234 },
	{ 241, 243 },
	{ 247, 248 },
};

constexpr u8 KEY_RELEASE_SPEED = 203;

// the Time Trip pad's factory calibration: raw at 5 % in from the left
// (bottom), its dead zone's middle, 5 % in from the right (top); the
// program adds 64 to a report
struct pad_axis { int low, middle, high; };
constexpr pad_axis PAD_ACROSS = { 160, (456 + 486) / 2, 870 };
constexpr pad_axis PAD_UP = { 165, (483 + 507) / 2, 881 };
constexpr int PAD_ADDED = 64;

class vsynth_base_state : public driver_device
{
public:
	vsynth_base_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_nand(*this, "nand")
		, m_eeprom(*this, "eeprom")
		, m_esp(*this, "esp")
		, m_ppc(*this, "ppc")
		, m_sdram(*this, "sdram")
		, m_mdout(*this, "mdout")
		, m_beeper(*this, "beeper")
		, m_switches(*this, "SW%u", 0U)
		, m_analog(*this, "AN%u", 0U)
		, m_dial(*this, "DIAL")
		, m_touch(*this, { "TOUCH_X", "TOUCH_Y", "TOUCH" })
		, m_config(*this, "CONFIG")
		, m_card(*this, "card")
		, m_card_detect(0x0100)
		, m_card_cd(1)
	{
	}

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void vsynth_common(machine_config &config) ATTR_COLD;
	void common_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	u64 nand_data_r(offs_t offset, u64 mem_mask);
	void nand_data_w(offs_t offset, u64 data, u64 mem_mask);
	void nand_ctrl_w(u8 data);

	void latch_w(u8 data);
	void esp_w(offs_t offset, u8 data);

	virtual void sub_w(u8 data);
	virtual void sub_message(const u8 *message);
	void sub_send(u8 b0, u8 b1, u8 b2, u8 b3);
	u8 sub_switch_row(int row) const;
	virtual u16 sub_analog(int number) const;
	virtual void sub_snapshot();
	virtual void sub_scan_more() { }
	void sub_xy(int path, required_ioport_array<3> &port, bool &on, u16 *xy);
	void sub_led(int position);
	virtual void sub_led_w(int position, int state) = 0;
	TIMER_CALLBACK_MEMBER(sub_tx);
	TIMER_CALLBACK_MEMBER(sub_scan);
	TIMER_CALLBACK_MEMBER(sub_blink);
	TIMER_CALLBACK_MEMBER(beep_off);

	void midi_rxd_w(int state);
	void midi_tx_w(u8 data);
	TIMER_CALLBACK_MEMBER(midi_rx_bit);
	TIMER_CALLBACK_MEMBER(midi_tx_bit);

	virtual u64 porta_r();

	u16 card_r(offs_t offset, u16 mem_mask);
	u16 card_space_r(offs_t offset, u16 mem_mask);
	void card_w(offs_t offset, u16 data, u16 mem_mask);
	u8 card_reg_r(int reg);
	void card_reg_w(int reg, u8 data);
	virtual void porta_w(u64 data);
	u64 portb_r();
	void portb_w(u64 data);

	required_device<sh7750r_device> m_maincpu;
	required_device<nand_device> m_nand;
	required_device<i2cmem_device> m_eeprom;
	required_device<roland_esp_device> m_esp;
	required_device<tc200e06_device> m_ppc;
	required_shared_ptr<u64> m_sdram;
	required_device<midi_port_device> m_mdout;
	required_device<beep_device> m_beeper;
	required_ioport_array<8> m_switches;
	optional_ioport_array<40> m_analog;
	required_ioport m_dial;
	required_ioport_array<3> m_touch;
	required_ioport m_config;

	const u8 (*m_poweron_switches)[8] = nullptr;
	u64 m_led_positions = 0;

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
	emu_timer *m_beep_timer;
	std::deque<u8> m_sub_tx_queue;
	bool m_sub_reports;
	bool m_sub_poweron;
	u8 m_sub_switches[8];
	u16 m_sub_analog[40];
	u8 m_sub_dial;
	bool m_sub_touch_on;
	u16 m_sub_touch_xy[2];
	u8 m_sub_leds[64];
	bool m_sub_blink;

	u8 m_nand_ctrl;
	u8 m_latch;
	u16 m_porta;

	required_device<pccard_slot_device> m_card;
	u16 m_card_detect;
	int m_card_cd;
};

class vsynth_state : public vsynth_base_state
{
public:
	vsynth_state(const machine_config &mconfig, device_type type, const char *tag)
		: vsynth_base_state(mconfig, type, tag)
		, m_flash(*this, "flash")
		, m_lcdc(*this, "lcdc")
		, m_outcap(*this, "outcap%u", 0U)
		, m_keys(*this, "KEY%u", 0U)
		, m_pad(*this, { "PAD_X", "PAD_Y", "PAD" })
		, m_leds(*this, LED_NAMES)
	{
		m_poweron_switches = POWERON_SWITCHES;
		m_led_positions = LED_POSITIONS;
	}

	void vsynth(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

	virtual u16 sub_analog(int number) const override;
	virtual void sub_snapshot() override;
	virtual void sub_scan_more() override;
	virtual void sub_led_w(int position, int state) override { m_leds[position] = state; }

private:
	void main_map(address_map &map) ATTR_COLD;

	void lcd_palette(palette_device &palette) const ATTR_COLD;
	u32 screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect);

	u8 lcdc_r(offs_t offset) { return m_lcdc->read(offset < 0x5000 ? offset ^ 1 : offset); }
	void lcdc_w(offs_t offset, u8 data) { m_lcdc->write(offset < 0x5000 ? offset ^ 1 : offset, data); }

	u64 flash_r(offs_t offset, u64 mem_mask);
	void flash_w(offs_t offset, u64 data, u64 mem_mask);
	static u16 pad_raw(const pad_axis &axis, int place);

	required_device<sharp_lh28f320bf_device> m_flash;
	required_device<m66273_device> m_lcdc;
	required_device_array<filter_rc_device, 2> m_outcap;
	required_ioport_array<2> m_keys;
	required_ioport_array<3> m_pad;
	output_finder<std::size(LED_NAMES)> m_leds;

	u64 m_sub_keys;
	bool m_sub_pad_on;
	u16 m_sub_pad_xy[2];
	int m_lcdenb;
};

class varios_state : public vsynth_base_state
{
public:
	varios_state(const machine_config &mconfig, device_type type, const char *tag)
		: vsynth_base_state(mconfig, type, tag)
		, m_flash(*this, "flash")
		, m_lcdc(*this, "lcdc")
		, m_leds(*this, "led%u", 0U)
	{
		m_card_detect = 0x0200;
		m_poweron_switches = VARIOS_POWERON_SWITCHES;
		m_led_positions = ~u64(0);
	}

	void varios(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	virtual u64 porta_r() override;
	virtual void porta_w(u64 data) override;
	virtual void sub_message(const u8 *message) override;
	virtual void sub_led_w(int position, int state) override { m_leds[position] = state; }

private:
	void main_map(address_map &map) ATTR_COLD;

	u64 flash_r(offs_t offset, u64 mem_mask);
	void flash_w(offs_t offset, u64 data, u64 mem_mask);

	void lcd_palette(palette_device &palette) const ATTR_COLD;
	HD44780_PIXEL_UPDATE(lcd_pixel_update);

	required_device<sharp_lh28f320bf_device> m_flash;
	required_device<hd44780_device> m_lcdc;
	output_finder<64> m_leds;

	u8 m_lcd_data;

	u8 usb_r(offs_t offset);
	void usb_w(offs_t offset, u8 data);
	void usb_message();
	void usb_irq();

	std::unique_ptr<u8[]> m_usb_ram;
	u8 m_usb_tag;
	u8 m_usb_count;
	u8 m_usb_got;
	u8 m_usb_message[32];
	bool m_usb_ack;
	u8 m_usb_body;
	std::deque<u8> m_usb_reply;
};

void varios_state::machine_start()
{
	vsynth_base_state::machine_start();
	save_item(NAME(m_lcd_data));
	m_usb_ram = std::make_unique<u8[]>(0x10000);
	std::fill_n(&m_usb_ram[0], 0x10000, 0);
	put_u16le(&m_usb_ram[0xc0], 0x0100);
	put_u16le(&m_usb_ram[0xc8], 0x0200);
	put_u16le(&m_usb_ram[0xca], 0x0300);
	put_u16le(&m_usb_ram[0xcc], 0x0400);
	save_pointer(NAME(m_usb_ram), 0x10000);
	save_item(NAME(m_usb_tag));
	save_item(NAME(m_usb_count));
	save_item(NAME(m_usb_got));
	save_item(NAME(m_usb_message));
	save_item(NAME(m_usb_ack));
	save_item(NAME(m_usb_body));
}

void varios_state::machine_reset()
{
	vsynth_base_state::machine_reset();
	m_lcd_data = 0;
	m_usb_tag = 0;
	m_usb_count = 0;
	m_usb_got = 0;
	m_usb_ack = false;
	m_usb_body = 0;
	m_usb_reply.clear();
	usb_irq();
}

void varios_state::usb_irq()
{
	m_maincpu->set_input_line(SH4_IRL2, (m_usb_ack || !m_usb_reply.empty()) ? ASSERT_LINE : CLEAR_LINE);
}

u8 varios_state::usb_r(offs_t offset)
{
	switch (offset)
	{
	case 0:
	case 1:
	{
		if (m_usb_reply.empty())
			return 0;
		const u8 data = m_usb_reply.front();
		if (!machine().side_effects_disabled())
		{
			m_usb_reply.pop_front();
			if (m_usb_body)
				m_usb_body--;
			else if (BIT(data, 6) && !BIT(data, 7))
				m_usb_body = (data & 0x1f) + 1;
			usb_irq();
		}
		return data;
	}
	case 2:
		if (m_usb_ack && !machine().side_effects_disabled())
		{
			m_usb_ack = false;
			usb_irq();
		}
		return (m_usb_body ? 0x06 : 0x00) | (m_usb_reply.empty() ? 0x02 : 0x00);
	}
	return 0;
}

void varios_state::usb_w(offs_t offset, u8 data)
{
	if (offset == 1)
	{
		m_usb_tag = data >> 6;
		m_usb_count = m_usb_tag == 1 ? (data & 0x1f) + 1 : 0;
		m_usb_got = 0;
		m_usb_ack = true;
		usb_irq();
		LOGMASKED(LOG_USB, "%s: usb message %02x\n", machine().describe_context(), data);
		return;
	}
	if (offset != 0 || m_usb_got >= m_usb_count)
		return;
	m_usb_message[m_usb_got++] = data;
	if (m_usb_got == m_usb_count)
		usb_message();
}

void varios_state::usb_message()
{
	const u16 address = m_usb_message[1] | m_usb_message[2] << 8;
	if (BIT(m_usb_message[0], 7))
	{
		for (int i = 3; i < m_usb_count; i++)
			m_usb_ram[u16(address + i - 3)] = m_usb_message[i];
		LOGMASKED(LOG_USB, "usb write %04x, %d bytes\n", address, m_usb_count - 3);
		return;
	}
	const int length = std::clamp<int>(m_usb_message[3], 1, 32);
	LOGMASKED(LOG_USB, "usb read %04x, %d bytes\n", address, length);
	m_usb_reply.push_back(0x40 | (length - 1));
	for (int i = 0; i < length; i++)
		m_usb_reply.push_back(m_usb_ram[u16(address + i)]);
	usb_irq();
}

u64 varios_state::porta_r()
{
	u64 data = vsynth_base_state::porta_r() & ~u64(0x0100);
	if (!BIT(m_porta, 15) && !BIT(m_porta, 12) && !machine().side_effects_disabled())
		data |= u64(BIT(BIT(m_porta, 13) ? m_lcdc->control_r() : m_lcdc->data_r(), 7)) << 8;
	return data;
}

void varios_state::sub_message(const u8 *message)
{
	if (message[0] == 0xf0 && message[2] == 0x05)
		for (int row = 0; row < 8; row++)
			for (int bit = 0; bit < 8; bit++)
				if (BIT(sub_switch_row(row), bit))
					sub_send(0x91, row, bit, 0x00);
	vsynth_base_state::sub_message(message);
}

void varios_state::porta_w(u64 data)
{
	const u16 old = m_porta;
	vsynth_base_state::porta_w(data);
	if (BIT(m_porta, 15) && !BIT(old, 12) && BIT(m_porta, 12))
	{
		LOGMASKED(LOG_LCD, "%s: lcd %s %02x\n", machine().describe_context(), BIT(m_porta, 13) ? "command" : "data", m_lcd_data);
		if (BIT(m_porta, 13))
			m_lcdc->control_w(m_lcd_data);
		else
			m_lcdc->data_w(m_lcd_data);
	}
}

u64 varios_state::flash_r(offs_t offset, u64 mem_mask)
{
	u64 data = 0;
	for (int i = 0; i < 4; i++)
		if (u16(mem_mask >> (16 * i)))
			data |= u64(m_flash->read(offset * 4 + i)) << (16 * i);
	return data;
}

void varios_state::flash_w(offs_t offset, u64 data, u64 mem_mask)
{
	for (int i = 0; i < 4; i++)
		if (u16(mem_mask >> (16 * i)))
			m_flash->write(offset * 4 + i, u16(data >> (16 * i)));
}

void varios_state::lcd_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x30, 0x40, 0xd0));
	palette.set_pen_color(1, rgb_t(0xf0, 0xf8, 0xff));
}

HD44780_PIXEL_UPDATE(varios_state::lcd_pixel_update)
{
	if (x < 5 && y < 8 && line < 2 && pos < 16)
		bitmap.pix(line * 9 + y, pos * 6 + x) = state;
}

class vsynthxt_state : public vsynth_base_state
{
public:
	vsynthxt_state(const machine_config &mconfig, device_type type, const char *tag)
		: vsynth_base_state(mconfig, type, tag)
		, m_uart(*this, "uart")
		, m_leds(*this, XT_LED_NAMES)
	{
		m_card_detect = 0x0200;
		m_poweron_switches = XT_POWERON_SWITCHES;
		m_led_positions = XT_LED_POSITIONS;
	}

	void vsynthxt(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	virtual u16 sub_analog(int number) const override;
	virtual void sub_led_w(int position, int state) override { m_leds[position] = state; }

private:
	void main_map(address_map &map) ATTR_COLD;

	u8 lcdc_r(offs_t offset);
	void lcdc_w(offs_t offset, u8 data);
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	void uart_w(offs_t offset, u8 data);

	required_device<ns16550_device> m_uart;
	output_finder<std::size(XT_LED_NAMES)> m_leds;

	std::unique_ptr<u8[]> m_lcd_vram;
	u8 m_lcd_regs[0x20];
	u8 m_lcd_lut[0x100][3];
	u8 m_lcd_lut_index;
	u8 m_lcd_lut_phase;
};

void vsynthxt_state::machine_start()
{
	vsynth_base_state::machine_start();
	m_lcd_vram = std::make_unique<u8[]>(LCD_VRAM_SIZE);
	std::fill_n(&m_lcd_vram[0], LCD_VRAM_SIZE, 0);
	std::fill(std::begin(m_lcd_regs), std::end(m_lcd_regs), 0);
	std::fill_n(&m_lcd_lut[0][0], 0x300, 0);
	m_lcd_lut_index = 0;
	m_lcd_lut_phase = 0;
	save_pointer(NAME(m_lcd_vram), LCD_VRAM_SIZE);
	save_item(NAME(m_lcd_regs));
	save_item(NAME(m_lcd_lut));
	save_item(NAME(m_lcd_lut_index));
	save_item(NAME(m_lcd_lut_phase));
}

static constexpr s8 CARD_ATA_REG[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 0, -1, -1, -1, -1, 1, 14, 15 };

u8 vsynth_base_state::card_reg_r(int reg)
{
	const int index = CARD_ATA_REG[reg & 15];
	return index < 0 ? 0xff : u8(m_card->read_memory(index, 0x00ff));
}

void vsynth_base_state::card_reg_w(int reg, u8 data)
{
	const int index = CARD_ATA_REG[reg & 15];
	if (index >= 0)
		m_card->write_memory(index, data, 0x00ff);
}

u16 vsynth_base_state::card_r(offs_t offset, u16 mem_mask)
{
	const u16 data = card_space_r(offset, mem_mask);
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_CARD, "%s: card %x read %07x = %04x & %04x\n", machine().describe_context(), m_maincpu->pcmcia_space(), offset << 1, data, mem_mask);
	return data;
}

u16 vsynth_base_state::card_space_r(offs_t offset, u16 mem_mask)
{
	const u32 space = m_maincpu->pcmcia_space() & 7;
	if (space >= 6)
		return m_card->read_reg(offset, mem_mask);
	if (!space)
		return 0xffff;

	const int reg = (offset << 1) & 15;
	if (mem_mask == 0xffff && !(reg & 7))
		return m_card->read_memory(0, 0xffff);
	u16 data = 0xffff;
	if (ACCESSING_BITS_0_7)
		data = (data & 0xff00) | card_reg_r(reg);
	if (ACCESSING_BITS_8_15)
		data = (data & 0x00ff) | card_reg_r(reg | 1) << 8;
	return data;
}

void vsynth_base_state::card_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOGMASKED(LOG_CARD, "%s: card %x write %07x = %04x & %04x\n", machine().describe_context(), m_maincpu->pcmcia_space(), offset << 1, data, mem_mask);
	const u32 space = m_maincpu->pcmcia_space() & 7;
	if (space >= 6)
		m_card->write_reg(offset, data, mem_mask);
	else if (space)
	{
		const int reg = (offset << 1) & 15;
		if (mem_mask == 0xffff && !(reg & 7))
			m_card->write_memory(0, data, 0xffff);
		else
		{
			if (ACCESSING_BITS_0_7)
				card_reg_w(reg, data);
			if (ACCESSING_BITS_8_15)
				card_reg_w(reg | 1, data >> 8);
		}
	}
}

void vsynthxt_state::machine_reset()
{
	vsynth_base_state::machine_reset();
	std::fill(std::begin(m_lcd_regs), std::end(m_lcd_regs), 0);
	m_lcd_lut_index = 0;
	m_lcd_lut_phase = 0;
}

u8 vsynthxt_state::lcdc_r(offs_t offset)
{
	if (offset < LCD_VRAM_SIZE)
		return m_lcd_vram[offset];
	if (offset < LCD_REGS)
		return 0xff;
	const u8 reg = offset & 0x1f;
	switch (reg)
	{
	case 0x00:
		return LCD_REVISION;
	case 0x15:
		return m_lcd_lut_index;
	case 0x17:
		return m_lcd_lut[m_lcd_lut_index][m_lcd_lut_phase] << 4;
	default:
		return m_lcd_regs[reg];
	}
}

void vsynthxt_state::lcdc_w(offs_t offset, u8 data)
{
	if (offset < LCD_VRAM_SIZE)
	{
		m_lcd_vram[offset] = data;
		return;
	}
	if (offset < LCD_REGS)
		return;
	const u8 reg = offset & 0x1f;
	LOGMASKED(LOG_LCD, "%s: lcd reg %02x = %02x\n", machine().describe_context(), reg, data);
	m_lcd_regs[reg] = data;
	switch (reg)
	{
	case 0x15:
		m_lcd_lut_index = data;
		m_lcd_lut_phase = 0;
		break;
	case 0x17:
		m_lcd_lut[m_lcd_lut_index][m_lcd_lut_phase] = data >> 4;
		if (++m_lcd_lut_phase == 3)
		{
			m_lcd_lut_phase = 0;
			m_lcd_lut_index++;
		}
		break;
	}
}

void vsynthxt_state::uart_w(offs_t offset, u8 data)
{
	// the XR16L580 raises THRE when IER's ETBEI is set, not again when the same IER is rewritten
	if (offset == 1 && !BIT(m_uart->ins8250_r(3), 7) && m_uart->ins8250_r(1) == data)
		return;
	if (offset == 0 && !BIT(m_uart->ins8250_r(3), 7))
		LOGMASKED(LOG_TUSB, "%s: to the TUSB3200 %02x\n", machine().describe_context(), data);
	m_uart->ins8250_w(offset, data);
}

u32 vsynthxt_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (BIT(m_lcd_regs[0x02], 3) || (m_lcd_regs[0x03] & 3) != 3)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}
	const int bpp = 1 << (m_lcd_regs[0x02] >> 6);
	const int width = (m_lcd_regs[0x04] + 1) * 8;
	const u32 start = (m_lcd_regs[0x0c] | m_lcd_regs[0x0d] << 8 | BIT(m_lcd_regs[0x10], 0) << 16) * 2;
	const u32 stride = width * bpp / 8 + m_lcd_regs[0x11] * 2;
	rgb_t pens[0x100];
	for (int i = 0; i < 0x100; i++)
		pens[i] = rgb_t(pal4bit(m_lcd_lut[i][0]), pal4bit(m_lcd_lut[i][1]), pal4bit(m_lcd_lut[i][2]));
	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		u32 *const dest = &bitmap.pix(y);
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
		{
			const u32 bit = x * bpp;
			const u8 byte = m_lcd_vram[(start + y * stride + bit / 8) % LCD_VRAM_SIZE];
			const u8 pixel = (byte >> (8 - bpp - bit % 8)) & ((1 << bpp) - 1);
			dest[x] = pens[pixel];
		}
	}
	return 0;
}

void vsynth_base_state::machine_start()
{
	m_midi_rx_timer = timer_alloc(FUNC(vsynth_base_state::midi_rx_bit), this);
	m_midi_tx_timer = timer_alloc(FUNC(vsynth_base_state::midi_tx_bit), this);
	m_sub_tx_timer = timer_alloc(FUNC(vsynth_base_state::sub_tx), this);
	m_sub_scan_timer = timer_alloc(FUNC(vsynth_base_state::sub_scan), this);
	m_sub_blink_timer = timer_alloc(FUNC(vsynth_base_state::sub_blink), this);
	m_sub_scan_timer->adjust(SUB_SCAN, 0, SUB_SCAN);
	m_sub_blink_timer->adjust(SUB_BLINK, 0, SUB_BLINK);
	m_beep_timer = timer_alloc(FUNC(vsynth_base_state::beep_off), this);
	m_sub_blink = false;
	std::fill(std::begin(m_sub_leds), std::end(m_sub_leds), 0);
	save_item(NAME(m_sub_message));
	save_item(NAME(m_sub_count));
	save_item(NAME(m_sub_reports));
	save_item(NAME(m_sub_poweron));
	save_item(NAME(m_sub_switches));
	save_item(NAME(m_sub_analog));
	save_item(NAME(m_sub_dial));
	save_item(NAME(m_sub_touch_on));
	save_item(NAME(m_sub_touch_xy));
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
	save_item(NAME(m_card_cd));
}

void vsynth_state::machine_start()
{
	vsynth_base_state::machine_start();
	save_item(NAME(m_sub_keys));
	save_item(NAME(m_sub_pad_on));
	save_item(NAME(m_sub_pad_xy));
	save_item(NAME(m_lcdenb));
}

void vsynth_base_state::machine_reset()
{
	m_nand_ctrl = 0;
	m_sub_count = 4;
	m_sub_tx_queue.clear();
	m_sub_tx_timer->adjust(attotime::never);
	m_sub_reports = false;
	m_sub_poweron = true;
	sub_snapshot();
	for (int i = 0; i < 64; i++)
	{
		m_sub_leds[i] = 0;
		sub_led(i);
	}
	m_beeper->set_state(0);
	m_beep_timer->adjust(attotime::never);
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


u64 vsynth_base_state::nand_data_r(offs_t offset, u64 mem_mask)
{
	u64 data = 0;
	for (int i = 0; i < 8; i++)
		if (u8(mem_mask >> (8 * i)))
			data |= u64(m_nand->data_r()) << (8 * i);
	return data;
}

void vsynth_base_state::nand_data_w(offs_t offset, u64 data, u64 mem_mask)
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

void vsynth_base_state::nand_ctrl_w(u8 data)
{
	LOGMASKED(LOG_NAND, "%s: nand control %02x\n", machine().describe_context(), data);
	m_nand_ctrl = data;
}


void vsynth_base_state::latch_w(u8 data)
{
	if (data != m_latch)
		LOGMASKED(LOG_LATCH, "%s: latch %02x\n", machine().describe_context(), data);
	m_latch = data;
}


void vsynth_base_state::sub_w(u8 data)
{
	if (BIT(data, 7))
		m_sub_count = 0;
	if (m_sub_count < 4)
		m_sub_message[m_sub_count++] = data;
	if (m_sub_count == 4)
		sub_message(m_sub_message);
}

void vsynth_base_state::sub_message(const u8 *message)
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
		m_sub_reports = (message[2] & 0x1e) != 0;
		if (m_sub_reports)
			sub_snapshot();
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

	case 0xa5:
		if (message[1] < 40)
		{
			const u16 value = sub_analog(message[1]);
			sub_send(0xb5, message[1], value & 0x3f, value >> 6);
		}
		break;

	case 0x96:
		if (const u16 tone = (message[1] & 0x7f) << 9 | (message[2] & 0x7f) << 2 | (message[3] & 3))
			m_beeper->set_clock((BEEP_TONE_CLOCK + tone / 2) / tone);
		m_beeper->set_state(1);
		m_beep_timer->adjust(BEEP_LENGTH);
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

TIMER_CALLBACK_MEMBER(vsynth_base_state::beep_off)
{
	m_beeper->set_state(0);
}

void vsynth_base_state::sub_send(u8 b0, u8 b1, u8 b2, u8 b3)
{
	LOGMASKED(LOG_SUB, "sub report %02x %02x %02x %02x\n", b0, b1, b2, b3);
	m_sub_tx_queue.insert(m_sub_tx_queue.end(), { b0, b1, b2, b3 });
	if (m_sub_tx_timer->expire().is_never())
		m_sub_tx_timer->adjust(attotime::zero);
}

TIMER_CALLBACK_MEMBER(vsynth_base_state::sub_tx)
{
	if (m_sub_tx_queue.empty())
	{
		m_sub_tx_timer->adjust(attotime::never);
		return;
	}
	address_space &space = m_maincpu->space(AS_PROGRAM);
	const u32 divider = (32 << (2 * (space.read_word(0xffe80000) & 3))) * (space.read_byte(0xffe80004) + 1);
	const attotime character = attotime::from_hz(MAIN_CLOCK * 3) * divider * 10;
	if (BIT(space.read_word(0xffe80008), 4) && (space.read_word(0xffe8001c) & 0x1f) < 16)
	{
		m_maincpu->scif_rx_w(m_sub_tx_queue.front());
		m_sub_tx_queue.pop_front();
	}
	m_sub_tx_timer->adjust(character);
}

u8 vsynth_base_state::sub_switch_row(int row) const
{
	u8 lines = m_switches[row]->read();
	if (m_sub_poweron)
		lines |= m_poweron_switches[(m_config->read() >> 4) & 7][row];
	return lines;
}

u16 vsynth_base_state::sub_analog(int number) const
{
	if (!m_analog[number])
		return 0;
	return std::min<u32>(m_analog[number]->read(), 100) * 0x3ff / 100;
}

u16 vsynthxt_state::sub_analog(int number) const
{
	if (number == 11)
		return 0x3ff;
	if (!m_analog[number])
		return 0;
	return std::min<u32>(m_analog[number]->read(), 100) * 0x7f / 100;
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
		if (number >= 12)
			return std::min<u32>(value, 100) * 0x7f / 100;
		return vsynth_base_state::sub_analog(number);
	}
}

void vsynth_base_state::sub_snapshot()
{
	for (int row = 0; row < 8; row++)
		m_sub_switches[row] = m_switches[row]->read();
	for (int number = 0; number < 40; number++)
		m_sub_analog[number] = sub_analog(number);
	m_sub_dial = m_dial->read();
	m_sub_touch_on = false;
	for (int i = 0; i < 2; i++)
		m_sub_touch_xy[i] = m_touch[i]->read();
}

void vsynth_state::sub_snapshot()
{
	vsynth_base_state::sub_snapshot();
	m_sub_keys = m_keys[0]->read() | u64(m_keys[1]->read()) << 32;
	m_sub_pad_on = false;
	m_sub_pad_xy[0] = m_sub_pad_xy[1] = 0;
}

void vsynth_base_state::sub_xy(int path, required_ioport_array<3> &port, bool &on, u16 *xy)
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

TIMER_CALLBACK_MEMBER(vsynth_base_state::sub_scan)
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
	sub_scan_more();
}

void vsynth_state::sub_scan_more()
{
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

	const bool on = BIT(m_pad[2]->read(), 0);
	const u16 across = on ? pad_raw(PAD_ACROSS, m_pad[0]->read() & 0x3ff) : 0;
	const u16 up = on ? pad_raw(PAD_UP, 0x3ff - (m_pad[1]->read() & 0x3ff)) : 0;
	if (on == m_sub_pad_on && (!on || (across == m_sub_pad_xy[0] && up == m_sub_pad_xy[1])))
		return;
	m_sub_pad_on = on;
	m_sub_pad_xy[0] = across;
	m_sub_pad_xy[1] = up;
	sub_send(0x94, 4, across & 0x3f, across >> 6);
	sub_send(0x94, 5, up & 0x3f, up >> 6);
}

u16 vsynth_state::pad_raw(const pad_axis &axis, int place)
{
	const int edge = 0x3ff / 20, half = 0x3ff / 2;
	const int raw = place < half
			? axis.middle - (axis.middle - axis.low) * (half - place) / (half - edge)
			: axis.middle + (axis.high - axis.middle) * (place - half) / (0x3ff - edge - half);
	return std::max(raw - PAD_ADDED, 1);
}

void vsynth_base_state::sub_led(int position)
{
	if (!BIT(m_led_positions, position))
		return;
	const u8 state = m_sub_leds[position];
	sub_led_w(std::popcount(m_led_positions & ((u64(1) << position) - 1)), state == 3 ? m_sub_blink : state != 0);
}

TIMER_CALLBACK_MEMBER(vsynth_base_state::sub_blink)
{
	m_sub_blink = !m_sub_blink;
	for (int i = 0; i < 64; i++)
		if (m_sub_leds[i] == 3)
			sub_led(i);
}


void vsynth_base_state::midi_rxd_w(int state)
{
	m_midi_rxd = state;
	if (m_midi_rx_bit < 0 && !state)
	{
		m_midi_rx_bit = 0;
		m_midi_rx_data = 0;
		m_midi_rx_timer->adjust(attotime::from_hz(31250) * 3 / 2);
	}
}

TIMER_CALLBACK_MEMBER(vsynth_base_state::midi_rx_bit)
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

void vsynth_base_state::midi_tx_w(u8 data)
{
	m_midi_tx_queue.push_back(data);
	if (m_midi_tx_bit < 0)
	{
		m_midi_tx_bit = 0;
		m_midi_tx_timer->adjust(attotime::zero);
	}
}

TIMER_CALLBACK_MEMBER(vsynth_base_state::midi_tx_bit)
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


u64 vsynth_base_state::porta_r()
{
	return (0x4100 & ~m_card_detect) | (m_card_cd ? m_card_detect : 0);
}

void vsynth_base_state::porta_w(u64 data)
{
	if (u16(data) != m_porta)
		LOGMASKED(LOG_PORT, "%s: port A %04x (control %06x)\n", machine().describe_context(), u16(data), u32(data >> 16));
	m_porta = u16(data);
}


u64 vsynth_base_state::portb_r()
{
	return m_eeprom->read_sda() << 1;
}

void vsynth_base_state::portb_w(u64 data)
{
	const u32 control = data >> 16;
	m_eeprom->write_scl(BIT(data, 0));
	m_eeprom->write_sda(((control >> 2) & 3) == 1 ? BIT(data, 1) : 1);
}


void vsynth_base_state::esp_w(offs_t offset, u8 data)
{
	m_ppc->update();
	if ((offset & 0x3fff) >= 0x2000)
		LOGMASKED(LOG_ESP, "%s: esp %04x = %02x\n", machine().describe_context(), offset, data);
	else
		LOGMASKED(LOG_ESP, "esp word %04x = %02x\n", offset, data);
	m_esp->host_w(offset, data);
}

void vsynth_base_state::common_map(address_map &map)
{
	map(0x10000000, 0x10003fff).r(m_esp, FUNC(roland_esp_device::host_r)).w(FUNC(vsynth_base_state::esp_w));
	map(0x12000000, 0x12000007).rw(FUNC(vsynth_base_state::nand_data_r), FUNC(vsynth_base_state::nand_data_w));
	map(0x13000000, 0x13000000).w(FUNC(vsynth_base_state::nand_ctrl_w));
	map(0x14000000, 0x17ffffff).rw(FUNC(vsynth_base_state::card_r), FUNC(vsynth_base_state::card_w));
}

void vsynth_state::main_map(address_map &map)
{
	common_map(map);
	map(0x00000000, 0x003fffff).rw(FUNC(vsynth_state::flash_r), FUNC(vsynth_state::flash_w));
	map(0x02000000, 0x02007fff).rw(FUNC(vsynth_state::lcdc_r), FUNC(vsynth_state::lcdc_w));
	map(0x04000000, 0x0400007f).lrw16(
			NAME([this] (offs_t offset) -> u16 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_USB, "%s: usb read %02x\n", machine().describe_context(), offset << 1); return 0; }),
			NAME([this] (offs_t offset, u16 data) { LOGMASKED(LOG_USB, "%s: usb write %02x = %04x\n", machine().describe_context(), offset << 1, data); }));
	map(0x08000000, 0x0803ffff).m(m_ppc, FUNC(tc200e06_device::map));
	map(0x0c000000, 0x0fffffff).ram().share(m_sdram);
	map(0x11000000, 0x11000000).w(FUNC(vsynth_state::latch_w));
	map(0x18000000, 0x1bffffff).lrw8(
			NAME([this] (offs_t offset) -> u8 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_UNKNOWN, "%s: area 6 read %07x\n", machine().describe_context(), offset); return 0xff; }),
			NAME([this] (offs_t offset, u8 data) { LOGMASKED(LOG_UNKNOWN, "%s: area 6 write %07x = %02x\n", machine().describe_context(), offset, data); }));
}

void vsynthxt_state::main_map(address_map &map)
{
	common_map(map);
	map(0x00000000, 0x007fffff).rom().region("flash", 0);
	map(0x02000000, 0x0200007f).lrw16(
			NAME([this] (offs_t offset) -> u16 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_USB, "%s: usb read %02x\n", machine().describe_context(), offset << 1); return 0; }),
			NAME([this] (offs_t offset, u16 data) { LOGMASKED(LOG_USB, "%s: usb write %02x = %04x\n", machine().describe_context(), offset << 1, data); }));
	map(0x04000000, 0x0403ffff).m(m_ppc, FUNC(tc200e06_device::map));
	map(0x08000000, 0x0fffffff).ram().share(m_sdram);
	map(0x11000000, 0x11000007).r(m_uart, FUNC(ns16550_device::ins8250_r)).w(FUNC(vsynthxt_state::uart_w));
	map(0x13800000, 0x13800000).lw8(NAME([this] (u8 data) { LOGMASKED(LOG_LATCH, "%s: latch 2 %02x\n", machine().describe_context(), data); }));
	map(0x18000000, 0x1801ffff).mirror(0x03fe0000).rw(FUNC(vsynthxt_state::lcdc_r), FUNC(vsynthxt_state::lcdc_w));
}

void varios_state::main_map(address_map &map)
{
	common_map(map);
	map(0x00000000, 0x003fffff).rw(FUNC(varios_state::flash_r), FUNC(varios_state::flash_w));
	map(0x04000000, 0x0400007f).lrw16(
			NAME([this] (offs_t offset) -> u16 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_USB, "%s: usb read %02x\n", machine().describe_context(), offset << 1); return 0; }),
			NAME([this] (offs_t offset, u16 data) { LOGMASKED(LOG_USB, "%s: usb write %02x = %04x\n", machine().describe_context(), offset << 1, data); }));
	map(0x08000000, 0x0803ffff).m(m_ppc, FUNC(tc200e06_device::map));
	map(0x0c000000, 0x0fffffff).ram().share(m_sdram);
	map(0x11000000, 0x11000002).rw(FUNC(varios_state::usb_r), FUNC(varios_state::usb_w));
	map(0x13800000, 0x13800000).lw8(NAME([this] (u8 data) { m_lcd_data = data; }));
	map(0x18000000, 0x1bffffff).lrw8(
			NAME([this] (offs_t offset) -> u8 { if (!machine().side_effects_disabled()) LOGMASKED(LOG_UNKNOWN, "%s: area 6 read %07x\n", machine().describe_context(), offset); return 0xff; }),
			NAME([this] (offs_t offset, u8 data) { LOGMASKED(LOG_UNKNOWN, "%s: area 6 write %07x = %02x\n", machine().describe_context(), offset, data); }));
}

void vsynth_base_state::io_map(address_map &map)
{
	map(SH4_IOPORT_16, SH4_IOPORT_16 + 7).rw(FUNC(vsynth_base_state::porta_r), FUNC(vsynth_base_state::porta_w));
	map(SH4_IOPORT_4, SH4_IOPORT_4 + 7).rw(FUNC(vsynth_base_state::portb_r), FUNC(vsynth_base_state::portb_w));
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
	PORT_BIT(0xff, 0x00, IPT_POSITIONAL) PORT_NAME("Value Dial") PORT_POSITIONS(256) PORT_WRAPS PORT_SENSITIVITY(15) PORT_KEYDELTA(1)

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


static INPUT_PORTS_START( vsynthxt )
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("V-Card")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Preview")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Key Pad")
	PORT_BIT(0xf8, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("7") PORT_CODE(KEYCODE_7_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("8") PORT_CODE(KEYCODE_8_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("9") PORT_CODE(KEYCODE_9_PAD)
	PORT_BIT(0xf8, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("4") PORT_CODE(KEYCODE_4_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("5") PORT_CODE(KEYCODE_5_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("6") PORT_CODE(KEYCODE_6_PAD)
	PORT_BIT(0xf8, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1") PORT_CODE(KEYCODE_1_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("2") PORT_CODE(KEYCODE_2_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("3") PORT_CODE(KEYCODE_3_PAD)
	PORT_BIT(0xf8, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("0") PORT_CODE(KEYCODE_0_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank Down")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Bank Up")
	PORT_BIT(0xf8, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW5")
	PORT_BIT(0x0f, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mode")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ctrl")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW6")
	PORT_BIT(0x07, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Enter")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Up")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Inc")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW7")
	PORT_BIT(0x07, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Down")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("AN2")
	PORT_ADJUSTER(50, "CTRL 1")

	PORT_START("AN3")
	PORT_ADJUSTER(50, "CTRL 2")

	PORT_START("AN4")
	PORT_ADJUSTER(50, "CTRL 3")

	PORT_START("AN5")
	PORT_ADJUSTER(50, "CTRL 4")

	PORT_START("AN6")
	PORT_ADJUSTER(50, "CTRL 5")

	PORT_START("AN7")
	PORT_ADJUSTER(50, "CTRL 6")

	PORT_START("AN8")
	PORT_ADJUSTER(50, "CTRL 7")

	PORT_START("AN9")
	PORT_ADJUSTER(50, "CTRL 8")

	PORT_START("AN10")
	PORT_ADJUSTER(50, "LCD Contrast")

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_POSITIONAL) PORT_NAME("Value Dial") PORT_POSITIONS(256) PORT_WRAPS PORT_SENSITIVITY(15) PORT_KEYDELTA(1)

	PORT_START("TOUCH_X")
	PORT_BIT(0x1ff, 160, IPT_LIGHTGUN_X) PORT_NAME("Touch Panel X") PORT_CROSSHAIR(X, 1.0, 0.0, 0) PORT_MINMAX(0, 319) PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("TOUCH_Y")
	PORT_BIT(0x0ff, 120, IPT_LIGHTGUN_Y) PORT_NAME("Touch Panel Y") PORT_CROSSHAIR(Y, 1.0, 0.0, 0) PORT_MINMAX(0, 239) PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("TOUCH")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_BUTTON1) PORT_NAME("Touch Panel")

	PORT_START("CONFIG")
	PORT_CONFNAME(0x70, 0x00, "Held at Power-On")
	PORT_CONFSETTING(0x00, "Nothing")
	PORT_CONFSETTING(0x10, "[1] (Program Updater)")
	PORT_CONFSETTING(0x20, "[1] [V-CARD] [PREVIEW]")
	PORT_CONFSETTING(0x30, "[PREVIEW] [BANK-] (Test Mode)")
INPUT_PORTS_END


static INPUT_PORTS_START( varios )
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Menu")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Enter (Value Push)")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Volume Push")

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right")

	PORT_START("SW2")
	PORT_START("SW3")
	PORT_START("SW4")
	PORT_START("SW5")
	PORT_START("SW6")
	PORT_START("SW7")

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_POSITIONAL) PORT_NAME("Value Dial") PORT_POSITIONS(256) PORT_WRAPS PORT_SENSITIVITY(15) PORT_KEYDELTA(1)

	PORT_START("TOUCH_X")
	PORT_START("TOUCH_Y")
	PORT_START("TOUCH")

	PORT_START("CONFIG")
	PORT_CONFNAME(0x70, 0x00, "Held at Power-On")
	PORT_CONFSETTING(0x00, "Nothing")
	PORT_CONFSETTING(0x10, "[MENU] [<CURSOR] (Select Program)")
	PORT_CONFSETTING(0x20, "[MENU] [<CURSOR] [VOLUME] (Flash ROM over USB)")
	PORT_CONFSETTING(0x30, "[MENU] [<CURSOR] [ENTER] (PC Card over USB)")
	PORT_CONFSETTING(0x40, "[MENU] [EXIT]")
	PORT_CONFSETTING(0x50, "[EXIT] [CURSOR>] (EEPROM initialise)")
INPUT_PORTS_END


static void vsynth_cards(device_slot_interface &device)
{
	device.option_add("cf", ATA_FLASH_PCCARD);
}

void vsynth_base_state::vsynth_common(machine_config &config)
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
	m_maincpu->set_addrmap(AS_IO, &vsynth_base_state::io_map);
	m_maincpu->scif_tx_callback().set(FUNC(vsynth_base_state::sub_w));
	m_maincpu->sci_tx_callback().set(FUNC(vsynth_base_state::midi_tx_w));

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(FUNC(vsynth_base_state::midi_rxd_w));
	MIDI_PORT(config, m_mdout, midiout_slot, "midiout");

	ROLAND_ESP(config, m_esp, 67.7376_MHz_XTAL);
	m_esp->set_eram_size(0x40000);

	TC200E06(config, m_ppc, 67.7376_MHz_XTAL / 1536);
	m_ppc->dreq_callback<0>().set(m_maincpu, FUNC(sh7750r_device::dreq_w<0>));
	m_ppc->dreq_callback<1>().set(m_maincpu, FUNC(sh7750r_device::dreq_w<1>));
	m_ppc->trs_callback().set([this] (offs_t offset, u32 data) { m_esp->tr_w(0x20 + 2 * offset, s32(data)); });
	m_ppc->frame_callback().set([this] (int state) { if (!state) m_esp->run_frame(); });
	m_ppc->trr_callback().set([this] (offs_t offset) { return u32(m_esp->tr_r(offset < 8 ? 0x90 + 2 * offset : 0xa0 + 2 * (offset - 8))); });

	SPEAKER(config, "speaker", 2).front();

	PCCARD_SLOT(config, m_card, vsynth_cards, nullptr);
	m_card->cd1().set([this] (int state) { m_card_cd = state; });

	BEEP(config, m_beeper, 0);
	m_beeper->add_route(ALL_OUTPUTS, "beep", 0.25);
	SPEAKER(config, "beep").front_center();
}

void vsynth_state::vsynth(machine_config &config)
{
	vsynth_common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &vsynth_state::main_map);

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

	config.set_default_layout(layout_roland_vsynth);

	for (int i = 0; i < 2; i++)
	{
		FILTER_RC(config, m_outcap[i]).set_rc(filter_rc_device::HIGHPASS, RES_2_PARALLEL(RES_K(10), RES_K(5.6)), 0, 0, CAP_U(100));
		m_ppc->add_route(i, m_outcap[i], 1.0);
		m_outcap[i]->add_route(ALL_OUTPUTS, "speaker", 1.0, i);
	}
}

void vsynthxt_state::vsynthxt(machine_config &config)
{
	vsynth_common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &vsynthxt_state::main_map);

	TOSHIBA_TC58DVM92A1(config, m_nand);
	I2C_24C08(config, m_eeprom);

	m_esp->set_external_sync(true);

	NS16550(config, m_uart, 6_MHz_XTAL);
	m_uart->out_int_callback().set_inputline(m_maincpu, SH4_IRL2);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(320, 240);
	screen.set_visarea_full();
	screen.set_screen_update(FUNC(vsynthxt_state::screen_update));

	config.set_default_layout(layout_roland_vsynthxt);

	m_ppc->add_route(0, "speaker", 1.0, 0);
	m_ppc->add_route(1, "speaker", 1.0, 1);
}


void varios_state::varios(machine_config &config)
{
	vsynth_common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &varios_state::main_map);

	SHARP_LH28F320BF(config, m_flash);
	SAMSUNG_K9F5608U0B(config, m_nand);
	I2C_24C32(config, m_eeprom);

	m_esp->set_external_sync(true);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(16 * 6 - 1, 2 * 9 - 1);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(hd44780_device::screen_update));
	screen.set_palette("palette");
	PALETTE(config, "palette", FUNC(varios_state::lcd_palette), 2);

	HD44780(config, m_lcdc, 270'000);
	m_lcdc->set_lcd_size(2, 16);
	m_lcdc->set_pixel_update_cb(FUNC(varios_state::lcd_pixel_update));

	m_ppc->add_route(0, "speaker", 1.0, 0);
	m_ppc->add_route(1, "speaker", 1.0, 1);
}


ROM_START( vsynth )
	ROM_REGION16_LE( 0x400000, "flash", 0 )
	ROM_LOAD( "v-synth_2.00.ic21", 0x000000, 0x400000, CRC(b7d681c7) SHA1(213eaa993809ef1fbc73f45033163d763dac759f) )

	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_LOAD( "k9f5608u0b.ic509", 0x000000, 0x2100000, CRC(25b257eb) SHA1(7ba33d5051f061f333163a38897b78f7854d4628) )

	ROM_REGION( 0x18000, "subcpu", 0 )
	ROM_LOAD( "hd6433061g45.ic2", 0x00000, 0x18000, NO_DUMP )
ROM_END

// the 2.00 program with version 1's factory waves and patches, from Roland's version 1 compatibility update
ROM_START( vsynthv1 )
	ROM_REGION16_LE( 0x400000, "flash", 0 )
	ROM_LOAD( "v-synth_2.00.ic21", 0x000000, 0x400000, CRC(b7d681c7) SHA1(213eaa993809ef1fbc73f45033163d763dac759f) )

	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_LOAD( "k9f5608u0b.ic509", 0x000000, 0x2100000, CRC(2b1c228f) SHA1(f0d22dc056ea2c7c1c129099f93a939afec15a51) )

	ROM_REGION( 0x18000, "subcpu", 0 )
	ROM_LOAD( "hd6433061g45.ic2", 0x00000, 0x18000, NO_DUMP )
ROM_END

ROM_START( vsynthxt )
	ROM_REGION64_LE( 0x800000, "flash", 0 )
	ROM_LOAD( "v-synth_xt_2.02.ic39", 0x000000, 0x800000, CRC(4dc59baa) SHA1(734d8b486c9efb0dafc67e5d08fee52985463290) )

	ROM_REGION( 0x4200000, "nand", 0 )
	ROM_LOAD( "tc58dvm92a1.ic42", 0x000000, 0x4200000, CRC(0c877e1a) SHA1(00c91ce011aaf0002234d80f0f0e9422e9b48fcc) )

	ROM_REGION( 0x18000, "subcpu", 0 )
	ROM_LOAD( "hd6433061g45.ic19", 0x00000, 0x18000, NO_DUMP )
ROM_END

ROM_START( varios )
	ROM_REGION16_LE( 0x400000, "flash", 0 )
	ROM_LOAD( "varios_1.07.bin", 0x000000, 0x400000, CRC(1bc0cad1) SHA1(58f05fd9dd4515b607f2d7e8c475b2cfb97e107a) )

	ROM_REGION( 0x18000, "subcpu", 0 )
	ROM_LOAD( "subcpu", 0x00000, 0x18000, NO_DUMP )
ROM_END

} // anonymous namespace


SYST( 2003, vsynth,   0,      0, vsynth_state::vsynth,     vsynth,   vsynth_state,   empty_init, "Roland", "V-Synth",    0 )
SYST( 2005, vsynthv1, vsynth, 0, vsynth_state::vsynth,     vsynth,   vsynth_state,   empty_init, "Roland", "V-Synth (version 1 waves)", 0 )
SYST( 2003, varios,   0,      0, varios_state::varios,     varios,   varios_state,   empty_init, "Roland", "VariOS",     MACHINE_NOT_WORKING )
SYST( 2005, vsynthxt, 0,      0, vsynthxt_state::vsynthxt, vsynthxt, vsynthxt_state, empty_init, "Roland", "V-Synth XT", 0 )
