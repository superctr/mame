// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland Fantom-X family (Fantom-XR so far)

    Main board:
    - IC1 HD6417706F133 (SH7706), 16 MHz x 8, big-endian
    - IC19 MBM29LV160BE flash, 2 MB: the boot program (not dumped)
    - IC2/IC6 K4S281632E SDRAM, 16 MB work RAM
    - IC53 TC58DVM82A1 NAND flash, 32 MB: program file and user data
    - IC102 T6TV2TBG-0002 WX tone generator; IC106 64 Mbit effect SDRAM
    - IC28/IC33 (WROM-A) and IC103/IC104 (WROM-B), 128 Mbit wave ROMs
    - IC20/IC24 SDRAM as sample RAM behind the area 2 interface, a DIMM
      slot, six SRX slots
    - IC56 M66291GP USB function controller
    - IC60 AK4527B codec, IC75 UDA1351TS DAC with receiver, IC62 TC9271FS
      transmitter
    - 160 x 48 graphic LCD on the sub board

    00000000-001fffff  boot flash (area 0)
    00800000           NAND control latch: CE, ALE, CLE
    01000000           NAND data
    03000000-0300c000  panel switch rows, four bytes 16 KiB apart
    03800000-03808000  panel LED latches
    08000000-0800000b  sample RAM interface, 32 bits (area 2): index, data, port
    0c000000-0cffffff  SDRAM (area 3)
    10000000-100003ff  WX host windows (area 4)
    10404000-1040407f  M66291 USB controller (area 4), INT0 on IRQ2
    18000000/18004000  LCD controller, command and data (area 6)

    IRQ0 WX.  SCI: MIDI.  Port J: NAND and card ready.

    WX serial pins: SD0, SD1, SD2 to the codec's DAC inputs 1-3, which feed
    DIRECT OUT 2 (no jack on the XR), OUTPUT B and OUTPUT A (MIX) with the
    headphones; SD3 to the digital output; SD4 from the codec's A/D.

    Panel: 18 switches in three active-low rows (the fourth reads open),
    18 LEDs in three latches (bit set = lit), the VALUE dial a quadrature
    pair on SCPDR bits 1 and 3.  The LEDs are outputs led_<name>.

    WX wave space (16-bit cells): 0000000-0ffffff WROM-A (IC28, IC33),
    3000000-3ffffff WROM-B (IC103, IC104); the program probes the SRX slots
    at 4000000, 7000000, 8000000, b000000, c000000 and f000000.

    TODO:
    - the LCD controller's part number, the SRX slots and the DIMM, the
      cards, which of mix cells 2cc-2cf the I/O table puts on which serial
      pin, the sample RAM's size classes beyond 16 MB

    The boot program is not in Roland's updates.  A stand-in boot flash, our
    own code, loads B:\ROLAND\FANX.PRG from the NAND, unpacks it to
    8c040000, enters it at 8c040040 and dispatches interrupts to the handlers
    the program registers by TRAPA #35.

****************************************************************************/

#include "emu.h"

#include "bus/midi/midi.h"
#include "cpu/sh/sh3comn.h"
#include "cpu/sh/sh4.h"
#include "machine/m66291.h"
#include "machine/nandflash.h"
#include "sound/roland_xv.h"
#include "video/st7565.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#define LOG_UNKNOWN (1U << 1)
#define LOG_PORT    (1U << 2)
#define LOG_NAND    (1U << 3)
#define LOG_AREA2    (1U << 4)
#define LOG_USB     (1U << 5)
#define LOG_LCD     (1U << 6)
#define LOG_PANEL   (1U << 7)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

struct led_t
{
	u8 latch;
	u8 bit;
	u8 invert;
};

const led_t s_leds[] =
{
	{ 2, 5, 0 },
	{ 2, 4, 0 },
	{ 2, 3, 0 },
	{ 2, 1, 0 },
	{ 2, 2, 0 },
	{ 1, 5, 0 },
	{ 2, 0, 0 },
	{ 1, 4, 0 },
	{ 1, 3, 0 },
	{ 1, 2, 0 },
	{ 1, 1, 0 },
	{ 1, 0, 0 },
	{ 0, 5, 0 },
	{ 0, 4, 0 },
	{ 0, 3, 0 },
	{ 0, 2, 0 },
	{ 0, 1, 0 },
	{ 0, 0, 0 },
};

constexpr u32 SAMPLE_RAM_BYTES = 0x1000000;

class fantomx_state : public driver_device
{
public:
	fantomx_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_nand(*this, "nand")
		, m_wx(*this, "wx")
		, m_usb(*this, "usb")
		, m_lcdc(*this, "lcdc")
		, m_panel(*this, "ROW%u", 0U)
		, m_encoder(*this, "ENCODER")
		, m_led_midi(*this, "led_midi")
		, m_led_usb(*this, "led_usb")
		, m_led_peak(*this, "led_peak")
		, m_led_menu(*this, "led_menu")
		, m_led_led4(*this, "led_led4")
		, m_led_shift(*this, "led_shift")
		, m_led_led6(*this, "led_led6")
		, m_led_enter(*this, "led_enter")
		, m_led_mode_red(*this, "led_mode_red")
		, m_led_mode_green(*this, "led_mode_green")
		, m_led_group(*this, "led_group")
		, m_led_fx(*this, "led_fx")
		, m_led_arp(*this, "led_arp")
		, m_led_sampling(*this, "led_sampling")
		, m_led_tone_switch1(*this, "led_tone_switch1")
		, m_led_tone_switch2(*this, "led_tone_switch2")
		, m_led_tone_switch3(*this, "led_tone_switch3")
		, m_led_tone_switch4(*this, "led_tone_switch4")
	{
	}

	void fantomxr(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	void main_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;
	void wx_wave_map(address_map &map) ATTR_COLD;

	u8 nand_r();
	void nand_w(u8 data);
	void latch_w(u8 data);
	u32 area2_r(offs_t offset);
	void area2_w(offs_t offset, u32 data, u32 mem_mask);
	void usb_int_w(int state);
	void lcd_palette(palette_device &palette) const ATTR_COLD;
	u8 lcd_r(offs_t offset);
	void lcd_w(offs_t offset, u8 data);
	u64 unknown_r(offs_t offset, u64 mem_mask);
	void unknown_w(offs_t offset, u64 data, u64 mem_mask);
	u64 port_r(offs_t offset, u64 mem_mask);
	void port_w(offs_t offset, u64 data, u64 mem_mask);
	u8 panel_r(offs_t offset);
	void led_w(offs_t offset, u8 data);
	u64 portj_r();
	u64 portsc_r();
	TIMER_CALLBACK_MEMBER(encoder_tick);

	required_device<sh7709_device> m_maincpu;
	required_device<toshiba_tc58dvm82a1_device> m_nand;
	required_device<roland_wx_device> m_wx;
	required_device<m66291_device> m_usb;
	required_device<st7565_device> m_lcdc;
	required_ioport_array<4> m_panel;
	required_ioport m_encoder;
	output_finder<> m_led_midi;
	output_finder<> m_led_usb;
	output_finder<> m_led_peak;
	output_finder<> m_led_menu;
	output_finder<> m_led_led4;
	output_finder<> m_led_shift;
	output_finder<> m_led_led6;
	output_finder<> m_led_enter;
	output_finder<> m_led_mode_red;
	output_finder<> m_led_mode_green;
	output_finder<> m_led_group;
	output_finder<> m_led_fx;
	output_finder<> m_led_arp;
	output_finder<> m_led_sampling;
	output_finder<> m_led_tone_switch1;
	output_finder<> m_led_tone_switch2;
	output_finder<> m_led_tone_switch3;
	output_finder<> m_led_tone_switch4;

	u8 m_latch;
	u8 m_led[4];
	std::unique_ptr<u32 []> m_sample_ram;
	u32 m_sr_index;
	u32 m_sr_reg[16];
	u32 m_sr_buf[128];
	unsigned m_sr_ptr;
	bool m_sr_write;
	void sr_load();
	void sr_store();
	void sr_command(u32 data);
	output_finder<> *m_led_out[18];
	u8 m_enc_phase;
	u8 m_enc_last;
	int m_enc_steps;
	emu_timer *m_enc_timer;
};

void fantomx_state::machine_start()
{
	output_finder<> *const outs[18] = {
		&m_led_midi,
		&m_led_usb,
		&m_led_peak,
		&m_led_menu,
		&m_led_led4,
		&m_led_shift,
		&m_led_led6,
		&m_led_enter,
		&m_led_mode_red,
		&m_led_mode_green,
		&m_led_group,
		&m_led_fx,
		&m_led_arp,
		&m_led_sampling,
		&m_led_tone_switch1,
		&m_led_tone_switch2,
		&m_led_tone_switch3,
		&m_led_tone_switch4
	};
	std::copy(std::begin(outs), std::end(outs), std::begin(m_led_out));
	m_enc_timer = timer_alloc(FUNC(fantomx_state::encoder_tick), this);
	m_enc_timer->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
	save_item(NAME(m_enc_phase));
	save_item(NAME(m_enc_last));
	save_item(NAME(m_enc_steps));
	save_item(NAME(m_latch));
	save_item(NAME(m_led));
	m_sample_ram = make_unique_clear<u32 []>(SAMPLE_RAM_BYTES / 4);
	save_pointer(NAME(m_sample_ram), SAMPLE_RAM_BYTES / 4);
	save_item(NAME(m_sr_index));
	save_item(NAME(m_sr_reg));
	save_item(NAME(m_sr_buf));
	save_item(NAME(m_sr_ptr));
	save_item(NAME(m_sr_write));
}

void fantomx_state::machine_reset()
{
	m_latch = 0;
	m_enc_phase = 2;
	m_enc_last = 0;
	m_enc_steps = 0;
	std::fill(std::begin(m_led), std::end(m_led), 0);
	m_sr_index = 0;
	m_sr_ptr = 0;
	m_sr_write = false;
	std::fill(std::begin(m_sr_reg), std::end(m_sr_reg), 0);
	std::fill(std::begin(m_sr_buf), std::end(m_sr_buf), 0);
}

u8 fantomx_state::nand_r()
{
	if (machine().side_effects_disabled() || !BIT(m_latch, 0))
		return 0xff;
	return m_nand->data_r();
}

void fantomx_state::nand_w(u8 data)
{
	if (!BIT(m_latch, 0))
		return;
	if (BIT(m_latch, 2))
		m_nand->command_w(data);
	else if (BIT(m_latch, 1))
		m_nand->address_w(data);
	else
		m_nand->data_w(data);
}

void fantomx_state::latch_w(u8 data)
{
	if (data != m_latch)
		LOGMASKED(LOG_NAND, "%s: nand latch %02x\n", machine().describe_context(), data);
	m_latch = data;
}

void fantomx_state::sr_load()
{
	const u32 base = (m_sr_reg[8] & (SAMPLE_RAM_BYTES - 1) & ~3U) / 4;
	for (int n = 0; n < 128; n++)
		m_sr_buf[n] = m_sample_ram[(base + n) & (SAMPLE_RAM_BYTES / 4 - 1)];
	m_sr_ptr = 0;
}

void fantomx_state::sr_store()
{
	const u32 base = (m_sr_reg[8] & (SAMPLE_RAM_BYTES - 1) & ~3U) / 4;
	for (int n = 0; n < 128; n++)
		m_sample_ram[(base + n) & (SAMPLE_RAM_BYTES / 4 - 1)] = m_sr_buf[n];
}

void fantomx_state::sr_command(u32 data)
{
	switch (data)
	{
	case 1:
		m_sr_write = false;
		sr_load();
		break;
	case 2:
		m_sr_write = true;
		m_sr_ptr = 0;
		break;
	case 3:
		sr_store();
		break;
	default:
		LOGMASKED(LOG_AREA2, "%s: sample RAM command %08x\n", machine().describe_context(), data);
		break;
	}
}

u32 fantomx_state::area2_r(offs_t offset)
{
	u32 data = 0;
	switch (offset)
	{
	case 0:
		data = m_sr_index;
		break;
	case 1:
		data = m_sr_index == 10 ? 0 : m_sr_reg[m_sr_index];
		break;
	case 2:
		data = m_sr_buf[m_sr_ptr];
		if (!machine().side_effects_disabled() && ++m_sr_ptr == 128)
		{
			m_sr_reg[8] += 0x200;
			sr_load();
		}
		break;
	}
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_AREA2, "%s: area 2 read %04x = %08x\n", machine().describe_context(), offset << 2, data);
	return data;
}

void fantomx_state::area2_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_AREA2, "%s: area 2 %04x = %08x & %08x\n", machine().describe_context(), offset << 2, data, mem_mask);
	switch (offset)
	{
	case 0:
		m_sr_index = data & 15;
		break;
	case 1:
		m_sr_reg[m_sr_index] = data;
		if (m_sr_index == 8)
			sr_command(m_sr_reg[10]);
		break;
	case 2:
		m_sr_buf[m_sr_ptr] = data;
		if (++m_sr_ptr == 128)
		{
			if (m_sr_write)
			{
				sr_store();
				m_sr_reg[8] += 0x200;
			}
			m_sr_ptr = 0;
		}
		break;
	}
}

void fantomx_state::usb_int_w(int state)
{
	m_maincpu->set_input_line(2, state ? CLEAR_LINE : ASSERT_LINE);
	if (state)
		m_maincpu->space(AS_PROGRAM).write_byte(0x04000004, 0xfb);
}

void fantomx_state::lcd_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0xc8, 0xd8, 0x70));
	palette.set_pen_color(1, rgb_t(0x20, 0x28, 0x10));
}

u8 fantomx_state::lcd_r(offs_t offset)
{
	return BIT(offset, 14) ? m_lcdc->data_read() : m_lcdc->status_read();
}

void fantomx_state::lcd_w(offs_t offset, u8 data)
{
	if (BIT(offset, 14))
		m_lcdc->data_write(data);
	else
	{
		LOGMASKED(LOG_LCD, "%s: lcd command %02x\n", machine().describe_context(), data);
		m_lcdc->control_write(data);
	}
}

u64 fantomx_state::unknown_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_UNKNOWN, "%s: read %08x & %016x\n", machine().describe_context(), offset << 3, mem_mask);
	return 0;
}

void fantomx_state::unknown_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_UNKNOWN, "%s: write %08x = %016x & %016x\n", machine().describe_context(), offset << 3, data, mem_mask);
}

u64 fantomx_state::port_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_PORT, "%s: port read %d\n", machine().describe_context(), offset);
	return 0xff;
}

void fantomx_state::port_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_PORT, "%s: port write %d = %016x & %016x\n", machine().describe_context(), offset, data, mem_mask);
}

u8 fantomx_state::panel_r(offs_t offset)
{
	return m_panel[offset >> 14]->read();
}

void fantomx_state::led_w(offs_t offset, u8 data)
{
	const int latch = offset >> 14;
	if (data != m_led[latch])
		LOGMASKED(LOG_PANEL, "%s: led latch %d = %02x\n", machine().describe_context(), latch, data);
	const u8 changed = data ^ m_led[latch];
	m_led[latch] = data;
	for (const led_t &led : s_leds)
	{
		if (led.latch == latch && BIT(changed, led.bit))
			*m_led_out[&led - s_leds] = BIT(data, led.bit) ^ led.invert;
	}
}

TIMER_CALLBACK_MEMBER(fantomx_state::encoder_tick)
{
	const u8 now = m_encoder->read();
	const u8 pressed = now & ~m_enc_last;
	m_enc_last = now;
	if (BIT(pressed, 0))
		m_enc_steps -= 4;
	if (BIT(pressed, 1))
		m_enc_steps += 4;
	if (m_enc_steps > 0)
	{
		m_enc_phase = (m_enc_phase + 1) & 3;
		m_enc_steps--;
	}
	else if (m_enc_steps < 0)
	{
		m_enc_phase = (m_enc_phase - 1) & 3;
		m_enc_steps++;
	}
}

u64 fantomx_state::portsc_r()
{
	const u8 state = m_enc_phase ^ (m_enc_phase >> 1);
	return 0xf5 | (BIT(state, 0) << 1) | (BIT(state, 1) << 3);
}

u64 fantomx_state::portj_r()
{
	return 0xfe | (m_nand->is_busy() ? 0 : 1);
}

void fantomx_state::main_map(address_map &map)
{
	map(0x00000000, 0x1fffffff).rw(FUNC(fantomx_state::unknown_r), FUNC(fantomx_state::unknown_w));
	map(0x00000000, 0x001fffff).rom().region("boot", 0);
	map(0x00800000, 0x00800000).w(FUNC(fantomx_state::latch_w));
	map(0x01000000, 0x01000003).rw(FUNC(fantomx_state::nand_r), FUNC(fantomx_state::nand_w));
	map(0x03000000, 0x03000000).select(0xc000).r(FUNC(fantomx_state::panel_r));
	map(0x03800000, 0x03800000).select(0xc000).w(FUNC(fantomx_state::led_w));
	map(0x08000000, 0x08003fff).rw(FUNC(fantomx_state::area2_r), FUNC(fantomx_state::area2_w));
	map(0x0c000000, 0x0cffffff).ram().share("sdram");
	map(0x10000000, 0x100003ff).rw(m_wx, FUNC(roland_wx_device::read), FUNC(roland_wx_device::write));
	map(0x10404000, 0x1040407f).rw(m_usb, FUNC(m66291_device::read), FUNC(m66291_device::write));
	map(0x18000000, 0x18000000).rw(FUNC(fantomx_state::lcd_r), FUNC(fantomx_state::lcd_w)).select(0x4000);
}

void fantomx_state::io_map(address_map &map)
{
	map(SH3_PORT_A, SH3_PORT_SC + 7).rw(FUNC(fantomx_state::port_r), FUNC(fantomx_state::port_w));
	map(SH3_PORT_J, SH3_PORT_J + 7).r(FUNC(fantomx_state::portj_r));
	map(SH3_PORT_SC, SH3_PORT_SC + 7).r(FUNC(fantomx_state::portsc_r));
}

void fantomx_state::wx_wave_map(address_map &map)
{
	map.unmap_value_high();
	map(0x0000000, 0x0ffffff).rom().region("wavea", 0);
	map(0x3000000, 0x3ffffff).rom().region("waveb", 0);
}

void fantomx_state::fantomxr(machine_config &config)
{
	SH7709(config, m_maincpu, 16_MHz_XTAL * 8, ENDIANNESS_BIG);
	m_maincpu->set_addrmap(AS_PROGRAM, &fantomx_state::main_map);
	m_maincpu->set_addrmap(AS_IO, &fantomx_state::io_map);

	TOSHIBA_TC58DVM82A1(config, m_nand);

	M66291(config, m_usb);
	m_usb->int0_handler().set(FUNC(fantomx_state::usb_int_w));

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(sh7709_device::sci_rxd_w));
	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->sci_txd_handler().set(mdout, FUNC(midi_port_device::write_txd));

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(160, 48);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(st7565_device::screen_update));
	screen.set_palette("palette");
	PALETTE(config, "palette", FUNC(fantomx_state::lcd_palette), 2);

	ST7565(config, m_lcdc);
	m_lcdc->set_segments(192);
	m_lcdc->set_panel(160, 48, 159, -1);
	m_lcdc->set_first_common(8);

	SPEAKER(config, "out2cc", 2).front();
	SPEAKER(config, "out2cd", 2).front();
	SPEAKER(config, "out2ce", 2).front();
	SPEAKER(config, "out2cf", 2).front();

	ROLAND_WX(config, m_wx, 16.9344_MHz_XTAL);
	m_wx->set_addrmap(roland_wx_device::AS_WAVE, &fantomx_state::wx_wave_map);
	m_wx->int_callback().set_inputline(m_maincpu, 0);
	for (int n = 0; n < 8; n++)
		m_wx->add_route(n, std::array<const char *, 4>{ "out2cc", "out2cd", "out2ce", "out2cf" }[n >> 1], 1.0, n & 1);
}

INPUT_PORTS_START(fantomxr)
	PORT_START("ROW0")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("GROUP")
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("SAMPLING")
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("UP")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("RIGHT")
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("EXIT")
	PORT_BIT(0xe0, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("ROW1")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("MODE")
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("ARP")
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("DEC")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("DOWN")
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("ENTER")
	PORT_BIT(0x20, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("VALUE Push")
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("OUTPUT Push")

	PORT_START("ROW2")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("INC")
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("FX")
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("SHIFT")
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("LEFT")
	PORT_BIT(0x10, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("MENU")
	PORT_BIT(0x60, IP_ACTIVE_LOW, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("INPUT Push")

	PORT_START("ROW3")
	PORT_BIT(0xff, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("ENCODER")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("VALUE Dial Left")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("VALUE Dial Right")
INPUT_PORTS_END

ROM_START( fantomxr )
	ROM_REGION64_BE( 0x200000, "boot", ROMREGION_ERASEFF )
	// stand-in for the boot program, built from our own source by wx/model/mameset.py
	ROM_LOAD( "boot_standin.ic19", 0x000000, 0x200000, CRC(7c722209) SHA1(ceba67a223a38272982d841064fc651da09c0498) )

	// the internal disk holding an update's tree, built by wx/model/mameset.py
	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_SYSTEM_BIOS( 0, "v202", "Version 2.02" )
	ROMX_LOAD( "tc58dvm82a1_v202.ic53", 0x000000, 0x2100000, CRC(6542a40c) SHA1(2d9ee850951a6c37bd3a1a5efe11609359741529), ROM_BIOS(0) )
	ROM_SYSTEM_BIOS( 1, "v103", "Version 1.03" )
	ROMX_LOAD( "tc58dvm82a1_v103.ic53", 0x000000, 0x2100000, CRC(bfb0469e) SHA1(0a8ce483efab07376b055797f21be8c065a7024d), ROM_BIOS(1) )

	// not dumped: stand-ins rebuilt from other machines' wave sets by xv/tools/sd_waves.py, part of each set
	ROM_REGION16_LE( 0x2000000, "wavea", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040algy536mjh.ic28", 0x0000000, 0x1000000, BAD_DUMP CRC(69429680) SHA1(ffbdeb43eea55f42eaded3b80fc208a2e60c37e1) )
	ROM_LOAD( "upd23c128040algy535mjh.ic33", 0x1000000, 0x1000000, BAD_DUMP CRC(f0351faa) SHA1(5223872a233d0059552c36fc3a5a2006fd5b4863) )

	ROM_REGION16_LE( 0x2000000, "waveb", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040blgy818mjh.ic103", 0x0000000, 0x1000000, BAD_DUMP CRC(a47ca14a) SHA1(3b4417fc421cee30a9ad0fd9319220a8dae32da2) )
	ROM_LOAD( "upd23c128040blgy819mjh.ic104", 0x1000000, 0x1000000, BAD_DUMP CRC(7a8a1a34) SHA1(b4f3581c6996b8a07499ccee7f0116536aa4b5d8) )
ROM_END

} // anonymous namespace


SYST( 2004, fantomxr, 0, 0, fantomx_state::fantomxr, fantomxr, fantomx_state, empty_init, "Roland", "Fantom-XR Sound Module", MACHINE_IMPERFECT_SOUND )
