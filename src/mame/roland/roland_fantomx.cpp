// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland Fantom-X family: the Fantom-XR, Fantom-X6, X7 and X8

    Main board (the XR's; the keyboards' below):
    - IC1 HD6417706F133 (SH7706), 16 MHz x 8, big-endian
    - IC19 MBM29LV160BE flash, 2 MB: the boot program
    - IC2/IC6 M12L64164A SDRAM, 16 MB work RAM
    - IC53 TC58DVM82A1 NAND flash, 32 MB: program file and user data
    - IC102 T6TV2TBG-0002 WX tone generator, with the BA (TC200E1005)
      inside; IC106 64 Mbit effect SDRAM
    - IC28/IC33 (WROM-A) and IC103/IC104 (WROM-B), 128 Mbit wave ROMs
    - IC20/IC24 SDRAM as sample RAM on the WX's own bus, a DIMM slot, six
      SRX slots (EXP A-F)
    - IC56 M66291GP USB function controller
    - PC card slot: ATA cards, CompactFlash by adapter
    - IC60 AK4527B codec, IC75 UDA1351TS DAC with receiver, IC62 TC9271FS
      transmitter
    - 160 x 48 graphic LCD on the sub board

    00000000-001fffff  boot flash (area 0)
    00800000           NAND control latch: CE, ALE, CLE
    01000000           NAND data
    02800000           PC card supply latch, bits 0-2
    03000000-0300c000  panel switch rows, four bytes 16 KiB apart
    03800000-03808000  panel LED latches
    08000000-08003fff  WX CS32 port, 32 bits (area 2):
    08000000-0800000b  the BA: index, data, block port
    08001800-08001817  record port control, six longs; bit 29 of the
                       first enables its DMA requests
    08003000-080030ff  record port, read by DMAC 0 on DREQ0
    0c000000-0cffffff  SDRAM (area 3)
    10000000-100003ff  WX host windows (area 4)
    10404000-1040407f  M66291 USB controller (area 4), INT0 on IRQ2
    14000000-14ffffff  PC card attribute memory (area 5)
    16000000-16ffffff  PC card I/O space, the ATA registers
    18000000/18004000  LCD controller, command and data (area 6)

    IRQ0 WX.  SCI: MIDI.  Port E bit 5: PC card detect, low with a card in.
    Port J: NAND ready.

    WX serial pins, by the XR's jack board:
    - SD0: DAC 1, OUTPUT A (MIX) and PHONES
    - SD1: DAC 2, OUTPUT B
    - SD2: DAC 3, the jack board's DIRECT OUT 2, not fitted on the XR
    - SD3: TC9271FS, DIGITAL OUT
    - SD4: the codec's A/D, from INPUT L/R or DIGITAL IN (UDA1351TS)
    The record port takes cells 3e0/3e1, where the program puts the mix
    the Sampling mode picks (OUTPUT A's, or the input alone for Solo).

    Panel: 18 switches in three active-low rows (the fourth reads open),
    18 LEDs in three latches (bit set = lit), the VALUE dial a quadrature
    pair on SCPDR bits 1 and 3.  The LEDs are outputs led_<name>.

    WX wave space (16-bit cells, 30 bits): 0000000-0ffffff WROM-A (IC28,
    IC33), 3000000-3ffffff WROM-B (IC103, IC104), SRX EXP A-F at 4000000,
    7000000, 8000000, b000000, c000000 and f000000.
    Bit 29 selects the WX's sample RAM: the SDRAM at 2f800000, a DIMM at
    30000000 (64-512 MB) or 20000000 (1 GB, the SDRAM then unused).

    Sample memory, the RAM option: 16M (no DIMM), 80M, 144M, 272M, 528M,
    1G.  The DIMM's SPD answers on PE6 (SCL) and PH4 (SDA).

    The keyboards' main board is the XR's with:
    - IC2/IC6 and IC20/IC24 K4S281632E: 32 MB work RAM, 32 MB sample RAM
      (the BA's 5e000000-5fffffff, cell 2f000000)
    - IC53 TC58DVM92A1 NAND flash, 64 MB: two volumes of two zones each
    - IC128 S1D13705F00A LCD controller at 18000000, 320 x 240 colour STN
    - no bus panel: the panel CPU (HD6433061G45, not dumped) with the
      SSC1080F0B key scan on the SCIF, as on the Fantom-S
    - four SRX slots, EXP A-D at cells 4000000, 7000000, 8000000, b000000
    - OUTPUT A from SD2, OUTPUT B from SD1
    - the BEAT lamp (red/green) on SCPDR bits 3 and 1: led_beat_red,
      led_beat_green
    - sample memory, the RAM option: 32M (no DIMM), 96M, 160M, 288M, 544M,
      1G
    The model (61, 76 or 88 keys) is B:\ROLAND\PJCODE.txt.  The keyboards'
    boot program is not dumped: a stand-in boot flash, our own code, loads
    B:\ROLAND\FANX.PRG and serves TRAPA #35.

    TODO:
    - the XR's LCD controller's part number

****************************************************************************/

#include "emu.h"

#include "fantoms_panel.h"
#include "wavecard.h"

#include "bus/midi/midi.h"
#include "bus/pccard/ataflash.h"
#include "bus/pccard/pccard.h"
#include "cpu/sh/sh3comn.h"
#include "cpu/sh/sh4.h"
#include "machine/i2chle.h"
#include "machine/m66291.h"
#include "machine/nandflash.h"
#include "machine/ram.h"
#include "sound/roland_xv.h"
#include "video/s1d13705.h"
#include "video/st7565.h"

#include "emupal.h"
#include "screen.h"
#include "softlist_dev.h"
#include "speaker.h"

#define LOG_UNKNOWN (1U << 1)
#define LOG_PORT    (1U << 2)
#define LOG_NAND    (1U << 3)
#define LOG_USB     (1U << 5)
#define LOG_LCD     (1U << 6)
#define LOG_PANEL   (1U << 7)
#define LOG_SPD     (1U << 8)
#define LOG_CARD    (1U << 9)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

// the DIMM's serial presence detect: an SDR SDRAM module of four banks, PC133 CL3
class fantomx_spd_device : public device_t, public i2c_hle_interface
{
public:
	fantomx_spd_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	void set_module(u32 megabytes);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual u8 read_data(u16 offset) override { return m_data[offset & 0xff]; }
	virtual bool is_present() const override { return m_megabytes != 0; }
	virtual const char *get_tag() override { return tag(); }

private:
	u8 m_data[256];
	u32 m_megabytes;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(FANTOMX_SPD, fantomx_spd_device, fantomx_spd_device, "fantomx_spd", "Roland Fantom-X DIMM presence detect")

namespace {

fantomx_spd_device::fantomx_spd_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, FANTOMX_SPD, tag, owner, clock)
	, i2c_hle_interface(mconfig, *this, 0x50)
	, m_megabytes(0)
{
	std::fill(std::begin(m_data), std::end(m_data), 0);
}

void fantomx_spd_device::device_start()
{
	save_item(NAME(m_data));
	save_item(NAME(m_megabytes));
}

void fantomx_spd_device::set_module(u32 megabytes)
{
	static const u8 s_base[36] = {
		0x80, 0x08, 0x04, 0x0c, 0x09, 0x01, 0x40, 0x00, 0x01, 0x75, 0x54, 0x00, 0x80, 0x08, 0x00, 0x01,
		0x8f, 0x04, 0x06, 0x01, 0x01, 0x00, 0x0e, 0xa0, 0x60, 0x00, 0x00, 0x14, 0x0f, 0x14, 0x2d, 0x10,
		0x15, 0x08, 0x15, 0x08 };
	// rows, columns, ranks, rank density
	static const struct { u32 megabytes; u8 rows, columns, ranks, density; } s_modules[] = {
		{   64, 12,  9, 1, 0x10 },
		{  128, 12, 10, 1, 0x20 },
		{  256, 13, 10, 1, 0x40 },
		{  512, 13, 10, 2, 0x40 },
		{ 1024, 13, 11, 2, 0x80 } };

	m_megabytes = 0;
	std::fill(std::begin(m_data), std::end(m_data), 0);
	for (const auto &m : s_modules)
	{
		if (m.megabytes != megabytes)
			continue;
		std::copy(std::begin(s_base), std::end(s_base), std::begin(m_data));
		m_data[3] = m.rows;
		m_data[4] = m.columns;
		m_data[5] = m.ranks;
		m_data[31] = m.density;
		m_data[62] = 0x12;
		u8 sum = 0;
		for (int i = 0; i < 63; i++)
			sum += m_data[i];
		m_data[63] = sum;
		m_data[126] = 0x64;
		m_data[127] = 0xaf;
		m_megabytes = megabytes;
	}
}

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

class fantomx_base_state : public driver_device
{
protected:
	fantomx_base_state(const machine_config &mconfig, device_type type, const char *tag, u32 sdram_bytes)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_nand(*this, "nand")
		, m_wx(*this, "wx")
		, m_usb(*this, "usb")
		, m_spd(*this, "spd")
		, m_ram(*this, RAM_TAG)
		, m_srx(*this, "exp%c", 'a')
		, m_card(*this, "card")
		, m_sdram_bytes(sdram_bytes)
		, m_card_cd(1)
	{
	}

	void card_slot(machine_config &config) ATTR_COLD;

	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void io_map(address_map &map) ATTR_COLD;
	void card_map(address_map &map) ATTR_COLD;

	u8 nand_r();
	void nand_w(u8 data);
	void latch_w(u8 data);
	void usb_int_w(int state);
	u64 unknown_r(offs_t offset, u64 mem_mask);
	void unknown_w(offs_t offset, u64 data, u64 mem_mask);
	u64 port_r(offs_t offset, u64 mem_mask);
	void port_w(offs_t offset, u64 data, u64 mem_mask);
	u64 portj_r();
	void porte_w(offs_t offset, u64 data, u64 mem_mask);
	u64 porth_r();
	void porth_w(offs_t offset, u64 data, u64 mem_mask);
	u64 porte_r();
	void card_power_w(u8 data);
	u16 card_attr_r(offs_t offset, u16 mem_mask);
	void card_attr_w(offs_t offset, u16 data, u16 mem_mask);
	u16 card_io_r(offs_t offset, u16 mem_mask);
	void card_io_w(offs_t offset, u16 data, u16 mem_mask);
	u8 card_reg_r(int reg);
	void card_reg_w(int reg, u8 data);

	required_device<sh7709_device> m_maincpu;
	required_device<nand_device> m_nand;
	required_device<roland_wx_device> m_wx;
	required_device<m66291_device> m_usb;
	required_device<fantomx_spd_device> m_spd;
	required_device<ram_device> m_ram;
	optional_device_array<roland_srx_slot_device, 6> m_srx;
	required_device<pccard_slot_device> m_card;

	const u32 m_sdram_bytes;
	u8 m_latch;
	u8 m_spd_sda;
	u8 m_cpu_sda;
	u8 m_card_power;
	int m_card_cd;
};

class fantomxr_state : public fantomx_base_state
{
public:
	fantomxr_state(const machine_config &mconfig, device_type type, const char *tag)
		: fantomx_base_state(mconfig, type, tag, 0x100'0000)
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
	void xr_io_map(address_map &map) ATTR_COLD;
	void wx_wave_map(address_map &map) ATTR_COLD;

	void lcd_palette(palette_device &palette) const ATTR_COLD;
	u8 lcd_r(offs_t offset);
	void lcd_w(offs_t offset, u8 data);
	u8 panel_r(offs_t offset);
	void led_w(offs_t offset, u8 data);
	u64 portsc_r();
	TIMER_CALLBACK_MEMBER(encoder_tick);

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

	u8 m_led[4];
	output_finder<> *m_led_out[18];
	u8 m_enc_phase;
	u8 m_enc_last;
	int m_enc_steps;
	emu_timer *m_enc_timer;
};

class fantomx_state : public fantomx_base_state
{
public:
	fantomx_state(const machine_config &mconfig, device_type type, const char *tag)
		: fantomx_base_state(mconfig, type, tag, 0x200'0000)
		, m_lcdc(*this, "lcdc")
		, m_panel(*this, "panel")
		, m_led_beat_green(*this, "led_beat_green")
		, m_led_beat_red(*this, "led_beat_red")
	{
	}

	void fantomx6(machine_config &config) ATTR_COLD;
	void fantomx7(machine_config &config) ATTR_COLD;
	void fantomx8(machine_config &config) ATTR_COLD;

private:
	void keyboard(machine_config &config) ATTR_COLD;
	void main_map(address_map &map) ATTR_COLD;
	void keyboard_io_map(address_map &map) ATTR_COLD;
	void wx_wave_map(address_map &map) ATTR_COLD;

	void portsc_w(offs_t offset, u64 data, u64 mem_mask);

	required_device<s1d13705_device> m_lcdc;
	required_device<panel_standin_device> m_panel;
	output_finder<> m_led_beat_green;
	output_finder<> m_led_beat_red;
};

void fantomx_base_state::machine_start()
{
	// the RAM option is the sample memory in all: the SDRAM and a module, or a 1 GB module alone
	const u32 total = m_ram->size();
	const u32 module = total >= 0x4000'0000 ? total : total - m_sdram_bytes;
	m_spd->set_module(module >> 20);
	m_wx->set_module(m_ram->pointer<u32>(), module);
	m_spd_sda = 1;
	m_cpu_sda = 1;
	save_item(NAME(m_spd_sda));
	save_item(NAME(m_cpu_sda));
	save_item(NAME(m_latch));
	save_item(NAME(m_card_power));
	save_item(NAME(m_card_cd));
}

void fantomx_base_state::machine_reset()
{
	m_latch = 0;
	m_card_power = 0;
}

void fantomxr_state::machine_start()
{
	fantomx_base_state::machine_start();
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

	m_enc_timer = timer_alloc(FUNC(fantomxr_state::encoder_tick), this);
	m_enc_timer->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
	save_item(NAME(m_enc_phase));
	save_item(NAME(m_enc_last));
	save_item(NAME(m_enc_steps));
	save_item(NAME(m_led));
}

void fantomxr_state::machine_reset()
{
	fantomx_base_state::machine_reset();
	m_enc_phase = 2;
	m_enc_last = 0;
	m_enc_steps = 0;
	std::fill(std::begin(m_led), std::end(m_led), 0);
}

u8 fantomx_base_state::nand_r()
{
	if (machine().side_effects_disabled() || !BIT(m_latch, 0))
		return 0xff;
	return m_nand->data_r();
}

void fantomx_base_state::nand_w(u8 data)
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

void fantomx_base_state::latch_w(u8 data)
{
	if (data != m_latch)
		LOGMASKED(LOG_NAND, "%s: nand latch %02x\n", machine().describe_context(), data);
	m_latch = data;
}

void fantomx_base_state::usb_int_w(int state)
{
	m_maincpu->set_input_line(2, state ? CLEAR_LINE : ASSERT_LINE);
	if (state)
		m_maincpu->space(AS_PROGRAM).write_byte(0x04000004, 0xfb);
}

void fantomxr_state::lcd_palette(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x24, 0x93, 0xde));
	palette.set_pen_color(1, rgb_t(0x1f, 0x3f, 0x9c));
}

u8 fantomxr_state::lcd_r(offs_t offset)
{
	return BIT(offset, 14) ? m_lcdc->data_read() : m_lcdc->status_read();
}

void fantomxr_state::lcd_w(offs_t offset, u8 data)
{
	if (BIT(offset, 14))
		m_lcdc->data_write(data);
	else
	{
		LOGMASKED(LOG_LCD, "%s: lcd command %02x\n", machine().describe_context(), data);
		m_lcdc->control_write(data);
	}
}

u64 fantomx_base_state::unknown_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_UNKNOWN, "%s: read %08x & %016x\n", machine().describe_context(), offset << 3, mem_mask);
	return 0;
}

void fantomx_base_state::unknown_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_UNKNOWN, "%s: write %08x = %016x & %016x\n", machine().describe_context(), offset << 3, data, mem_mask);
}

u64 fantomx_base_state::port_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_PORT, "%s: port read %d\n", machine().describe_context(), offset);
	return 0xff;
}

void fantomx_base_state::port_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_PORT, "%s: port write %d = %016x & %016x\n", machine().describe_context(), offset, data, mem_mask);
}

u8 fantomxr_state::panel_r(offs_t offset)
{
	return m_panel[offset >> 14]->read();
}

void fantomxr_state::led_w(offs_t offset, u8 data)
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

TIMER_CALLBACK_MEMBER(fantomxr_state::encoder_tick)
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

u64 fantomxr_state::portsc_r()
{
	const u8 state = m_enc_phase ^ (m_enc_phase >> 1);
	return 0xf5 | (BIT(state, 0) << 1) | (BIT(state, 1) << 3);
}

void fantomx_base_state::porte_w(offs_t offset, u64 data, u64 mem_mask)
{
	const bool output = BIT(data, 16 + 2 * 6, 2) == 1;
	m_spd->scl_write(output ? BIT(data, 6) : 1);
}

u64 fantomx_base_state::porth_r()
{
	return 0xef | ((m_spd_sda & m_cpu_sda) << 4);
}

void fantomx_base_state::porth_w(offs_t offset, u64 data, u64 mem_mask)
{
	const bool output = BIT(data, 16 + 2 * 4, 2) == 1;
	m_cpu_sda = output ? BIT(data, 4) : 1;
	LOGMASKED(LOG_SPD, "%s: sda %d\n", machine().describe_context(), m_cpu_sda);
	m_spd->sda_write(m_cpu_sda);
}

u64 fantomx_base_state::portj_r()
{
	return 0xfe | (m_nand->is_busy() ? 0 : 1);
}

u64 fantomx_base_state::porte_r()
{
	return m_card_cd ? 0xff : 0xdf;
}

void fantomx_base_state::card_power_w(u8 data)
{
	if (data != m_card_power)
		LOGMASKED(LOG_CARD, "%s: card supply %02x\n", machine().describe_context(), data);
	if (BIT(data, 2) && !BIT(m_card_power, 2) && m_card->get_card_device())
		m_card->get_card_device()->device().reset();
	m_card_power = data;
}

u16 fantomx_base_state::card_attr_r(offs_t offset, u16 mem_mask)
{
	return m_card->read_reg_swap(offset, mem_mask);
}

void fantomx_base_state::card_attr_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOGMASKED(LOG_CARD, "%s: card attribute %06x = %04x & %04x\n", machine().describe_context(), offset << 1, data, mem_mask);
	m_card->write_reg_swap(offset, data, mem_mask);
}

// the I/O space's sixteen bytes as the card's register indices: the task file, the data register's two bytes, error,
// alternate status and drive address
static constexpr s8 s_card_regs[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 0, 0, -1, -1, -1, 1, 14, 15 };

u8 fantomx_base_state::card_reg_r(int reg)
{
	const int index = s_card_regs[reg];
	return index < 0 ? 0xff : u8(m_card->read_memory(index, 0x00ff));
}

void fantomx_base_state::card_reg_w(int reg, u8 data)
{
	const int index = s_card_regs[reg];
	if (index >= 0)
		m_card->write_memory(index, data, 0x00ff);
}

u16 fantomx_base_state::card_io_r(offs_t offset, u16 mem_mask)
{
	const int reg = (offset << 1) & 15;
	if (mem_mask == 0xffff && !(reg & 7))
		return swapendian_int16(m_card->read_memory(0, 0xffff));
	u16 data = 0xffff;
	if (ACCESSING_BITS_8_15)
		data = (data & 0x00ff) | card_reg_r(reg) << 8;
	if (ACCESSING_BITS_0_7)
		data = (data & 0xff00) | card_reg_r(reg | 1);
	return data;
}

void fantomx_base_state::card_io_w(offs_t offset, u16 data, u16 mem_mask)
{
	const int reg = (offset << 1) & 15;
	if (mem_mask == 0xffff && !(reg & 7))
		m_card->write_memory(0, swapendian_int16(data), 0xffff);
	else
	{
		if (ACCESSING_BITS_8_15)
			card_reg_w(reg, data >> 8);
		if (ACCESSING_BITS_0_7)
			card_reg_w(reg | 1, data & 0xff);
	}
}

void fantomx_base_state::card_map(address_map &map)
{
	map(0x02800000, 0x02800000).w(FUNC(fantomx_base_state::card_power_w));
	map(0x14000000, 0x14ffffff).rw(FUNC(fantomx_base_state::card_attr_r), FUNC(fantomx_base_state::card_attr_w));
	map(0x16000000, 0x1600000f).mirror(0xfffff0).rw(FUNC(fantomx_base_state::card_io_r), FUNC(fantomx_base_state::card_io_w));
}

void fantomxr_state::main_map(address_map &map)
{
	map(0x00000000, 0x1fffffff).rw(FUNC(fantomxr_state::unknown_r), FUNC(fantomxr_state::unknown_w));
	map(0x00000000, 0x001fffff).rom().region("boot", 0);
	map(0x00800000, 0x00800000).w(FUNC(fantomxr_state::latch_w));
	map(0x01000000, 0x01000003).rw(FUNC(fantomxr_state::nand_r), FUNC(fantomxr_state::nand_w));
	card_map(map);
	map(0x03000000, 0x03000000).select(0xc000).r(FUNC(fantomxr_state::panel_r));
	map(0x03800000, 0x03800000).select(0xc000).w(FUNC(fantomxr_state::led_w));
	map(0x08000000, 0x08003fff).m(m_wx, FUNC(roland_wx_device::cs32_map));
	map(0x0c000000, 0x0cffffff).ram().share("sdram");
	map(0x10000000, 0x100003ff).rw(m_wx, FUNC(roland_wx_device::read), FUNC(roland_wx_device::write));
	map(0x10404000, 0x1040407f).rw(m_usb, FUNC(m66291_device::read), FUNC(m66291_device::write));
	map(0x18000000, 0x18000000).rw(FUNC(fantomxr_state::lcd_r), FUNC(fantomxr_state::lcd_w)).select(0x4000);
}

void fantomx_base_state::io_map(address_map &map)
{
	map(SH3_PORT_A, SH3_PORT_SC + 7).rw(FUNC(fantomx_base_state::port_r), FUNC(fantomx_base_state::port_w));
	map(SH3_PORT_E, SH3_PORT_E + 7).rw(FUNC(fantomx_base_state::porte_r), FUNC(fantomx_base_state::porte_w));
	map(SH3_PORT_H, SH3_PORT_H + 7).rw(FUNC(fantomx_base_state::porth_r), FUNC(fantomx_base_state::porth_w));
	map(SH3_PORT_J, SH3_PORT_J + 7).r(FUNC(fantomx_base_state::portj_r));
}

void fantomxr_state::xr_io_map(address_map &map)
{
	io_map(map);
	map(SH3_PORT_SC, SH3_PORT_SC + 7).r(FUNC(fantomxr_state::portsc_r));
}

void fantomxr_state::wx_wave_map(address_map &map)
{
	constexpr offs_t SRX_BASE[6] = { 0x4000000, 0x7000000, 0x8000000, 0xb000000, 0xc000000, 0xf000000 };

	map.unmap_value_high();
	map(0x0000000, 0x0ffffff).rom().region("wavea", 0);
	map(0x3000000, 0x3ffffff).rom().region("waveb", 0);
	for (int slot = 0; slot < 6; slot++)
		map(SRX_BASE[slot], SRX_BASE[slot] + 0xffffff).r(m_srx[slot], FUNC(roland_srx_slot_device::read16));
}

static void fantomx_cards(device_slot_interface &device)
{
	device.option_add("cf", ATA_FLASH_PCCARD);
}

void fantomx_base_state::card_slot(machine_config &config)
{
	PCCARD_SLOT(config, m_card, fantomx_cards, nullptr);
	m_card->cd1().set([this] (int state) { m_card_cd = state; });
}

void fantomxr_state::fantomxr(machine_config &config)
{
	SH7709(config, m_maincpu, 16_MHz_XTAL * 8, ENDIANNESS_BIG);
	m_maincpu->set_addrmap(AS_PROGRAM, &fantomxr_state::main_map);
	m_maincpu->set_addrmap(AS_IO, &fantomxr_state::xr_io_map);

	TOSHIBA_TC58DVM82A1(config, m_nand);

	M66291(config, m_usb);
	m_usb->int0_handler().set(FUNC(fantomxr_state::usb_int_w));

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
	PALETTE(config, "palette", FUNC(fantomxr_state::lcd_palette), 2);

	ST7565(config, m_lcdc);
	m_lcdc->set_segments(192);
	m_lcdc->set_panel(160, 48, 159, -1);
	m_lcdc->set_first_common(8);

	SPEAKER(config, "outa", 2).front();
	SPEAKER(config, "outb", 2).front();
	SPEAKER(config, "digital", 2).front();

	ROLAND_WX(config, m_wx, 16.9344_MHz_XTAL);

	// the sample memory in all
	RAM(config, m_ram).set_default_size("16M").set_extra_options("80M,144M,272M,528M,1G");
	m_ram->set_default_value(0);

	for (int slot = 0; slot < 6; slot++)
		ROLAND_SRX_SLOT(config, m_srx[slot], 0).set_image_names(util::string_format("xp-%c", 'a' + slot), util::string_format("xp-%c", 'a' + slot)).set_open(0xffff);
	SOFTWARE_LIST(config, "srx_list").set_original("roland_srx");

	FANTOMX_SPD(config, m_spd);
	m_spd->sda_callback().set([this] (int state) { m_spd_sda = state; });
	m_wx->set_addrmap(roland_wx_device::AS_WAVE, &fantomxr_state::wx_wave_map);
	m_wx->int_callback().set_inputline(m_maincpu, 0);
	m_wx->dreq_callback().set(m_maincpu, FUNC(sh7709_device::dreq_w<0>));
	m_wx->add_route(0, "outa", 1.0, 0);
	m_wx->add_route(1, "outa", 1.0, 1);
	m_wx->add_route(2, "outb", 1.0, 0);
	m_wx->add_route(3, "outb", 1.0, 1);
	m_wx->add_route(6, "digital", 1.0, 0);
	m_wx->add_route(7, "digital", 1.0, 1);

	auto &input(MICROPHONE(config, "input", 2));
	input.front();
	input.add_route(0, "wx:core0", 1.0, 0);
	input.add_route(1, "wx:core0", 1.0, 1);

	card_slot(config);
}

void fantomx_state::portsc_w(offs_t offset, u64 data, u64 mem_mask)
{
	m_led_beat_green = BIT(data, 1);
	m_led_beat_red = BIT(data, 3);
}

void fantomx_state::main_map(address_map &map)
{
	map(0x00000000, 0x1fffffff).rw(FUNC(fantomx_state::unknown_r), FUNC(fantomx_state::unknown_w));
	map(0x00000000, 0x001fffff).rom().region("boot", 0);
	map(0x00800000, 0x00800000).w(FUNC(fantomx_state::latch_w));
	map(0x01000000, 0x01000003).rw(FUNC(fantomx_state::nand_r), FUNC(fantomx_state::nand_w));
	card_map(map);
	map(0x08000000, 0x08003fff).m(m_wx, FUNC(roland_wx_device::cs32_map));
	map(0x0c000000, 0x0dffffff).ram().share("sdram");
	map(0x10000000, 0x100003ff).rw(m_wx, FUNC(roland_wx_device::read), FUNC(roland_wx_device::write));
	map(0x10404000, 0x1040407f).rw(m_usb, FUNC(m66291_device::read), FUNC(m66291_device::write));
	map(0x18000000, 0x1801ffff).rw(m_lcdc, FUNC(s1d13705_device::read), FUNC(s1d13705_device::write));
}

void fantomx_state::keyboard_io_map(address_map &map)
{
	io_map(map);
	map(SH3_PORT_SC, SH3_PORT_SC + 7).w(FUNC(fantomx_state::portsc_w));
}

void fantomx_state::wx_wave_map(address_map &map)
{
	constexpr offs_t SRX_BASE[4] = { 0x4000000, 0x7000000, 0x8000000, 0xb000000 };

	map.unmap_value_high();
	map(0x0000000, 0x0ffffff).rom().region("wavea", 0);
	map(0x3000000, 0x3ffffff).rom().region("waveb", 0);
	for (int slot = 0; slot < 4; slot++)
		map(SRX_BASE[slot], SRX_BASE[slot] + 0xffffff).r(m_srx[slot], FUNC(roland_srx_slot_device::read16));
}

void fantomx_state::keyboard(machine_config &config)
{
	SH7709(config, m_maincpu, 16_MHz_XTAL * 8, ENDIANNESS_BIG);
	m_maincpu->set_addrmap(AS_PROGRAM, &fantomx_state::main_map);
	m_maincpu->set_addrmap(AS_IO, &fantomx_state::keyboard_io_map);

	TOSHIBA_TC58DVM92A1(config, m_nand);

	M66291(config, m_usb);
	m_usb->int0_handler().set(FUNC(fantomx_state::usb_int_w));

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(sh7709_device::sci_rxd_w));
	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->sci_txd_handler().set(mdout, FUNC(midi_port_device::write_txd));

	m_maincpu->scif_txd_handler().set(m_panel, FUNC(panel_standin_device::rx_w));
	m_panel->txd_callback().set(m_maincpu, FUNC(sh7709_device::scif_rxd_w));

	S1D13705(config, m_lcdc);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(320, 240);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(s1d13705_device::screen_update));

	SPEAKER(config, "outa", 2).front();
	SPEAKER(config, "outb", 2).front();
	SPEAKER(config, "digital", 2).front();

	ROLAND_WX(config, m_wx, 16.9344_MHz_XTAL);
	m_wx->set_sample_sdram(m_sdram_bytes);

	// the sample memory in all
	RAM(config, m_ram).set_default_size("32M").set_extra_options("96M,160M,288M,544M,1G");
	m_ram->set_default_value(0);

	for (int slot = 0; slot < 4; slot++)
		ROLAND_SRX_SLOT(config, m_srx[slot], 0).set_image_names(util::string_format("xp-%c", 'a' + slot), util::string_format("xp-%c", 'a' + slot)).set_open(0xffff);
	SOFTWARE_LIST(config, "srx_list").set_original("roland_srx");

	FANTOMX_SPD(config, m_spd);
	m_spd->sda_callback().set([this] (int state) { m_spd_sda = state; });
	m_wx->set_addrmap(roland_wx_device::AS_WAVE, &fantomx_state::wx_wave_map);
	m_wx->int_callback().set_inputline(m_maincpu, 0);
	m_wx->dreq_callback().set(m_maincpu, FUNC(sh7709_device::dreq_w<0>));
	m_wx->add_route(4, "outa", 1.0, 0);
	m_wx->add_route(5, "outa", 1.0, 1);
	m_wx->add_route(2, "outb", 1.0, 0);
	m_wx->add_route(3, "outb", 1.0, 1);
	m_wx->add_route(6, "digital", 1.0, 0);
	m_wx->add_route(7, "digital", 1.0, 1);

	auto &input(MICROPHONE(config, "input", 2));
	input.front();
	input.add_route(0, "wx:core0", 1.0, 0);
	input.add_route(1, "wx:core0", 1.0, 1);

	card_slot(config);
}

void fantomx_state::fantomx6(machine_config &config)
{
	FANTOMX6_PANEL(config, m_panel, 31250);
	keyboard(config);
}

void fantomx_state::fantomx7(machine_config &config)
{
	FANTOMX7_PANEL(config, m_panel, 31250);
	keyboard(config);
}

void fantomx_state::fantomx8(machine_config &config)
{
	FANTOMX8_PANEL(config, m_panel, 31250);
	keyboard(config);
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
	ROM_LOAD( "mbm29lv160be.ic19", 0x000000, 0x200000, CRC(b5387caf) SHA1(d0b2b25671982e928cb866b8401516c0642ed86b) )

	// the internal disk holding an update's tree, built by wx/model/mameset.py
	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_SYSTEM_BIOS( 0, "v202", "Version 2.02" )
	ROMX_LOAD( "tc58dvm82a1_v202.ic53", 0x000000, 0x2100000, CRC(6542a40c) SHA1(2d9ee850951a6c37bd3a1a5efe11609359741529), ROM_BIOS(0) )
	ROM_SYSTEM_BIOS( 1, "v103", "Version 1.03" )
	ROMX_LOAD( "tc58dvm82a1_v103.ic53", 0x000000, 0x2100000, CRC(bfb0469e) SHA1(0a8ce483efab07376b055797f21be8c065a7024d), ROM_BIOS(1) )

	ROM_REGION16_LE( 0x2000000, "wavea", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040algy536mjh.ic28", 0x0000000, 0x1000000, CRC(21e2c84a) SHA1(a2a901ef7dcde8bad5d85af4bff505fe0789e2d6) )
	ROM_LOAD( "upd23c128040algy535mjh.ic33", 0x1000000, 0x1000000, CRC(7c2d3076) SHA1(82b37c81ac68c8540960dada33c2d36d6e1eac2a) )

	ROM_REGION16_LE( 0x2000000, "waveb", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040blgy818mjh.ic103", 0x0000000, 0x1000000, CRC(092d4bae) SHA1(3472da2569ae5d26ae9191cf84b6363460fea47e) )
	ROM_LOAD( "upd23c128040blgy819mjh.ic104", 0x1000000, 0x1000000, CRC(daa0b15f) SHA1(94fc671d33e7901d3d99f986825db53abe34f7f2) )
ROM_END

INPUT_PORTS_START(fantomx)
INPUT_PORTS_END

#define FANTOMX_WAVE_ROMS \
	ROM_REGION16_LE( 0x2000000, "wavea", ROMREGION_ERASE00 ) \
	ROM_LOAD( "upd23c128040algy536mjh.ic28", 0x0000000, 0x1000000, CRC(21e2c84a) SHA1(a2a901ef7dcde8bad5d85af4bff505fe0789e2d6) ) \
	ROM_LOAD( "upd23c128040algy535mjh.ic33", 0x1000000, 0x1000000, CRC(7c2d3076) SHA1(82b37c81ac68c8540960dada33c2d36d6e1eac2a) ) \
	ROM_REGION16_LE( 0x2000000, "waveb", ROMREGION_ERASE00 ) \
	ROM_LOAD( "upd23c128040blgy818mjh.ic103", 0x0000000, 0x1000000, CRC(092d4bae) SHA1(3472da2569ae5d26ae9191cf84b6363460fea47e) ) \
	ROM_LOAD( "upd23c128040blgy819mjh.ic104", 0x1000000, 0x1000000, CRC(daa0b15f) SHA1(94fc671d33e7901d3d99f986825db53abe34f7f2) )

// the boot program is not dumped: a stand-in, our own code, built by wx/model/fantomx.py, as are the NANDs, each
// holding an update's tree with the model's PJCODE.txt and a user volume as the factory leaves it
#define FANTOMX_BOOT \
	ROM_REGION64_BE( 0x200000, "boot", ROMREGION_ERASEFF ) \
	ROM_LOAD( "boot_standin.ic19", 0x000000, 0x200000, CRC(d44ec2f5) SHA1(ccc8b41bf760ea58fdb83b80ee472e84813a4a74) )

ROM_START( fantomx6 )
	FANTOMX_BOOT

	ROM_REGION( 0x4200000, "nand", 0 )
	ROM_SYSTEM_BIOS( 0, "v210", "Version 2.10" )
	ROMX_LOAD( "tc58dvm92a1_x6_v210.ic53", 0x000000, 0x4200000, CRC(846a4230) SHA1(89e5b5328f814a1188d7b4a91420be52fbf715e8), ROM_BIOS(0) )
	ROM_SYSTEM_BIOS( 1, "v107", "Version 1.07" )
	ROMX_LOAD( "tc58dvm92a1_x6_v107.ic53", 0x000000, 0x4200000, CRC(9a378c3e) SHA1(867084a453837e0da7ec1d426d2c64c05f68caae), ROM_BIOS(1) )

	FANTOMX_WAVE_ROMS
ROM_END

ROM_START( fantomx7 )
	FANTOMX_BOOT

	ROM_REGION( 0x4200000, "nand", 0 )
	ROM_SYSTEM_BIOS( 0, "v210", "Version 2.10" )
	ROMX_LOAD( "tc58dvm92a1_x7_v210.ic53", 0x000000, 0x4200000, CRC(6c330bd6) SHA1(5a6a193eedfadb3e0da04e47a59315284e4b9f8c), ROM_BIOS(0) )
	ROM_SYSTEM_BIOS( 1, "v107", "Version 1.07" )
	ROMX_LOAD( "tc58dvm92a1_x7_v107.ic53", 0x000000, 0x4200000, CRC(4e36c667) SHA1(d86a9165b047ddc0736d624310989874be949abb), ROM_BIOS(1) )

	FANTOMX_WAVE_ROMS
ROM_END

ROM_START( fantomx8 )
	FANTOMX_BOOT

	ROM_REGION( 0x4200000, "nand", 0 )
	ROM_SYSTEM_BIOS( 0, "v210", "Version 2.10" )
	ROMX_LOAD( "tc58dvm92a1_x8_v210.ic53", 0x000000, 0x4200000, CRC(6447846a) SHA1(0ba2faaf979b107d966038a11219fa1ad472f27f), ROM_BIOS(0) )
	ROM_SYSTEM_BIOS( 1, "v107", "Version 1.07" )
	ROMX_LOAD( "tc58dvm92a1_x8_v107.ic53", 0x000000, 0x4200000, CRC(163412cf) SHA1(638d1ae012616be987bdbf601b0b585ce4f5308f), ROM_BIOS(1) )

	FANTOMX_WAVE_ROMS
ROM_END

} // anonymous namespace


SYST( 2004, fantomxr, 0,        0, fantomxr_state::fantomxr, fantomxr, fantomxr_state, empty_init, "Roland", "Fantom-XR Sound Module", 0 )
SYST( 2004, fantomx6, 0,        0, fantomx_state::fantomx6,  fantomx,  fantomx_state,  empty_init, "Roland", "Fantom-X6", 0 )
SYST( 2004, fantomx7, fantomx6, 0, fantomx_state::fantomx7,  fantomx,  fantomx_state,  empty_init, "Roland", "Fantom-X7", 0 )
SYST( 2004, fantomx8, fantomx6, 0, fantomx_state::fantomx8,  fantomx,  fantomx_state,  empty_init, "Roland", "Fantom-X8", 0 )
