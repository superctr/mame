// license:BSD-3-Clause
// copyright-holders:superctr
/**************************************************************************************************

Korg 01/W family (c) 1991

01R/W (rack, KLM-1576 main board):
- NEC uPD70216 (V50) @ 20 MHz
- 128 KB DRAM, 64 KB + 32 KB battery-backed SRAM
- Korg TG88 (Fujitsu MB87726), tone generator, 6 MB of PCM ROM
- Korg WS89 (Fujitsu MB635107), waveshaper, 128 KB table ROM
- Korg DF88 (Fujitsu MB87727), digital filter and amplifier
- Korg MDE (Fujitsu MB87405), effects processor, 64K x 20 DRAM
- Burr-Brown PCM55HP DAC, 4 outputs
- Korg KSP (Mitsubishi M37450M4-616FP), switches, LEDs, value slider, pedals
- 240 x 64 LCD with Toshiba T6963C
- RAM/ROM card slot, PCM card slot

01/W Pro (76 keys, KLM-1589 main board), otherwise as the 01R/W:
- 10 MB of PCM ROM, 256 KB DRAM, no separate sequencer SRAM
- Hitachi HD63265 floppy disk controller, 3.5" 2DD drive
- joystick, aftertouch

TODO:
- KSP is simulated, its mask ROM is not dumped
- waveshaper table ROM is not dumped, its contents are reconstructed from recordings
- PCM ROMs are not dumped, their contents are reconstructed from the 01/W Pro's
- pedals, LCD contrast
- 01/W Pro: keys, floppy disk controller is taken for a HD63266F
- other keyboard models (01/W, 01/WFD, 01/WProX)

**************************************************************************************************/

#include "emu.h"

#include "korg_memcard.h"
#include "korg_mute.h"

#include "bus/generic/carts.h"
#include "bus/generic/slot.h"
#include "bus/midi/midi.h"
#include "cpu/nec/v5x.h"
#include "imagedev/floppy.h"
#include "machine/i8255.h"
#include "machine/nvram.h"
#include "machine/rescap.h"
#include "machine/upd765.h"
#include "sound/korg_df88.h"
#include "sound/korg_mde.h"
#include "sound/korg_tg88.h"
#include "sound/korg_ws89.h"
#include "video/t6963c.h"

#include "formats/hxchfe_dsk.h"

#include "emupal.h"
#include "screen.h"
#include "softlist_dev.h"
#include "speaker.h"

#include <algorithm>

#include "korg01rw.lh"
#include "korg01wpro.lh"


namespace {

class korg01w_state : public driver_device
{
public:
	korg01w_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_ppi(*this, "ppi")
		, m_lcdc(*this, "lcdc")
		, m_tg(*this, "tg")
		, m_ws(*this, "ws")
		, m_df(*this, "df")
		, m_mde(*this, "mde")
		, m_mute(*this, "mute")
		, m_fdc(*this, "fdc")
		, m_floppy(*this, "fdc:0")
		, m_memcard(*this, "memcard")
		, m_pcmcard(*this, "pcmcard")
		, m_seqram(*this, "seqram", 0x10000, ENDIANNESS_LITTLE)
		, m_switches(*this, "SW%u", 0U)
		, m_analog(*this, "AN%u", 0U)
		, m_leds(*this, "led%u.%u", 0U, 0U)
	{ }

	void korg01rw(machine_config &config);
	void korg01wpro(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	static constexpr unsigned KSP_LINES = 5;
	static constexpr unsigned KSP_CHANNELS = 8;
	static constexpr unsigned KSP_QUEUE = 256;

	required_device<v50_device> m_maincpu;
	required_device<i8255_device> m_ppi;
	required_device<t6963c_device> m_lcdc;
	required_device<korg_tg88_device> m_tg;
	required_device<korg_ws89_device> m_ws;
	required_device<korg_df88_device> m_df;
	required_device<korg_mde_device> m_mde;
	required_device<korg_mute_device> m_mute;
	optional_device<hd63266f_device> m_fdc;
	optional_device<floppy_connector> m_floppy;
	required_device<korg_memcard_device> m_memcard;
	required_device<generic_slot_device> m_pcmcard;
	memory_share_creator<u16> m_seqram;
	required_ioport_array<KSP_LINES> m_switches;
	optional_ioport_array<KSP_CHANNELS> m_analog;
	output_finder<4, 4> m_leds;

	emu_timer *m_ksp_timer;
	bool m_ksp_running;
	u8 m_ksp_input;
	u8 m_ksp_column;
	u8 m_ksp_switch[KSP_LINES];
	u8 m_ksp_analog[KSP_CHANNELS];
	u8 m_ksp_queue[KSP_QUEUE];
	u8 m_ksp_head;
	u8 m_ksp_tail;
	u8 m_card_bank;

	void common(machine_config &config) ATTR_COLD;

	void mem_map(address_map &map) ATTR_COLD;
	void rack_mem_map(address_map &map) ATTR_COLD;
	void pro_mem_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;
	void pro_io_map(address_map &map) ATTR_COLD;
	void lcd_map(address_map &map) ATTR_COLD;
	void tg_map(address_map &map) ATTR_COLD;
	void pro_tg_map(address_map &map) ATTR_COLD;

	void palette_init(palette_device &palette) const;

	u8 card_r(offs_t offset);
	void card_w(offs_t offset, u8 data);
	u16 pcm_card_r(offs_t offset);

	u8 ppi_pa_r();
	u8 ppi_pc_r();
	void ppi_pc_w(u8 data);
	void ppi_pb_w(u8 data);
	void pro_ppi_pb_w(u8 data);

	void ksp_queue(u8 data);
	void ksp_scan(bool all);
	void ksp_reset(int state);
	TIMER_CALLBACK_MEMBER(ksp_ready);
	u8 ksp_r();
	void ksp_w(u8 data);
};


void korg01w_state::machine_start()
{
	m_ksp_timer = timer_alloc(FUNC(korg01w_state::ksp_ready), this);

	m_ksp_running = false;
	m_ksp_input = 0;
	m_ksp_column = 0;
	std::fill(std::begin(m_ksp_switch), std::end(m_ksp_switch), 0);
	std::fill(std::begin(m_ksp_analog), std::end(m_ksp_analog), 0);
	m_ksp_head = m_ksp_tail = 0;
	m_card_bank = 0;

	save_item(NAME(m_ksp_running));
	save_item(NAME(m_ksp_input));
	save_item(NAME(m_ksp_column));
	save_item(NAME(m_ksp_switch));
	save_item(NAME(m_ksp_analog));
	save_item(NAME(m_ksp_queue));
	save_item(NAME(m_ksp_head));
	save_item(NAME(m_ksp_tail));
	save_item(NAME(m_card_bank));
}

void korg01w_state::machine_reset()
{
	if (m_fdc)
		m_fdc->set_floppy(m_floppy->get_device());
	ksp_reset(0);
}


/*
    Panel microcontroller
*/

void korg01w_state::ksp_queue(u8 data)
{
	m_ksp_queue[m_ksp_head++] = data;
}

void korg01w_state::ksp_scan(bool all)
{
	for (unsigned line = 0; line < KSP_LINES; line++)
	{
		const u8 state = m_switches[line]->read();
		const u8 changed = all ? 0xff : (state ^ m_ksp_switch[line]);
		m_ksp_switch[line] = state;
		for (unsigned bit = 0; bit < 8; bit++)
		{
			if (BIT(changed, bit))
			{
				ksp_queue(BIT(state, bit) ? 0x60 : 0x40);
				ksp_queue(line * 8 + bit);
			}
		}
	}

	for (unsigned channel = 0; channel < KSP_CHANNELS; channel++)
	{
		const u8 state = m_analog[channel].read_safe(0);
		if (all || state != m_ksp_analog[channel])
		{
			m_ksp_analog[channel] = state;
			ksp_queue(0x20 | channel);
			ksp_queue(state);
		}
	}
}

void korg01w_state::ksp_reset(int state)
{
	if (bool(state) == m_ksp_running)
		return;

	m_ksp_running = state;
	m_ksp_head = m_ksp_tail = 0;
	m_maincpu->set_input_line(INPUT_LINE_IRQ3, CLEAR_LINE);
	if (m_ksp_running)
	{
		ksp_scan(true);
		m_ksp_timer->adjust(attotime::from_msec(10));
	}
	else
		m_ksp_timer->adjust(attotime::never);
}

TIMER_CALLBACK_MEMBER(korg01w_state::ksp_ready)
{
	if (m_ksp_head == m_ksp_tail)
		ksp_scan(false);
	m_maincpu->set_input_line(INPUT_LINE_IRQ3, ASSERT_LINE);
}

u8 korg01w_state::ksp_r()
{
	if (machine().side_effects_disabled())
		return m_ksp_queue[m_ksp_tail];

	switch (m_ksp_input & 0xf0)
	{
	case 0x40:
		m_ksp_column = m_ksp_input & 3;
		break;

	case 0x60:
		for (unsigned i = 0; i < 4; i++)
			m_leds[m_ksp_column][i] = BIT(~m_ksp_input, i);
		break;
	}
	m_ksp_input = 0;

	m_maincpu->set_input_line(INPUT_LINE_IRQ3, CLEAR_LINE);
	if (m_ksp_running)
		m_ksp_timer->adjust(attotime::from_usec(500));

	return m_ksp_head != m_ksp_tail ? m_ksp_queue[m_ksp_tail++] : 0;
}

void korg01w_state::ksp_w(u8 data)
{
	m_ksp_input = data;
}

void korg01w_state::ppi_pb_w(u8 data)
{
	if (!BIT(data, 0))
	{
		m_tg->reset();
		m_df->reset();
		m_mde->reset();
	}
	m_mute->mute_w(BIT(data, 1));
	ksp_reset(BIT(data, 2));
}

void korg01w_state::pro_ppi_pb_w(u8 data)
{
	ppi_pb_w(data);

	floppy_image_device *const floppy = m_floppy->get_device();
	if (floppy)
		floppy->mon_w(!BIT(data, 5));
	m_fdc->reset_w(!BIT(data, 6));
	m_fdc->tc_w(!BIT(data, 7));
}

/*
    Cards
*/

u8 korg01w_state::card_r(offs_t offset)
{
	return m_memcard->read(m_card_bank << 15 | offset);
}

void korg01w_state::card_w(offs_t offset, u8 data)
{
	m_memcard->write(m_card_bank << 15 | offset, data);
}

u16 korg01w_state::pcm_card_r(offs_t offset)
{
	return m_pcmcard->exists() ? m_pcmcard->read16_rom(offset) : 0x00ff; // pulled up and down
}

u8 korg01w_state::ppi_pa_r()
{
	return (m_memcard->detect_r() ? 0xa0 : 0x00) | (m_memcard->protect_r() << 4); // PA5: card battery good
}

u8 korg01w_state::ppi_pc_r()
{
	return m_pcmcard->exists() ? 0x00 : 0x01;
}

void korg01w_state::ppi_pc_w(u8 data)
{
	m_card_bank = BIT(data, 7) | (BIT(data, 6) << 1);
}


/*
    Address maps
*/

void korg01w_state::mem_map(address_map &map)
{
	map(0x40000, 0x4ffff).rw(FUNC(korg01w_state::card_r), FUNC(korg01w_state::card_w)).umask16(0xff00);
	map(0x50000, 0x5ffff).ram().share("nvram");
	map(0x70000, 0x701ff).rw(m_df, FUNC(korg_df88_device::read), FUNC(korg_df88_device::write));
	map(0x74000, 0x743ff).rw(m_tg, FUNC(korg_tg88_device::read), FUNC(korg_tg88_device::write));
	map(0x78000, 0x7807f).w(m_ws, FUNC(korg_ws89_device::write)).umask16(0x00ff);
	map(0x7c000, 0x7c00f).w(m_mde, FUNC(korg_mde_device::write)).umask16(0x00ff);
	map(0x80000, 0xfffff).rom().region("maincpu", 0);
}

void korg01w_state::rack_mem_map(address_map &map)
{
	mem_map(map);
	map(0x00000, 0x1ffff).ram();
	map(0x40000, 0x4ffff).lrw8(
			NAME([this] (offs_t offset) -> u8 { return m_seqram[offset]; }),
			NAME([this] (offs_t offset, u8 data) { m_seqram[offset] = data; })).umask16(0x00ff);
}

void korg01w_state::pro_mem_map(address_map &map)
{
	mem_map(map);
	map(0x00000, 0x3ffff).ram();
}

void korg01w_state::io_map(address_map &map)
{
	map.global_mask(0xffff);
	map(0x0040, 0x0047).rw(m_ppi, FUNC(i8255_device::read), FUNC(i8255_device::write)).umask16(0x00ff);
	map(0x0080, 0x0080).rw(FUNC(korg01w_state::ksp_r), FUNC(korg01w_state::ksp_w));
	map(0x0090, 0x0093).rw(m_lcdc, FUNC(t6963c_device::read), FUNC(t6963c_device::write)).umask16(0x00ff);
}

void korg01w_state::pro_io_map(address_map &map)
{
	io_map(map);
	map(0x0030, 0x0033).m(m_fdc, FUNC(hd63266f_device::map)).umask16(0x00ff);
}

void korg01w_state::lcd_map(address_map &map)
{
	map.global_mask(0x1fff);
	map(0x0000, 0x1fff).ram();
}

void korg01w_state::tg_map(address_map &map)
{
	map(0x0000000, 0x07fffff).rom().region("pcm", 0);
	map(0x0800000, 0x0ffffff).lr16(NAME([] () -> u16 { return 0x00ff; })); // pulled up and down
	map(0x1000000, 0x1ffffff).r(FUNC(korg01w_state::pcm_card_r));
}

void korg01w_state::pro_tg_map(address_map &map)
{
	map(0x0000000, 0x09fffff).rom().region("pcm", 0);
	map(0x1000000, 0x1ffffff).r(FUNC(korg01w_state::pcm_card_r));
}


/*
    Inputs
*/

static INPUT_PORTS_START( korg01rw )
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("7") PORT_CODE(KEYCODE_7_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("8") PORT_CODE(KEYCODE_8_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("9") PORT_CODE(KEYCODE_9_PAD)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("5") PORT_CODE(KEYCODE_5_PAD)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("4") PORT_CODE(KEYCODE_4_PAD)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("6") PORT_CODE(KEYCODE_6_PAD)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Rec/Write") PORT_CODE(KEYCODE_R)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Int/Card")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Bank") PORT_CODE(KEYCODE_B)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Global") PORT_CODE(KEYCODE_G)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Seq") PORT_CODE(KEYCODE_Q)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Edit Prog") PORT_CODE(KEYCODE_O)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Prog") PORT_CODE(KEYCODE_P)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Edit Combi") PORT_CODE(KEYCODE_V)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Combi") PORT_CODE(KEYCODE_C)

	PORT_START("SW2")
	PORT_BIT(0x03, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D") PORT_CODE(KEYCODE_F4)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C") PORT_CODE(KEYCODE_F3)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B") PORT_CODE(KEYCODE_F2)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A") PORT_CODE(KEYCODE_F1)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Page +") PORT_CODE(KEYCODE_PGDN)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Page -") PORT_CODE(KEYCODE_PGUP)

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F") PORT_CODE(KEYCODE_F6)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G") PORT_CODE(KEYCODE_F7)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("H") PORT_CODE(KEYCODE_F8)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("-") PORT_CODE(KEYCODE_LEFT) PORT_CODE(KEYCODE_MINUS_PAD)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("+") PORT_CODE(KEYCODE_RIGHT) PORT_CODE(KEYCODE_PLUS_PAD)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E") PORT_CODE(KEYCODE_F5)

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Compare") PORT_CODE(KEYCODE_BACKSPACE)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("0") PORT_CODE(KEYCODE_0_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("10's Hold") PORT_CODE(KEYCODE_ENTER_PAD)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("2") PORT_CODE(KEYCODE_2_PAD)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1") PORT_CODE(KEYCODE_1_PAD)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("3") PORT_CODE(KEYCODE_3_PAD)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Start/Stop") PORT_CODE(KEYCODE_SPACE)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Reset") PORT_CODE(KEYCODE_HOME)

	PORT_START("AN2")
	PORT_ADJUSTER(0x80, "Value") PORT_MINMAX(0x00, 0xff)

	PORT_START("AN6")
	PORT_BIT(0xff, 0x99, IPT_CUSTOM)
INPUT_PORTS_END

static INPUT_PORTS_START( korg01wpro )
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("+") PORT_CODE(KEYCODE_RIGHT) PORT_CODE(KEYCODE_PLUS_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Page +") PORT_CODE(KEYCODE_PGDN)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("-") PORT_CODE(KEYCODE_LEFT) PORT_CODE(KEYCODE_MINUS_PAD)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Page -") PORT_CODE(KEYCODE_PGUP)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Down") PORT_CODE(KEYCODE_DOWN)

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Reset") PORT_CODE(KEYCODE_HOME)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("9") PORT_CODE(KEYCODE_9_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Compare") PORT_CODE(KEYCODE_BACKSPACE)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Start/Stop") PORT_CODE(KEYCODE_SPACE)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("6") PORT_CODE(KEYCODE_6_PAD)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("3") PORT_CODE(KEYCODE_3_PAD)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Rec/Write") PORT_CODE(KEYCODE_R)

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Bank") PORT_CODE(KEYCODE_B)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Edit Combi") PORT_CODE(KEYCODE_V)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Disk") PORT_CODE(KEYCODE_K)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Combi") PORT_CODE(KEYCODE_C)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Seq") PORT_CODE(KEYCODE_Q)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Edit Prog") PORT_CODE(KEYCODE_O)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Global") PORT_CODE(KEYCODE_G)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Prog") PORT_CODE(KEYCODE_P)

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("0") PORT_CODE(KEYCODE_0_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("7") PORT_CODE(KEYCODE_7_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("10's Hold") PORT_CODE(KEYCODE_ENTER_PAD)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("8") PORT_CODE(KEYCODE_8_PAD)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("2") PORT_CODE(KEYCODE_2_PAD)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("4") PORT_CODE(KEYCODE_4_PAD)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1") PORT_CODE(KEYCODE_1_PAD)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("5") PORT_CODE(KEYCODE_5_PAD)

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("H") PORT_CODE(KEYCODE_F8)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("D") PORT_CODE(KEYCODE_F4)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("G") PORT_CODE(KEYCODE_F7)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("C") PORT_CODE(KEYCODE_F3)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("F") PORT_CODE(KEYCODE_F6)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("B") PORT_CODE(KEYCODE_F2)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("E") PORT_CODE(KEYCODE_F5)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("A") PORT_CODE(KEYCODE_F1)

	PORT_START("AN0")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_X) PORT_NAME("Pitch Bend") PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("AN1")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_Y) PORT_NAME("Modulation") PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("AN2")
	PORT_ADJUSTER(0x80, "Value") PORT_MINMAX(0x00, 0xff)

	PORT_START("AN6")
	PORT_BIT(0xff, 0x99, IPT_CUSTOM)
INPUT_PORTS_END


/*
    Machine configuration
*/

void korg01w_state::palette_init(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x33, 0xca, 0xbd));
	palette.set_pen_color(1, rgb_t(0x0c, 0x4a, 0x50));
}

void korg01w_floppy_formats(format_registration &fr)
{
	floppy_image_device::default_pc_floppy_formats(fr);
	fr.add(FLOPPY_HFE_FORMAT);
}

static void korg01w_floppies(device_slot_interface &device)
{
	device.option_add("35dd", FLOPPY_35_DD);
}

void korg01w_state::common(machine_config &config)
{
	V50(config, m_maincpu, 20_MHz_XTAL);
	m_maincpu->set_addrmap(AS_IO, &korg01w_state::io_map);
	m_maincpu->tout2_cb().set_inputline(m_maincpu, INPUT_LINE_IRQ2);

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0);

	I8255(config, m_ppi); // uPD71055
	m_ppi->out_pc_callback().set(FUNC(korg01w_state::ppi_pc_w));

	KORG_MEMCARD(config, m_memcard).set_new_size(0x10000); // SRC-512
	GENERIC_CARTSLOT(config, m_pcmcard, generic_plain_slot, "korg01w_pcm", "bin");
	m_pcmcard->set_width(GENERIC_ROM16_WIDTH);
	SOFTWARE_LIST(config, "pcm_list").set_original("korg01w_pcm");

	T6963C(config, m_lcdc);
	m_lcdc->set_addrmap(0, &korg01w_state::lcd_map);
	m_lcdc->set_md(4);
	m_lcdc->set_fs(2);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(240, 64);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(t6963c_device::screen_update));
	screen.set_palette("palette");

	PALETTE(config, "palette", FUNC(korg01w_state::palette_init), 2);

	SPEAKER(config, "speaker", 2).front();
	SPEAKER(config, "aux", 2).rear();

	KORG_TG88(config, m_tg, 32_MHz_XTAL);

	KORG_WS89(config, m_ws, 32_MHz_XTAL);
	m_ws->set_table_tag("wstable");
	KORG_DF88(config, m_df, 32_MHz_XTAL);

	KORG_MDE(config, m_mde, 32_MHz_XTAL);
	for (unsigned i = 0; i < 4; i++)
		m_mde->add_route(i, m_mute, 1.0, i);

	KORG_MUTE(config, m_mute);
	m_mute->set_circuit(RES_M(1), CAP_U(0.001), -5.0, 5.0, 3.6);
	m_mute->set_coupling(RES_2_PARALLEL(RES_K(10), RES_K(10)), CAP_U(10), RES_2_PARALLEL(RES_K(100), RES_K(11)), CAP_U(10));
	m_mute->add_route(0, "speaker", -0.5, 0);
	m_mute->add_route(1, "speaker", -0.5, 1);
	m_mute->add_route(2, "aux", -0.5, 0);
	m_mute->add_route(3, "aux", -0.5, 1);

	for (unsigned i = 0; i < 32; i++)
	{
		m_tg->add_route(i, m_ws, 1.0, i);
		m_ws->add_route(i, m_df, 1.0, i);
	}
	for (unsigned i = 0; i < 4; i++)
		m_df->add_route(i, m_mde, 1.0, i);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(v50_device::rxd_w));
	MIDI_PORT(config, "mdout", midiout_slot, "midiout");
	m_maincpu->txd_handler_cb().set("mdout", FUNC(midi_port_device::write_txd));
}

void korg01w_state::korg01rw(machine_config &config)
{
	common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &korg01w_state::rack_mem_map);

	NVRAM(config, "seqram", nvram_device::DEFAULT_ALL_0);

	m_ppi->in_pa_callback().set([this] () -> u8 { return ppi_pa_r() | 0x08; }); // rack
	m_ppi->out_pb_callback().set(FUNC(korg01w_state::ppi_pb_w));
	m_ppi->in_pc_callback().set([this] () -> u8 { return ppi_pc_r() | 0x08; });

	m_tg->set_addrmap(0, &korg01w_state::tg_map);

	config.set_default_layout(layout_korg01rw);
}

void korg01w_state::korg01wpro(machine_config &config)
{
	common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &korg01w_state::pro_mem_map);
	m_maincpu->set_addrmap(AS_IO, &korg01w_state::pro_io_map);

	m_ppi->in_pa_callback().set([this] () -> u8 { return ppi_pa_r() | 0x42; }); // floppy disk drive, 76 keys
	m_ppi->out_pb_callback().set(FUNC(korg01w_state::pro_ppi_pb_w));
	m_ppi->in_pc_callback().set([this] () -> u8 {
		floppy_image_device *const floppy = m_floppy->get_device();
		return ppi_pc_r() | 0x0a | ((floppy && !floppy->ready_r()) ? 0x04 : 0x00); // no pedal
	});

	HD63266F(config, m_fdc, 32_MHz_XTAL / 2); // HD63265
	m_fdc->set_select_lines_connected(false);
	m_fdc->intrq_wr_callback().set_inputline(m_maincpu, INPUT_LINE_IRQ4);
	FLOPPY_CONNECTOR(config, m_floppy, korg01w_floppies, "35dd", korg01w_floppy_formats).enable_sound(true);

	m_tg->set_addrmap(0, &korg01w_state::pro_tg_map);

	config.set_default_layout(layout_korg01wpro);
}


/*
    ROM definitions
*/

#define KORG01W_COMMON \
	ROM_REGION16_LE(0x800000, "pcm", ROMREGION_ERASEFF) /* banks 2 and 3 are 8 bits wide, the low byte pulled up */ \
	ROM_LOAD16_BYTE("mb838000-4a7.ic47",    0x000000, 0x100000, BAD_DUMP CRC(6f9f9c80) SHA1(552df4118d72da9406af533c1a2f94f3618dc069)) /* reconstructed from the 01/W Pro's */ \
	ROM_LOAD16_BYTE("mb838000-4a9.ic49",    0x000001, 0x100000, BAD_DUMP CRC(abc372d8) SHA1(37774c7d7f1019db2876405e9e82727ee03c620e)) /* reconstructed from the 01/W Pro's */ \
	ROM_LOAD16_BYTE("mb838000-4a8.ic48",    0x200000, 0x100000, BAD_DUMP CRC(d835f5f5) SHA1(4a44d649e27e081384a628e7295b11f60346cb7f)) /* reconstructed from the 01/W Pro's */ \
	ROM_LOAD16_BYTE("mb838000-5a0.ic50",    0x200001, 0x100000, BAD_DUMP CRC(7d90be09) SHA1(ba571e47c184d797a0f87f1654eb27ca3f244b3d)) /* reconstructed from the 01/W Pro's */ \
	ROM_LOAD16_BYTE("upd23c8001e-338.ic51", 0x400001, 0x100000, BAD_DUMP CRC(b8839a69) SHA1(0a47ec4127983e825e19c78b52e3e6d310e03fcc)) /* reconstructed from the 01/W Pro's */ \
	ROM_LOAD16_BYTE("upd23c8001e-339.ic52", 0x600001, 0x100000, BAD_DUMP CRC(3b083769) SHA1(0c52d6e222f6bb21f64e88d4f53ed6a7302ea2aa)) /* reconstructed from the 01/W Pro's */ \
	\
	ROM_REGION16_LE(0x20000, "wstable", 0) \
	ROM_LOAD("lh531ap6.ic43", 0x00000, 0x20000, BAD_DUMP CRC(0e6cb6a1) SHA1(8f2b5455a4621b557c9ceee57eb4b1979e0eb027)) /* handcrafted from recordings */ \
	\
	ROM_REGION(0x2000, "ksp", 0) \
	ROM_LOAD("m37450m4-616fp.ic16", 0x0000, 0x2000, NO_DUMP) \
	\
	ROM_REGION(0x400, "lcdc:cgrom", 0) \
	ROM_LOAD("t6963c_0101.bin", 0x000, 0x400, CRC(547d118b) SHA1(0dd3e3acd3d47e6ece644c98c390fc86587373e9))

ROM_START( korg01rw )
	ROM_REGION16_LE(0x80000, "maincpu", 0)
	ROM_LOAD16_BYTE("912262.ic31", 0x00000, 0x40000, CRC(d9d2b9b0) SHA1(0ffac24e07baa00af8eed5f369c4fd9f115c7ff1))
	ROM_LOAD16_BYTE("912162.ic32", 0x00001, 0x40000, CRC(e62f608e) SHA1(61fb98d9ae9d7db96c6c66bacd5e9e9ac4a6ba12))

	KORG01W_COMMON

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "01rw_factory.bin", 0x0000, 0x10000, CRC(835226b7) SHA1(fbb9e72682d87c93d6548b173be3dddc4787d4fb) )

	ROM_REGION( 0x10000, "seqram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "01rw_factory_seq.bin", 0x0000, 0x10000, CRC(6693f170) SHA1(b93c42d39f177f8bc1a92d025860cca6237caa3d) )
ROM_END

ROM_START( korg01rw37 )
	ROM_REGION16_LE(0x80000, "maincpu", ROMREGION_ERASEFF)
	ROM_LOAD16_BYTE("910539.ic31", 0x00000, 0x40000, CRC(cdfbe53f) SHA1(2b7a7bffb40b554e97c346265a7acc67d6a43e97))
	ROM_LOAD16_BYTE("910439.ic32", 0x40001, 0x20000, CRC(843435b0) SHA1(8623e9a04b9553fd1527328ce60e1105820b88e5))

	KORG01W_COMMON

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "01rw_factory.bin", 0x0000, 0x10000, CRC(835226b7) SHA1(fbb9e72682d87c93d6548b173be3dddc4787d4fb) )

	ROM_REGION( 0x10000, "seqram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "01rw_factory_seq.bin", 0x0000, 0x10000, CRC(6693f170) SHA1(b93c42d39f177f8bc1a92d025860cca6237caa3d) )
ROM_END

ROM_START( korg01wpro )
	ROM_REGION16_LE(0x80000, "maincpu", 0)
	ROM_LOAD16_BYTE("912258.ic26", 0x00000, 0x40000, CRC(f359b3de) SHA1(d24ca572a4512e03f0cc5a8d7c21d744ef055384))
	ROM_LOAD16_BYTE("912158.ic25", 0x00001, 0x40000, CRC(591bb90a) SHA1(2c39d2eddfa793f1a6d083319de9fa5d63e04c8b))

	ROM_REGION16_LE(0xa00000, "pcm", 0)
	ROM_LOAD("lh5375nb.ic5", 0x000000, 0x200000, CRC(3d6b7302) SHA1(edf97bb8c523feb51f13ece471ad480b46c018ce))
	ROM_LOAD("lh5375nd.ic6", 0x200000, 0x200000, CRC(3f595643) SHA1(9502b5d5586b7785c1166909a40ce87b80e409f3))
	ROM_LOAD("lh5375ne.ic7", 0x400000, 0x200000, CRC(22bf402e) SHA1(bac5c9e69fffeee676f43f7bc240511e71a9d874))
	ROM_LOAD("lh5375nh.ic8", 0x600000, 0x200000, CRC(81b657ea) SHA1(25cdedb7f1a96eec46a7e667208fbda3fbbab59b))
	ROM_LOAD("lh5375nj.ic9", 0x800000, 0x200000, CRC(500ea098) SHA1(25fca78556b755ae5a2130130fdc4ab2b73601ba))

	ROM_REGION16_LE(0x20000, "wstable", 0)
	ROM_LOAD("lh531ap6.ic14", 0x00000, 0x20000, BAD_DUMP CRC(0e6cb6a1) SHA1(8f2b5455a4621b557c9ceee57eb4b1979e0eb027)) // handcrafted from recordings

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4.ic55", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x400, "lcdc:cgrom", 0)
	ROM_LOAD("t6963c_0101.bin", 0x000, 0x400, CRC(547d118b) SHA1(0dd3e3acd3d47e6ece644c98c390fc86587373e9))

	ROM_REGION( 0x10000, "nvram", ROMREGION_ERASE00 )
	ROM_LOAD_OPTIONAL( "01wpro_factory.bin", 0x0000, 0x10000, CRC(fd5f6092) SHA1(e81b675625a26580c91b54e13ad83875fbd17300) )
ROM_END

} // anonymous namespace


SYST(1992, korg01rw,   0,        0, korg01rw, korg01rw, korg01w_state, empty_init, "Korg", "01R/W (v62)", MACHINE_NOT_WORKING | MACHINE_SUPPORTS_SAVE)
SYST(1992, korg01rw37, korg01rw, 0, korg01rw, korg01rw, korg01w_state, empty_init, "Korg", "01R/W (v37)", MACHINE_NOT_WORKING | MACHINE_SUPPORTS_SAVE)
SYST(1992, korg01wpro, 0,        0, korg01wpro, korg01wpro, korg01w_state, empty_init, "Korg", "01/W Pro (v58)", MACHINE_NOT_WORKING | MACHINE_SUPPORTS_SAVE)
