// license:BSD-3-Clause
// copyright-holders:AJR, superctr
/****************************************************************************

    Skeleton driver for Korg WaveStation vector synthesizer.

    The A/D's two analog inputs: MAME's audio input, or a stereo WAV file
    on the tape_in slot (-cass), plays from power-on.

    TODO:
    - INPUT LEVEL meter (IR2E27A and clip latch, not driven by the CPU)
    - KSP (M37450M4-233FP) simulated at a high level, mask ROM not dumped
    - EX keyboard keys

****************************************************************************/

#include "emu.h"
#include "korg_memcard.h"

#include "bus/generic/carts.h"
#include "bus/generic/slot.h"
#include "bus/midi/midi.h"
#include "cpu/h16/hd641016.h"
#include "cpu/m6502/m3745x.h"
#include "imagedev/cassette.h"
#include "machine/i8255.h"
#include "machine/nvram.h"
#include "sound/korg_df88.h"
#include "sound/korg_mde.h"
#include "sound/korg_tg88.h"
#include "video/hd44780.h"
#include "video/t6963c.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#define LOG_UNMAPPED (1U << 1)
#define LOG_KSP      (1U << 2)

#define VERBOSE (LOG_UNMAPPED)
#include "logmacro.h"


namespace {

class korgws_state : public driver_device
{
public:
	korgws_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_ksp(*this, "ksp")
		, m_lcdc(*this, "lcdc")
		, m_hd44780(*this, "hd44780")
		, m_ppi(*this, "ppi")
		, m_tg(*this, "tg")
		, m_df(*this, "df")
		, m_mde(*this, "mde")
		, m_progcard(*this, "progcard")
		, m_pcmcard(*this, "pcmcard")
		, m_waves(*this, "exroms")
		, m_wavedata(*this, "wavedata")
		, m_base(*this, "baseroms")
		, m_boot_view(*this, "boot")
		, m_switches(*this, "SW%u", 0U)
		, m_analog(*this, "AD%u", 0U)
		, m_encoder(*this, "ENCODER")
		, m_keys(*this, "KEY%u", 0U)
		, m_lamp_perf(*this, "perf")
		, m_lamp_multi(*this, "multi")
		, m_lamp_edit(*this, "edit")
		, m_lamp_write(*this, "write-compare")
		, m_lamp_midi(*this, "midi")
		, m_lamp_compare(*this, "compare")
	{
	}

	void korgws(machine_config &config);
	void korgwsex(machine_config &config);
	void korgwsad(machine_config &config);
	void korgwssr(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	u16 unmapped_r(offs_t offset, u16 mem_mask);
	void unmapped_w(offs_t offset, u16 data, u16 mem_mask);

	void progcard_detect_w(int state);
	DECLARE_DEVICE_IMAGE_LOAD_MEMBER(pcm_card_load);
	DECLARE_DEVICE_IMAGE_UNLOAD_MEMBER(pcm_card_unload);
	u16 pcm_card_r(offs_t offset);
	template <unsigned Channel> u16 analog_input_r();
	void pcm_card_detect();

	void common_map(address_map &map) ATTR_COLD;
	void h16_map(address_map &map) ATTR_COLD;
	void wssr_map(address_map &map) ATTR_COLD;
	void lcd_map(address_map &map) ATTR_COLD;
	void tg_map(address_map &map) ATTR_COLD;
	void tg_ad_map(address_map &map) ATTR_COLD;
	void tg_sr_map(address_map &map) ATTR_COLD;

	void palette_init(palette_device &palette) const;
	void palette_init_sr(palette_device &palette) const;

	void sr_panel_w(u8 data);
	u8 sr_keys_r();
	void sr_rows_w(u8 data);

	void ksp_queue(u8 data);
	void ksp_scan(bool all);
	void ksp_reset_w(int state);
	void ksp_rxd_w(int state);
	void ksp_command(u8 data);
	TIMER_CALLBACK_MEMBER(ksp_ready);
	TIMER_CALLBACK_MEMBER(encoder_step);

	required_device<hd641016_device> m_maincpu;
	required_device<m3745x_device> m_ksp;
	optional_device<t6963c_device> m_lcdc;
	optional_device<hd44780_device> m_hd44780;
	optional_device<i8255_device> m_ppi;
	required_device<korg_tg88_device> m_tg;
	required_device<korg_df88_device> m_df;
	required_device<korg_mde_device> m_mde;
	required_device<korg_memcard_device> m_progcard;
	required_device<generic_slot_device> m_pcmcard;
	u32 m_pcm_mask = 0x3ffff;
	optional_region_ptr<u8> m_waves;
	optional_region_ptr<u8> m_wavedata;
	optional_region_ptr<u8> m_base;
	memory_view m_boot_view;
	optional_ioport_array<5> m_switches;
	optional_ioport_array<8> m_analog;
	required_ioport m_encoder;
	optional_ioport_array<4> m_keys;
	output_finder<> m_lamp_perf;
	output_finder<> m_lamp_multi;
	output_finder<> m_lamp_edit;
	output_finder<> m_lamp_write;
	output_finder<> m_lamp_midi;
	output_finder<> m_lamp_compare;

	std::unique_ptr<u16[]> m_ram;
	memory_passthrough_handler m_boot_tap;
	std::set<offs_t> m_unmapped_logged;

	emu_timer *m_ksp_timer;
	emu_timer *m_encoder_timer;
	bool m_ksp_running;
	bool m_ksp_srdy;
	u8 m_ksp_tx;
	u8 m_ksp_rx;
	u8 m_ksp_bits;
	u8 m_ksp_select;
	u8 m_ksp_port[2];
	u8 m_ksp_switch[5];
	u8 m_ksp_analog[8];
	u8 m_ksp_queue[256];
	u8 m_ksp_head;
	u8 m_ksp_tail;
	u8 m_encoder_pos;
	u8 m_encoder_phase;
	u8 m_sr_rows;
};

void korgws_state::machine_start()
{
	m_ram = make_unique_clear<u16[]>(0x20000 / 2);
	subdevice<nvram_device>("nvram")->set_base(m_ram.get(), 0x20000);
	m_boot_view[1].install_ram(0x000000, 0x01ffff, m_ram.get());
	m_boot_view.select(0);

	m_ksp_timer = timer_alloc(FUNC(korgws_state::ksp_ready), this);
	m_encoder_timer = timer_alloc(FUNC(korgws_state::encoder_step), this);
	m_ksp_running = false;
	m_ksp_srdy = false;
	m_ksp_tx = 0;
	m_ksp_rx = 0;
	m_ksp_bits = 0;
	m_ksp_select = 0;
	std::fill(std::begin(m_ksp_port), std::end(m_ksp_port), 0);
	std::fill(std::begin(m_ksp_switch), std::end(m_ksp_switch), 0);
	std::fill(std::begin(m_ksp_analog), std::end(m_ksp_analog), 0);
	m_ksp_head = m_ksp_tail = 0;
	m_encoder_pos = 0;
	m_encoder_phase = 0;
	m_sr_rows = 0xf0;

	save_item(NAME(m_ksp_running));
	save_item(NAME(m_ksp_srdy));
	save_item(NAME(m_ksp_tx));
	save_item(NAME(m_ksp_rx));
	save_item(NAME(m_ksp_bits));
	save_item(NAME(m_ksp_select));
	save_item(NAME(m_ksp_port));
	save_item(NAME(m_ksp_switch));
	save_item(NAME(m_ksp_analog));
	save_item(NAME(m_ksp_queue));
	save_item(NAME(m_ksp_head));
	save_item(NAME(m_ksp_tail));
	save_item(NAME(m_encoder_pos));
	save_item(NAME(m_encoder_phase));
	save_item(NAME(m_sr_rows));
}

void korgws_state::machine_reset()
{
	ksp_reset_w(0);
	m_maincpu->dcd0_w(!m_progcard->detect_r());
	pcm_card_detect();
	if (m_hd44780)
	{
		m_maincpu->cts0_w(1);
		m_maincpu->cts1_w(1);
	}
	m_encoder_pos = m_encoder->read();
	m_encoder_timer->adjust(attotime::from_usec(250), 0, attotime::from_usec(250));

	m_boot_view.select(0);
	m_boot_tap.remove();
	m_boot_tap = m_maincpu->space(AS_PROGRAM).install_read_tap(0xc00000, 0xc7ffff, "boot",
			[this] (offs_t offset, u16 &data, u16 mem_mask)
			{
				if (!machine().side_effects_disabled())
				{
					m_boot_view.select(1);
					m_boot_tap.remove();
				}
			},
			&m_boot_tap);
}

u16 korgws_state::unmapped_r(offs_t offset, u16 mem_mask)
{
	if (!machine().side_effects_disabled() && m_unmapped_logged.insert(offset).second)
		LOGMASKED(LOG_UNMAPPED, "%s: unmapped read from %06X & %04X\n", machine().describe_context(), offset * 2, mem_mask);
	return 0;
}

void korgws_state::unmapped_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (m_unmapped_logged.insert(offset | 0x800000).second)
		LOGMASKED(LOG_UNMAPPED, "%s: unmapped write %04X & %04X to %06X\n", machine().describe_context(), data, mem_mask, offset * 2);
}


/*
    Cards
*/

void korgws_state::progcard_detect_w(int state)
{
	m_maincpu->dcd0_w(!state);
}

DEVICE_IMAGE_LOAD_MEMBER(korgws_state::pcm_card_load)
{
	const u32 size = m_pcmcard->common_get_size("rom");
	const u32 most = m_hd44780 ? 0x1000000 : 0x80000;
	if (size < 0x40 || size > most || (size & 1))
		return std::make_pair(image_error::INVALIDLENGTH, m_hd44780 ? "PCM cards are up to 16 MB" : "PCM cards are up to 512 KB");

	u32 room = 0x80000;
	while (room < size)
		room <<= 1;
	m_pcmcard->rom_alloc(room, GENERIC_ROM16_WIDTH, ENDIANNESS_LITTLE);
	u8 *const rom = m_pcmcard->get_rom_base();
	std::fill_n(rom, room, 0);
	m_pcmcard->common_load_rom(rom, size, "rom");
	m_pcm_mask = room / 2 - 1;
	pcm_card_detect();

	return std::make_pair(std::error_condition(), std::string());
}

DEVICE_IMAGE_UNLOAD_MEMBER(korgws_state::pcm_card_unload)
{
	m_maincpu->dcd1_w(m_hd44780 ? 1 : 0);
}

u16 korgws_state::pcm_card_r(offs_t offset)
{
	return m_pcmcard->exists() ? m_pcmcard->read16_rom(offset & m_pcm_mask) : 0;
}

void korgws_state::pcm_card_detect()
{
	m_maincpu->dcd1_w(m_pcmcard->exists() == !m_hd44780);
}


/*
    Key scan processor
*/

void korgws_state::ksp_queue(u8 data)
{
	m_ksp_queue[m_ksp_head++] = data;
}

void korgws_state::ksp_scan(bool all)
{
	for (unsigned line = 0; line < 5; line++)
	{
		if (!m_switches[line])
			continue;
		const u8 state = m_switches[line]->read();
		const u8 changed = all ? 0 : (state ^ m_ksp_switch[line]);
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

	for (unsigned channel = 0; channel < 8; channel++)
	{
		if (!m_analog[channel])
			continue;
		const u8 state = m_analog[channel]->read();
		if (all || state != m_ksp_analog[channel])
		{
			m_ksp_analog[channel] = state;
			ksp_queue(0x20 | channel);
			ksp_queue(state);
		}
	}
}

void korgws_state::ksp_reset_w(int state)
{
	if (bool(state) == m_ksp_running)
		return;

	m_ksp_running = state;
	m_ksp_head = m_ksp_tail = 0;
	m_ksp_srdy = false;
	m_ksp_select = 0;
	m_maincpu->set_input_line(hd641016_device::IRQ0_LINE, CLEAR_LINE);
	if (m_ksp_running)
	{
		ksp_scan(true);
		m_ksp_timer->adjust(attotime::from_msec(10));
	}
	else
		m_ksp_timer->adjust(attotime::never);
}

TIMER_CALLBACK_MEMBER(korgws_state::ksp_ready)
{
	if (m_ksp_head == m_ksp_tail)
		ksp_scan(false);
	m_ksp_tx = m_ksp_head != m_ksp_tail ? m_ksp_queue[m_ksp_tail++] : 0;
	m_ksp_rx = 0;
	m_ksp_bits = 0;
	m_ksp_srdy = true;
	m_maincpu->rxd1_w(BIT(m_ksp_tx, 0));
	m_maincpu->set_input_line(hd641016_device::IRQ0_LINE, ASSERT_LINE);
}

void korgws_state::ksp_rxd_w(int state)
{
	if (!m_ksp_srdy)
		return;

	if (m_ksp_bits == 0)
		m_maincpu->set_input_line(hd641016_device::IRQ0_LINE, CLEAR_LINE);
	m_ksp_rx = (m_ksp_rx >> 1) | (state ? 0x80 : 0);
	if (++m_ksp_bits < 8)
	{
		m_maincpu->rxd1_w(BIT(m_ksp_tx, m_ksp_bits));
		return;
	}

	m_ksp_srdy = false;
	m_maincpu->rxd1_w(1);
	ksp_command(m_ksp_rx);
	m_ksp_timer->adjust(attotime::from_usec(500));
}

void korgws_state::ksp_command(u8 data)
{
	switch (data & 0xf0)
	{
	case 0x40:
		m_ksp_select = data & 1;
		break;

	case 0x60:
		if (m_ksp_port[m_ksp_select] != (data & 0x0f))
			LOGMASKED(LOG_KSP, "KSP: port %d = %X\n", m_ksp_select, data & 0x0f);
		m_ksp_port[m_ksp_select] = data & 0x0f;
		if (m_ksp_select == 0)
		{
			m_lamp_compare = BIT(data, 0);
			m_lamp_midi = BIT(data, 3);
			m_mde->set_output_gain(ALL_OUTPUTS, BIT(data, 2) ? 0.0 : 1.0);
		}
		break;

	default:
		LOGMASKED(LOG_KSP, "KSP: command %02X\n", data);
		break;
	}
}

TIMER_CALLBACK_MEMBER(korgws_state::encoder_step)
{
	static const u8 gray[4] = { 0, 1, 3, 2 };
	const u8 target = m_encoder->read();
	if (target == m_encoder_pos)
		return;

	if (s8(target - m_encoder_pos) > 0)
		m_encoder_phase++;
	else
		m_encoder_phase--;
	if ((m_encoder_phase & 3) == 0)
		m_encoder_pos += s8(target - m_encoder_pos) > 0 ? 1 : -1;

	const u8 lines = gray[m_encoder_phase & 3];
	m_maincpu->cts1_w(BIT(lines, 0));
	m_maincpu->cts0_w(BIT(lines, 1));
}


/*
    SR panel
*/

void korgws_state::sr_panel_w(u8 data)
{
	if (BIT(data, 6))
	{
		m_hd44780->rs_w(BIT(data, 4));
		m_hd44780->rw_w(BIT(data, 5));
		m_hd44780->e_w(1);
	}
	else
	{
		m_hd44780->e_w(0);
		m_hd44780->rs_w(BIT(data, 4));
		m_hd44780->rw_w(BIT(data, 5));
	}

	m_lamp_write = BIT(data, 0);
	m_lamp_perf = BIT(data, 1);
	m_lamp_multi = !BIT(data, 1);
	m_lamp_edit = BIT(data, 2);
	m_lamp_midi = BIT(data, 3);
	m_mde->set_output_gain(ALL_OUTPUTS, BIT(data, 7) ? 0.0 : 1.0);
}

u8 korgws_state::sr_keys_r()
{
	u8 data = 0x0f;
	for (unsigned row = 0; row < 4; row++)
		if (!BIT(m_sr_rows, row + 4))
			data &= m_keys[row]->read();
	return data;
}

void korgws_state::sr_rows_w(u8 data)
{
	m_sr_rows = data;
}


void korgws_state::common_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(korgws_state::unmapped_r), FUNC(korgws_state::unmapped_w));
	map(0x000000, 0x01ffff).view(m_boot_view);
	m_boot_view[0](0x000000, 0x01ffff).rom().region("sysroms", 0);
}

void korgws_state::h16_map(address_map &map)
{
	common_map(map);
	map(0xc00000, 0xc3ffff).rom().region("sysroms", 0);
	map(0x040000, 0x04ffff).rw(m_progcard, FUNC(korg_memcard_device::read), FUNC(korg_memcard_device::write)).umask16(0xff00);
	map(0x080000, 0x0803ff).rw(m_tg, FUNC(korg_tg88_device::read), FUNC(korg_tg88_device::write));
	map(0x0c0000, 0x0c03ff).rw(m_df, FUNC(korg_df88_device::read), FUNC(korg_df88_device::write));
	map(0x140000, 0x14000f).w(m_mde, FUNC(korg_mde_device::write)).umask16(0x00ff);
	map(0x100000, 0x103fff).lrw8(
			NAME([this] () { return m_lcdc->read(0); }),
			NAME([this] (u8 data) { m_lcdc->write(0, data); })).umask16(0xff00);
	map(0x104000, 0x107fff).lrw8(
			NAME([this] () { return m_lcdc->read(1); }),
			NAME([this] (u8 data) { m_lcdc->write(1, data); })).umask16(0xff00);
}

void korgws_state::wssr_map(address_map &map)
{
	common_map(map);
	map(0xc00000, 0xc7ffff).rom().region("sysroms", 0);
	map(0x080000, 0x08ffff).rw(m_progcard, FUNC(korg_memcard_device::read), FUNC(korg_memcard_device::write)).umask16(0xff00);
	map(0x100000, 0x1003ff).rw(m_tg, FUNC(korg_tg88_device::read), FUNC(korg_tg88_device::write));
	map(0x180000, 0x1803ff).rw(m_df, FUNC(korg_df88_device::read), FUNC(korg_df88_device::write));
	map(0x200000, 0x200007).rw(m_ppi, FUNC(i8255_device::read), FUNC(i8255_device::write)).umask16(0xff00);
	map(0x280000, 0x28000f).w(m_mde, FUNC(korg_mde_device::write)).umask16(0x00ff);
}


void korgws_state::lcd_map(address_map &map)
{
	map.global_mask(0x1fff);
	map(0x0000, 0x1fff).ram();
}

void korgws_state::tg_map(address_map &map)
{
	map(0x1000000, 0x11fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_base ? m_base[offset] << 8 : 0; }));
	map(0x1200000, 0x12fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_base ? m_base[0x100001 + offset * 2] << 8 | m_base[0x100000 + offset * 2] : 0; }));
	map(0x1400000, 0x14fffff).r(FUNC(korgws_state::pcm_card_r));
	map(0x1500000, 0x16fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_waves ? m_waves[offset] << 8 : 0; }));
	map(0x1700000, 0x17fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_waves ? m_waves[0x100001 + offset * 2] << 8 | m_waves[0x100000 + offset * 2] : 0; }));
}

template <unsigned Channel>
u16 korgws_state::analog_input_r()
{
	return std::clamp<int>(std::lround(m_tg->wave_input(Channel) * 32768.0), -32768, 32767) & 0xfffe;
}

void korgws_state::tg_ad_map(address_map &map)
{
	tg_map(map);
	map(0x1300000, 0x137ffff).r(FUNC(korgws_state::analog_input_r<0>));
	map(0x1380000, 0x13fffff).r(FUNC(korgws_state::analog_input_r<1>));
}

void korgws_state::tg_sr_map(address_map &map)
{
	map(0x0000000, 0x0ffffff).r(FUNC(korgws_state::pcm_card_r));
	map(0x1000000, 0x11fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_wavedata[0x300000 + offset] << 8; }));
	map(0x1200000, 0x12fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_wavedata[0x100001 + offset * 2] << 8 | m_wavedata[0x100000 + offset * 2]; }));
	map(0x1500000, 0x16fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_wavedata[0x200000 + (offset ^ 0x80000)] << 8; }));
	map(0x1700000, 0x17fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_wavedata[0x000001 + offset * 2] << 8 | m_wavedata[offset * 2]; }));
}

void korgws_state::palette_init(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x33, 0xca, 0xbd));
	palette.set_pen_color(1, rgb_t(0x0c, 0x4a, 0x50));
}

void korgws_state::palette_init_sr(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0xb4, 0xe6, 0x2c));
	palette.set_pen_color(1, rgb_t(0x2a, 0x3a, 0x10));
}


static INPUT_PORTS_START(korgws)
	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Enter") PORT_CODE(KEYCODE_ENTER) PORT_CODE(KEYCODE_ENTER_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("0") PORT_CODE(KEYCODE_0_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Mark/Jump") PORT_CODE(KEYCODE_J)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Footswitch") PORT_CODE(KEYCODE_F)
	PORT_BIT(0xf0, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("SKEY2") PORT_CODE(KEYCODE_F2)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("SKEY1") PORT_CODE(KEYCODE_F1)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Dec") PORT_CODE(KEYCODE_MINUS)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Inc") PORT_CODE(KEYCODE_EQUALS)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Right") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Left") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Up") PORT_CODE(KEYCODE_UP)

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("3") PORT_CODE(KEYCODE_3_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("-") PORT_CODE(KEYCODE_MINUS_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Exit") PORT_CODE(KEYCODE_ESC)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Compare") PORT_CODE(KEYCODE_C)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("SKEY6") PORT_CODE(KEYCODE_F6)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("SKEY5") PORT_CODE(KEYCODE_F5)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("SKEY4") PORT_CODE(KEYCODE_F4)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("SKEY3") PORT_CODE(KEYCODE_F3)

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("7") PORT_CODE(KEYCODE_7_PAD)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("8") PORT_CODE(KEYCODE_8_PAD)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("9") PORT_CODE(KEYCODE_9_PAD)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("4") PORT_CODE(KEYCODE_4_PAD)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("5") PORT_CODE(KEYCODE_5_PAD)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("6") PORT_CODE(KEYCODE_6_PAD)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("1") PORT_CODE(KEYCODE_1_PAD)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("2") PORT_CODE(KEYCODE_2_PAD)

	PORT_START("ENCODER")
	PORT_BIT(0xff, 0x00, IPT_DIAL) PORT_NAME("Value") PORT_SENSITIVITY(50) PORT_KEYDELTA(1) PORT_CODE_DEC(KEYCODE_PGDN) PORT_CODE_INC(KEYCODE_PGUP)
INPUT_PORTS_END

static INPUT_PORTS_START(korgwsex)
	PORT_INCLUDE(korgws)

	PORT_START("AD0")
	PORT_BIT(0xff, 0x80, IPT_PADDLE) PORT_NAME("Pitch Wheel") PORT_SENSITIVITY(50) PORT_KEYDELTA(4) PORT_CENTERDELTA(16) PORT_PLAYER(2)

	PORT_START("AD1")
	PORT_BIT(0xff, 0x00, IPT_PEDAL3) PORT_NAME("Aftertouch") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD2")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_X) PORT_NAME("Joystick X") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD3")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_Y) PORT_NAME("Joystick Y") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD4")
	PORT_BIT(0xff, 0x00, IPT_PEDAL2) PORT_NAME("Assignable Pedal 2") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD5")
	PORT_BIT(0xff, 0x00, IPT_PEDAL) PORT_NAME("Assignable Pedal 1") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD6")
	PORT_BIT(0xff, 0x00, IPT_PADDLE_V) PORT_NAME("Mod Wheel") PORT_SENSITIVITY(50) PORT_KEYDELTA(4) PORT_PLAYER(2)

	PORT_START("AD7")
	PORT_BIT(0xff, 0xb2, IPT_UNUSED)
INPUT_PORTS_END

static INPUT_PORTS_START(korgwsad)
	PORT_INCLUDE(korgws)

	PORT_START("AD0")
	PORT_BIT(0xff, 0xb2, IPT_UNUSED)

	PORT_START("AD1")
	PORT_BIT(0xff, 0xb2, IPT_UNUSED)

	PORT_START("AD2")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_X) PORT_NAME("Joystick X") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD3")
	PORT_BIT(0xff, 0x80, IPT_AD_STICK_Y) PORT_NAME("Joystick Y") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD4")
	PORT_BIT(0xff, 0x00, IPT_PEDAL2) PORT_NAME("Assignable Pedal 2") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)

	PORT_START("AD5")
	PORT_BIT(0xff, 0x00, IPT_PEDAL) PORT_NAME("Assignable Pedal 1") PORT_SENSITIVITY(50) PORT_KEYDELTA(4)
INPUT_PORTS_END

static INPUT_PORTS_START(korgwssr)
	PORT_START("KEY0")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("minus-no") PORT_CODE(KEYCODE_MINUS)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("page-minus") PORT_CODE(KEYCODE_PGDN)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("midi-global") PORT_CODE(KEYCODE_G)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("write-compare") PORT_CODE(KEYCODE_W)
	PORT_BIT(0xf0, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("KEY1")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("plus-yes") PORT_CODE(KEYCODE_EQUALS)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("page-plus") PORT_CODE(KEYCODE_PGUP)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("edit") PORT_CODE(KEYCODE_E)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("multi") PORT_CODE(KEYCODE_M)
	PORT_BIT(0xf0, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("KEY2")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("cursor-down") PORT_CODE(KEYCODE_DOWN)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("cursor-right") PORT_CODE(KEYCODE_RIGHT)
	PORT_BIT(0x04, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("perf") PORT_CODE(KEYCODE_P)
	PORT_BIT(0x08, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("bank") PORT_CODE(KEYCODE_B)
	PORT_BIT(0xf0, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("KEY3")
	PORT_BIT(0x01, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("cursor-up") PORT_CODE(KEYCODE_UP)
	PORT_BIT(0x02, IP_ACTIVE_LOW, IPT_OTHER) PORT_NAME("cursor-left") PORT_CODE(KEYCODE_LEFT)
	PORT_BIT(0xfc, IP_ACTIVE_LOW, IPT_UNUSED)

	PORT_START("ENCODER")
	PORT_BIT(0xff, 0x00, IPT_UNUSED)
INPUT_PORTS_END

void korgws_state::korgws(machine_config &config)
{
	HD641016(config, m_maincpu, 20_MHz_XTAL); // HD641016CP10
	m_maincpu->set_addrmap(AS_PROGRAM, &korgws_state::h16_map);
	m_maincpu->txd1_handler().set(FUNC(korgws_state::ksp_rxd_w));
	m_maincpu->rts1_handler().set(FUNC(korgws_state::ksp_reset_w));

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0); // 128K battery-backed RAM

	M37450(config, m_ksp, 20_MHz_XTAL / 2).set_disable(); // M37450M4-233FP

	T6963C(config, m_lcdc);
	m_lcdc->set_addrmap(0, &korgws_state::lcd_map);
	m_lcdc->set_md(4);
	m_lcdc->set_fs(2);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(240, 64);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(t6963c_device::screen_update));
	screen.set_palette("palette");
	PALETTE(config, "palette", FUNC(korgws_state::palette_init), 2);

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(hd641016_device::rxd0_w));
	MIDI_PORT(config, "mdout", midiout_slot, "midiout");
	m_maincpu->txd0_handler().set("mdout", FUNC(midi_port_device::write_txd));

	SPEAKER(config, "speaker", 2).front();

	KORG_TG88(config, m_tg, 32_MHz_XTAL);
	m_tg->set_addrmap(0, &korgws_state::tg_map);
	KORG_DF88(config, m_df, 32_MHz_XTAL);
	KORG_MDE(config, m_mde, 32_MHz_XTAL);
	for (unsigned i = 0; i < 32; i++)
		m_tg->add_route(i, m_df, 1.0, i);
	m_df->add_route(0, m_mde, 1.0, 0);
	m_df->add_route(1, m_mde, 1.0, 2);
	m_df->add_route(2, m_mde, 1.0, 1);
	m_df->add_route(3, m_mde, 1.0, 3);
	m_mde->add_route(0, "speaker", 1.0, 0);
	m_mde->add_route(1, "speaker", 1.0, 1);

	KORG_MEMCARD(config, m_progcard);
	m_progcard->detect_handler().set(FUNC(korgws_state::progcard_detect_w));
	GENERIC_CARTSLOT(config, m_pcmcard, generic_plain_slot, nullptr, "bin");
	m_pcmcard->set_width(GENERIC_ROM16_WIDTH);
	m_pcmcard->set_device_load(FUNC(korgws_state::pcm_card_load));
	m_pcmcard->set_device_unload(FUNC(korgws_state::pcm_card_unload));
}

void korgws_state::korgwsex(machine_config &config)
{
	korgws(config);
	m_df->set_shift(6);
}

void korgws_state::korgwsad(machine_config &config)
{
	korgws(config);
	m_tg->set_addrmap(0, &korgws_state::tg_ad_map);
	m_tg->set_wave_inputs(2);

	microphone_device &line_in(MICROPHONE(config, "line_in", 2));
	line_in.front();
	line_in.add_route(0, m_tg, 1.0, 0);
	line_in.add_route(1, m_tg, 1.0, 1);

	cassette_image_device &tape_in(CASSETTE(config, "tape_in"));
	tape_in.set_stereo();
	tape_in.set_default_state(CASSETTE_PLAY | CASSETTE_MOTOR_ENABLED | CASSETTE_SPEAKER_ENABLED);
	tape_in.add_route(0, m_tg, 1.0, 0);
	tape_in.add_route(1, m_tg, 1.0, 1);
}

void korgws_state::korgwssr(machine_config &config)
{
	korgws(config);
	m_df->set_shift(6);
	m_maincpu->set_addrmap(AS_PROGRAM, &korgws_state::wssr_map);
	m_tg->set_addrmap(0, &korgws_state::tg_sr_map);
	m_maincpu->txd1_handler().set_nop();
	m_maincpu->rts1_handler().set_nop();
	config.device_remove("lcdc");

	I8255(config, m_ppi);
	m_ppi->in_pa_callback().set(m_hd44780, FUNC(hd44780_device::db_r));
	m_ppi->out_pa_callback().set(m_hd44780, FUNC(hd44780_device::db_w));
	m_ppi->out_pb_callback().set(FUNC(korgws_state::sr_panel_w));
	m_ppi->in_pc_callback().set(FUNC(korgws_state::sr_keys_r));
	m_ppi->out_pc_callback().set(FUNC(korgws_state::sr_rows_w));

	HD44780(config, m_hd44780, 270'000);
	m_hd44780->set_lcd_size(2, 16);

	screen_device &screen(*subdevice<screen_device>("screen"));
	screen.set_size(6 * 16, 9 * 2);
	screen.set_visarea_full();
	screen.set_screen_update(m_hd44780, FUNC(hd44780_device::screen_update));
	subdevice<palette_device>("palette")->set_init(FUNC(korgws_state::palette_init_sr));
}

ROM_START(korgwsex)
	ROM_REGION16_BE(0x40000, "sysroms", 0) // original EPROM type is NEC D27C1000A-12
	ROM_LOAD16_BYTE("wsex_319_u18.bin", 0x00000, 0x20000, CRC(623eba63) SHA1(5c5e0842d74a9fefbdea01817325a3349f6f9dd6))
	ROM_LOAD16_BYTE("wsex_319_u19.bin", 0x00001, 0x20000, CRC(c7b00f02) SHA1(196e4e403cbae728ec21d27d7b5762963e559028))

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4-233fp.ic34", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x200000, "exroms", 0)
	ROM_LOAD("ws3p7.bin", 0x000000, 0x80000, CRC(ac2e21e3) SHA1(57cd4701a5ca91a74536d7f7ead4074cfe605607))
	ROM_LOAD("ws3p8.bin", 0x080000, 0x80000, CRC(7480bacf) SHA1(8d6e61c11ba909767413df2cae09259e6d8b1476))
	ROM_LOAD16_BYTE("ws3p9.bin", 0x100000, 0x80000, CRC(80a23b7b) SHA1(10b1831b1c2d5d63dd9f4e74cfcfb73c2862f59e))
	ROM_LOAD16_BYTE("ws4p0.bin", 0x100001, 0x80000, CRC(adf239cf) SHA1(a2236f1b0f63c3f854f8ec8751aeb9e167ea0f47))

	ROM_REGION(0x200000, "baseroms", 0)
	ROM_LOAD("upd23c4001ec-200.ic9", 0x000000, 0x80000, CRC(7d2bc4dc) SHA1(c64457a47b598d0bff611f606a993a697a3fb2a8))
	ROM_LOAD("upd23c4001ec-201.ic8", 0x080000, 0x80000, CRC(5b7d4bed) SHA1(9be2c71ade748611048ae1fee540745114e15797))
	ROM_LOAD16_BYTE("mb834000a-20p-g-5e5.ic7", 0x100000, 0x80000, CRC(bdf3420f) SHA1(699cdc5e9ad0defd938cf8a7b383afad3f728796))
	ROM_LOAD16_BYTE("mb834000a-20p-g-5e6.ic6", 0x100001, 0x80000, CRC(94c1b15a) SHA1(a0677105f02b33e8bb86770ab401f505ea89f4ca))

	ROM_REGION(0x400, "lcdc:cgrom", 0)
	ROM_LOAD("t6963c_0101.bin", 0x000, 0x400, CRC(547d118b) SHA1(0dd3e3acd3d47e6ece644c98c390fc86587373e9))
ROM_END

ROM_START(korgwsad)
	ROM_REGION16_BE(0x40000, "sysroms", 0)
	ROM_SYSTEM_BIOS(0, "v125", "v1.25 Firmware")
	ROMX_LOAD("wsad_1p25_910205l.ic41", 0x00000, 0x20000, CRC(22e5631e) SHA1(ea51e2f2e9effc3985d547d60b109c40e93d4d33), ROM_BIOS(0) | ROM_SKIP(1)) // 27C1000-15
	ROMX_LOAD("wsad_1p25_910305r.ic40", 0x00001, 0x20000, CRC(6a201cbe) SHA1(ee4194baec787d112795b2f34fb21d752c592179), ROM_BIOS(0) | ROM_SKIP(1)) // MBM27C1000-15z
	ROM_SYSTEM_BIOS(1, "v118", "v1.18 Firmware")
	ROMX_LOAD("wsad_118_ic204", 0x00000, 0x20000, CRC(ee3fd19e) SHA1(726c7c3cc201d3360d6274118c13871f8aa46fbd), ROM_BIOS(1) | ROM_SKIP(1))
	ROMX_LOAD("wsad_118_ic304", 0x00001, 0x20000, CRC(4ad559a6) SHA1(f0db05586e7c7be0ce93edd1e07e83d27b69b661), ROM_BIOS(1) | ROM_SKIP(1))

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4-616fp.bin", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x200000, "exroms", 0)
	ROM_LOAD("mb834000a-20p-g-3p7.ic3", 0x000000, 0x80000, CRC(ac2e21e3) SHA1(57cd4701a5ca91a74536d7f7ead4074cfe605607))
	ROM_LOAD("mb834000a-20p-g-3p8.ic2", 0x080000, 0x80000, CRC(7480bacf) SHA1(8d6e61c11ba909767413df2cae09259e6d8b1476))
	ROM_LOAD16_BYTE("mb834000a-20p-g-3p9.ic4", 0x100000, 0x80000, CRC(80a23b7b) SHA1(10b1831b1c2d5d63dd9f4e74cfcfb73c2862f59e))
	ROM_LOAD16_BYTE("mb834000a-20p-g-4p0.ic1", 0x100001, 0x80000, CRC(adf239cf) SHA1(a2236f1b0f63c3f854f8ec8751aeb9e167ea0f47))

	ROM_REGION(0x200000, "baseroms", 0)
	ROM_LOAD("upd23c4001ec-200.ic8", 0x000000, 0x80000, CRC(7d2bc4dc) SHA1(c64457a47b598d0bff611f606a993a697a3fb2a8))
	ROM_LOAD("upd23c4001ec-201.ic7", 0x080000, 0x80000, CRC(5b7d4bed) SHA1(9be2c71ade748611048ae1fee540745114e15797))
	ROM_LOAD16_BYTE("mb834000a-20p-g-5e5.ic6", 0x100000, 0x80000, CRC(bdf3420f) SHA1(699cdc5e9ad0defd938cf8a7b383afad3f728796))
	ROM_LOAD16_BYTE("mb834000a-20p-g-5e6.ic5", 0x100001, 0x80000, CRC(94c1b15a) SHA1(a0677105f02b33e8bb86770ab401f505ea89f4ca))

	ROM_REGION(0x400, "lcdc:cgrom", 0)
	ROM_LOAD("t6963c_0101.bin", 0x000, 0x400, CRC(547d118b) SHA1(0dd3e3acd3d47e6ece644c98c390fc86587373e9))
ROM_END

ROM_START(korgwssr)
	ROM_REGION16_BE(0x80000, "sysroms", 0)
	ROM_LOAD16_BYTE("920305.ic22", 0x00000, 0x40000, CRC(8307a5da) SHA1(31ce491afb74ac1dfa20ae7320b8d1370fa93698))
	ROM_LOAD16_BYTE("920405.ic23", 0x00001, 0x40000, CRC(2d367253) SHA1(c0f8a104a036dd39d220491cc15713158ab3d62a))

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4-233fp.bin", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x400000, "wavedata", 0)
	ROM_LOAD("814.ic1", 0x000000, 0x100000, CRC(b41506f3) SHA1(89647e5f9eb08079853aa549e5cb5ccb3d5a9ea4) )
	ROM_LOAD("815.ic2", 0x100000, 0x100000, CRC(9acf8ed1) SHA1(d4bc613cf2c9a7b2405b224622ab6309a88a867f) )
	ROM_LOAD("816.ic3", 0x200000, 0x100000, CRC(6c5987b3) SHA1(6f530860253cfbc37ed04196f11089945f0d56fe) )
	ROM_LOAD("817.ic4", 0x300000, 0x100000, CRC(78765e22) SHA1(ee40823175a58d14f33ec16c5029bab670154ccb) )
ROM_END

} // anonymous namespace


SYST(1992, korgwsex, 0, 0, korgwsex, korgwsex, korgws_state, empty_init, "Korg", "WaveStation EX", MACHINE_NOT_WORKING)
SYST(1991, korgwsad, 0, 0, korgwsad, korgwsad, korgws_state, empty_init, "Korg", "WaveStation A/D", MACHINE_NOT_WORKING)
SYST(1992, korgwssr, 0, 0, korgwssr, korgwssr, korgws_state, empty_init, "Korg", "WaveStation SR", 0)
