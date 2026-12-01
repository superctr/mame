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

    TODO:
    - the sub CPU: panel, keyboard and controllers
    - the PPC's A/D lines (ESP4 words 10-16); which converter each DA line
      feeds
    - the touch panel, USB, PC card

****************************************************************************/

#include "emu.h"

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

#include <deque>

#define LOG_PPC     (1U << 1)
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

class vsynth_ppc_device : public device_t, public device_sound_interface
{
public:
	vsynth_ppc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	template <typename T> void set_esp(T &&tag) { m_esp.set_tag(std::forward<T>(tag)); }
	auto dreq0_callback() { return m_dreq_cb[0].bind(); }
	auto dreq1_callback() { return m_dreq_cb[1].bind(); }

	void update() { m_stream->update(); }

	u32 ctrl_r(offs_t offset, u32 mem_mask);
	void ctrl_w(offs_t offset, u32 data, u32 mem_mask);
	void out_w(offs_t offset, u32 data, u32 mem_mask);
	u32 in_r(offs_t offset);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void sound_stream_update(sound_stream &stream) override;

private:
	static constexpr u32 SLOTS = 8;
	static constexpr u32 FIFO_FRAMES = 4;

	TIMER_CALLBACK_MEMBER(frame);

	required_device<roland_esp_device> m_esp;
	devcb_write_line::array<2> m_dreq_cb;
	sound_stream *m_stream;
	emu_timer *m_timer;

	u32 m_ctrl[2];
	s32 m_out[FIFO_FRAMES * SLOTS];
	u32 m_out_head;
	u32 m_out_count;
	s32 m_in[FIFO_FRAMES * SLOTS];
	u32 m_in_head;
	u32 m_in_count;
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(VSYNTH_PPC, vsynth_ppc_device, vsynth_ppc_device, "vsynth_ppc", "Roland TC200E06 PPC")

namespace {

vsynth_ppc_device::vsynth_ppc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, VSYNTH_PPC, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_esp(*this, finder_base::DUMMY_TAG)
	, m_dreq_cb(*this)
{
}

void vsynth_ppc_device::device_start()
{
	m_stream = stream_alloc(0, 2, clock());
	m_timer = timer_alloc(FUNC(vsynth_ppc_device::frame), this);
	save_item(NAME(m_ctrl));
	save_item(NAME(m_out));
	save_item(NAME(m_out_head));
	save_item(NAME(m_out_count));
	save_item(NAME(m_in));
	save_item(NAME(m_in_head));
	save_item(NAME(m_in_count));
}

void vsynth_ppc_device::device_reset()
{
	m_ctrl[0] = m_ctrl[1] = 0;
	m_out_head = m_out_count = 0;
	m_in_head = m_in_count = 0;
	std::fill(std::begin(m_in), std::end(m_in), 0);
	m_timer->adjust(attotime::from_hz(clock()), 0, attotime::from_hz(clock()));
}

u32 vsynth_ppc_device::ctrl_r(offs_t offset, u32 mem_mask)
{
	switch (offset)
	{
	case 0x4002: return m_ctrl[0];
	case 0x4003: return m_ctrl[1];
	}
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_PPC, "%s: ppc read %05x & %08x\n", machine().describe_context(), 0x20000 + (offset << 2), mem_mask);
	return 0;
}

void vsynth_ppc_device::ctrl_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (offset < 2)
	{
		if ((data ^ m_ctrl[offset]) & ~0x60000000)
			LOGMASKED(LOG_PPC, "%s: ppc control %d = %08x\n", machine().describe_context(), offset, data);
		COMBINE_DATA(&m_ctrl[offset]);
		return;
	}
	LOGMASKED(LOG_PPC, "%s: ppc write %05x = %08x & %08x\n", machine().describe_context(), 0x20000 + (offset << 2), data, mem_mask);
}

void vsynth_ppc_device::out_w(offs_t offset, u32 data, u32 mem_mask)
{
	m_stream->update();
	if (m_out_count == FIFO_FRAMES * SLOTS)
		return;
	m_out[(m_out_head + m_out_count) % (FIFO_FRAMES * SLOTS)] = s32(data);
	m_out_count++;
}

u32 vsynth_ppc_device::in_r(offs_t offset)
{
	if (machine().side_effects_disabled())
		return 0;
	m_stream->update();
	if (!m_in_count)
		return 0;
	const s32 data = m_in[m_in_head];
	m_in_head = (m_in_head + 1) % (FIFO_FRAMES * SLOTS);
	m_in_count--;
	return data;
}

TIMER_CALLBACK_MEMBER(vsynth_ppc_device::frame)
{
	m_stream->update();
	for (int n = 0; n < 2; n++)
		if (BIT(m_ctrl[0], 29 + n))
		{
			m_dreq_cb[n](1);
			m_dreq_cb[n](0);
		}
}

void vsynth_ppc_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
	{
		s32 slot[SLOTS] = { };
		if (m_out_count >= SLOTS)
		{
			for (u32 k = 0; k < SLOTS; k++)
				slot[k] = m_out[(m_out_head + k) % (FIFO_FRAMES * SLOTS)];
			m_out_head = (m_out_head + SLOTS) % (FIFO_FRAMES * SLOTS);
			m_out_count -= SLOTS;
		}
		for (u32 k = 0; k < SLOTS; k++)
			m_esp->ser_w(0x20 + 2 * k, slot[k] >> 8);
		m_esp->run_frame();
		if (m_in_count == FIFO_FRAMES * SLOTS)
		{
			m_in_head = (m_in_head + SLOTS) % (FIFO_FRAMES * SLOTS);
			m_in_count -= SLOTS;
		}
		for (u32 k = 0; k < SLOTS; k++)
			m_in[(m_in_head + m_in_count + k) % (FIFO_FRAMES * SLOTS)] = m_esp->ser_r(0x90 + 2 * k) << 8;
		m_in_count += SLOTS;
		stream.put_int_clamp(0, sample, m_esp->ser_r(0xa0), 0x800000);
		stream.put_int_clamp(1, sample, m_esp->ser_r(0xa2), 0x800000);
	}
}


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
	required_device<vsynth_ppc_device> m_ppc;
	required_device_array<filter_rc_device, 2> m_outcap;
	required_shared_ptr<u64> m_sdram;
	required_device<midi_port_device> m_mdout;

	emu_timer *m_midi_rx_timer;
	emu_timer *m_midi_tx_timer;
	int m_midi_rxd;
	int m_midi_rx_bit;
	u8 m_midi_rx_data;
	std::deque<u8> m_midi_tx_queue;
	int m_midi_tx_bit;

	u8 m_sub_message[4];
	u8 m_sub_count;

	u8 m_nand_ctrl;
	u8 m_latch;
	u16 m_porta;
	int m_lcdenb;
};

void vsynth_state::machine_start()
{
	m_midi_rx_timer = timer_alloc(FUNC(vsynth_state::midi_rx_bit), this);
	m_midi_tx_timer = timer_alloc(FUNC(vsynth_state::midi_tx_bit), this);
	save_item(NAME(m_sub_message));
	save_item(NAME(m_sub_count));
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
	map(0x08000000, 0x0800ffff).w(m_ppc, FUNC(vsynth_ppc_device::out_w));
	map(0x08010000, 0x0801ffff).r(m_ppc, FUNC(vsynth_ppc_device::in_r));
	map(0x08020000, 0x0803ffff).rw(m_ppc, FUNC(vsynth_ppc_device::ctrl_r), FUNC(vsynth_ppc_device::ctrl_w));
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

	VSYNTH_PPC(config, m_ppc, 67.7376_MHz_XTAL / 1536);
	m_ppc->set_esp(m_esp);
	m_ppc->dreq0_callback().set(m_maincpu, FUNC(sh7750r_device::dreq_w<0>));
	m_ppc->dreq1_callback().set(m_maincpu, FUNC(sh7750r_device::dreq_w<1>));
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
