// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland MC-909 Sampling Groovebox
    Roland Fantom-S

    The Fantom-S is the same main board with both wave ROMs fitted (the
    Fantom-X's -536/-535) and 32 MB of work SDRAM (K4S281632D), its program
    B:\ROLAND\FANS.PRG, loaded at 8c040000; its panel CPU (HD6433061G45) is
    on the jack board with the keyboard's SSC1080F0B.

    Main board:
    - IC1 HD6417706F133 (SH7706), 16 MHz x 8, big-endian
    - IC19 MBM29LV160BE flash, 2 MB: the boot program (not dumped)
    - IC2/IC6 HY57V641620 SDRAM, 16 MB work RAM
    - IC53 TC58256AFT NAND flash, 32 MB: the internal disk (B:), program file
      and user data
    - IC27 TC223C660CF-503 XV tone generator; IC28 128 Mbit wave ROM (not
      dumped), IC33 a second wave ROM position (not fitted); IC20/IC24 SDRAM
      and a DIMM slot as wave RAM; IC37 LC324260 effect DRAM
    - IC22 TC223C080AF-101 ESP4, effects; IC23 GM71V18163 DRAM
    - IC4 TC200E06 "PPC", IC21 TC200E1005AF-11 "BA" gate arrays
    - IC49 M66273FP LCD controller, 320 x 240
    - IC36 M66291GP USB function controller
    - IC60 AK4527B codec, IC75 UDA1351TS DAC with receiver, IC62 TC9271FS
      transmitter

    Panel sheet:
    - IC2 HD6433061G43 (H8/3061, mask ROM, not dumped): panel, pads, sliders,
      D Beam, on the main CPU's SCIF
    - IC20 SSC1080F0B key scan gate array

    00000000-001fffff  boot flash (area 0)
    00800000-00803fff  ESP4 host port (area 0, 8 bits)
    08000000-0803ffff  PPC (area 2, 32 bits)
    08040000-0804000b  BA: index, indexed register, 512-byte buffer port
    0c000000-0cffffff  SDRAM (area 3)
    10000000           NAND/SmartMedia control latch (area 4)
    10000004           NAND data
    10000008           SmartMedia data
    1000000c           output latch: mic switch, input select, converter resets
    14000000-14007fff  LCD controller (area 5)
    18000000-180001ff  XV host registers (area 6)
    18200200-1820027f  M66291 USB controller (area 6)

    IRQ0 XV, IRQ1 PPC, IRQ2 USB; DREQ0 PPC, DREQ1 LCD controller.
    SCI: MIDI.  SCIF: the panel CPU.  Port J: NAND and SmartMedia ready,
    card switches.  Ports C/D/E: the SRX slot's ID EEPROM.  Ports E/H: I2C,
    the DIMM's SPD.

    XV wave space (16-bit cells): 0000000-0ffffff chip select 0, IC28 and
    IC33, 16 MB each, picked by WA24 when IC33 is fitted (with IC42), IC28
    alone answering both halves otherwise; 3000000-3ffffff the SRX board.

    Audio: XV SDO6 to the AK4527B's DAC 3, MIX OUT; SDO5 to DAC 2, DIRECT
    OUT 1; SDO4 to DAC 1, DIRECT OUT 2; SDO7 to the TC9271 transmitter; SDO3
    to the PPC.  The XV's link (PO0-PO4, SDO0) drives the ESP4's TRR0-5
    (RETURN0-5), the ESP4's TRS0-5 the XV's link in (SEND0-5); the XV's
    SYSCKO (67.7376 MHz) is the ESP4's OSC and its SYNC the ESP4's SYI and
    the PPC's.  Link words 2c0-2cb/2d0-2db reach ESP4 words 00-2c/30-5c
    (every fourth); ESP4 words 82-ae/b2-de return to 2e0-2eb/2f0-2fb.

    TODO:
    - the PPC's A/D line from SDO3; the panel CPU's pads, knobs, sliders
      and D Beam
    - the BA's SDRAM and the DIMM on the XV's wave bus
    - the SRX slot's ID EEPROM

    The boot program is not in Roland's updates.  A stand-in boot flash, our
    own code, loads B:\ROLAND\GPRO.PRG from the NAND, unpacks it to
    8c010000, enters it at 8c010040 and dispatches interrupts to the handlers
    the program registers by TRAPA #35.

****************************************************************************/

#include "emu.h"

#include "tc200e06.h"
#include "wavecard.h"

#include "bus/midi/midi.h"
#include "cpu/sh/sh3comn.h"
#include "cpu/sh/sh4.h"
#include "machine/m66291.h"
#include "machine/nandflash.h"
#include "sound/roland_esp.h"
#include "sound/roland_xv.h"
#include "video/m66273.h"

#include "diserial.h"
#include "emupal.h"
#include "screen.h"
#include "softlist_dev.h"
#include "speaker.h"

#include <deque>

#define LOG_UNKNOWN (1U << 1)
#define LOG_ESP     (1U << 2)
#define LOG_PORT    (1U << 3)
#define LOG_NAND    (1U << 4)
#define LOG_PPC     (1U << 5)
#define LOG_PANEL   (1U << 7)
#define LOG_LATCH   (1U << 8)
#define LOG_XV      (1U << 9)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

class mc909_panel_device : public device_t, public device_serial_interface
{
public:
	mc909_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	auto txd_callback() { return m_txd_cb.bind(); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

	virtual void rcv_complete() override;
	virtual void tra_callback() override;
	virtual void tra_complete() override;

private:
	TIMER_CALLBACK_MEMBER(scan);
	void send(u8 b0, u8 b1, u8 b2, u8 b3);

	devcb_write_line m_txd_cb;
	required_ioport_array<16> m_switches;
	emu_timer *m_scan_timer;
	std::deque<u8> m_tx_queue;
	u8 m_rx_msg[4];
	u8 m_rx_pos;
	bool m_reports;
	u8 m_lines[16];
};

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(MC909_PANEL, mc909_panel_device, mc909_panel_device, "mc909_panel", "Roland MC-909 panel CPU (stand-in)")

namespace {

mc909_panel_device::mc909_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, MC909_PANEL, tag, owner, clock)
	, device_serial_interface(mconfig, *this)
	, m_txd_cb(*this)
	, m_switches(*this, "SW%u", 0U)
{
}

static INPUT_PORTS_START(mc909_panel)
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 12")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 4")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sel4")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F4")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Chop")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tap")

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 11")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 3")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sel3")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F3")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Edit")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 10")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 2")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sel2")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F2")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Reverb")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 9")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 1")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sel1")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F1")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pitch")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam 2")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Master On")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tempo/Mute Ctrl")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part Sel")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sw4")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Solo")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Assign")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW5")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Master Band")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Hold")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("ARP")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sw3")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Porta")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam 1")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW6")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("V-LINK")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Oct Up")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("RPS")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sw2")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Unison")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Wave Sel")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW7")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Chord")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Oct Down")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pattern Call")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tone Sw1")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Lfo")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Filter")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW8")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Rec")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("FWD")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("TTE Hold")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("TTE Push")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Auto Sync")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW9")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Play")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("BWD")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Up")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("TTE Pitch")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("TTE BPM")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mix In")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW10")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Stop")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Top")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Patch")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("MFX2")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sampling")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW11")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part Assign")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mixer Assign")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Down")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pattern")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("MFX1")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Menu")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW12")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 16")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 8")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Enter")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Song")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Comp")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Time Stretch")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW13")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 15")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 7")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Write")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Knob Assign")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Normalize")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW14")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 14")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 6")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Inc")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F6")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Combine")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)

	PORT_START("SW15")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 13")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Part 5")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F5")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Emphasis")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)
INPUT_PORTS_END

ioport_constructor mc909_panel_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(mc909_panel);
}

void mc909_panel_device::device_start()
{
	set_data_frame(1, 8, PARITY_NONE, STOP_BITS_1);
	set_rate(clock());
	m_scan_timer = timer_alloc(FUNC(mc909_panel_device::scan), this);

	save_item(NAME(m_rx_msg));
	save_item(NAME(m_rx_pos));
	save_item(NAME(m_reports));
	save_item(NAME(m_lines));
}

void mc909_panel_device::device_reset()
{
	m_txd_cb(1);
	m_tx_queue.clear();
	m_rx_pos = 0;
	m_reports = false;
	std::fill(std::begin(m_lines), std::end(m_lines), 0);
	m_scan_timer->adjust(attotime::from_msec(5), 0, attotime::from_msec(5));
}

void mc909_panel_device::rcv_complete()
{
	receive_register_extract();
	const u8 data = get_received_char();
	LOGMASKED(LOG_PANEL, "panel <- %02x\n", data);
	if (data >= 0x90)
		m_rx_pos = 0;
	else if (m_rx_pos == 0)
		return;
	m_rx_msg[m_rx_pos++] = data;
	if (m_rx_pos == 4)
	{
		m_rx_pos = 0;
		if (m_rx_msg[0] == 0xf0)
			m_reports = m_rx_msg[2] != 0;
	}
}

void mc909_panel_device::tra_callback()
{
	m_txd_cb(transmit_register_get_data_bit());
}

void mc909_panel_device::tra_complete()
{
	if (!m_tx_queue.empty())
	{
		transmit_register_setup(m_tx_queue.front());
		m_tx_queue.pop_front();
	}
}

void mc909_panel_device::send(u8 b0, u8 b1, u8 b2, u8 b3)
{
	LOGMASKED(LOG_PANEL, "panel -> %02x %02x %02x %02x\n", b0, b1, b2, b3);
	m_tx_queue.insert(m_tx_queue.end(), { b0, b1, b2, b3 });
	if (is_transmit_register_empty())
		tra_complete();
}

TIMER_CALLBACK_MEMBER(mc909_panel_device::scan)
{
	if (!m_reports)
		return;
	for (int row = 0; row < 16; row++)
	{
		const u8 lines = m_switches[row]->read();
		const u8 changed = lines ^ m_lines[row];
		m_lines[row] = lines;
		for (int bit = 0; bit < 8; bit++)
			if (BIT(changed, bit))
				send(BIT(lines, bit) ? 0x91 : 0x90, row, bit, 0x00);
	}
}

class mc909_state : public driver_device
{
public:
	mc909_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_nand(*this, "nand")
		, m_lcdc(*this, "lcdc")
		, m_usb(*this, "usb")
		, m_xv(*this, "xv")
		, m_esp(*this, "esp")
		, m_ppc(*this, "ppc")
		, m_panel(*this, "panel")
		, m_srx(*this, "srx")
		, m_waverom(*this, "waverom%u", 0U)
		, m_config(*this, "CONFIG")
	{
	}

	void mc909(machine_config &config) ATTR_COLD;
	void fantoms(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	void common_map(address_map &map) ATTR_COLD;
	void mc909_map(address_map &map) ATTR_COLD;
	void fantoms_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;
	void xv_wave_map(address_map &map) ATTR_COLD;

	void lcd_palette(palette_device &palette) const ATTR_COLD;
	u32 screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect);

	u16 wave_r(offs_t offset);

	void link_send_w(offs_t offset, u32 data);
	u32 link_return_r(offs_t offset);
	void xv_sync_w(int state);

	void xv_w(offs_t offset, u8 data);
	u8 esp_r(offs_t offset);
	void esp_w(offs_t offset, u8 data);
	void ctrl_w(u8 data);
	u8 nand_r();
	void nand_w(u8 data);
	void latch_w(u8 data);
	u32 ba_r(offs_t offset);
	void ba_w(offs_t offset, u32 data);
	u64 unknown_r(offs_t offset, u64 mem_mask);
	void unknown_w(offs_t offset, u64 data, u64 mem_mask);
	u64 port_r(offs_t offset, u64 mem_mask);
	void port_w(offs_t offset, u64 data, u64 mem_mask);
	u64 portj_r();

	required_device<sh7709_device> m_maincpu;
	required_device<toshiba_tc58256aft_device> m_nand;
	required_device<m66273_device> m_lcdc;
	required_device<m66291_device> m_usb;
	required_device<roland_xv_device> m_xv;
	required_device<roland_esp_device> m_esp;
	required_device<tc200e06_device> m_ppc;
	required_device<mc909_panel_device> m_panel;
	required_device<roland_srx_slot_device> m_srx;
	required_region_ptr_array<u16, 2> m_waverom;
	required_ioport m_config;

	u8 m_ctrl;
	u8 m_latch;
	int m_lcdenb;
	std::unique_ptr<u32[]> m_smpl;
	u32 m_ba_index;
	u32 m_ba_reg[16];
	u32 m_ba_buf[128];
	u32 m_ba_pos;
	u64 m_frame;
};

void mc909_state::machine_start()
{
	save_item(NAME(m_ctrl));
	save_item(NAME(m_latch));
	save_item(NAME(m_lcdenb));
	m_smpl = std::make_unique<u32[]>(0x1000000 / 4);
	save_pointer(NAME(m_smpl), 0x1000000 / 4);
	save_item(NAME(m_ba_index));
	save_item(NAME(m_ba_reg));
	save_item(NAME(m_ba_buf));
	save_item(NAME(m_ba_pos));
	save_item(NAME(m_frame));
	m_lcdenb = 0;
	m_frame = 0;
}

void mc909_state::machine_reset()
{
	m_ctrl = 0;
	m_latch = 0;
	m_ba_index = 0;
	std::fill(std::begin(m_ba_reg), std::end(m_ba_reg), 0);
	m_ba_pos = 0;
}

void mc909_state::lcd_palette(palette_device &palette) const
{
	for (int i = 0; i < m66273_device::LEVELS; i++)
	{
		const int level = 0xff * (m66273_device::LEVELS - 1 - i) / (m66273_device::LEVELS - 1);
		palette.set_pen_color(i, rgb_t(level, level, level));
	}
}

u32 mc909_state::screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect)
{
	if (!m_lcdenb)
	{
		bitmap.fill(0, cliprect);
		return 0;
	}
	return m_lcdc->screen_update(screen, bitmap, cliprect);
}

u16 mc909_state::wave_r(offs_t offset)
{
	const int chip = BIT(m_config->read(), 0) ? BIT(offset, 23) : 0;
	return m_waverom[chip][offset & 0x7fffff];
}

void mc909_state::link_send_w(offs_t offset, u32 data)
{
	m_esp->tr_w((offset < 12 ? 0x00 : 0x30 - 4 * 12) + 4 * offset, data);
}

u32 mc909_state::link_return_r(offs_t offset)
{
	return m_esp->tr_r((offset < 12 ? 0x82 : 0xb2 - 4 * 12) + 4 * offset);
}

void mc909_state::xv_sync_w(int state)
{
	if (!state)
	{
		m_esp->run_frame();
		m_frame++;
	}
	m_ppc->sync_w(state);
}

void mc909_state::xv_w(offs_t offset, u8 data)
{
	if (offset < 0x80 || (offset >= 0x12c && offset < 0x130))
		LOGMASKED(LOG_XV, "%.6f %u: xv %03x = %02x\n", machine().time().as_double(), u32(m_frame), offset, data);
	m_xv->write(offset, data);
}

u8 mc909_state::esp_r(offs_t offset)
{
	return m_esp->host_r(offset);
}

void mc909_state::esp_w(offs_t offset, u8 data)
{
	LOGMASKED(LOG_ESP, "%.6f %u %s: esp %04x = %02x\n", machine().time().as_double(), u32(m_frame), machine().describe_context(), offset, data);
	m_esp->host_w(offset, data);
}

void mc909_state::ctrl_w(u8 data)
{
	if ((data ^ m_ctrl) & 0xf0)
		LOGMASKED(LOG_NAND, "%s: smartmedia control %x\n", machine().describe_context(), data >> 4);
	m_ctrl = data;
}

u8 mc909_state::nand_r()
{
	if (machine().side_effects_disabled() || !BIT(m_ctrl, 0))
		return 0xff;
	return m_nand->data_r();
}

void mc909_state::nand_w(u8 data)
{
	if (!BIT(m_ctrl, 0))
		return;
	if (m_ctrl & 6)
		LOGMASKED(LOG_NAND, "%s: nand %x <- %02x\n", machine().describe_context(), m_ctrl & 0xf, data);
	if (BIT(m_ctrl, 2))
		m_nand->command_w(data);
	else if (BIT(m_ctrl, 1))
		m_nand->address_w(data);
	else
		m_nand->data_w(data);
}

void mc909_state::latch_w(u8 data)
{
	if (data != m_latch)
		LOGMASKED(LOG_LATCH, "%s: latch %02x\n", machine().describe_context(), data);
	m_latch = data;
}

u32 mc909_state::ba_r(offs_t offset)
{
	switch (offset)
	{
	case 1:
		if (m_ba_index == 10)
			return 0;
		if (!machine().side_effects_disabled())
			LOGMASKED(LOG_PPC, "%s: ba read reg %x\n", machine().describe_context(), m_ba_index);
		return m_ba_reg[m_ba_index & 15];
	case 2:
		if (machine().side_effects_disabled())
			return m_ba_buf[m_ba_pos & 127];
		return m_ba_buf[m_ba_pos++ & 127];
	}
	return 0;
}

void mc909_state::ba_w(offs_t offset, u32 data)
{
	switch (offset)
	{
	case 0:
		m_ba_index = data & 15;
		break;
	case 1:
		if (m_ba_index != 8 && m_ba_index != 10)
			LOGMASKED(LOG_PPC, "%s: ba reg %x = %08x\n", machine().describe_context(), m_ba_index, data);
		m_ba_reg[m_ba_index] = data;
		if (m_ba_index == 8)
		{
			const u32 base = (data & 0xfffe00) >> 2;
			if ((data & 0xff000000) != 0x17000000)
				LOGMASKED(LOG_PPC, "%s: ba command %x at %08x\n", machine().describe_context(), m_ba_reg[10], data);
			m_ba_pos = 0;
			switch (m_ba_reg[10])
			{
			case 1:
				for (int i = 0; i < 128; i++)
					m_ba_buf[i] = (data & 0xff000000) == 0x17000000 ? m_smpl[base + i] : 0xffffffff;
				break;
			case 3:
				if ((data & 0xff000000) == 0x17000000)
					std::copy_n(m_ba_buf, 128, &m_smpl[base]);
				break;
			}
		}
		break;
	case 2:
		m_ba_buf[m_ba_pos++ & 127] = data;
		if (m_ba_reg[10] == 2 && m_ba_pos == 128 && (m_ba_reg[8] & 0xff000000) == 0x17000000)
			std::copy_n(m_ba_buf, 128, &m_smpl[(m_ba_reg[8] & 0xfffe00) >> 2]);
		break;
	}
}

u64 mc909_state::unknown_r(offs_t offset, u64 mem_mask)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_UNKNOWN, "%s: read %08x & %016x\n", machine().describe_context(), offset << 3, mem_mask);
	return 0;
}

void mc909_state::unknown_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_UNKNOWN, "%s: write %08x = %016x & %016x\n", machine().describe_context(), offset << 3, data, mem_mask);
}

u64 mc909_state::port_r(offs_t offset, u64 mem_mask)
{
	return 0xff;
}

void mc909_state::port_w(offs_t offset, u64 data, u64 mem_mask)
{
	LOGMASKED(LOG_PORT, "%s: port write %d = %016x & %016x\n", machine().describe_context(), offset, data, mem_mask);
}

u64 mc909_state::portj_r()
{
	return 0xfe | (m_nand->is_busy() ? 0 : 1);
}

void mc909_state::common_map(address_map &map)
{
	map(0x00000000, 0x1fffffff).rw(FUNC(mc909_state::unknown_r), FUNC(mc909_state::unknown_w));
	map(0x00000000, 0x001fffff).rom().region("boot", 0);
	map(0x00800000, 0x00803fff).rw(FUNC(mc909_state::esp_r), FUNC(mc909_state::esp_w));
	map(0x08000000, 0x0803ffff).m(m_ppc, FUNC(tc200e06_device::map));
	map(0x08040000, 0x0804000b).mirror(0x3fff0).rw(FUNC(mc909_state::ba_r), FUNC(mc909_state::ba_w));
	map(0x10000000, 0x10000000).w(FUNC(mc909_state::ctrl_w));
	map(0x10000004, 0x10000007).rw(FUNC(mc909_state::nand_r), FUNC(mc909_state::nand_w));
	map(0x10000008, 0x10000008).lr8(NAME([] () -> u8 { return 0xff; }));
	map(0x1000000c, 0x1000000c).w(FUNC(mc909_state::latch_w));
	map(0x14000000, 0x14007fff).rw(m_lcdc, FUNC(m66273_device::read), FUNC(m66273_device::write));
	map(0x14005000, 0x140050ff).lrw8(
			NAME([this] (offs_t offset) { return m_lcdc->read(0x5000 + (offset ^ 1)); }),
			NAME([this] (offs_t offset, u8 data) { m_lcdc->write(0x5000 + (offset ^ 1), data); }));
	map(0x18000000, 0x180001ff).r(m_xv, FUNC(roland_xv_device::read)).w(FUNC(mc909_state::xv_w));
	map(0x18200200, 0x1820027f).rw(m_usb, FUNC(m66291_device::read), FUNC(m66291_device::write));
}

void mc909_state::mc909_map(address_map &map)
{
	common_map(map);
	map(0x0c000000, 0x0cffffff).ram();
}

void mc909_state::fantoms_map(address_map &map)
{
	common_map(map);
	map(0x0c000000, 0x0dffffff).ram();
}

void mc909_state::io_map(address_map &map)
{
	map(SH3_PORT_A, SH3_PORT_SC + 7).rw(FUNC(mc909_state::port_r), FUNC(mc909_state::port_w));
	map(SH3_PORT_J, SH3_PORT_J + 7).r(FUNC(mc909_state::portj_r));
}

void mc909_state::xv_wave_map(address_map &map)
{
	map.unmap_value_high();
	map(0x00000000, 0x01ffffff).r(FUNC(mc909_state::wave_r));
	map(0x03000000, 0x03ffffff).r(m_srx, FUNC(roland_srx_slot_device::read16));
}

void mc909_state::mc909(machine_config &config)
{
	SH7709(config, m_maincpu, 16_MHz_XTAL * 8, ENDIANNESS_BIG);
	m_maincpu->set_addrmap(AS_PROGRAM, &mc909_state::mc909_map);
	m_maincpu->set_addrmap(AS_IO, &mc909_state::io_map);

	TOSHIBA_TC58256AFT(config, m_nand);

	M66291(config, m_usb);
	m_usb->int0_handler().set_inputline(m_maincpu, 2).invert();

	midi_port_device &mdin(MIDI_PORT(config, "mdin", midiin_slot, "midiin"));
	mdin.rxd_handler().set(m_maincpu, FUNC(sh7709_device::sci_rxd_w));
	midi_port_device &mdout(MIDI_PORT(config, "mdout", midiout_slot, "midiout"));
	m_maincpu->sci_txd_handler().set(mdout, FUNC(midi_port_device::write_txd));

	MC909_PANEL(config, m_panel, 31250);
	m_maincpu->scif_txd_handler().set(m_panel, FUNC(mc909_panel_device::rx_w));
	m_panel->txd_callback().set(m_maincpu, FUNC(sh7709_device::scif_rxd_w));

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(320, 240);
	screen.set_visarea_full();
	screen.set_screen_update(FUNC(mc909_state::screen_update));
	screen.set_palette("palette");
	PALETTE(config, "palette", FUNC(mc909_state::lcd_palette), m66273_device::LEVELS);

	M66273(config, m_lcdc, 16_MHz_XTAL / 2);
	m_lcdc->set_screen("screen");
	m_lcdc->cse_callback().set([this] (int state) { m_maincpu->dreq_w<1>(!state); });
	m_lcdc->lcdenb_callback().set([this] (int state) { m_lcdenb = state; });

	SPEAKER(config, "mix", 2).front();
	SPEAKER(config, "direct1", 2).front();
	SPEAKER(config, "direct2", 2).front();

	ROLAND_XV(config, m_xv, 16.9344_MHz_XTAL);
	m_xv->set_addrmap(roland_xv_device::AS_WAVE, &mc909_state::xv_wave_map);
	m_xv->int_callback().set_inputline(m_maincpu, 0);
	m_xv->link_out_callback().set(FUNC(mc909_state::link_send_w));
	m_xv->link_in_callback().set(FUNC(mc909_state::link_return_r));
	m_xv->sync_callback().set(FUNC(mc909_state::xv_sync_w));
	m_xv->add_route(0, "direct2", 1.0, 0);
	m_xv->add_route(1, "direct2", 1.0, 1);
	m_xv->add_route(2, "direct1", 1.0, 0);
	m_xv->add_route(3, "direct1", 1.0, 1);
	m_xv->add_route(4, "mix", 1.0, 0);
	m_xv->add_route(5, "mix", 1.0, 1);

	ROLAND_SRX_SLOT(config, m_srx, 0).set_image_names("srx", "srx").set_open(0xffff);
	SOFTWARE_LIST(config, "srx_list").set_original("roland_srx");

	ROLAND_ESP(config, m_esp, 16.9344_MHz_XTAL * 4);
	m_esp->set_eram_size(0x80000);
	m_esp->set_external_sync(true);

	TC200E06(config, m_ppc, 16.9344_MHz_XTAL / 384);
	m_ppc->set_external_sync(true);
	m_ppc->dreq_callback<0>().set(m_maincpu, FUNC(sh7709_device::dreq_w<0>));
}

void mc909_state::fantoms(machine_config &config)
{
	mc909(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &mc909_state::fantoms_map);
}

INPUT_PORTS_START(mc909)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "Wave ROM IC33")
	PORT_CONFSETTING(0x00, "Not fitted")
	PORT_CONFSETTING(0x01, "Fitted")
INPUT_PORTS_END

INPUT_PORTS_START(fantoms)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x01, "Wave ROM IC33")
	PORT_CONFSETTING(0x00, "Not fitted")
	PORT_CONFSETTING(0x01, "Fitted")
INPUT_PORTS_END

ROM_START( mc909 )
	ROM_REGION64_BE( 0x200000, "boot", ROMREGION_ERASEFF )
	// stand-in for the boot program, built from our own source by mc909/model/mameset.py
	ROM_LOAD( "boot_standin.ic19", 0x000000, 0x200000, CRC(de9d616b) SHA1(a63d3eefa2970076111dc8f0edcbeb5d41fb5ed1) )

	// the internal disk as the updater leaves it, built from the update by mc909/model/mameset.py
	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_LOAD( "tc58256aft.ic53", 0x000000, 0x2100000, CRC(926332ea) SHA1(b6940a74da98230db59260cf1b08a674c4c67117) )

	ROM_REGION16_BE( 0x1000000, "waverom0", ROMREGION_ERASE00 )
	ROM_LOAD( "wave.ic28", 0x000000, 0x1000000, NO_DUMP )

	ROM_REGION16_BE( 0x1000000, "waverom1", ROMREGION_ERASE00 )
	ROM_LOAD( "wave.ic33", 0x000000, 0x1000000, NO_DUMP )

	ROM_REGION( 0x20000, "panelcpu", 0 )
	ROM_LOAD( "hd6433061g43.ic2", 0x00000, 0x20000, NO_DUMP )
ROM_END

ROM_START( fantoms )
	ROM_REGION64_BE( 0x200000, "boot", ROMREGION_ERASEFF )
	// stand-in for the boot program, built from our own source by mc909/model/fantoms.py
	ROM_LOAD( "boot_standin.ic19", 0x000000, 0x200000, CRC(51e3831e) SHA1(568e54ed3c9177154ef9b83eaa11b5bd749d2715) )

	// the internal disk holding the 1.09 update's tree, built by mc909/model/fantoms.py
	ROM_REGION( 0x2100000, "nand", 0 )
	ROM_LOAD( "tc58256aft.ic53", 0x000000, 0x2100000, CRC(cf85828f) SHA1(f07064525ffe4f9aeb3ac524aa1cec6ab07e93d8) )

	// the Fantom-X's group A, the same chips; stand-ins until they are dumped
	ROM_REGION16_LE( 0x1000000, "waverom0", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040algy536mjh.ic28", 0x000000, 0x1000000, BAD_DUMP CRC(69429680) SHA1(ffbdeb43eea55f42eaded3b80fc208a2e60c37e1) )

	ROM_REGION16_LE( 0x1000000, "waverom1", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040algy535mjh.ic33", 0x000000, 0x1000000, BAD_DUMP CRC(f0351faa) SHA1(5223872a233d0059552c36fc3a5a2006fd5b4863) )

	ROM_REGION( 0x20000, "panelcpu", 0 )
	ROM_LOAD( "hd6433061g45.ic2", 0x00000, 0x20000, NO_DUMP )
ROM_END

} // anonymous namespace


SYST( 2002, mc909, 0, 0, mc909_state::mc909, mc909, mc909_state, empty_init, "Roland", "MC-909 Sampling Groovebox", MACHINE_NOT_WORKING )
SYST( 2003, fantoms, 0, 0, mc909_state::fantoms, fantoms, mc909_state, empty_init, "Roland", "Fantom-S", MACHINE_NOT_WORKING )
