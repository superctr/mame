// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Roland MC-909 Sampling Groovebox
    Roland Fantom-S

    The Fantom-S is the same main board with both wave ROMs fitted (the
    Fantom-X's -536/-535) and 32 MB of work SDRAM (K4S281632D), its program
    B:\ROLAND\FANS.PRG, loaded at 8c040000; its panel CPU (HD6433061G45) is
    on the jack board with the keyboard's SSC1080F0B.  Its DAC 1 stage is
    not fitted: OUTPUT A (MIX) is SDO6, OUTPUT B (or INDIVIDUAL 1-4) SDO5.
    The Fantom-S88 is the same board and program with 88 keys (A0-C8) on
    the same panel CPU.  The program takes keys 0-60 as C2-C7 only, so the
    S88's stand-in sends those and holds back the rest.
    The panel stand-in sends 64 switches in eight rows, the keys,
    16 pads as levels (analog 0-15), the bender, modulation, aftertouch,
    pedals, four knobs and D Beam (16-25) and the VALUE dial.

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
#include "machine/tc200e1005.h"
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

class panel_standin_device : public device_t, public device_serial_interface
{
public:
	auto txd_callback() { return m_txd_cb.bind(); }

protected:
	panel_standin_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void rcv_complete() override;
	virtual void tra_callback() override;
	virtual void tra_complete() override;

	virtual void scan_inputs() = 0;
	void send(u8 b0, u8 b1, u8 b2, u8 b3);
	template <unsigned N> void send_switches(required_ioport_array<N> &ports, u8 *lines)
	{
		for (int row = 0; row < N; row++)
		{
			const u8 now = ports[row]->read();
			const u8 changed = now ^ lines[row];
			lines[row] = now;
			for (int bit = 0; bit < 8; bit++)
				if (BIT(changed, bit))
					send(BIT(now, bit) ? 0x91 : 0x90, row, bit, 0x00);
		}
	}

private:
	TIMER_CALLBACK_MEMBER(scan);

	devcb_write_line m_txd_cb;
	emu_timer *m_scan_timer;
	std::deque<u8> m_tx_queue;
	u8 m_rx_msg[4];
	u8 m_rx_pos;
	bool m_reports;
};

class mc909_panel_device : public panel_standin_device
{
public:
	mc909_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

	virtual void scan_inputs() override;

private:
	required_ioport_array<16> m_switches;
	u8 m_lines[16];
};

class fantoms_panel_device : public panel_standin_device
{
public:
	fantoms_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	fantoms_panel_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, int keys, int lowest);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

	virtual void scan_inputs() override;

private:
	enum : int { PADS = 16, ANALOGS = 26, PROGRAM_KEYS = 61, PROGRAM_LOWEST = 36 };

	u16 analog(int number) const;

	const int m_key_count;
	const int m_lowest;
	required_ioport_array<8> m_switches;
	optional_ioport_array<3> m_keys;
	required_ioport m_pads;
	optional_ioport_array<ANALOGS> m_analog;
	required_ioport m_dial;
	required_ioport m_config;
	u8 m_lines[8];
	u8 m_key_state[96];
	s16 m_analog_sent[ANALOGS];
	u8 m_dial_last;
};

class fantoms88_panel_device : public fantoms_panel_device
{
public:
	fantoms88_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

constexpr u8 KEY_SPEED[4][2] =
{
	{ 186, 198 },
	{ 227, 234 },
	{ 241, 243 },
	{ 247, 248 },
};

constexpr u8 KEY_RELEASE_SPEED = 203;

constexpr u8 PAD_PRESSURE[4] = { 72, 128, 192, 255 };

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(MC909_PANEL, mc909_panel_device, mc909_panel_device, "mc909_panel", "Roland MC-909 panel CPU (stand-in)")
DEFINE_DEVICE_TYPE_PRIVATE(FANTOMS_PANEL, fantoms_panel_device, fantoms_panel_device, "fantoms_panel", "Roland Fantom-S panel CPU (stand-in)")
DEFINE_DEVICE_TYPE_PRIVATE(FANTOMS88_PANEL, fantoms88_panel_device, fantoms88_panel_device, "fantoms88_panel", "Roland Fantom-S88 panel CPU (stand-in)")

namespace {

panel_standin_device::panel_standin_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, type, tag, owner, clock)
	, device_serial_interface(mconfig, *this)
	, m_txd_cb(*this)
{
}

void panel_standin_device::device_start()
{
	set_data_frame(1, 8, PARITY_NONE, STOP_BITS_1);
	set_rate(clock());
	m_scan_timer = timer_alloc(FUNC(panel_standin_device::scan), this);

	save_item(NAME(m_rx_msg));
	save_item(NAME(m_rx_pos));
	save_item(NAME(m_reports));
}

void panel_standin_device::device_reset()
{
	m_txd_cb(1);
	m_tx_queue.clear();
	m_rx_pos = 0;
	m_reports = false;
	m_scan_timer->adjust(attotime::from_msec(5), 0, attotime::from_msec(5));
}

void panel_standin_device::rcv_complete()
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

void panel_standin_device::tra_callback()
{
	m_txd_cb(transmit_register_get_data_bit());
}

void panel_standin_device::tra_complete()
{
	if (!m_tx_queue.empty())
	{
		transmit_register_setup(m_tx_queue.front());
		m_tx_queue.pop_front();
	}
}

void panel_standin_device::send(u8 b0, u8 b1, u8 b2, u8 b3)
{
	LOGMASKED(LOG_PANEL, "panel -> %02x %02x %02x %02x\n", b0, b1, b2, b3);
	m_tx_queue.insert(m_tx_queue.end(), { b0, b1, b2, b3 });
	if (is_transmit_register_empty())
		tra_complete();
}

TIMER_CALLBACK_MEMBER(panel_standin_device::scan)
{
	if (m_reports)
		scan_inputs();
}

mc909_panel_device::mc909_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: panel_standin_device(mconfig, MC909_PANEL, tag, owner, clock)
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
	panel_standin_device::device_start();
	save_item(NAME(m_lines));
}

void mc909_panel_device::device_reset()
{
	panel_standin_device::device_reset();
	std::fill(std::begin(m_lines), std::end(m_lines), 0);
}

void mc909_panel_device::scan_inputs()
{
	send_switches(m_switches, m_lines);
}

fantoms_panel_device::fantoms_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: fantoms_panel_device(mconfig, FANTOMS_PANEL, tag, owner, clock, 61, 36)
{
}

fantoms_panel_device::fantoms_panel_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, int keys, int lowest)
	: panel_standin_device(mconfig, type, tag, owner, clock)
	, m_key_count(keys)
	, m_lowest(lowest)
	, m_switches(*this, "SW%u", 0U)
	, m_keys(*this, "KEY%u", 0U)
	, m_pads(*this, "PADS")
	, m_analog(*this, "AN%u", 0U)
	, m_dial(*this, "DIAL")
	, m_config(*this, "CONFIG")
{
}

static INPUT_PORTS_START(fantoms_panel_common)
	PORT_START("SW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Effects")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Dec")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Inc")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Shift")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Exit")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Enter")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Skip Back Sampling")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Hold")

	PORT_START("SW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Edit")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Song Edit")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Left")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Up")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Down")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Cursor Right")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sampling")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Roll")

	PORT_START("SW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Mixer")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Layer/Split")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Patch/Rhythm")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Save/Load")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sample Edit")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Sample List")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad Setting")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Clip Board")

	PORT_START("SW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Write")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("V-LINK")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Reset")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("BWD")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("FWD")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Stop")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Play")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Rec")

	PORT_START("SW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Solo Synth")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Piano Mode")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Select/Edit")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Chord Memory")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio Hold")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Arpeggio On/Off")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Control Select")

	PORT_START("SW5")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Assignable")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("D Beam Pad Trigger")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Ext Source")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Assign 1")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Assign 2")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("-Oct")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("+Oct")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("RPS")

	PORT_START("SW6")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F3")
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F1")
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F2")
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Menu")
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F4")
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F5")
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F6")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F7")

	PORT_START("SW7")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Tempo")
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("F8")

	PORT_START("PADS")
	PORT_BIT(0x0001, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 1")
	PORT_BIT(0x0002, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 2")
	PORT_BIT(0x0004, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 3")
	PORT_BIT(0x0008, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 4")
	PORT_BIT(0x0010, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 5")
	PORT_BIT(0x0020, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 6")
	PORT_BIT(0x0040, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 7")
	PORT_BIT(0x0080, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 8")
	PORT_BIT(0x0100, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 9")
	PORT_BIT(0x0200, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 10")
	PORT_BIT(0x0400, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 11")
	PORT_BIT(0x0800, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 12")
	PORT_BIT(0x1000, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 13")
	PORT_BIT(0x2000, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 14")
	PORT_BIT(0x4000, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 15")
	PORT_BIT(0x8000, IP_ACTIVE_HIGH, IPT_KEYPAD) PORT_NAME("Pad 16")

	PORT_START("AN16")
	PORT_BIT(0x3ff, 0x200, IPT_PADDLE) PORT_NAME("Pitch Bend Lever") PORT_MINMAX(0x000, 0x3ff) PORT_SENSITIVITY(50) PORT_KEYDELTA(32) PORT_CENTERDELTA(64)

	PORT_START("AN17")
	PORT_ADJUSTER(0, "Modulation Lever")

	PORT_START("AN18")
	PORT_BIT(0xff, 0x00, IPT_PEDAL) PORT_NAME("Aftertouch") PORT_MINMAX(0x00, 0xff) PORT_SENSITIVITY(50) PORT_KEYDELTA(8)

	PORT_START("AN19")
	PORT_ADJUSTER(0, "Control Pedal")

	PORT_START("AN20")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_OTHER) PORT_NAME("Hold Pedal")

	PORT_START("AN21")
	PORT_ADJUSTER(50, "Realtime Control Knob 1")

	PORT_START("AN22")
	PORT_ADJUSTER(50, "Realtime Control Knob 2")

	PORT_START("AN23")
	PORT_ADJUSTER(50, "Realtime Control Knob 3")

	PORT_START("AN24")
	PORT_ADJUSTER(50, "Realtime Control Knob 4")

	PORT_START("AN25")
	PORT_ADJUSTER(0, "D Beam")

	PORT_START("DIAL")
	PORT_BIT(0xff, 0x00, IPT_POSITIONAL) PORT_NAME("Value Dial") PORT_POSITIONS(256) PORT_WRAPS PORT_SENSITIVITY(15) PORT_KEYDELTA(1)

	PORT_START("CONFIG")
	PORT_CONFNAME(0x03, 0x02, "Key Velocity")
	PORT_CONFSETTING(0x00, "32")
	PORT_CONFSETTING(0x01, "64")
	PORT_CONFSETTING(0x02, "100")
	PORT_CONFSETTING(0x03, "127")
	PORT_CONFNAME(0x0c, 0x08, "Pad Pressure")
	PORT_CONFSETTING(0x00, "Light")
	PORT_CONFSETTING(0x04, "Medium")
	PORT_CONFSETTING(0x08, "Firm")
	PORT_CONFSETTING(0x0c, "Full")
INPUT_PORTS_END

static INPUT_PORTS_START(fantoms_panel)
	PORT_INCLUDE(fantoms_panel_common)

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

INPUT_PORTS_END

static INPUT_PORTS_START(fantoms88_panel)
	PORT_INCLUDE(fantoms_panel_common)

	PORT_START("KEY0")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A0")
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#0")
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B0")
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C1")
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#1")
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D1")
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#1")
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E1")
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F1")
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#1")
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G1")
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#1")
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A1")
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#1")
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B1")
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C2")
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#2")
	PORT_BIT(0x00020000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D2")
	PORT_BIT(0x00040000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#2")
	PORT_BIT(0x00080000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E2")
	PORT_BIT(0x00100000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F2")
	PORT_BIT(0x00200000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#2")
	PORT_BIT(0x00400000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G2")
	PORT_BIT(0x00800000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#2")
	PORT_BIT(0x01000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A2")
	PORT_BIT(0x02000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#2")
	PORT_BIT(0x04000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B2")
	PORT_BIT(0x08000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C3")
	PORT_BIT(0x10000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#3")
	PORT_BIT(0x20000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D3")
	PORT_BIT(0x40000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#3")
	PORT_BIT(0x80000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E3")

	PORT_START("KEY1")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F3")
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#3")
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G3")
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#3")
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A3")
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#3")
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B3")
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C4")
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#4")
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D4")
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#4")
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E4")
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F4")
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#4")
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G4")
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#4")
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A4")
	PORT_BIT(0x00020000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#4")
	PORT_BIT(0x00040000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B4")
	PORT_BIT(0x00080000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C5")
	PORT_BIT(0x00100000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#5")
	PORT_BIT(0x00200000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D5")
	PORT_BIT(0x00400000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#5")
	PORT_BIT(0x00800000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E5")
	PORT_BIT(0x01000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F5")
	PORT_BIT(0x02000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#5")
	PORT_BIT(0x04000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G5")
	PORT_BIT(0x08000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#5")
	PORT_BIT(0x10000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A5")
	PORT_BIT(0x20000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#5")
	PORT_BIT(0x40000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B5")
	PORT_BIT(0x80000000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C6")

	PORT_START("KEY2")
	PORT_BIT(0x00000001, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#6")
	PORT_BIT(0x00000002, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D6")
	PORT_BIT(0x00000004, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#6")
	PORT_BIT(0x00000008, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E6")
	PORT_BIT(0x00000010, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F6")
	PORT_BIT(0x00000020, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#6")
	PORT_BIT(0x00000040, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G6")
	PORT_BIT(0x00000080, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#6")
	PORT_BIT(0x00000100, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A6")
	PORT_BIT(0x00000200, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#6")
	PORT_BIT(0x00000400, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B6")
	PORT_BIT(0x00000800, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C7")
	PORT_BIT(0x00001000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C#7")
	PORT_BIT(0x00002000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D7")
	PORT_BIT(0x00004000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D#7")
	PORT_BIT(0x00008000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E7")
	PORT_BIT(0x00010000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F7")
	PORT_BIT(0x00020000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F#7")
	PORT_BIT(0x00040000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G7")
	PORT_BIT(0x00080000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G#7")
	PORT_BIT(0x00100000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A7")
	PORT_BIT(0x00200000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A#7")
	PORT_BIT(0x00400000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B7")
	PORT_BIT(0x00800000, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C8")

INPUT_PORTS_END

ioport_constructor fantoms_panel_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(fantoms_panel);
}

fantoms88_panel_device::fantoms88_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: fantoms_panel_device(mconfig, FANTOMS88_PANEL, tag, owner, clock, 88, 21)
{
}

ioport_constructor fantoms88_panel_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(fantoms88_panel);
}

void fantoms_panel_device::device_start()
{
	panel_standin_device::device_start();
	save_item(NAME(m_lines));
	save_item(NAME(m_key_state));
	save_item(NAME(m_analog_sent));
	save_item(NAME(m_dial_last));
}

void fantoms_panel_device::device_reset()
{
	panel_standin_device::device_reset();
	std::fill(std::begin(m_lines), std::end(m_lines), 0);
	std::fill(std::begin(m_key_state), std::end(m_key_state), 0);
	std::fill(std::begin(m_analog_sent), std::end(m_analog_sent), -1);
	m_dial_last = m_dial->read();
}

u16 fantoms_panel_device::analog(int number) const
{
	if (number < PADS)
		return BIT(m_pads->read(), number) ? 0xff - PAD_PRESSURE[BIT(m_config->read(), 2, 2)] : 0xff;
	if (!m_analog[number])
		return 0;
	const int value = m_analog[number]->read();
	switch (number)
	{
	case 16:
		return 92 + (value - 0x200) / 8;
	case 18:
		return value >> 1;
	case 20:
		return BIT(value, 0) ? 0x7f : 0;
	case 25:
		return std::min(value, 100) * 0xff / 100;
	default:
		return std::min(value, 100) * 0x7f / 100;
	}
}

void fantoms_panel_device::scan_inputs()
{
	send_switches(m_switches, m_lines);

	const u8 *speeds = KEY_SPEED[m_config->read() & 3];
	for (int key = 0; key < m_key_count; key++)
	{
		const u8 down = BIT(m_keys[key >> 5]->read(), key & 31);
		if (down == m_key_state[key])
			continue;
		m_key_state[key] = down;
		const int k = m_lowest + key - PROGRAM_LOWEST;
		if (k < 0 || k >= PROGRAM_KEYS)
			continue;
		const u8 speed = down ? speeds[BIT(0x54a, k % 12)] : KEY_RELEASE_SPEED;
		send(down ? 0x93 : 0x92, k, speed & 0x0f, speed >> 4);
	}

	for (int number = 0; number < ANALOGS; number++)
	{
		const u16 value = analog(number);
		if (value != m_analog_sent[number])
		{
			m_analog_sent[number] = value;
			send(0x94, number, value & 0x3f, value >> 6);
		}
	}

	const u8 dial = m_dial->read();
	const s8 step = s8(dial - m_dial_last);
	m_dial_last = dial;
	if (step)
		send(0x95, 0x00, u8(step) & 0x0f, u8(step) >> 4);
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
		, m_ba(*this, "ba")
		, m_panel(*this, "panel")
		, m_srx(*this, "srx")
		, m_waverom(*this, "waverom%u", 0U)
		, m_config(*this, "CONFIG")
	{
	}

	void mc909(machine_config &config) ATTR_COLD;
	void fantoms(machine_config &config) ATTR_COLD;
	void fantoms88(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	void common_map(address_map &map) ATTR_COLD;
	void common(machine_config &config) ATTR_COLD;
	void panel(machine_config &config) ATTR_COLD;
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
	required_device<tc200e1005_device> m_ba;
	required_device<panel_standin_device> m_panel;
	required_device<roland_srx_slot_device> m_srx;
	required_region_ptr_array<u16, 2> m_waverom;
	required_ioport m_config;

	u8 m_ctrl;
	u8 m_latch;
	int m_lcdenb;
	u64 m_frame;
};

void mc909_state::machine_start()
{
	save_item(NAME(m_ctrl));
	save_item(NAME(m_latch));
	save_item(NAME(m_lcdenb));
	save_item(NAME(m_frame));
	m_lcdenb = 0;
	m_frame = 0;
}

void mc909_state::machine_reset()
{
	m_ctrl = 0;
	m_latch = 0;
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
	map(0x08040000, 0x0804000f).mirror(0x3fff0).m(m_ba, FUNC(tc200e1005_device::map));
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

void mc909_state::common(machine_config &config)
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

	ROLAND_XV(config, m_xv, 16.9344_MHz_XTAL);
	m_xv->set_addrmap(roland_xv_device::AS_WAVE, &mc909_state::xv_wave_map);
	m_xv->int_callback().set_inputline(m_maincpu, 0);
	m_xv->link_out_callback().set(FUNC(mc909_state::link_send_w));
	m_xv->link_in_callback().set(FUNC(mc909_state::link_return_r));
	m_xv->sync_callback().set(FUNC(mc909_state::xv_sync_w));
	ROLAND_SRX_SLOT(config, m_srx, 0).set_image_names("srx", "srx").set_open(0xffff);
	SOFTWARE_LIST(config, "srx_list").set_original("roland_srx");

	ROLAND_ESP(config, m_esp, 16.9344_MHz_XTAL * 4);
	m_esp->set_eram_size(0x80000);
	m_esp->set_external_sync(true);

	TC200E1005(config, m_ba).set_sdram(0x1700'0000, 0x100'0000);

	TC200E06(config, m_ppc, 16.9344_MHz_XTAL / 384);
	m_ppc->set_external_sync(true);
	m_ppc->dreq_callback<0>().set(m_maincpu, FUNC(sh7709_device::dreq_w<0>));
}

void mc909_state::panel(machine_config &config)
{
	m_maincpu->scif_txd_handler().set(m_panel, FUNC(panel_standin_device::rx_w));
	m_panel->txd_callback().set(m_maincpu, FUNC(sh7709_device::scif_rxd_w));
}

void mc909_state::mc909(machine_config &config)
{
	common(config);
	MC909_PANEL(config, m_panel, 31250);
	panel(config);

	SPEAKER(config, "mix", 2).front();
	SPEAKER(config, "direct1", 2).front();
	SPEAKER(config, "direct2", 2).front();
	m_xv->add_route(0, "direct2", 1.0, 0);
	m_xv->add_route(1, "direct2", 1.0, 1);
	m_xv->add_route(2, "direct1", 1.0, 0);
	m_xv->add_route(3, "direct1", 1.0, 1);
	m_xv->add_route(4, "mix", 1.0, 0);
	m_xv->add_route(5, "mix", 1.0, 1);
}

void mc909_state::fantoms(machine_config &config)
{
	common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &mc909_state::fantoms_map);
	FANTOMS_PANEL(config, m_panel, 31250);
	panel(config);

	SPEAKER(config, "output_a", 2).front();
	SPEAKER(config, "output_b", 2).front();
	m_xv->add_route(2, "output_b", 1.0, 0);
	m_xv->add_route(3, "output_b", 1.0, 1);
	m_xv->add_route(4, "output_a", 1.0, 0);
	m_xv->add_route(5, "output_a", 1.0, 1);
}

void mc909_state::fantoms88(machine_config &config)
{
	common(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &mc909_state::fantoms_map);
	FANTOMS88_PANEL(config, m_panel, 31250);
	panel(config);

	SPEAKER(config, "output_a", 2).front();
	SPEAKER(config, "output_b", 2).front();
	m_xv->add_route(2, "output_b", 1.0, 0);
	m_xv->add_route(3, "output_b", 1.0, 1);
	m_xv->add_route(4, "output_a", 1.0, 0);
	m_xv->add_route(5, "output_a", 1.0, 1);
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

	// stand-in for the undumped chip, built from the wave sets in hand by xv/tools/sd_waves.py -t mc909
	ROM_REGION16_LE( 0x1000000, "waverom0", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040lgy.ic28", 0x000000, 0x1000000, BAD_DUMP CRC(0dd776ed) SHA1(5f225488e179762e5b036867acee2a85cc0c3d2a) )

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
	ROM_LOAD( "upd23c128040algy536mjh.ic28", 0x000000, 0x1000000, BAD_DUMP CRC(5a51a90c) SHA1(b92355af5b23992bcc7c76705263ac422611b319) )

	ROM_REGION16_LE( 0x1000000, "waverom1", ROMREGION_ERASE00 )
	ROM_LOAD( "upd23c128040algy535mjh.ic33", 0x000000, 0x1000000, BAD_DUMP CRC(4bfecfd6) SHA1(2ad1f4682045e5be9abdae0185016c067dcbdf4f) )

	ROM_REGION( 0x20000, "panelcpu", 0 )
	ROM_LOAD( "hd6433061g45.ic2", 0x00000, 0x20000, NO_DUMP )
ROM_END

#define rom_fantoms88 rom_fantoms

} // anonymous namespace


SYST( 2002, mc909, 0, 0, mc909_state::mc909, mc909, mc909_state, empty_init, "Roland", "MC-909 Sampling Groovebox", MACHINE_NOT_WORKING )
SYST( 2003, fantoms, 0, 0, mc909_state::fantoms, fantoms, mc909_state, empty_init, "Roland", "Fantom-S", MACHINE_NOT_WORKING )
SYST( 2003, fantoms88, fantoms, 0, mc909_state::fantoms88, fantoms, mc909_state, empty_init, "Roland", "Fantom-S88", MACHINE_NOT_WORKING )
