// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Stand-ins for the panel CPU (HD6433061, H8/3061, mask ROM not dumped)
    of the MC-909, the Fantom-S and the Fantom-X keyboards, on the main
    CPU's SCIF: four-byte messages, the first with bit 7 set.

    The Fantom-S and Fantom-X panels send 64 switches in eight rows, the
    keys, 16 pads as levels (analog 0-15), the bender, modulation,
    aftertouch, pedals, four knobs and D Beam (16-25) and the VALUE dial.
    They take 49 LEDs in seven rows (97 row bit state: off, on, blinking)
    as outputs led_<name>.

****************************************************************************/

#ifndef MAME_ROLAND_FANTOMS_PANEL_H
#define MAME_ROLAND_FANTOMS_PANEL_H

#pragma once

#include "diserial.h"

#include <deque>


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
	virtual void message(const u8 *msg) { }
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

class fantoms_panel_device : public panel_standin_device
{
public:
	fantoms_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	enum : int { LEDS = 49 };

	fantoms_panel_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, int keys, int lowest, int program_keys, int program_lowest, const char *const (&led_names)[LEDS]);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

	virtual void scan_inputs() override;
	virtual void message(const u8 *msg) override;

private:
	enum : int { PADS = 16, ANALOGS = 26 };

	TIMER_CALLBACK_MEMBER(blink);
	void led_update(int position);

	u16 analog(int number) const;

	const int m_key_count;
	const int m_lowest;
	const int m_program_keys;
	const int m_program_lowest;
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
	output_finder<LEDS> m_leds;
	emu_timer *m_blink_timer;
	u8 m_led_state[64];
	bool m_blink_phase;
};

class fantoms88_panel_device : public fantoms_panel_device
{
public:
	fantoms88_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

class fantomx_panel_device : public fantoms_panel_device
{
protected:
	fantomx_panel_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, int keys, int lowest);
};

class fantomx6_panel_device : public fantomx_panel_device
{
public:
	fantomx6_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

class fantomx7_panel_device : public fantomx_panel_device
{
public:
	fantomx7_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

class fantomx8_panel_device : public fantomx_panel_device
{
public:
	fantomx8_panel_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
};

DECLARE_DEVICE_TYPE(FANTOMS_PANEL, fantoms_panel_device)
DECLARE_DEVICE_TYPE(FANTOMS88_PANEL, fantoms88_panel_device)
DECLARE_DEVICE_TYPE(FANTOMX6_PANEL, fantomx6_panel_device)
DECLARE_DEVICE_TYPE(FANTOMX7_PANEL, fantomx7_panel_device)
DECLARE_DEVICE_TYPE(FANTOMX8_PANEL, fantomx8_panel_device)

#endif // MAME_ROLAND_FANTOMS_PANEL_H
