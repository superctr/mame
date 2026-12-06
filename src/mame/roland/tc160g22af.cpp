// license:BSD-3-Clause
// copyright-holders:superctr
/****************************************************************************

    Toshiba TC160G22AF-1253, Roland's SH-2 bus peripheral gate array.

    Fitted as IC2 on the SC-8850, IC4 on the XV-3080 and XV-5080, IC3 on
    the XP-30, XV-88, SH-32 and VP-9000, and IC31 on the JX-305.
    - sixteen interrupt sources on one line, each with an enable bit:
      0 the switches, 1 the encoder, 2-6 the EXINT0-4 pins, 7 and up timers
    - an eight by eight switch matrix and a value encoder
    - an LED matrix of up to sixteen rows of eight
    - an HD44780 port (LP0-7, RS, RXW, LE), or two four bit latches on LP0-7
    - an eight bit port, PWM outputs and fifteen chip selects
    - a MIDI IN pin whose activity restarts timer source 7
    - timers: 7 every 512 ms, 8 every 256 ms, 9 every 20 ms, 10 every 10 ms
      and 11 every 1 ms
    The register that picks the LCD port's mode is not known; the board
    gives it.

****************************************************************************/

#include "emu.h"
#include "tc160g22af.h"

#include <algorithm>

#define LOG_REG     (1U << 1)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(TC160G22AF, tc160g22af_device, "tc160g22af", "Roland TC160G22AF gate array")

tc160g22af_device::tc160g22af_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, TC160G22AF, tag, owner, clock)
	, m_int_cb(*this)
	, m_row_cb(*this, 0x00)
	, m_encoder_cb(*this, 0x00)
	, m_port_cb(*this, 0xff)
	, m_leds_cb(*this)
	, m_lcd_cb(*this)
	, m_lp_cb(*this)
	, m_port_out_cb(*this)
	, m_lcd_bus(false)
	, m_midi_in(1)
{
}

void tc160g22af_device::device_start()
{
	m_scan_timer = timer_alloc(FUNC(tc160g22af_device::scan), this);
	for (int timer = 0; timer < TIMERS; timer++)
		m_timer[timer] = timer_alloc(FUNC(tc160g22af_device::tick), this);

	save_item(NAME(m_regs));
	save_item(NAME(m_requests));
	save_item(NAME(m_source));
	save_item(NAME(m_presented));
	save_item(NAME(m_rows));
	save_item(NAME(m_key));
	save_item(NAME(m_key_waiting));
	save_item(NAME(m_fifo));
	save_item(NAME(m_fifo_head));
	save_item(NAME(m_fifo_tail));
	save_item(NAME(m_encoder_position));
	save_item(NAME(m_encoder_delta));
	save_item(NAME(m_lp));
	save_item(NAME(m_midi_in));
}

void tc160g22af_device::device_reset()
{
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	m_requests = 0;
	m_source = 0;
	m_presented = false;
	m_key = 0;
	m_key_waiting = false;
	m_fifo_head = m_fifo_tail = 0;
	for (int row = 0; row < ROWS; row++)
		m_rows[row] = m_row_cb[row]();
	m_encoder_position = m_encoder_cb();
	m_encoder_delta = 0;
	m_lp = 0;
	m_int_cb(CLEAR_LINE);

	m_scan_timer->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
	for (int source = FIRST_TIMER; source < FIRST_TIMER + TIMERS; source++)
		start_timer(source);
}

void tc160g22af_device::start_timer(int source)
{
	static const attotime PERIOD[TIMERS] = {
		attotime::from_msec(512), attotime::from_msec(256), attotime::from_msec(20),
		attotime::from_msec(10), attotime::from_msec(1) };

	const attotime &period = PERIOD[source - FIRST_TIMER];
	m_timer[source - FIRST_TIMER]->adjust(period, source, period);
}

void tc160g22af_device::midi_in_w(int state)
{
	if (state != m_midi_in)
		start_timer(SOURCE_MIDI);
	m_midi_in = state;
}

void tc160g22af_device::raise(int source)
{
	m_requests |= 1 << source;
	present();
}

void tc160g22af_device::present()
{
	const u16 enabled = m_requests & (m_regs[REG_ENABLE_LOW] | (m_regs[REG_ENABLE_HIGH] << 8));
	if (m_presented || !enabled)
		return;

	for (m_source = 0; !BIT(enabled, m_source); m_source++) { }
	m_presented = true;
	m_int_cb(ASSERT_LINE);
}

void tc160g22af_device::take()
{
	m_requests &= ~(1 << m_source);
	m_presented = false;
	m_int_cb(CLEAR_LINE);
	present();
}

void tc160g22af_device::deliver_key()
{
	if (m_key_waiting || m_fifo_head == m_fifo_tail)
		return;
	m_key = m_fifo[m_fifo_head];
	m_fifo_head = (m_fifo_head + 1) % FIFO_SIZE;
	m_key_waiting = true;
	raise(SOURCE_KEY);
}

TIMER_CALLBACK_MEMBER(tc160g22af_device::tick)
{
	raise(param);
}

TIMER_CALLBACK_MEMBER(tc160g22af_device::scan)
{
	const u8 position = m_encoder_cb();
	m_encoder_delta += s8(position - m_encoder_position);
	m_encoder_position = position;
	if (m_encoder_delta != 0)
		raise(SOURCE_ENCODER);

	for (int row = 0; row < ROWS; row++)
	{
		const u8 now = m_row_cb[row]();
		const u8 changed = now ^ m_rows[row];
		m_rows[row] = now;
		for (int column = 0; column < 8; column++)
		{
			if (!BIT(changed, column))
				continue;
			const u8 next = (m_fifo_tail + 1) % FIFO_SIZE;
			if (next == m_fifo_head)
				continue;
			m_fifo[m_fifo_tail] = (BIT(now, column) << 7) | (row << 3) | column;
			m_fifo_tail = next;
		}
	}
	deliver_key();
}

u8 tc160g22af_device::read(offs_t offset)
{
	u8 data = m_regs[offset];
	switch (offset)
	{
	case 0x00: case 0x01: case 0x02: case 0x03:
	case 0x04: case 0x05: case 0x06: case 0x07:
		data = m_row_cb[offset]();
		break;

	case REG_PORT0:
	case REG_PORT1:
		data = m_port_cb[offset - REG_PORT0]();
		break;

	case REG_SOURCE:
		data = m_source;
		if (!machine().side_effects_disabled() && m_presented && m_source > SOURCE_ENCODER)
			take();
		break;

	case REG_ENCODER:
		data = u8(std::clamp<s32>(m_encoder_delta, -128, 127));
		if (!machine().side_effects_disabled())
		{
			m_encoder_delta -= s8(data);
			if (m_presented && m_source == SOURCE_ENCODER)
				take();
			else
				m_requests &= ~(1 << SOURCE_ENCODER);
		}
		break;

	case REG_KEY:
		data = m_key;
		if (!machine().side_effects_disabled())
		{
			m_key_waiting = false;
			if (m_presented && m_source == SOURCE_KEY)
				take();
			else
				m_requests &= ~(1 << SOURCE_KEY);
			deliver_key();
		}
		break;

	default:
		if (!machine().side_effects_disabled())
			LOGMASKED(LOG_REG, "%s: read %02x = %02x\n", machine().describe_context(), offset, data);
		break;
	}
	return data;
}

void tc160g22af_device::write(offs_t offset, u8 data)
{
	m_regs[offset] = data;
	switch (offset)
	{
	case REG_ENABLE_LOW:
	case REG_ENABLE_HIGH:
		present();
		break;

	case REG_LP_HIGH:
	case REG_LP_LOW:
		lp_w(offset, data);
		break;

	case REG_PORT0:
		m_port_out_cb(data);
		break;

	default:
		if (offset >= REG_LEDS && offset < REG_LEDS + LED_ROWS)
			m_leds_cb(offset - REG_LEDS, data);
		else
			LOGMASKED(LOG_REG, "%s: write %02x = %02x\n", machine().describe_context(), offset, data);
		break;
	}
}

void tc160g22af_device::lp_w(offs_t offset, u8 data)
{
	if (m_lcd_bus)
	{
		m_lcd_cb(offset == REG_LP_LOW, data);
		return;
	}
	if (offset == REG_LP_LOW)
		m_lp = (m_lp & 0xf0) | (data & 0x0f);
	else
		m_lp = (m_lp & 0x0f) | (data << 4);
	m_lp_cb(m_lp);
}
