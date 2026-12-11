// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Renesas (Mitsubishi) M66291 USB 2.0 full-speed device controller

    See m66291.h for the part and the stream format.

***************************************************************************/

#include "emu.h"
#include "m66291.h"

#define LOG_REG    (1U << 1)
#define LOG_USB    (1U << 2)
#define LOG_FIFO   (1U << 3)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(M66291, m66291_device, "m66291", "Renesas M66291 USB Device Controller")


m66291_device::m66291_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, M66291, tag, owner, clock)
	, m_bitb(*this, "bitb")
	, m_int_cb(*this)
	, m_dreq_cb(*this)
{
}

void m66291_device::device_add_mconfig(machine_config &config)
{
	BITBANGER(config, m_bitb, 0);
}

void m66291_device::device_start()
{
	m_poll_timer = timer_alloc(FUNC(m66291_device::poll), this);
	m_pulse_timer[0] = timer_alloc(FUNC(m66291_device::pulse_end), this);
	m_pulse_timer[1] = timer_alloc(FUNC(m66291_device::pulse_end), this);
	m_poll_timer->adjust(attotime::from_usec(100), 0, attotime::from_usec(100));

	for (int n = 0; n < 7; n++)
		m_ep[n].idx = n;

	save_item(NAME(m_enable));
	save_item(NAME(m_dvsq));
	save_item(NAME(m_ctsq));
}

void m66291_device::device_reset()
{
	m_enable = 0;
	m_isoc = 0;
	m_sof_cnt = 0;
	m_pol = 0;
	std::fill(std::begin(m_en), std::end(m_en), 0);
	m_frame = 0;
	m_vbus_int = m_resm = m_sofr = m_dvst = m_ctrt = false;
	m_dvsq = 0;
	m_suspended = false;
	m_valid = false;
	m_ctsq = 0;
	m_rdy = m_nrdy = m_emp = 0;
	m_usb_addr = 0;
	std::fill(std::begin(m_setup), std::end(m_setup), 0);
	m_ctrl = 0;
	m_ep0_mxps = 8;
	m_auto = 0;
	m_ep0_sdln = 0;
	std::fill(std::begin(m_sel), std::end(m_sel), 0);
	m_ep0_pid = 0;
	m_ccpl = false;
	m_data_acked = false;
	m_auto_resp = false;
	m_req_in = false;
	m_trn_cmp[0] = m_trn_cmp[1] = 0;
	m_tren[0] = m_tren[1] = false;
	m_port_cntl = m_port_data = m_iadj = 0;
	for (int n = 0; n < 7; n++)
	{
		m_cfg0[n] = 0;
		m_cfg1[n] = 0x0040;
		config_ep(n);
	}
	config_ep0();
	reset_buffers();
	m_rx.clear();
	m_vbus = false;

	for (int p = 0; p < 2; p++)
	{
		m_pin_pulsing[p] = false;
		m_pin_active[p] = false;
		m_dreq_active[p] = false;
		m_pulse_timer[p]->adjust(attotime::never);
		m_int_cb[p](1);
		m_dreq_cb[p](1);
	}
}


bool m66291_device::sie_active() const
{
	return BIT(m_enable, 0) && (m_enable & 0x0300);
}

u8 m66291_device::pid(const ep_t &e) const
{
	return e.idx == 0 ? m_ep0_pid : (m_cfg1[e.idx] >> 14);
}

void m66291_device::reset_buffers()
{
	auto clear = [] (ep_t &e)
	{
		e.cpu.clear();
		e.sie.clear();
		e.acc.clear();
		e.rd = 0;
		e.sie_pos = 0;
		e.trn = 0;
		e.ival = false;
		e.sie_full = false;
		e.zlp_pending = false;
		e.seq = false;
	};
	for (ep_t &e : m_ep)
		clear(e);
	clear(m_e0o);
	clear(m_e0i);
}

void m66291_device::reset_soft()
{
	m_pol = 0;
	std::fill(std::begin(m_en), std::end(m_en), 0);
	m_isoc = 0;
	m_sof_cnt = 0;
	m_vbus_int = m_resm = m_sofr = m_dvst = m_ctrt = false;
	m_dvsq = 0;
	m_suspended = false;
	m_valid = false;
	m_ctsq = 0;
	m_rdy = m_nrdy = m_emp = 0;
	m_usb_addr = 0;
	std::fill(std::begin(m_setup), std::end(m_setup), 0);
	reset_buffers();
	update_irq(true);
}

void m66291_device::config_ep(int n)
{
	ep_t &e = m_ep[n];
	const u16 c0 = m_cfg0[n];
	const u16 c1 = m_cfg1[n];
	e.idx = n;
	e.valid = (c0 >> 14) != 0;
	e.in = BIT(c0, 13);
	e.dbl = BIT(c0, 7);
	e.cont = BIT(c0, 6);
	e.mxps = c1 & 0x3ff;
	e.nulmd = BIT(c1, 12);
	e.octl = BIT(c1, 10);
	e.cap = e.cont ? (BIT(c0, 8, 4) + 1) * 64 : e.mxps;
}

void m66291_device::config_ep0()
{
	m_e0o.idx = m_e0i.idx = 0;
	m_e0o.valid = m_e0i.valid = true;
	m_e0o.in = false;
	m_e0i.in = true;
	m_e0o.dbl = m_e0i.dbl = false;
	m_e0o.mxps = m_e0i.mxps = m_ep0_mxps;
	m_e0o.cont = BIT(m_ctrl, 7);
	m_e0o.cap = m_e0o.cont ? 256 : m_ep0_mxps;
	m_e0i.cont = BIT(m_ctrl, 15);
	m_e0i.cap = m_e0i.cont ? std::max<u16>(m_ep0_sdln, 1) : m_ep0_mxps;
	m_e0i.nulmd = m_e0i.cont && m_ep0_sdln < 256;
}

m66291_device::ep_t *m66291_device::port_ep(int port)
{
	if (port == 0)
		return BIT(m_sel[0], 0) ? &m_e0i : &m_e0o;
	const int n = m_sel[port] & 0xf;
	return (n >= 1 && n <= 6 && m_ep[n].valid) ? &m_ep[n] : nullptr;
}

const m66291_device::ep_t *m66291_device::port_ep(int port) const
{
	return const_cast<m66291_device *>(this)->port_ep(port);
}


u16 m66291_device::status0() const
{
	u16 v = 0;
	v |= m_vbus_int << 15;
	v |= m_resm << 14;
	v |= m_sofr << 13;
	v |= m_dvst << 12;
	v |= m_ctrt << 11;
	v |= ((m_emp & m_en[3]) != 0) << 10;
	v |= ((m_nrdy & m_en[2]) != 0) << 9;
	v |= ((m_rdy & m_en[1]) != 0) << 8;
	v |= m_vbus << 7;
	v |= (m_dvsq | (m_suspended ? 4 : 0)) << 4;
	v |= m_valid << 3;
	v |= m_ctsq;
	return v;
}

bool m66291_device::pin_pending(int pin) const
{
	const u16 act = status0() & m_en[0] & 0xff00;
	return (pin ? (act & m_pol) : (act & ~m_pol)) != 0;
}

void m66291_device::drive_int(int pin, bool active)
{
	
	m_int_cb[pin](active ? BIT(m_pol, 0) : !BIT(m_pol, 0));
}

void m66291_device::update_irq(bool cleared)
{
	for (int p = 0; p < 2; p++)
	{
		if (m_pin_pulsing[p])
			continue;
		const bool a = pin_pending(p);
		if (!BIT(m_pol, 1) && cleared && m_pin_active[p] && a)
		{
			m_pin_pulsing[p] = true;
			drive_int(p, false);
			m_pulse_timer[p]->adjust(attotime::from_usec(1), p);
		}
		else if (a != m_pin_active[p])
		{
			m_pin_active[p] = a;
			drive_int(p, a);
		}
	}
}

TIMER_CALLBACK_MEMBER(m66291_device::pulse_end)
{
	m_pin_pulsing[param] = false;
	m_pin_active[param] = pin_pending(param);
	drive_int(param, m_pin_active[param]);
}

void m66291_device::update_dreq()
{
	for (int d = 0; d < 2; d++)
	{
		const u16 sel = m_sel[2 + d];
		const ep_t *e = port_ep(2 + d);
		const bool active = BIT(sel, 8) && e && (e->in ? !e->ival : (e->ival && e->rd < e->cpu.size()));
		if (active != m_dreq_active[d])
		{
			m_dreq_active[d] = active;
			m_dreq_cb[d](active ? BIT(sel, 10) : !BIT(sel, 10));
		}
	}
}

void m66291_device::set_rdy(int idx, bool state)
{
	if (state)
		m_rdy |= 1 << idx;
	else
		m_rdy &= ~(1 << idx);
	update_irq(!state);
}

void m66291_device::set_nrdy(int idx)
{
	m_nrdy |= 1 << idx;
	update_irq();
}

void m66291_device::set_emp(int idx)
{
	m_emp |= 1 << idx;
	update_irq();
}

void m66291_device::set_dvst(u16 cause)
{
	if (m_en[0] & cause)
		m_dvst = true;
	update_irq();
}

void m66291_device::set_ctrt(u16 cause)
{
	if (!cause || (m_en[0] & cause))
		m_ctrt = true;
	update_irq();
}

void m66291_device::set_ctsq(u8 ctsq)
{
	m_ctsq = ctsq;
}


void m66291_device::ival_set(ep_t &e, bool state)
{
	if (e.ival == state)
		return;
	e.ival = state;
	const bool rdyset = e.in ? !state : state;
	if (e.idx == 0 && e.in)
	{
		if (!state)
			set_emp(0);
	}
	else if (rdyset)
		set_rdy(e.idx, true);
	else if (!BIT(m_pol, 2))
		set_rdy(e.idx, false);
}

void m66291_device::complete_write(ep_t &e)
{
	if (e.ival)
		return;
	if (!e.sie_full)
	{
		e.sie = std::move(e.cpu);
		e.cpu.clear();
		e.sie_full = true;
		e.sie_pos = 0;
		e.zlp_pending = false;
		if (e.dbl)
		{
			ival_set(e, true);
			ival_set(e, false);
		}
		else
			ival_set(e, true);
	}
	else
		ival_set(e, true);
}

void m66291_device::tx_complete(ep_t &e)
{
	e.sie_full = false;
	e.sie.clear();
	e.sie_pos = 0;
	e.zlp_pending = false;
	if (e.dbl && e.ival)
	{
		e.sie = std::move(e.cpu);
		e.cpu.clear();
		e.sie_full = true;
		ival_set(e, false);
	}
	else
	{
		if (!e.dbl)
			ival_set(e, false);
		if (e.idx != 0)
			set_emp(e.idx);
	}
}

void m66291_device::rx_store(ep_t &e, std::vector<u8> &&data)
{
	if (!e.ival)
	{
		e.cpu = std::move(data);
		e.rd = 0;
		ival_set(e, true);
	}
	else
	{
		e.sie = std::move(data);
		e.sie_full = true;
	}
}

void m66291_device::read_done(ep_t &e)
{
	e.cpu.clear();
	e.rd = 0;
	ival_set(e, false);
	if (e.sie_full)
	{
		e.cpu = std::move(e.sie);
		e.sie.clear();
		e.sie_full = false;
		ival_set(e, true);
	}
}

void m66291_device::bclr(ep_t &e)
{
	if (!e.in)
	{
		if (e.ival)
			read_done(e);
	}
	else if (!e.ival)
		e.cpu.clear();
	else if (e.idx == 0)
	{
		e.sie.clear();
		e.sie_full = false;
		e.cpu.clear();
		ival_set(e, false);
	}
}

void m66291_device::write_byte(ep_t &e, u8 data)
{
	if (e.ival || !e.in)
		return;
	if (e.cap && e.cpu.size() >= e.cap)
		return;
	e.cpu.push_back(data);
	if (e.cap && e.cpu.size() >= e.cap)
		complete_write(e);
}

u8 m66291_device::read_byte(ep_t &e)
{
	if (e.in || !e.ival || e.rd >= e.cpu.size())
		return 0;
	const u8 b = e.cpu[e.rd++];
	if (e.rd >= e.cpu.size())
		read_done(e);
	return b;
}

u16 m66291_device::fifo_read(int port, u16 mem_mask)
{
	ep_t *e = port_ep(port);
	if (!e || e->in)
		return 0;
	const bool octl = BIT(m_sel[port], port == 0 ? 10 : 6) || e->octl;
	const bool bswp = BIT(m_sel[port], 7);
	if (octl || mem_mask != 0xffff)
	{
		const u8 b = read_byte(*e);
		LOGMASKED(LOG_FIFO, "ep%d read %02x\n", e->idx, b);
		return octl ? b : (b | b << 8);
	}
	const bool two = e->ival && e->cpu.size() - e->rd >= 2;
	const u8 first = read_byte(*e);
	const u8 second = two ? read_byte(*e) : 0;
	LOGMASKED(LOG_FIFO, "ep%d read %02x %02x\n", e->idx, first, second);
	return bswp ? (first << 8 | second) : (second << 8 | first);
}

void m66291_device::fifo_write(int port, u16 data, u16 mem_mask)
{
	ep_t *e = port_ep(port);
	if (!e || !e->in)
		return;
	const bool octl = BIT(m_sel[port], port == 0 ? 10 : 6) || e->octl;
	const bool bswp = BIT(m_sel[port], 7);
	if (octl)
	{
		write_byte(*e, mem_mask & 0x00ff ? data & 0xff : data >> 8);
		return;
	}
	if (mem_mask == 0xffff)
	{
		if (bswp)
		{
			write_byte(*e, data >> 8);
			write_byte(*e, data);
		}
		else
		{
			write_byte(*e, data);
			write_byte(*e, data >> 8);
		}
	}
	else
		write_byte(*e, (mem_mask & 0x00ff) ? data & 0xff : data >> 8);
}

u16 m66291_device::data_length(const ep_t *e, bool countdown) const
{
	if (!e || e->in || !e->ival)
		return 0;
	return countdown ? e->cpu.size() - e->rd : e->cpu.size();
}

u16 m66291_device::fifo_control_r(int port) const
{
	const ep_t *e = port_ep(port);
	if (port == 0)
	{
		u16 v = m_ep0_pid << 14;
		v |= e->ival << 13;
		v |= !sie_active() << 11;
		v |= m_ccpl << 10;
		v |= data_length(e, BIT(m_sel[0], 15)) & 0x1ff;
		return v;
	}
	u16 v = 0;
	if (port > 1)
		v |= m_tren[port - 2] << 14;
	if (e)
		v |= e->ival << 13;
	v |= (!e || (!e->in && !e->ival)) << 11;
	v |= data_length(e, BIT(m_sel[port], 15)) & 0x7ff;
	return v;
}

void m66291_device::fifo_control_w(int port, u16 data)
{
	ep_t *e = port_ep(port);
	if (port == 0)
	{
		if (!m_valid)
		{
			m_ep0_pid = data >> 14;
			m_ccpl = BIT(data, 10);
		}
	}
	else if (port > 1)
	{
		m_tren[port - 2] = BIT(data, 14);
		if (BIT(data, 15) && e)
			e->trn = 0;
	}
	if (!e)
		return;
	if (BIT(data, 12))
		bclr(*e);
	if (BIT(data, 13) && e->in && !e->ival)
		complete_write(*e);
}


void m66291_device::send(u8 code)
{
	m_bitb->output(code);
}

void m66291_device::send_data(bool data1, const std::vector<u8> &data)
{
	m_bitb->output(data1 ? RSP_DATA1 : RSP_DATA0);
	m_bitb->output(data.size() & 0xff);
	m_bitb->output(data.size() >> 8);
	for (u8 b : data)
		m_bitb->output(b);
}

TIMER_CALLBACK_MEMBER(m66291_device::poll)
{
	if (!m_bitb->exists())
		return;
	u8 buf[1024];
	const u32 n = m_bitb->input(buf, sizeof(buf));
	m_rx.insert(m_rx.end(), buf, buf + n);
	if (m_rx.empty())
		return;

	size_t need = 0;
	switch (m_rx[0])
	{
	case 0x01: need = 2; break;
	case 0x02: need = 3; break;
	case 0x03: need = 11; break;
	case 0x04: need = m_rx.size() >= 6 ? 6 + (m_rx[4] | m_rx[5] << 8) : 6; break;
	case 0x05: need = 3; break;
	default:
		LOGMASKED(LOG_USB, "stream: dropping %02x\n", m_rx[0]);
		m_rx.erase(m_rx.begin());
		return;
	}
	if (m_rx.size() < need)
		return;
	std::vector<u8> frame(m_rx.begin(), m_rx.begin() + need);
	m_rx.erase(m_rx.begin(), m_rx.begin() + need);
	process(frame.data());
	update_dreq();
}

void m66291_device::process(const u8 *f)
{
	switch (f[0])
	{
	case 0x01:
		bus_op(f[1]);
		break;

	case 0x02:
		if (sie_active() && m_dvsq >= 1)
		{
			m_frame = (f[1] | f[2] << 8) & 0x7ff;
			m_sofr = true;
			update_irq();
			send(RSP_ACK);
		}
		else
			send(RSP_NONE);
		break;

	default:
	{
		const u8 addr = f[1];
		const u8 ep = f[2] & 0xf;
		if (!sie_active() || m_dvsq < 1 || m_suspended || addr != m_usb_addr || ep > 6)
		{
			send(RSP_NONE);
			break;
		}
		if (f[0] == 0x03)
		{
			if (ep != 0)
			{
				send(RSP_NONE);
				break;
			}
			do_setup(f + 3);
			send(RSP_ACK);
		}
		else if (f[0] == 0x04)
		{
			const u8 rsp = do_out(ep, f + 6, f[4] | f[5] << 8, f[3] != 0);
			LOGMASKED(LOG_USB, "out ep%d len %d: %02x\n", ep, f[4] | f[5] << 8, rsp);
			send(rsp);
		}
		else
		{
			std::vector<u8> data;
			bool data1 = false;
			const u8 rsp = do_in(ep, data, data1);
			LOGMASKED(LOG_USB, "in ep%d: %02x len %d\n", ep, rsp, int(data.size()));
			if (rsp == RSP_DATA0)
				send_data(data1, data);
			else
				send(rsp);
		}
		break;
	}
	}
}

void m66291_device::bus_op(u8 op)
{
	LOGMASKED(LOG_USB, "bus op %d\n", op);
	switch (op)
	{
	case 0:
	case 1:
		if (m_vbus != (op == 1))
		{
			m_vbus = op == 1;
			m_vbus_int = true;
			if (!m_vbus)
			{
				m_dvsq = 0;
				m_suspended = false;
			}
			update_irq();
		}
		send(RSP_ACK);
		break;

	case 2:
		if (!sie_active() || !m_vbus)
		{
			send(RSP_NONE);
			break;
		}
		m_dvsq = 1;
		m_suspended = false;
		m_usb_addr = 0;
		m_ctsq = 0;
		m_valid = false;
		m_auto_resp = false;
		reset_buffers();
		set_dvst(0x80);
		send(RSP_ACK);
		break;

	case 3:
		if (!sie_active() || m_dvsq < 1)
		{
			send(RSP_NONE);
			break;
		}
		m_suspended = true;
		set_dvst(0x10);
		send(RSP_ACK);
		break;

	case 4:
		if (m_suspended)
		{
			m_suspended = false;
			m_resm = true;
			update_irq();
		}
		send(RSP_ACK);
		break;

	default:
		send(RSP_NONE);
		break;
	}
}

bool m66291_device::is_request(u8 type, u8 request) const
{
	return m_setup[0] == type && m_setup[1] == request;
}

void m66291_device::do_setup(const u8 *p)
{
	std::copy(p, p + 8, m_setup);
	LOGMASKED(LOG_USB, "setup %02x %02x %02x%02x %02x%02x %02x%02x\n", p[0], p[1], p[3], p[2], p[5], p[4], p[7], p[6]);
	m_valid = true;
	m_ep0_pid = 0;
	m_ccpl = false;
	m_data_acked = false;
	m_auto_resp = false;
	for (ep_t *e : { &m_e0o, &m_e0i })
	{
		e->cpu.clear();
		e->sie.clear();
		e->acc.clear();
		e->rd = 0;
		e->sie_pos = 0;
		e->ival = false;
		e->sie_full = false;
		e->zlp_pending = false;
	}
	m_rdy &= ~1;
	m_e0i.seq = true;
	m_req_in = BIT(p[0], 7);
	const u16 value = p[2] | p[3] << 8;
	const u16 length = p[6] | p[7] << 8;
	m_ctsq = length == 0 ? 5 : (m_req_in ? 1 : 3);

	if (is_request(0x00, 5) && BIT(m_auto, 0) && m_dvsq == 1)
		m_auto_resp = true;
	else if (is_request(0x00, 9) && BIT(m_auto, 1) && ((m_dvsq == 2 && value) || (m_dvsq == 3 && !value)))
		m_auto_resp = true;

	if (m_auto_resp)
	{
		m_valid = false;
		m_ep0_pid = 1;
		m_ccpl = true;
		m_ctsq = 5;
		update_irq();
	}
	else
		set_ctrt(0);
}

void m66291_device::seq_error()
{
	m_ctsq = 6;
	m_ep0_pid = 2;
	set_ctrt(1);
}

void m66291_device::status_complete()
{
	const u16 value = m_setup[2] | m_setup[3] << 8;
	m_ctsq = 0;
	if (is_request(0x00, 5) && m_dvsq == 1)
	{
		m_usb_addr = value & 0x7f;
		if (value)
		{
			m_dvsq = 2;
			set_dvst(0x40);
		}
	}
	else if (is_request(0x00, 9))
	{
		if (m_dvsq == 2 && value)
		{
			m_dvsq = 3;
			set_dvst(0x20);
		}
		else if (m_dvsq == 3 && !value)
		{
			m_dvsq = 2;
			set_dvst(0x20);
		}
	}
	if (!m_auto_resp)
		set_ctrt(2);
	m_auto_resp = false;
}

u8 m66291_device::do_in(int ep, std::vector<u8> &data, bool &data1)
{
	if (ep == 0)
		return ep0_in(data, data1);
	ep_t &e = m_ep[ep];
	if (!e.valid || !e.in)
		return RSP_NONE;
	return generic_in(e, data, data1);
}

u8 m66291_device::do_out(int ep, const u8 *data, unsigned len, bool pid1)
{
	if (ep == 0)
		return ep0_out(data, len);
	ep_t &e = m_ep[ep];
	if (!e.valid || e.in)
		return RSP_NONE;
	return generic_out(e, data, len, pid1);
}

u8 m66291_device::generic_in(ep_t &e, std::vector<u8> &data, bool &data1)
{
	const u8 p = pid(e);
	if (p == 0)
		return RSP_NAK;
	if (p & 2)
	{
		set_nrdy(e.idx);
		return RSP_STALL;
	}
	if (!e.sie_full)
	{
		set_nrdy(e.idx);
		return RSP_NAK;
	}
	unsigned n = 0;
	if (!e.zlp_pending)
		n = std::min<unsigned>(e.mxps, e.sie.size() - e.sie_pos);
	data.assign(e.sie.begin() + e.sie_pos, e.sie.begin() + e.sie_pos + n);
	data1 = e.seq;
	e.seq = !e.seq;
	e.sie_pos += n;
	bool done;
	if (e.zlp_pending)
		done = true;
	else if (e.sie_pos >= e.sie.size())
	{
		if (n == e.mxps && n > 0 && e.nulmd)
		{
			e.zlp_pending = true;
			done = false;
		}
		else
			done = true;
	}
	else
		done = false;
	if (done)
		tx_complete(e);
	return RSP_DATA0;
}

u8 m66291_device::generic_out(ep_t &e, const u8 *data, unsigned len, bool pid1)
{
	const u8 p = pid(e);
	if (p == 0)
		return RSP_NAK;
	if (p & 2)
	{
		set_nrdy(e.idx);
		return RSP_STALL;
	}
	if (len > e.mxps)
	{
		set_emp(e.idx);
		if (e.idx == 0)
			seq_error();
		else
			m_cfg1[e.idx] |= 0x8000;
		return RSP_STALL;
	}
	const bool ready = e.dbl ? !e.sie_full : !e.ival;
	if (!ready)
	{
		set_nrdy(e.idx);
		return RSP_NAK;
	}
	if (e.idx != 0)
	{
		if (pid1 != e.seq)
			return RSP_ACK;
		e.seq = !e.seq;
	}
	if (BIT(m_cfg1[e.idx], 11) && e.idx != 0)
		return RSP_ACK;
	if (e.cont)
	{
		e.acc.insert(e.acc.end(), data, data + len);
		e.trn++;
		const unsigned slot = e.idx;
		bool complete = len < e.mxps || e.acc.size() >= e.cap;
		for (int d = 0; d < 2; d++)
		{
			if (m_tren[d] && (m_sel[2 + d] & 0xf) == slot && e.trn == m_trn_cmp[d])
				complete = true;
		}
		if (complete)
		{
			rx_store(e, std::move(e.acc));
			e.acc.clear();
		}
	}
	else
		rx_store(e, std::vector<u8>(data, data + len));
	return RSP_ACK;
}

u8 m66291_device::ep0_in(std::vector<u8> &data, bool &data1)
{
	switch (m_ctsq)
	{
	case 1:
	{
		const u8 rsp = generic_in(m_e0i, data, data1);
		if (rsp == RSP_DATA0)
			m_data_acked = true;
		return rsp;
	}

	case 3:
		if (!m_data_acked)
		{
			seq_error();
			return RSP_STALL;
		}
		m_ctsq = 4;
		set_ctrt(8);
		[[fallthrough]];
	case 4:
	case 5:
		if (m_ep0_pid & 2)
			return RSP_STALL;
		if (m_ep0_pid == 0 || !m_ccpl)
			return RSP_NAK;
		data.clear();
		data1 = true;
		status_complete();
		return RSP_DATA0;

	case 2:
		seq_error();
		return RSP_STALL;

	case 6:
		return RSP_STALL;

	default:
		return RSP_NAK;
	}
}

u8 m66291_device::ep0_out(const u8 *data, unsigned len)
{
	switch (m_ctsq)
	{
	case 3:
	{
		const u8 rsp = generic_out(m_e0o, data, len, false);
		if (rsp == RSP_ACK)
			m_data_acked = true;
		return rsp;
	}

	case 1:
		if (!m_data_acked)
		{
			seq_error();
			return RSP_STALL;
		}
		m_ctsq = 2;
		set_ctrt(4);
		[[fallthrough]];
	case 2:
		if (len != 0)
		{
			seq_error();
			return RSP_STALL;
		}
		if (m_ep0_pid & 2)
			return RSP_STALL;
		if (m_ep0_pid == 0 || !m_ccpl)
			return RSP_NAK;
		status_complete();
		return RSP_ACK;

	case 4:
	case 5:
		seq_error();
		return RSP_STALL;

	case 6:
		return RSP_STALL;

	default:
		return RSP_NAK;
	}
}


u16 m66291_device::read(offs_t offset, u16 mem_mask)
{
	const unsigned reg = offset << 1;
	u16 data = 0;

	switch (reg)
	{
	case 0x00: data = m_enable; break;
	case 0x08: data = m_usb_addr; break;
	case 0x0a: data = (m_isoc & 0x800) | (m_frame & 0x7ff); break;
	case 0x0c: data = m_sof_cnt; break;
	case 0x0e: data = m_pol; break;
	case 0x10: case 0x12: case 0x14: case 0x16: data = m_en[(reg - 0x10) >> 1]; break;
	case 0x18: data = status0(); break;
	case 0x1a: data = m_rdy; break;
	case 0x1c: data = m_nrdy; break;
	case 0x1e: data = m_emp; break;
	case 0x20: case 0x22: case 0x24: case 0x26:
		data = m_setup[(reg - 0x20)] | m_setup[(reg - 0x20) + 1] << 8;
		break;
	case 0x28: data = m_ctrl; break;
	case 0x2a: data = m_ep0_mxps; break;
	case 0x2c: data = m_auto; break;
	case 0x30: data = m_sel[0]; break;
	case 0x32: data = fifo_control_r(0); break;
	case 0x34: data = fifo_read(0, mem_mask); break;
	case 0x36: data = m_ep0_sdln; break;
	case 0x40: data = m_sel[1]; break;
	case 0x42: data = fifo_control_r(1); break;
	case 0x44: data = fifo_read(1, mem_mask); break;
	case 0x46:
	{
		const ep_t *e = port_ep(1);
		if (e && !e->in)
			data = (e->acc.size() + (e->sie_full ? e->sie.size() : 0)) & 0x7ff;
		break;
	}
	case 0x48: data = m_sel[2]; break;
	case 0x4a: data = fifo_control_r(2); break;
	case 0x4c: data = fifo_read(2, mem_mask); break;
	case 0x4e: { const ep_t *e = port_ep(2); data = (m_tren[0] && e) ? e->trn : m_trn_cmp[0]; break; }
	case 0x50: data = m_sel[3]; break;
	case 0x52: data = fifo_control_r(3); break;
	case 0x54: data = fifo_read(3, mem_mask); break;
	case 0x56: { const ep_t *e = port_ep(3); data = (m_tren[1] && e) ? e->trn : m_trn_cmp[1]; break; }
	case 0x58:
	{
		data = BIT(m_sel[0], 0) ? m_e0i.ival : m_e0o.ival;
		for (int n = 1; n < 7; n++)
		{
			const ep_t &e = m_ep[n];
			if (e.valid && (e.in ? !e.ival : e.ival))
				data |= 1 << n;
		}
		break;
	}
	case 0x5a: data = m_port_cntl; break;
	case 0x5c: data = m_port_data; break;
	case 0x5e: data = m_iadj; break;
	default:
		if (reg >= 0x60 && reg < 0x78)
		{
			const int n = ((reg - 0x60) >> 2) + 1;
			data = (reg & 2) ? m_cfg1[n] : m_cfg0[n];
		}
		break;
	}

	if (!machine().side_effects_disabled())
	{
		if (reg != 0x34 && reg != 0x44 && reg != 0x4c && reg != 0x54)
			LOGMASKED(LOG_REG, "%s: read %02x = %04x\n", machine().describe_context(), reg, data);
		update_dreq();
	}
	return data;
}

void m66291_device::write(offs_t offset, u16 data, u16 mem_mask)
{
	const unsigned reg = offset << 1;

	if (reg == 0x34 || reg == 0x44 || reg == 0x4c || reg == 0x54)
	{
		fifo_write(reg == 0x34 ? 0 : (reg == 0x44 ? 1 : (reg == 0x4c ? 2 : 3)), data, mem_mask);
		update_dreq();
		return;
	}

	u16 old = 0;
	{
		auto guard = machine().disable_side_effects();
		old = read(offset, 0xffff);
	}
	data = (old & ~mem_mask) | (data & mem_mask);
	LOGMASKED(LOG_REG, "%s: write %02x = %04x\n", machine().describe_context(), reg, data);

	switch (reg)
	{
	case 0x00:
		m_enable = data & 0xf301;
		if (BIT(old, 0) && !BIT(data, 0))
			reset_soft();
		break;

	case 0x04:
		for (int n = 1; n < 7; n++)
		{
			if (BIT(data, n))
				m_ep[n].seq = false;
		}
		break;

	case 0x0a:
		m_isoc = data & 0x800;
		break;

	case 0x0c:
		m_sof_cnt = data & 0xc000;
		break;

	case 0x0e:
		m_pol = data & 0xff07;
		update_irq();
		break;

	case 0x10:
		m_en[0] = data;
		update_irq();
		break;

	case 0x12: case 0x14: case 0x16:
		m_en[(reg - 0x10) >> 1] = data & 0x7f;
		update_irq();
		break;

	case 0x18:
		if (!BIT(data, 15)) m_vbus_int = false;
		if (!BIT(data, 14)) m_resm = false;
		if (!BIT(data, 13)) m_sofr = false;
		if (!BIT(data, 12)) m_dvst = false;
		if (!BIT(data, 11)) m_ctrt = false;
		if (!BIT(data, 3)) m_valid = false;
		update_irq(true);
		break;

	case 0x1a:
		if (BIT(m_pol, 2))
		{
			m_rdy &= data;
			update_irq(true);
		}
		break;

	case 0x1c:
		m_nrdy &= data;
		update_irq(true);
		break;

	case 0x1e:
		m_emp &= data;
		update_irq(true);
		break;

	case 0x28:
		m_ctrl = data & 0xbfbf;
		config_ep0();
		break;

	case 0x2a:
		m_ep0_mxps = data & 0x7f;
		config_ep0();
		break;

	case 0x2c:
		m_auto = data & 3;
		break;

	case 0x30:
		m_sel[0] = data & 0x8481;
		break;

	case 0x32:
		fifo_control_w(0, data);
		break;

	case 0x36:
		m_ep0_sdln = data & 0x1ff;
		config_ep0();
		break;

	case 0x40:
	{
		m_sel[1] = data & 0x80cf;
		ep_t *e = port_ep(1);
		if (BIT(data, 12) && e)
		{
			if (!e->in && e->ival)
				e->rd = 0;
			else if (e->in && !e->ival)
				e->cpu.clear();
		}
		break;
	}

	case 0x42:
		fifo_control_w(1, data);
		break;

	case 0x46:
	{
		ep_t *e = port_ep(1);
		if (e && BIT(data, 13) && !e->in && !e->acc.empty())
		{
			rx_store(*e, std::move(e->acc));
			e->acc.clear();
		}
		if (e && BIT(data, 12) && e->in)
		{
			e->sie.clear();
			e->sie_full = false;
			e->sie_pos = 0;
			e->zlp_pending = false;
			if (!e->dbl)
				e->ival = false;
		}
		break;
	}

	case 0x48:
	case 0x50:
	{
		const int port = reg == 0x48 ? 2 : 3;
		m_sel[port] = data & 0xefcf;
		ep_t *e = port_ep(port);
		if (BIT(data, 12) && e)
		{
			if (!e->in && e->ival)
				e->rd = 0;
			else if (e->in && !e->ival)
				e->cpu.clear();
		}
		break;
	}

	case 0x4a:
		fifo_control_w(2, data);
		break;

	case 0x52:
		fifo_control_w(3, data);
		break;

	case 0x4e:
		m_trn_cmp[0] = data;
		break;

	case 0x56:
		m_trn_cmp[1] = data;
		break;

	case 0x5a:
		m_port_cntl = data & 0x7f7f;
		break;

	case 0x5c:
		m_port_data = data & 0x7f;
		break;

	case 0x5e:
		m_iadj = data & 1;
		break;

	default:
		if (reg >= 0x60 && reg < 0x78)
		{
			const int n = ((reg - 0x60) >> 2) + 1;
			if (reg & 2)
			{
				const bool aclr = BIT(data, 11);
				const bool was = BIT(m_cfg1[n], 11);
				m_cfg1[n] = data & 0xdfff;
				config_ep(n);
				if (aclr && !was)
				{
					ep_t &e = m_ep[n];
					e.cpu.clear();
					e.sie.clear();
					e.acc.clear();
					e.rd = 0;
					e.ival = false;
					e.sie_full = false;
					e.zlp_pending = false;
				}
			}
			else
			{
				if (m_cfg0[n] != data)
				{
					m_cfg0[n] = data;
					config_ep(n);
					ep_t &e = m_ep[n];
					e.cpu.clear();
					e.sie.clear();
					e.acc.clear();
					e.rd = 0;
					e.ival = false;
					e.sie_full = false;
					e.zlp_pending = false;
					e.seq = false;
					m_rdy &= ~(1 << n);
				}
			}
		}
		break;
	}

	update_dreq();
}
