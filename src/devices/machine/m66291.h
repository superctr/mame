// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Renesas (Mitsubishi) M66291 USB 2.0 full-speed device controller

    - 3 KiB FIFO in 64-byte blocks, endpoint 0 and six configurable
      endpoints (bulk, interrupt, isochronous), single or double buffered,
      single or continuous transfer
    - EP0, CPU and two DMA FIFO ports, 8 or 16 bits, either byte order
    - control transfer sequencer with SET_ADDRESS and SET_CONFIGURATION
      automatic responses, device state and interrupt queuing registers
    - INT0/INT1 outputs (edge or level, either polarity), DREQ0/DREQ1
    - seven general purpose pins P0-P6 are not modelled

    The USB side is a byte stream through a bitbanger (-bitb FILE or
    -bitb socket.HOST:PORT), carrying the transactions a host would issue.
    Every request frame is answered by one response frame.

    request, from the host (multi-byte fields little-endian):
      01 op             bus: 0 Vbus off, 1 Vbus on, 2 reset, 3 suspend, 4 resume
      02 fr.l fr.h      SOF with the frame number
      03 addr ep d0..d7 SETUP, 8 bytes
      04 addr ep pid len.l len.h data...   OUT, pid 0 DATA0, 1 DATA1
      05 addr ep        IN
    response, from the device:
      d0 ACK   d1 NAK   d2 STALL   d3 no response (not addressed or idle bus)
      d4 len.l len.h data...   DATA0   d5 len.l len.h data...   DATA1

***************************************************************************/

#ifndef MAME_MACHINE_M66291_H
#define MAME_MACHINE_M66291_H

#pragma once

#include "imagedev/bitbngr.h"

#include <vector>


class m66291_device : public device_t
{
public:
	m66291_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	auto int0_handler() { return m_int_cb[0].bind(); }
	auto int1_handler() { return m_int_cb[1].bind(); }
	auto dreq0_handler() { return m_dreq_cb[0].bind(); }
	auto dreq1_handler() { return m_dreq_cb[1].bind(); }

	u16 read(offs_t offset, u16 mem_mask = 0xffff);
	void write(offs_t offset, u16 data, u16 mem_mask = 0xffff);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	struct ep_t
	{
		u8 idx = 0;
		bool in = false;
		bool valid = false;
		bool dbl = false;
		bool cont = false;
		bool nulmd = false;
		bool octl = false;
		bool aclr = false;
		u16 mxps = 0;
		u16 cap = 0;
		bool seq = false;
		bool ival = false;
		bool sie_full = false;
		bool zlp_pending = false;
		u16 rd = 0;
		u16 sie_pos = 0;
		u16 trn = 0;
		std::vector<u8> cpu;
		std::vector<u8> sie;
		std::vector<u8> acc;
	};

	enum : u8
	{
		RSP_ACK = 0xd0,
		RSP_NAK = 0xd1,
		RSP_STALL = 0xd2,
		RSP_NONE = 0xd3,
		RSP_DATA0 = 0xd4,
		RSP_DATA1 = 0xd5
	};

	TIMER_CALLBACK_MEMBER(poll);
	TIMER_CALLBACK_MEMBER(pulse_end);
	bool pin_pending(int pin) const;

	bool sie_active() const;
	u8 pid(const ep_t &e) const;
	void reset_buffers();
	void reset_soft();
	void config_ep(int n);
	void config_ep0();
	ep_t *port_ep(int port);
	const ep_t *port_ep(int port) const;

	u16 status0() const;
	void set_rdy(int idx, bool state);
	void set_nrdy(int idx);
	void set_emp(int idx);
	void update_irq(bool cleared = false);
	void drive_int(int pin, bool active);
	void update_dreq();
	void set_dvst(u16 cause);
	void set_ctrt(u16 cause);
	void set_ctsq(u8 ctsq);

	void ival_set(ep_t &e, bool state);
	void complete_write(ep_t &e);
	void tx_complete(ep_t &e);
	void rx_store(ep_t &e, std::vector<u8> &&data);
	void read_done(ep_t &e);
	void bclr(ep_t &e);
	void write_byte(ep_t &e, u8 data);
	u8 read_byte(ep_t &e);
	u16 fifo_read(int port, u16 mem_mask);
	void fifo_write(int port, u16 data, u16 mem_mask);
	u16 fifo_control_r(int port) const;
	void fifo_control_w(int port, u16 data);
	u16 data_length(const ep_t *e, bool countdown) const;

	void process(const u8 *frame);
	void send(u8 code);
	void send_data(bool data1, const std::vector<u8> &data);
	void bus_op(u8 op);
	void do_setup(const u8 *pkt);
	u8 do_in(int ep, std::vector<u8> &data, bool &data1);
	u8 do_out(int ep, const u8 *data, unsigned len, bool pid1);
	u8 ep0_in(std::vector<u8> &data, bool &data1);
	u8 ep0_out(const u8 *data, unsigned len);
	u8 generic_in(ep_t &e, std::vector<u8> &data, bool &data1);
	u8 generic_out(ep_t &e, const u8 *data, unsigned len, bool pid1);
	void status_complete();
	void seq_error();
	bool is_request(u8 type, u8 request) const;

	required_device<bitbanger_device> m_bitb;
	devcb_write_line::array<2> m_int_cb;
	devcb_write_line::array<2> m_dreq_cb;
	emu_timer *m_poll_timer;
	emu_timer *m_pulse_timer[2];

	std::vector<u8> m_rx;

	u16 m_enable;
	u16 m_isoc;
	u16 m_sof_cnt;
	u16 m_pol;
	u16 m_en[4];
	u16 m_frame;
	bool m_vbus;
	bool m_vbus_int;
	bool m_resm;
	bool m_sofr;
	bool m_dvst;
	bool m_ctrt;
	u8 m_dvsq;
	bool m_suspended;
	bool m_valid;
	u8 m_ctsq;
	u8 m_rdy;
	u8 m_nrdy;
	u8 m_emp;
	u8 m_usb_addr;
	u8 m_setup[8];
	u16 m_ctrl;
	u16 m_ep0_mxps;
	u16 m_auto;
	u16 m_ep0_sdln;
	u16 m_sel[4];
	u8 m_ep0_pid;
	bool m_ccpl;
	bool m_data_acked;
	bool m_req_in;
	u16 m_trn_cmp[2];
	bool m_tren[2];
	u16 m_port_cntl;
	u16 m_port_data;
	u16 m_iadj;
	u16 m_cfg0[7];
	u16 m_cfg1[7];
	bool m_pin_active[2];
	bool m_pin_pulsing[2];
	bool m_dreq_active[2];
	bool m_auto_resp;
	ep_t m_ep[7];
	ep_t m_e0o;
	ep_t m_e0i;
};

DECLARE_DEVICE_TYPE(M66291, m66291_device)

#endif // MAME_MACHINE_M66291_H
