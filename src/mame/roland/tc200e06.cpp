// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Toshiba TC200E06 (Roland PPC gate array)

    The audio bridge between an SH CPU's DMA and the serial chain of an
    ESP4 or a tone generator, in the V-Synth (IC20) and the MC-909 (IC4).
    144 pins.

    Pins:
    - CPU bus: CPU-DATA[31:0], CPU-ADRS[9:2], CPU-CS, CPU-RD, CPU-WR,
      CPU-RDY, CPU-CLK, RESET
    - DMA: CPU-DMARQ0/1 out, CPU-DMAAK0/1 in
    - interrupts: INT-IN0-2 in; CPU-INT0-2, CPU-INTPPC out
    - chain: TRS[5:0], TRCKO out; TRR-A[5:0], TRCKI-A and TRR-B[5:0],
      TRCKI-B in
    - frame: SYI in, SYO out
    - converters: MCK, BCK, LRCK out; AD-DATA0-3, AD-DATAS in;
      DA-DATA0-3, DA-DATAS out
    - IDE: CPU-IDE-CS, PPC-IDE-CS0/1, IDE-RD, IDE-WR, IDE-IO-RDY
    - clocks: ESP-CLK, PLL-CLK, IIS-RESET, IIS-BCK

    Host interface, 32 bits:
      00000-0ffff  write: output FIFO
      10000-1ffff  read: input FIFO
      20000/20004  control words 0 and 1
      30008/3000c  control words 0 and 1 read back

    A frame: eight 32-bit slots each way, one DMA request per frame on
    each enabled side (control word 0 bit 29 input, bit 30 output),
    held until served: the input FIFO's until a word is read, the output
    FIFO's until the unit arriving fills it.  FIFOs: 16 frames out,
    4 in.

    TODO:
    - the A/D lines, the interrupt outputs, INT-IN merging, IDE
    - control word fields other than bits 29 and 30; 20040-20048

***************************************************************************/

#include "emu.h"
#include "tc200e06.h"

#include <algorithm>
#include <iterator>

#define LOG_CONTROL (1U << 1)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(TC200E06, tc200e06_device, "tc200e06", "Toshiba TC200E06 (Roland PPC)")

tc200e06_device::tc200e06_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, TC200E06, tag, owner, clock)
	, device_sound_interface(mconfig, *this)
	, m_dreq_cb(*this)
	, m_trs_cb(*this)
	, m_frame_cb(*this)
	, m_trr_cb(*this, 0)
	, m_stream(nullptr)
	, m_timer(nullptr)
	, m_external_sync(false)
{
}

void tc200e06_device::device_start()
{
	m_stream = stream_alloc(0, 2 * DA_LINES, clock());
	m_timer = timer_alloc(FUNC(tc200e06_device::frame_timer), this);
	m_syi = 1;
	save_item(NAME(m_ctrl));
	save_item(NAME(m_out));
	save_item(NAME(m_out_head));
	save_item(NAME(m_out_count));
	save_item(NAME(m_in));
	save_item(NAME(m_in_head));
	save_item(NAME(m_in_count));
	save_item(NAME(m_da));
	save_item(NAME(m_syi));
	save_item(NAME(m_dreq));
}

void tc200e06_device::device_reset()
{
	m_ctrl[0] = m_ctrl[1] = 0;
	m_out_head = m_out_count = 0;
	m_in_head = m_in_count = 0;
	m_dreq[0] = m_dreq[1] = false;
	std::fill(std::begin(m_in), std::end(m_in), 0);
	std::fill(std::begin(m_da), std::end(m_da), 0);
	if (!m_external_sync)
		m_timer->adjust(attotime::from_hz(clock()), 0, attotime::from_hz(clock()));
}

void tc200e06_device::map(address_map &map)
{
	map(0x00000, 0x0ffff).w(FUNC(tc200e06_device::out_w));
	map(0x10000, 0x1ffff).r(FUNC(tc200e06_device::in_r));
	map(0x20000, 0x3ffff).rw(FUNC(tc200e06_device::ctrl_r), FUNC(tc200e06_device::ctrl_w));
}

u32 tc200e06_device::ctrl_r(offs_t offset, u32 mem_mask)
{
	if (BIT(offset, 14))
		switch (offset & 0x3f)
		{
		case 2: return m_ctrl[0];
		case 3: return m_ctrl[1];
		}
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_CONTROL, "%s: ppc read %05x & %08x\n", machine().describe_context(), 0x20000 + (offset << 2), mem_mask);
	return 0;
}

void tc200e06_device::ctrl_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (!BIT(offset, 14) && (offset & 0x3f) < 2)
	{
		const int n = offset & 1;
		if ((data ^ m_ctrl[n]) & ~0x60000000)
			LOGMASKED(LOG_CONTROL, "%s: ppc control %d = %08x\n", machine().describe_context(), n, data);
		COMBINE_DATA(&m_ctrl[n]);
		return;
	}
	LOGMASKED(LOG_CONTROL, "%s: ppc write %05x = %08x & %08x\n", machine().describe_context(), 0x20000 + (offset << 2), data, mem_mask);
}

void tc200e06_device::out_w(offs_t offset, u32 data, u32 mem_mask)
{
	m_stream->update();
	if (m_out_count >= OUT_WORDS - SLOTS)
		served(1);
	if (m_out_count == OUT_WORDS)
		return;
	m_out[(m_out_head + m_out_count) % OUT_WORDS] = s32(data);
	m_out_count++;
}

u32 tc200e06_device::in_r(offs_t offset)
{
	if (machine().side_effects_disabled())
		return 0;
	m_stream->update();
	served(0);
	if (!m_in_count)
		return 0;
	const s32 data = m_in[m_in_head];
	m_in_head = (m_in_head + 1) % IN_WORDS;
	m_in_count--;
	return data;
}

void tc200e06_device::request()
{
	for (int n = 0; n < 2; n++)
		if (BIT(m_ctrl[0], 29 + n))
		{
			if (m_dreq[n])
				m_dreq_cb[n](0);
			m_dreq[n] = true;
			m_dreq_cb[n](1);
		}
}

void tc200e06_device::served(int n)
{
	if (m_dreq[n])
	{
		m_dreq[n] = false;
		m_dreq_cb[n](0);
	}
}

TIMER_CALLBACK_MEMBER(tc200e06_device::frame_timer)
{
	m_stream->update();
	frame();
	request();
}

void tc200e06_device::sync_w(int state)
{
	if (m_external_sync && m_syi && !state)
	{
		m_stream->update();
		frame();
		request();
	}
	m_syi = state;
}

void tc200e06_device::frame()
{
	s32 slot[SLOTS] = { };
	if (m_out_count >= SLOTS)
	{
		for (u32 k = 0; k < SLOTS; k++)
			slot[k] = m_out[(m_out_head + k) % OUT_WORDS];
		m_out_head = (m_out_head + SLOTS) % OUT_WORDS;
		m_out_count -= SLOTS;
	}
	for (u32 k = 0; k < SLOTS; k++)
		m_trs_cb(k, slot[k] >> 8);

	m_frame_cb(0);
	m_frame_cb(1);

	if (m_in_count == IN_WORDS)
	{
		m_in_head = (m_in_head + SLOTS) % IN_WORDS;
		m_in_count -= SLOTS;
	}
	for (u32 k = 0; k < SLOTS; k++)
		m_in[(m_in_head + m_in_count + k) % IN_WORDS] = s32(m_trr_cb(k)) << 8;
	m_in_count += SLOTS;
	for (u32 n = 0; n < 2 * DA_LINES; n++)
		m_da[n] = s32(m_trr_cb(SLOTS + n));
}

void tc200e06_device::sound_stream_update(sound_stream &stream)
{
	for (int sample = 0; sample < stream.samples(); sample++)
		for (u32 n = 0; n < 2 * DA_LINES; n++)
			stream.put_int_clamp(n, sample, m_da[n], 0x800000);
}
