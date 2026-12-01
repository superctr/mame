// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Roland WSP (T6TZ3AFG-0001, T6TZ3XBG-0001)

    TODO:
    - the row form with W0 bit 14 and W1 bit 15 (V-Synth GT only)
    - the word width of the external RAM
    - the static-cell link's latency between the cores
    - the voices' input scale from the mix cells
    - the 0x4000 space, words 0x1a-0x1f, 0x21, 0x24, 0x3e, 0x3f
    - the pins' words 0x41/0x42, inputs, the clock groups
    - predicate mode 5's interrupt (reason 10)

***************************************************************************/

#include "emu.h"
#include "roland_wsp.h"

#define LOG_HOST  (1U << 1)

#define VERBOSE (0)
#include "logmacro.h"


namespace {

// the constant cells at 3c0-3ff, by their offset from 3c0
constexpr int HIGH_QUARTER = 0x15;
constexpr int HIGH_HALF = 0x16;
constexpr int HIGH_ZERO = 0x1e;

// pin k's configuration words: 0x40 + 4 (7 - k) and the three after it
constexpr unsigned PIN_WORDS = 0x40;
constexpr u16 PIN_ENABLE = 0x8000;
constexpr u16 PIN_OUTPUT = 0x4000;

} // anonymous namespace


DEFINE_DEVICE_TYPE(ROLAND_WSP_CORE, roland_wsp_core_device, "roland_wsp_core", "Roland WSP core")
DEFINE_DEVICE_TYPE(ROLAND_WSP, roland_wsp_device, "roland_wsp", "Roland WSP")


roland_wsp_core_device::roland_wsp_core_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: roland_xv_device(mconfig, ROLAND_WSP_CORE, tag, owner, clock)
	, m_peer(nullptr)
{
	m_rows_mapped = ROWS;
	m_row_budget = ROW_SLOTS;
	m_pc_mask = MAX_ROWS - 1;
	m_pram_end = SPACE_PRAM + 4 * ROWS;
	m_eram_mask = (1 << ERAM_BITS) - 1;
	m_wide_records = true;
	m_recompile = false;
	m_voice_from_mix = true;
	std::fill(std::begin(m_high), std::end(m_high), 0);
	m_high[HIGH_QUARTER] = 0x20'0000;
	m_high[HIGH_HALF] = 0x40'0000;
	m_high[HIGH_ZERO] = 0;
	m_high_cells = m_high;
	std::fill(std::begin(m_static_out), std::end(m_static_out), 0);
}

void roland_wsp_core_device::device_start()
{
	if (m_peer)
		m_static_link = m_peer->m_static_out;
	roland_xv_device::device_start();
	save_item(NAME(m_static_out));
}

void roland_wsp_core_device::row_written(int n, u16 w0, u16 w1)
{
	if (!BIT(w0, 15) && BIT(w0, 14) && BIT(w1, 15))
		logerror("row %03x: W0 bit 14 with W1 bit 15 (%04x %04x), run as the XV reads it\n", n, w0, w1);
}

void roland_wsp_core_device::snapshot()
{
	for (int i = 0; i < STATIC_LINKS; i++)
		m_static_out[i] = util::sext(m_iram[IBUS_STATIC + 2 * i], 24);
}

void roland_wsp_core_device::before_frames()
{
	snapshot();
	if (m_peer)
		m_peer->snapshot();
}

void roland_wsp_core_device::serial_out()
{
	for (int k = 0; k < SERIAL_OUTS; k++)
	{
		const unsigned base = PIN_WORDS + 4 * (PINS - 1 - k);
		const u16 config = reg(base);
		const bool out = (config & (PIN_ENABLE | PIN_OUTPUT)) == (PIN_ENABLE | PIN_OUTPUT);
		const u16 cell = IBUS_TRANSPORT + (reg(base + 3) & (IBUS_SERIAL_CELLS - 2));
		m_out[2 * k] = out ? m_bus[cell - IBUS_MIX] : 0;
		m_out[2 * k + 1] = out ? m_bus[cell + 1 - IBUS_MIX] : 0;
	}
}


roland_wsp_device::roland_wsp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, ROLAND_WSP, tag, owner, clock)
	, device_mixer_interface(mconfig, *this)
	, m_core(*this, "core%u", 0U)
	, m_int_cb(*this)
{
}

void roland_wsp_device::device_add_mconfig(machine_config &config)
{
	ROLAND_WSP_CORE(config, m_core[0], DERIVED_CLOCK(1, 1));
	m_core[0]->set_link(m_core[1]);
	m_core[0]->int_callback().set([this] (int state) { core_int(0, state); });
	m_core[0]->add_route(2, *this, 1.0, 0);
	m_core[0]->add_route(3, *this, 1.0, 1);

	ROLAND_WSP_CORE(config, m_core[1], DERIVED_CLOCK(1, 1));
	m_core[1]->int_callback().set([this] (int state) { core_int(1, state); });
}

void roland_wsp_device::device_start()
{
	m_eram = std::make_unique<s32[]>(1 << roland_wsp_core_device::ERAM_BITS);
	std::fill_n(m_eram.get(), 1 << roland_wsp_core_device::ERAM_BITS, 0);
	m_core[0]->set_shared(m_eram.get(), m_core[1]);
	m_core[1]->set_shared(m_eram.get(), m_core[0]);
	save_pointer(NAME(m_eram), 1 << roland_wsp_core_device::ERAM_BITS);
	save_item(NAME(m_int));
	save_item(NAME(m_pending_word));
	save_item(NAME(m_pending_data));
	save_item(NAME(m_high_word));
	save_item(NAME(m_high_data));
}

void roland_wsp_device::device_reset()
{
	for (int c = 0; c < 2; c++)
	{
		m_int[c] = false;
		m_pending_word[c] = -1;
		m_high_word[c] = -1;
	}
	m_int_cb(1);
}

void roland_wsp_device::core_int(int c, int state)
{
	m_int[c] = state;
	m_int_cb((m_int[0] || m_int[1]) ? 0 : 1);
}

// the host's longs: the even word of a pair carries the low half (strap "LS word first")
bool roland_wsp_device::paired(unsigned word)
{
	return word == roland_xv_device::DATA_HIGH || word == roland_xv_device::DATA_LOW
			|| (word >= roland_xv_device::PHASE && word < roland_xv_device::CUTOFF)
			|| (word >= 0xe0 && word < 0xfc);
}

void roland_wsp_device::core_w(int c, unsigned word, u16 data)
{
	m_core[c]->write(2 * word, data >> 8);
	m_core[c]->write(2 * word + 1, data & 0xff);
}

u16 roland_wsp_device::core_r(int c, unsigned word)
{
	const u8 high = m_core[c]->read(2 * word);
	return (high << 8) | m_core[c]->read(2 * word + 1);
}

void roland_wsp_device::host_w(offs_t offset, u16 data, u16 mem_mask)
{
	const int c = BIT(offset, 8);
	const unsigned word = offset & 0xff;
	LOGMASKED(LOG_HOST, "core %d word %02x = %04x\n", c, word, data);
	m_high_word[c] = -1;
	if (paired(word))
	{
		if (!BIT(word, 0))
		{
			if (m_pending_word[c] >= 0)
				core_w(c, m_pending_word[c], m_pending_data[c]);
			m_pending_word[c] = word;
			m_pending_data[c] = data;
			return;
		}
		if (m_pending_word[c] == int(word - 1))
		{
			m_pending_word[c] = -1;
			core_w(c, word - 1, data);
			core_w(c, word, m_pending_data[c]);
			return;
		}
	}
	if (m_pending_word[c] >= 0)
	{
		core_w(c, m_pending_word[c], m_pending_data[c]);
		m_pending_word[c] = -1;
	}
	core_w(c, word, data);
}

u16 roland_wsp_device::host_r(offs_t offset, u16 mem_mask)
{
	const int c = BIT(offset, 8);
	const unsigned word = offset & 0xff;
	if (machine().side_effects_disabled())
		return core_r(c, word);
	if (word == roland_xv_device::DATA_HIGH)
	{
		const u16 high = core_r(c, roland_xv_device::DATA_HIGH);
		const u16 low = core_r(c, roland_xv_device::DATA_LOW);
		m_high_word[c] = roland_xv_device::DATA_LOW;
		m_high_data[c] = high;
		return low;
	}
	if (word == roland_xv_device::DATA_LOW && m_high_word[c] == int(word))
	{
		m_high_word[c] = -1;
		return m_high_data[c];
	}
	m_high_word[c] = -1;
	return core_r(c, word);
}
