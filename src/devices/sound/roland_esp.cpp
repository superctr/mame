// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
/*
 * Roland ESP (Toshiba TC170C140AF, "ESP2"), two-core effects and synthesis processor
 *
 * - two cores in lockstep, 1024 program words each (768 executable), 24 bits and on core 1 a
 *   five-bit external-memory field above them
 * - a frame of 768 DSP clocks, or 384 where the board runs the chip at half its input clock;
 *   the last twelve clocks decode nothing; the circular memories step at the frame's end,
 *   or at the clock the board sets
 * - per core 256 words of circular data memory and two 30-bit accumulators read three clocks late
 * - shared: 256 words of circular memory, which carry the serial audio in (00-6e) and out
 *   (80-de to the next chip's 00-5e; e0-ef to the converters, silent while 2001 bit 7 is set),
 *   eight coefficient registers, a mailbox, and up to 512K words of external delay memory
 *   driven by core 1
 * - host port, eight bits wide: 0000-0fff core 0's program, 1000-1fff core 1's, 2000-2007 the
 *   configuration registers; the fourth byte of a word commits it
 * - DINT0 a level and DINT1 a pulse, set by either core
 * - the debugger's program space: core 0 at 000, core 1 at 400
 *
 * TODO:
 * - the half-rate frame's tail and serial slots, the pause bit, a busy flag on the host port
 * - the external-memory schedules of 2003 bits 6:5 = 11 and 2005 bit 4
 * - the read register's sub-word states during a transfer
 * - the registers' and memories' power-on state
 * - whether 2001 bit 7 silences the converters' inputs too, and from which clock
 */

#include "emu.h"
#include "roland_esp.h"
#include "roland_espd.h"

DEFINE_DEVICE_TYPE(ROLAND_ESP, roland_esp_device, "roland_esp", "Roland ESP")
DEFINE_DEVICE_TYPE(ROLAND_ESP4, roland_esp4_device, "roland_esp4", "Roland ESP4 (TC223C080)")

roland_esp_device::roland_esp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: roland_esp_device(mconfig, ROLAND_ESP, tag, owner, clock)
{
}

roland_esp4_device::roland_esp4_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: roland_esp_device(mconfig, ROLAND_ESP4, tag, owner, clock)
{
}

roland_esp_device::roland_esp_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
	: cpu_device(mconfig, type, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_BIG, 32, 11, -2, address_map_constructor(FUNC(roland_esp_device::program_map), this))
	, m_dint0_cb(*this)
	, m_dint1_cb(*this)
	, m_frame(ROWS)
	, m_rotation_clock(0)
	, m_eram_mask(0x1ffff)
	, m_eram_fitted(true)
	, m_external_sync(false)
	, m_serial_connected(true)
{
}

void roland_esp_device::program_map(address_map &map)
{
	map(0, 0x7ff).rw(FUNC(roland_esp_device::program_r), FUNC(roland_esp_device::program_w));
}

device_memory_interface::space_config_vector roland_esp_device::memory_space_config() const
{
	return { { AS_PROGRAM, &m_program_config } };
}

std::unique_ptr<util::disasm_interface> roland_esp_device::create_disassembler()
{
	return std::make_unique<roland_esp_disassembler>();
}

void roland_esp_device::device_start()
{
	m_eram = make_unique_clear<u16[]>(ERAM_SIZE);
	m_eram_raw = make_unique_clear<s32[]>(ERAM_SIZE);
	m_ops = std::make_unique<decoded[]>(2 * PROGRAM_SIZE);
	std::fill_n(&m_ops[0], 2 * PROGRAM_SIZE, decode(0));
	for (unsigned n = 0; n < 2; n++)
	{
		std::fill_n(m_words[n], PROGRAM_SIZE, 0);
		std::fill_n(m_cells[n], MEMORY_SIZE, 0);
		m_pos[n] = 0;
		m_host_tail[n] = NO_TAIL;
	}
	std::fill_n(m_shared, MEMORY_SIZE, 0);
	std::fill_n(m_k, 8, 0);
	std::fill_n(m_serial_in, SERIAL_WORDS, 0);
	std::fill_n(m_serial_out, SERIAL_WORDS, 0);
	m_shared_pos = 0;
	m_eram_pos = 0;
	m_eram_cycle = 0;

	set_icountptr(m_icount);
	state_add(STATE_GENPC, "GENPC", m_state_pc).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_state_pc).noshow();
	state_add(0, "PC0", m_pc[0]);
	state_add(1, "PC1", m_pc[1]);
	state_add(2, "A0", m_acc[0][0]);
	state_add(3, "B0", m_acc[0][1]);
	state_add(4, "A1", m_acc[1][0]);
	state_add(5, "B1", m_acc[1][1]);
	state_add(6, "CLOCK", m_cycle);
	state_add(7, "POS0", m_pos[0]);
	state_add(8, "POS1", m_pos[1]);
	state_add(9, "ERAMP", m_eram_pos);
	state_add(10, "MAILBOX", m_mailbox);

	save_pointer(NAME(m_eram), ERAM_SIZE);
	save_pointer(NAME(m_eram_raw), ERAM_SIZE);
	save_item(NAME(m_words));
	save_item(NAME(m_cells));
	save_item(NAME(m_shared));
	save_item(NAME(m_k));
	save_item(NAME(m_acc));
	save_item(NAME(m_history));
	save_item(NAME(m_head));
	save_item(NAME(m_pos));
	save_item(NAME(m_shared_pos));
	save_item(NAME(m_pc));
	save_item(NAME(m_jump_at));
	save_item(NAME(m_jump_to));
	save_item(NAME(m_last_x));
	save_item(NAME(m_last_transform));
	save_item(NAME(m_last_k));
	save_item(NAME(m_gate_positive));
	save_item(NAME(m_gate_negative));
	save_item(NAME(m_sign_ready));
	save_item(NAME(m_sign_value));
	save_item(NAME(m_compare_pending));
	save_item(NAME(m_negative));
	save_item(NAME(m_clear));
	save_item(NAME(m_dint_level));
	save_item(NAME(m_irq1_sign));
	save_item(NAME(m_host_tail));
	save_item(NAME(m_mailbox));
	save_item(NAME(m_reg));
	save_item(NAME(m_staging));
	save_item(NAME(m_serial_in));
	save_item(NAME(m_serial_out));
	save_item(NAME(m_dint0));
	save_item(NAME(m_irq1_history));
	save_item(NAME(m_irq1_request));
	save_item(NAME(m_dint1_low));
	save_item(NAME(m_cycle));
	save_item(NAME(m_run));
	save_item(NAME(m_conditional));
	save_item(NAME(m_slots));
	save_item(NAME(m_eram_pos));
	save_item(NAME(m_eram_var));
	save_item(NAME(m_eram_write_latch));
	save_item(NAME(m_eram_read_code));
	save_item(NAME(m_eram_read_raw));
	save_item(NAME(m_eram_cycle));
	save_item(NAME(m_eram_next_command));
	save_item(NAME(m_eram_start));
	save_item(NAME(m_eram_commit));
	save_item(NAME(m_eram_active));
	save_item(NAME(m_eram_short));
	save_item(NAME(m_eram_mode));
	save_item(NAME(m_eram_deferred));
	save_item(NAME(m_eram_offset));
	save_item(NAME(m_eram_var_next));
	save_item(NAME(m_eram_high));
	save_item(NAME(m_eram_address));
	save_item(NAME(m_eram_low_address));
	save_item(NAME(m_eram_write_latch_next));
	save_item(NAME(m_eram_write_code_next));
	save_item(NAME(m_eram_read_code_next));
	save_item(NAME(m_eram_raw_next));
	save_item(NAME(m_eram_format));
	save_item(NAME(m_eram_spacing));
}

void roland_esp_device::device_reset()
{
	for (unsigned n = 0; n < 2; n++)
	{
		m_acc[n][0] = m_acc[n][1] = 0;
		for (auto &history : m_history[n])
			std::fill_n(history, 3, 0);
		m_head[n] = 0;
		m_pc[n] = 0;
		m_jump_at[n] = NO_JUMP;
		m_jump_to[n] = 0;
		m_last_x[n] = 0;
		m_last_transform[n] = 0;
		m_last_k[n] = false;
		m_gate_positive[n] = m_gate_negative[n] = 0;
		m_sign_ready[n] = m_sign_value[n] = 0;
		m_compare_pending[n] = m_negative[n] = m_clear[n] = false;
		m_dint_level[n] = 0;
		m_irq1_sign[n] = false;
		m_run[n] = false;
	}
	std::fill_n(m_reg, 8, 0);
	std::fill_n(m_staging, 4, 0);
	m_mailbox = 0;
	m_dint0 = 0;
	m_irq1_history = m_irq1_request = m_dint1_low = false;
	m_cycle = 0;
	m_conditional = m_slots = false;
	m_eram_var = m_eram_write_latch = m_eram_read_raw = 0;
	m_eram_read_code = 0;
	m_eram_next_command = m_eram_cycle;
	m_eram_start[0] = m_eram_start[1] = m_eram_commit = m_eram_cycle;
	m_eram_active[0] = m_eram_active[1] = false;
	m_eram_short[0] = m_eram_short[1] = false;
	m_eram_mode[0] = m_eram_mode[1] = 0;
	m_eram_deferred = 0;
	m_eram_offset = m_eram_var_next = m_eram_high = 0;
	m_eram_address = m_eram_low_address = 0;
	m_eram_write_latch_next = m_eram_raw_next = 0;
	m_eram_write_code_next = m_eram_read_code_next = 0;
	m_state_pc = 0;
	m_icount = 0;
	m_stepping = false;
	eram_configure();
}

void roland_esp_device::device_post_load()
{
	for (u32 index = 0; index < 2 * PROGRAM_SIZE; index++)
		m_ops[index] = decode(word_r(index));
}

u32 roland_esp_device::program_r(offs_t offset)
{
	return word_r(offset & 0x7ff);
}

void roland_esp_device::program_w(offs_t offset, u32 data, u32 mem_mask)
{
	word_w(offset & 0x7ff, (word_r(offset & 0x7ff) & ~mem_mask) | (data & mem_mask));
}

void roland_esp_device::word_w(u32 index, u32 data)
{
	const unsigned n = BIT(index, 10);
	data &= n ? 0x0fffffff : 0x00ffffff;
	m_words[n][index & 0x3ff] = data;
	m_ops[index & 0x7ff] = decode(data);
}

roland_esp_device::decoded roland_esp_device::decode(u32 word)
{
	static constexpr u8 SHIFTS[] = { 7, 6, 5, 3 };
	decoded d{};
	d.sub = SP_NONE;
	d.field = (word >> 23) & 0x1f;
	if (!word)
		return d;
	const u32 op = (word >> 16) & 0x7c;
	const u32 scale = (word >> 8) & 3;
	d.m = word >> 10;
	d.c = s8(word);
	d.shift = SHIFTS[scale];
	switch (op)
	{
	case 0x00: case 0x04: case 0x10: case 0x14:
		d.op = MAC;
		d.b = BIT(op, 4);
		d.replace = BIT(op, 2);
		break;
	case 0x54:
		d.op = MAC;
		break;
	case 0x08: case 0x0c: case 0x18: case 0x1c: case 0x58: case 0x5c:
		d.op = STORE_SAT;
		d.b = op == 0x18 || op == 0x1c || op == 0x5c;
		d.store_b = BIT(op, 2);
		d.replace = op < 0x20;
		break;
	case 0x20: case 0x24:
		d.op = SHARED_READ;
		d.b = BIT(scale, 1);
		d.replace = op == 0x24;
		d.shift = BIT(scale, 0) ? 6 : 7;
		d.shared = true;
		break;
	case 0x28: case 0x2c:
		d.op = SHARED_STORE;
		d.b = BIT(scale, 1);
		d.replace = true;
		d.store_b = op == 0x2c;
		d.shared = true;
		break;
	case 0x30:
		d.op = MUL_K;
		d.b = BIT(word, 1);
		d.replace = !BIT(word, 0);
		break;
	case 0x34:
		d.op = SPECIAL;
		if (d.m >= 0xc0 || (d.m & 0xcf) == 0x45)
		{
			d.sub = std::min<u8>(d.m & 15, SP_READ_LATCH);
			d.b = BIT(d.m, 5);
			d.replace = BIT(d.m, 4);
		}
		else if (d.m >= 0xa0 && d.m < 0xb0)
		{
			d.k_index = (d.m >> 1) & 7;
			d.k_from_b = BIT(d.m, 0);
			d.k_writers = d.k_index >= 6 ? 3 : d.k_index < 3 ? 2 : 1;
		}
		break;
	case 0x38: case 0x3c:
		d.op = SHARED_STORE_ADD;
		d.store_b = op == 0x3c;
		d.shared = true;
		break;
	case 0x40: case 0x44:
		d.op = STORE_RAW;
		d.replace = op == 0x44;
		break;
	case 0x48: case 0x4c:
		d.op = STORE_RECT;
		d.replace = op == 0x4c;
		break;
	case 0x50:
		d.op = COMPARE;
		d.replace = true;
		break;
	case 0x60: case 0x64: case 0x70: case 0x74:
		d.op = INVERT;
		d.replace = BIT(op, 2);
		break;
	case 0x68: case 0x6c:
		d.op = FOLD_POS;
		d.replace = op == 0x6c;
		break;
	default:
		d.op = FOLD_NEG;
		d.replace = op == 0x7c;
		break;
	}
	return d;
}

u16 roland_esp_device::pack(s32 value)
{
	value = narrow(value);
	for (unsigned e = 0; e < 4; e++)
	{
		const s32 mantissa = value >> (4 + 2 * e);
		if (mantissa >= -8192 && mantissa <= 8191)
			return (mantissa & 0x3fff) | (e << 14);
	}
	return 0;
}

u32 roland_esp_device::hold_position(u32 position, u32 mask)
{
	u32 result = position & 15;
	for (unsigned shift = 4; shift < 20; shift += 4)
		result |= (((position >> shift) - (BIT(position, shift - 1) ? 0 : 1)) & 15) << shift;
	return result & mask;
}

u32 roland_esp_device::host_value() const
{
	const u32 mode = m_reg[3] & 3;
	if ((m_reg[4] & 0x30) && mode)
	{
		const u32 value = stored(BIT(m_reg[4], 5), 0);
		return mode == 1 ? value & ~u32(0x3ff) : value;
	}
	return m_mailbox;
}

u8 roland_esp_device::host_r(offs_t offset)
{
	return host_value() >> (8 * (offset & 3));
}

void roland_esp_device::host_w(offs_t offset, u8 data)
{
	offset &= 0x3fff;
	if (offset >= 0x2000)
	{
		if (offset < 0x2008)
			register_w(offset & 7, data);
		return;
	}
	m_staging[offset & 3] = data;
	if ((offset & 3) == 3)
		commit(offset >> 2);
}

void roland_esp_device::register_w(u32 index, u8 data)
{
	const u8 old = m_reg[index];
	m_reg[index] = data;
	switch (index)
	{
	case 1:
		if (BIT(data, 6) && !BIT(old, 6))
		{
			m_pos[0] = hold_position(m_pos[0], 0xff);
			m_pos[1] = hold_position(m_pos[1], 0xff);
			m_shared_pos = hold_position(m_shared_pos, 0xff);
			m_eram_pos = hold_position(m_eram_pos, 0x7ffff);
		}
		break;
	case 3:
		eram_configure();
		break;
	case 5:
		for (unsigned n = 0; n < 2; n++)
		{
			m_clear[n] = BIT(data, 5 + n);
			if (m_clear[n])
				std::fill_n(m_cells[n], MEMORY_SIZE, 0);
		}
		eram_configure();
		break;
	}
}

void roland_esp_device::commit(u32 index)
{
	const u32 core = index & 0x400;
	const u32 row = index & 0x3ff;
	const bool both = BIT(m_reg[3], 3);
	m_host_tail[core >> 10] = row;
	if (both)
		m_host_tail[!(core >> 10)] = row;
	const auto at = [core, row] (u32 k) { return core | (row < ROWS ? std::min(row + k, ROWS - 1) : (row + k) & 0x3ff); };
	const auto put = [this, both] (u32 address, u32 data)
	{
		word_w(address, data);
		if (both)
			word_w(address ^ 0x400, data);
	};
	const u8 *const b = m_staging;
	switch (m_reg[3] & 3)
	{
	case 0:
		put(at(0), b[0] | (b[1] << 8) | (b[2] << 16) | (u32(b[3]) << 24));
		break;
	case 1:
		{
			const u32 first = (word_r(at(0)) & ~0x3ff) | b[0] | ((b[1] & 3) << 8);
			const u32 second = ((at(1) == at(0) ? first : word_r(at(1))) & ~0x3ff) | (b[1] >> 2) | ((b[2] & 15) << 6);
			if (at(1) != at(0))
				put(at(0), first);
			put(at(1), second);
		}
		break;
	case 2:
		{
			const u32 fields[] = { u32(b[0] >> 3), u32(b[1] & 31), u32((b[1] >> 5) | ((b[2] & 3) << 3)), u32((b[2] >> 2) & 31), u32((b[2] >> 7) | ((b[3] & 15) << 1)) };
			u32 words[5];
			for (unsigned k = 0; k < 5; k++)
				words[k] = ((k && at(k - 1) == at(k) ? words[k - 1] : word_r(at(k))) & ~(u32(31) << 23)) | (fields[k] << 23);
			for (unsigned k = 0; k < 5; k++)
				if (k == 4 || at(k + 1) != at(k))
					put(at(k), words[k]);
		}
		break;
	case 3:
		m_mailbox = word_r(index & 0x7ff);
		break;
	}
}

s32 roland_esp_device::coefficient(u32 index, u32 transform) const
{
	s32 value = index == 6 ? s32((u32(m_eram_var) << 11) & 0x7fffff) : m_k[index == 7 ? 5 : index];
	if (transform == 0x08)
		value = ~value;
	else if (transform == 0x10)
		value = value >= 0 ? (~value & 0x7fffff) : ~(value & 0x7fffff);
	return value;
}

inline void roland_esp_device::pipeline(unsigned n)
{
	const unsigned head = m_head[n];
	m_history[n][0][head] = m_acc[n][0];
	m_history[n][1][head] = m_acc[n][1];
	m_head[n] = head == 2 ? 0 : head + 1;
}

inline void roland_esp_device::condition(unsigned n, bool compare)
{
	if (!(compare || m_compare_pending[n] || m_gate_positive[n] || m_gate_negative[n] || m_sign_ready[n]))
		return;
	m_gate_positive[n] >>= 1;
	m_gate_negative[n] >>= 1;
	if (BIT(m_sign_ready[n], 0))
		m_negative[n] = BIT(m_sign_value[n], 0);
	m_sign_ready[n] >>= 1;
	m_sign_value[n] >>= 1;
	if (m_compare_pending[n])
	{
		m_sign_ready[n] |= 4;
		if (m_acc[n][0] < 0)
			m_sign_value[n] |= 4;
		m_gate_positive[n] |= 0x018;
		m_gate_negative[n] |= 0x1e0;
	}
	m_compare_pending[n] = compare;
}

inline void roland_esp_device::idle(unsigned n)
{
	condition(n, false);
	m_last_k[n] = false;
	pipeline(n);
}

inline int roland_esp_device::fetch(unsigned n) const
{
	const u32 pc = m_pc[n];
	if (pc >= ROWS)
		return -1;
	return pc == u32(m_jump_at[n]) ? m_jump_to[n] : pc;
}

inline void roland_esp_device::publish(unsigned n, const decoded &d)
{
	if (BIT(d.k_writers, n))
		m_k[d.k_index] = stored(n, d.k_from_b);
}

void roland_esp_device::stall(unsigned n)
{
	if (m_jump_at[n] != NO_JUMP && m_jump_at[n] > m_pc[n] + 1)
		m_jump_at[n]--;
	idle(n);
}

void roland_esp_device::step(unsigned n, u32 word, const decoded &d)
{
	if (m_pc[n] == u32(m_jump_at[n]))
	{
		m_pc[n] = m_jump_to[n];
		m_jump_at[n] = NO_JUMP;
	}
	m_pc[n]++;
	if (d.op == NOP)
	{
		idle(n);
		return;
	}
	static constexpr s32 CONSTANTS[] = { 0, 0x10, 0x400, 0x10000, 0x400000 };
	const u8 at = d.m + m_pos[n];
	s32 x = (d.m >= 1 && d.m <= 4) ? CONSTANTS[d.m] : m_cells[n][at];
	s32 y = d.c;
	switch (d.op)
	{
	case STORE_SAT:
		x = stored(n, d.store_b);
		if (!m_clear[n])
			m_cells[n][at] = x;
		break;
	case SHARED_READ:
		x = m_shared[u8(d.m + m_shared_pos)];
		break;
	case SHARED_STORE:
		m_shared[u8(d.m + m_shared_pos)] = stored(n, d.store_b);
		break;
	case SHARED_STORE_ADD:
		x = m_shared[u8(d.m + m_shared_pos)] = stored(n, d.store_b);
		break;
	case MUL_K:
		{
			const u32 flags = u8(d.c);
			if (BIT(flags, 2))
			{
				x = stored(n, d.b);
				if ((flags & 0x1c) == 0x1c)
					x = x >= 0 ? 0x7fffff : -0x800000;
				if (!m_clear[n])
					m_cells[n][at] = x;
			}
			m_last_transform[n] = flags & 0x18;
			y = s8(coefficient(flags >> 5, m_last_transform[n]) >> 16);
		}
		break;
	case SPECIAL:
		switch (d.sub)
		{
		case SP_JUMP_ZERO: case SP_JUMP_NEGATIVE: case SP_JUMP_POSITIVE: case SP_JUMP:
			{
				const s32 v = m_history[n][d.b][m_head[n]];
				if (!m_conditional || d.sub == SP_JUMP || (d.sub == SP_JUMP_ZERO && !v) || (d.sub == SP_JUMP_NEGATIVE && v < 0) || (d.sub == SP_JUMP_POSITIVE && v >= 0))
				{
					m_jump_at[n] = m_pc[n] + 2;
					m_jump_to[n] = word & (m_conditional ? 0x3ff : 0xff);
				}
			}
			break;
		case SP_DINT:
			m_dint_level[n] = delayed(n, d.b) < 0;
			break;
		case SP_IRQ1:
			m_irq1_sign[n] = delayed(n, d.b) < 0;
			break;
		case SP_FINE:
			x = m_last_x[n] >> 7;
			if (m_last_k[n])
				y = (coefficient(u8(d.c) >> 5, m_last_transform[n]) >> 9) & 0x7f;
			break;
		case SP_VARIABLE:
			if (n)
				m_eram_var = m_history[n][d.b][m_head[n]];
			break;
		case SP_MAILBOX:
			m_mailbox = stored(n, d.b);
			break;
		case SP_WRITE_LATCH:
			if (n)
				m_eram_write_latch = stored(n, d.b);
			break;
		case SP_READ_LATCH:
			x = n ? eram_read_latch() : 0;
			if (!m_clear[n])
				m_cells[n][u8((d.m | 0xf0) + m_pos[n])] = x;
			break;
		}
		break;
	case STORE_RAW:
		x = narrow(delayed(n, 0));
		if (!m_clear[n])
			m_cells[n][at] = x;
		break;
	case STORE_RECT:
		x = std::max<s32>(0, stored(n, 0));
		if (!m_clear[n])
			m_cells[n][at] = x;
		break;
	case INVERT:
		x = ~x & 0x7fffff;
		break;
	case FOLD_POS:
		x = stored(n, 0);
		if (!m_clear[n])
			m_cells[n][at] = x;
		x = (x >= 0 ? ~x : x) & 0x7fffff;
		break;
	case FOLD_NEG:
		x = stored(n, 0);
		if (!m_clear[n])
			m_cells[n][at] = x;
		x = (x < 0 ? ~x : x) & 0x7fffff;
		break;
	}
	if (BIT(m_negative[n] ? m_gate_negative[n] : m_gate_positive[n], 0))
		x = 0;
	const s32 product = (x * y) >> d.shift;
	m_acc[n][d.b] = accumulator((d.replace ? 0 : m_acc[n][d.b]) + product);
	condition(n, d.op == COMPARE);
	m_last_x[n] = x;
	m_last_k[n] = d.op == MUL_K;
	pipeline(n);
}

void roland_esp_device::tail(unsigned n, u32 t)
{
	static constexpr u8 SHIFTS[] = { 7, 6, 5, 3 };
	if (m_pc[n] < ROWS)
	{
		const u32 word = m_words[n][m_pc[n]++];
		if (t < 2)
		{
			m_last_x[n] = m_cells[n][u8((t && !BIT(m_reg[1], 6) ? 0xff : 0) + m_pos[n])];
			m_acc[n][0] = accumulator(m_acc[n][0] + ((m_last_x[n] * s8(word)) >> SHIFTS[(word >> 8) & 3]));
		}
		else if (m_host_tail[n] != NO_TAIL)
		{
			const u32 row = m_host_tail[n] + (t - 2) / 2;
			const u32 host = m_words[n][m_host_tail[n] < s32(ROWS) ? std::min(row, ROWS - 1) : row & 0x3ff];
			m_acc[n][0] = accumulator(m_acc[n][0] + ((m_last_x[n] * s8(host)) >> SHIFTS[(host >> 8) & 3]));
		}
	}
	idle(n);
}

void roland_esp_device::begin_frame()
{
	const bool paused = BIT(m_reg[2], 6);
	m_run[0] = BIT(m_reg[4], 6) && !paused && !BIT(m_reg[2], 0);
	m_run[1] = BIT(m_reg[4], 7) && !paused;
	m_conditional = BIT(m_reg[3], 4);
	m_slots = !BIT(m_reg[2], 4);
}

void roland_esp_device::clock()
{
	static constexpr u16 INPUT_CLOCKS[][2] = { { 10, 0x62 }, { 26, 0x64 }, { 42, 0x66 }, { 378, 0x68 }, { 394, 0x6a }, { 410, 0x6c }, { 426, 0x6e } };
	const u32 decode_end = m_frame - TAIL;
	const u32 cycle = m_cycle;
	if (!cycle)
	{
		if (!clocked())
		{
			const u8 level = m_dint_level[BIT(m_reg[1], 4)];
			if (level != m_dint0)
				m_dint0_cb(level);
			m_dint0 = level;
			return;
		}
		begin_frame();
	}
	if (m_dint1_low && (cycle == 38 || cycle == 550))
		m_dint1_cb(cycle == 38 ? 0 : 1);
	if (cycle < decode_end)
	{
		if (m_serial_connected)
		{
			if ((cycle & 15) == 2)
			{
				if (m_slots)
					receive((cycle >> 4) << 1);
			}
			else if ((cycle & 15) == 10)
			{
				for (const auto &input : INPUT_CLOCKS)
					if (input[0] == cycle)
						receive(input[1]);
			}
		}
		const int w0 = m_run[0] ? fetch(0) : -1;
		const int w1 = m_run[1] ? fetch(1) : -1;
		if (w0 >= 0)
			publish(0, m_ops[w0]);
		if (w1 >= 0)
			publish(1, m_ops[PROGRAM_SIZE + w1]);
		eram_clock(m_run[1] && m_pc[1] < ROWS ? m_ops[PROGRAM_SIZE + m_pc[1]].field : 0, m_run[1] && cycle < decode_end - 1, true);
		if (!m_run[0])
			m_pc[0] += m_pc[0] < ROWS;
		else if (w0 >= 0)
		{
			if (w1 >= 0 && m_ops[w0].shared && m_ops[PROGRAM_SIZE + w1].shared)
				stall(0);
			else
				step(0, m_words[0][w0], m_ops[w0]);
		}
		if (!m_run[1])
			m_pc[1] += m_pc[1] < ROWS;
		else if (w1 >= 0)
			step(1, m_words[1][w1], m_ops[PROGRAM_SIZE + w1]);
	}
	else
	{
		const u32 t = cycle - decode_end;
		if (!t && m_serial_connected)
		{
			if (m_slots)
				for (u32 k = 0; k < 48; k++)
					if (2 + 16 * k >= decode_end)
						receive(2 * k);
			for (const auto &input : INPUT_CLOCKS)
				if (input[0] >= decode_end)
					receive(input[1]);
		}
		eram_clock(0, false, t != 1);
		for (unsigned n = 0; n < 2; n++)
		{
			if (m_run[n])
				tail(n, t);
			else
				m_pc[n] += m_pc[n] < ROWS;
		}
	}
	if (++m_cycle == m_frame)
		end_frame();
	else if (m_cycle == m_rotation_clock)
		rotate();
}

void roland_esp_device::rotate()
{
	if (!BIT(m_reg[1], 6))
	{
		m_pos[0]--;
		m_pos[1]--;
		m_shared_pos--;
		m_eram_pos = (m_eram_pos - 1) & 0x7ffff;
	}
}

void roland_esp_device::end_frame()
{
	m_cycle = 0;
	if (m_dint1_low && m_frame <= 550)
		m_dint1_cb(1);
	const bool sign = m_irq1_sign[BIT(m_reg[1], 5)];
	m_irq1_request = sign != m_irq1_history;
	m_irq1_history = sign;
	m_dint1_low = m_irq1_request;
	const u8 level = m_dint_level[BIT(m_reg[1], 4)];
	if (level != m_dint0)
		m_dint0_cb(level);
	m_dint0 = level;
	const bool rotated = m_rotation_clock && m_rotation_clock < m_frame && !BIT(m_reg[1], 6);
	const u32 sent = BIT(m_reg[1], 7) ? CONVERTER_OUT - 0x80 : SERIAL_WORDS;
	for (u32 word = 0; word < SERIAL_WORDS; word++)
		m_serial_out[word] = word < sent ? m_shared[u8(0x80 + word + rotated + m_shared_pos)] : 0;
	if (m_serial_connected)
		m_shared[u8(0x5f + rotated + m_shared_pos)] = m_serial_in[0x5f];
	m_pc[0] = m_pc[1] = 0;
	if (!m_rotation_clock || m_rotation_clock >= m_frame)
		rotate();
}

void roland_esp_device::execute_run()
{
	if (!m_stepping)
	{
		m_icount = 0;
		return;
	}
	while (m_icount > 0)
	{
		m_state_pc = m_pc[0];
		debugger_instruction_hook(m_state_pc);
		clock();
		m_icount--;
	}
}

void roland_esp_device::run_frame()
{
	m_stepping = true;
	m_icount = clocked() ? m_frame - m_cycle : 1;
	execute_run();
	m_stepping = false;
}

void roland_esp_device::eram_configure()
{
	m_eram_format = (m_reg[3] >> 5) & 3;
	m_eram_spacing = m_eram_format ? 5 : 4;
}

void roland_esp_device::eram_write_byte(u32 address, bool high, s32 value)
{
	if (!m_eram_fitted)
		return;
	u16 &cell = m_eram[address & m_eram_mask];
	const u16 keep = high ? 0x00ff : 0xff00;
	cell = (cell & keep) | (pack(value) & ~keep);
}

void roland_esp_device::eram_raw_write(u32 address, u32 bits, s32 value)
{
	if (!m_eram_fitted)
		return;
	s32 &cell = m_eram_raw[address & m_eram_mask];
	cell = narrow((cell & ~bits) | (value & bits));
}

void roland_esp_device::eram_clock(u32 field, bool accept, bool transfer)
{
	const u64 c = m_eram_cycle++;
	if (!field && !m_eram_active[0] && !m_eram_active[1] && !m_eram_deferred)
		return;
	accept = accept && c >= m_eram_next_command;
	s64 stage = s64(c - m_eram_start[0]);
	if (accept && !m_eram_active[0] && (field & 0x18))
	{
		m_eram_active[0] = true;
		m_eram_short[0] = false;
		m_eram_mode[0] = field;
		m_eram_start[0] = c;
		m_eram_next_command = c + m_eram_spacing;
		m_eram_offset = m_eram_var_next = 0;
		stage = 0;
	}
	else if (m_eram_active[0] && stage >= 1 && stage <= 4)
	{
		m_eram_offset += field << (5 * (stage - 1));
		m_eram_var_next |= (u32(m_eram_var) >> 12) & (0x1f << (5 * (stage - 1))) & 0x3ffff;
	}
	if (m_eram_active[0] && stage == 4 && accept && (field & 0x18))
		m_eram_deferred = field;
	const bool write = (m_eram_mode[1] & 0x18) == 0x10;
	if (m_eram_format < 2)
		eram_raw_clock(c, write, transfer);
	else if (m_eram_active[1] && c + 1 == m_eram_commit)
	{
		if (write)
		{
			if (transfer && !m_eram_short[1])
				eram_write_byte(m_eram_low_address, false, m_eram_write_latch_next);
			m_eram_write_code_next = (m_eram_write_code_next & 0x00ff) | (pack(m_eram_write_latch) & 0xff00);
			m_eram_read_code = pack(m_eram_write_latch);
		}
		else
			m_eram_read_code = (m_eram_read_code_next & 0xff) * 0x101;
	}
	else if (m_eram_active[1] && c == m_eram_commit)
	{
		if (write)
		{
			if (transfer)
			{
				m_eram_write_code_next = (m_eram_write_code_next & 0x00ff) | (pack(m_eram_write_latch) & 0xff00);
				eram_write_byte(m_eram_address, true, m_eram_write_latch);
				m_eram_read_code = (m_eram_read_code & 0x00ff) | (m_eram_write_code_next & 0xff00);
			}
		}
		else if (transfer)
			m_eram_read_code = (eram_code(m_eram_address) & 0xff00) | (m_eram_read_code_next & 0x00ff);
		m_eram_active[1] = false;
	}
	if (m_eram_active[0] && stage == 5)
		eram_address_formed(c, field, accept, transfer);
}

void roland_esp_device::eram_address_formed(u64 c, u32 field, bool accept, bool transfer)
{
	const s64 gap = s64(m_eram_start[0] - m_eram_start[1]);
	m_eram_active[1] = true;
	m_eram_mode[1] = m_eram_mode[0];
	m_eram_short[1] = m_eram_short[0];
	m_eram_start[1] = m_eram_start[0];
	m_eram_commit = m_eram_start[1] + (m_eram_format ? 7 : 6);
	m_eram_active[0] = false;
	m_eram_write_latch_next = m_eram_write_latch;
	m_eram_write_code_next = pack(m_eram_write_latch);
	const u32 previous = m_eram_address;
	u32 address = m_eram_pos + (m_eram_offset & 0x3ffff);
	if ((m_eram_mode[1] & 0x18) == 0x18)
	{
		u32 absolute = 0;
		for (unsigned bit = 0; bit < 20; bit += 5)
			if (BIT(m_eram_offset, bit))
				absolute |= 0x1f << bit;
		address = (m_eram_pos & ~absolute) + m_eram_var_next + BIT(m_eram_offset, 1);
		m_eram_high = m_eram_offset & 0x100;
	}
	if (m_eram_high)
		address += 0x40000;
	m_eram_address = address & 0x7ffff;
	m_eram_low_address = transfer ? m_eram_address : (previous & ~0x1ff) | (m_eram_address & 0x1ff);
	if (m_eram_format < 2)
		eram_raw_start(transfer);
	else if ((m_eram_mode[1] & 0x18) == 0x10)
		m_eram_read_code = (m_eram_read_code & 0xff00) | (m_eram_write_code_next & 0x00ff);
	else
	{
		m_eram_read_code_next = eram_code(m_eram_low_address);
		if (m_eram_short[1])
			m_eram_read_code_next = (m_eram_read_code_next >> 8) * 0x101;
		if (gap > 12 || m_eram_short[1])
			m_eram_read_code = (m_eram_read_code & 0xff00) | (m_eram_read_code_next & 0x00ff);
	}
	if (m_eram_deferred || (accept && (field & 0x18)))
	{
		const bool deferred = m_eram_deferred != 0;
		m_eram_active[0] = true;
		m_eram_short[0] = true;
		m_eram_mode[0] = deferred ? m_eram_deferred : field;
		m_eram_start[0] = c - (deferred ? 1 : 0);
		m_eram_next_command = m_eram_start[0] + m_eram_spacing;
		m_eram_offset = deferred ? field : 0;
		m_eram_var_next = deferred ? (u32(m_eram_var) >> 12) & 0x1f : 0;
		m_eram_deferred = 0;
	}
}

void roland_esp_device::eram_raw_clock(u64 c, bool write, bool transfer)
{
	if (!m_eram_active[1])
		return;
	if (!m_eram_format)
	{
		if (c == m_eram_commit)
		{
			if (write)
				m_eram_read_raw = narrow(m_eram_write_latch);
			m_eram_active[1] = false;
		}
	}
	else if (c + 1 == m_eram_commit)
	{
		if (write)
		{
			if (transfer && !m_eram_short[1])
				eram_raw_write(m_eram_low_address, 0x000fff, m_eram_write_latch_next);
			m_eram_read_raw = narrow(m_eram_write_latch);
		}
		else
			m_eram_read_raw = narrow((m_eram_raw_next & 0xfff) * 0x1001);
	}
	else if (c == m_eram_commit)
	{
		if (write)
		{
			if (transfer)
			{
				eram_raw_write(m_eram_address, 0xfff000, m_eram_write_latch);
				m_eram_read_raw = narrow((m_eram_read_raw & 0x000fff) | (m_eram_write_latch & 0xfff000));
			}
		}
		else if (transfer)
			m_eram_read_raw = narrow((eram_raw(m_eram_address) & 0xfff000) | (m_eram_raw_next & 0x000fff));
		m_eram_active[1] = false;
	}
}

void roland_esp_device::eram_raw_start(bool transfer)
{
	const bool write = (m_eram_mode[1] & 0x18) == 0x10;
	if (!m_eram_format)
	{
		if (transfer)
		{
			if (write)
			{
				eram_raw_write(m_eram_address, 0xffffff, m_eram_write_latch_next);
				m_eram_read_raw = narrow(m_eram_write_latch_next);
			}
			else
				m_eram_read_raw = eram_raw(m_eram_address);
		}
		if (!write)
			m_eram_active[1] = false;
	}
	else
	{
		m_eram_raw_next = write ? m_eram_write_latch_next : eram_raw(m_eram_low_address);
		m_eram_read_raw = narrow((m_eram_read_raw & 0xfff000) | (m_eram_raw_next & 0x000fff));
	}
}
