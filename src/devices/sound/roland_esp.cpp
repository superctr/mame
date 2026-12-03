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
 * - shared: 256 words of circular memory, eight coefficient registers, a mailbox, and up to
 *   512K words of external delay memory driven by core 1
 * - chain (TR) port: words 80-de out to the next chip's 00-5e
 * - converter port: AD0-AD3 in, two slots each (ADk at 60+2k and 68+2k); DA0-DA7 out, odd lines
 *   two slots each (DA(2k+1) from e(4k) and e(4k+2)), silent while 2001 bit 7 is set
 * - host port, eight bits wide: 0000-0fff core 0's program, 1000-1fff core 1's, 2000-2007 the
 *   configuration registers; the fourth byte of a word commits it
 * - ESP4 (TC223C080): a commit against running cores is served at the frame's end, one a frame,
 *   and byte 3 bit 7 of the port reads set until it is
 * - DINT0 a level and DINT1 a pulse, set by either core
 * - the debugger's program space: core 0 at 000, core 1 at 400
 *
 * TODO:
 * - the half-rate frame's tail and serial slots, the pause bit
 * - whether the ESP2 serves its host port as the ESP4 is taken to
 * - the external-memory schedules of 2003 bits 6:5 = 11 and 2005 bit 4
 * - the read register's sub-word states during a transfer
 * - the registers' and memories' power-on state
 * - whether 2001 bit 7 silences the converters' inputs too, and from which clock
 * - what the even DA lines send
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
	set_host_deferred(true);
}

roland_esp_device::roland_esp_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock)
	: cpu_device(mconfig, type, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_BIG, 32, 11, -2, address_map_constructor(FUNC(roland_esp_device::program_map), this))
	, m_dint0_cb(*this)
	, m_dint1_cb(*this)
	, m_dint_log(nullptr)
	, m_eram_log(nullptr)
	, m_s(nullptr)
	, m_frame(ROWS)
	, m_rotation_clock(0)
	, m_eram_mask(0x1ffff)
	, m_eram_fitted(true)
	, m_external_sync(false)
	, m_serial_connected(true)
	, m_host_deferred(false)
	, m_pending_head(0)
	, m_pending_count(0)
{
}

roland_esp_device::~roland_esp_device()
{
}

roland_esp_device::recompiler::~recompiler() = default;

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

void *roland_esp_device::alloc_near(size_t bytes, size_t align)
{
	if (m_recompiler)
		return m_recompiler->alloc_near(bytes, align);
	m_heap.emplace_back(std::make_unique<u8[]>(bytes + align));
	return reinterpret_cast<void *>((uintptr_t(m_heap.back().get()) + align - 1) & ~uintptr_t(align - 1));
}

void roland_esp_device::device_start()
{
	m_recompiler = recompiler::create(*this);
	m_s = new (alloc_near(sizeof(state), alignof(state))) state();
	m_eram = make_unique_clear<u16[]>(ERAM_SIZE);
	m_eram_raw = make_unique_clear<s32[]>(ERAM_SIZE);
	const decoded nop = decode(0);
	for (unsigned n = 0; n < 2; n++)
	{
		std::fill_n(m_s->ops[n], PROGRAM_SIZE, nop);
		m_s->host_tail[n] = NO_TAIL;
	}

	set_icountptr(m_icount);
	state_add(STATE_GENPC, "GENPC", m_state_pc).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_state_pc).noshow();
	state_add(0, "PC0", m_s->pc[0]);
	state_add(1, "PC1", m_s->pc[1]);
	state_add(2, "A0", m_s->acc[0][0]);
	state_add(3, "B0", m_s->acc[0][1]);
	state_add(4, "A1", m_s->acc[1][0]);
	state_add(5, "B1", m_s->acc[1][1]);
	state_add(6, "CLOCK", m_s->cycle);
	state_add(7, "POS0", m_s->pos[0]);
	state_add(8, "POS1", m_s->pos[1]);
	state_add(9, "ERAMP", m_s->eram.pos);
	state_add(10, "MAILBOX", m_s->mailbox);

	save_pointer(NAME(m_eram), ERAM_SIZE);
	save_pointer(NAME(m_eram_raw), ERAM_SIZE);
	save_item(NAME(m_s->words));
	save_item(NAME(m_s->cells));
	save_item(NAME(m_s->shared));
	save_item(NAME(m_s->k));
	save_item(NAME(m_s->acc));
	save_item(NAME(m_s->history));
	save_item(NAME(m_s->last_x));
	save_item(NAME(m_s->serial_in));
	save_item(NAME(m_s->serial_out));
	save_item(NAME(m_s->mailbox));
	save_item(NAME(m_s->ctl.cycle));
	save_item(NAME(m_s->ctl.next_command));
	save_item(NAME(m_s->ctl.start));
	save_item(NAME(m_s->ctl.commit));
	save_item(NAME(m_s->ctl.offset));
	save_item(NAME(m_s->ctl.high));
	save_item(NAME(m_s->ctl.active));
	save_item(NAME(m_s->ctl.is_short));
	save_item(NAME(m_s->ctl.mode));
	save_item(NAME(m_s->ctl.deferred));
	save_item(NAME(m_s->ctl.format));
	save_item(NAME(m_s->ctl.spacing));
	save_item(NAME(m_s->eram.pos));
	save_item(NAME(m_s->eram.var));
	save_item(NAME(m_s->eram.write_latch));
	save_item(NAME(m_s->eram.read_raw));
	save_item(NAME(m_s->eram.var_next));
	save_item(NAME(m_s->eram.address));
	save_item(NAME(m_s->eram.low_address));
	save_item(NAME(m_s->eram.write_latch_next));
	save_item(NAME(m_s->eram.raw_next));
	save_item(NAME(m_s->eram.read_code));
	save_item(NAME(m_s->eram.write_code_next));
	save_item(NAME(m_s->eram.read_code_next));
	save_item(NAME(m_s->pc));
	save_item(NAME(m_s->jump_at));
	save_item(NAME(m_s->jump_to));
	save_item(NAME(m_s->gate_positive));
	save_item(NAME(m_s->gate_negative));
	save_item(NAME(m_s->host_tail));
	save_item(NAME(m_s->cycle));
	save_item(NAME(m_s->head));
	save_item(NAME(m_s->pos));
	save_item(NAME(m_s->shared_pos));
	save_item(NAME(m_s->last_transform));
	save_item(NAME(m_s->last_k));
	save_item(NAME(m_s->sign_ready));
	save_item(NAME(m_s->sign_value));
	save_item(NAME(m_s->compare_pending));
	save_item(NAME(m_s->negative));
	save_item(NAME(m_s->clear));
	save_item(NAME(m_s->dint_level));
	save_item(NAME(m_s->irq1_sign));
	save_item(NAME(m_s->reg));
	save_item(NAME(m_s->staging));
	save_item(NAME(m_s->dint0));
	save_item(NAME(m_s->irq1_history));
	save_item(NAME(m_s->irq1_request));
	save_item(NAME(m_s->dint1_low));
	save_item(NAME(m_s->run));
	save_item(NAME(m_s->conditional));
	save_item(NAME(m_s->slots));
	save_item(NAME(m_pending_index));
	save_item(NAME(m_pending_mode));
	save_item(NAME(m_pending_bytes));
	save_item(NAME(m_pending_head));
	save_item(NAME(m_pending_count));
}

void roland_esp_device::device_reset()
{
	state &s = *m_s;
	for (unsigned n = 0; n < 2; n++)
	{
		s.acc[n][0] = s.acc[n][1] = 0;
		for (auto &history : s.history[n])
			std::fill_n(history, 3, 0);
		s.head[n] = 0;
		s.pc[n] = 0;
		s.jump_at[n] = NO_JUMP;
		s.jump_to[n] = 0;
		s.last_x[n] = 0;
		s.last_transform[n] = 0;
		s.last_k[n] = 0;
		s.gate_positive[n] = s.gate_negative[n] = 0;
		s.sign_ready[n] = s.sign_value[n] = 0;
		s.compare_pending[n] = s.negative[n] = s.clear[n] = 0;
		s.dint_level[n] = 0;
		s.irq1_sign[n] = 0;
		s.run[n] = 0;
	}
	std::fill_n(s.reg, 8, 0);
	std::fill_n(s.staging, 4, 0);
	m_pending_head = m_pending_count = 0;
	s.mailbox = 0;
	s.dint0 = 0;
	s.irq1_history = s.irq1_request = s.dint1_low = 0;
	s.cycle = 0;
	s.conditional = s.slots = 0;
	eram_control &e = s.ctl;
	e.next_command = e.cycle;
	e.start[0] = e.start[1] = e.commit = e.cycle;
	e.offset = e.high = 0;
	e.active[0] = e.active[1] = 0;
	e.is_short[0] = e.is_short[1] = 0;
	e.mode[0] = e.mode[1] = 0;
	e.deferred = 0;
	const u32 pos = s.eram.pos;
	s.eram = eram_state();
	s.eram.pos = pos;
	m_state_pc = 0;
	m_icount = 0;
	m_stepping = false;
	eram_configure();
	if (m_recompiler)
		m_recompiler->reset();
}

void roland_esp_device::device_post_load()
{
	for (u32 index = 0; index < 2 * PROGRAM_SIZE; index++)
		m_s->ops[BIT(index, 10)][index & 0x3ff] = decode(word_r(index));
	if (m_recompiler)
		m_recompiler->reset();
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
	u32 &word = m_s->words[n][index & 0x3ff];
	if (word == data)
		return;
	const u32 old = word;
	word = data;
	m_s->ops[n][index & 0x3ff] = decode(data);
	if (m_recompiler)
		m_recompiler->word_changed(index & 0x7ff, old, data);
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

// a circular memory's words in the place a position puts them: word w at [w] from the position up, at [w + 256] below it
void roland_esp_device::move(s32 *memory, u8 &position, u8 to)
{
	if (to == position)
		return;
	if (position && to == position - 1)
		memory[to] = memory[to + MEMORY_SIZE];
	else
	{
		s32 words[MEMORY_SIZE];
		for (u32 w = 0; w < MEMORY_SIZE; w++)
			words[w] = memory[w >= position ? w : w + MEMORY_SIZE];
		for (u32 w = 0; w < MEMORY_SIZE; w++)
			memory[w >= to ? w : w + MEMORY_SIZE] = words[w];
	}
	position = to;
}

u32 roland_esp_device::host_value() const
{
	const u32 mode = m_s->reg[3] & 3;
	if ((m_s->reg[4] & 0x30) && mode)
	{
		const u32 value = stored(BIT(m_s->reg[4], 5), 0);
		return mode == 1 ? value & ~u32(0x3ff) : value;
	}
	return m_s->mailbox;
}

u8 roland_esp_device::host_r(offs_t offset)
{
	const u8 data = host_value() >> (8 * (offset & 3));
	return m_pending_count && (offset & 3) == 3 ? data | 0x80 : data;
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
	m_s->staging[offset & 3] = data;
	if ((offset & 3) == 3)
		commit(offset >> 2);
}

void roland_esp_device::register_w(u32 index, u8 data)
{
	state &s = *m_s;
	const u8 old = s.reg[index];
	s.reg[index] = data;
	if (m_recompiler)
		m_recompiler->registers_changed();
	switch (index)
	{
	case 1:
		if (BIT(data, 6) && !BIT(old, 6))
		{
			move(s.cells[0], s.pos[0], hold_position(s.pos[0], 0xff));
			move(s.cells[1], s.pos[1], hold_position(s.pos[1], 0xff));
			move(s.shared, s.shared_pos, hold_position(s.shared_pos, 0xff));
			s.eram.pos = hold_position(s.eram.pos, 0x7ffff);
		}
		break;
	case 3:
		eram_configure();
		break;
	case 5:
		for (unsigned n = 0; n < 2; n++)
		{
			s.clear[n] = BIT(data, 5 + n);
			if (s.clear[n])
				std::fill_n(s.cells[n], 2 * MEMORY_SIZE, 0);
		}
		eram_configure();
		break;
	}
	if (!decoding())
		serve(m_pending_count);
}

void roland_esp_device::commit(u32 index)
{
	const state &s = *m_s;
	if (!m_host_deferred || (!m_pending_count && !decoding()))
	{
		apply(index, s.reg[3], s.staging);
		return;
	}
	if (m_pending_count == PENDING)
		serve(1);
	const u32 slot = (m_pending_head + m_pending_count++) % PENDING;
	m_pending_index[slot] = index;
	m_pending_mode[slot] = s.reg[3];
	std::copy_n(s.staging, 4, m_pending_bytes[slot]);
}

void roland_esp_device::serve(u32 count)
{
	for (count = std::min(count, m_pending_count); count; count--)
	{
		const u32 slot = m_pending_head;
		m_pending_head = (m_pending_head + 1) % PENDING;
		m_pending_count--;
		apply(m_pending_index[slot], m_pending_mode[slot], m_pending_bytes[slot]);
	}
}

void roland_esp_device::apply(u32 index, u8 mode, const u8 *b)
{
	state &s = *m_s;
	const u32 core = index & 0x400;
	const u32 row = index & 0x3ff;
	const bool both = BIT(mode, 3);
	s.host_tail[core >> 10] = row;
	if (both)
		s.host_tail[!(core >> 10)] = row;
	const auto at = [core, row] (u32 k) { return core | (row < ROWS ? std::min(row + k, ROWS - 1) : (row + k) & 0x3ff); };
	const auto put = [this, both] (u32 address, u32 data)
	{
		word_w(address, data);
		if (both)
			word_w(address ^ 0x400, data);
	};
	const auto same = [this, both, core] (u32 address, u32 data, unsigned n, u8 fields)
	{
		if (m_recompiler && (both || n == core >> 10) && m_s->words[n][address & 0x3ff] == data)
			m_recompiler->patched((n << 10) | (address & 0x3ff), fields);
	};
	switch (mode & 3)
	{
	case 0:
		put(at(0), b[0] | (b[1] << 8) | (b[2] << 16) | (u32(b[3]) << 24));
		break;
	case 1:
		{
			const u32 first = (word_r(at(0)) & ~0x3ff) | b[0] | ((b[1] & 3) << 8);
			const u32 second = ((at(1) == at(0) ? first : word_r(at(1))) & ~0x3ff) | (b[1] >> 2) | ((b[2] & 15) << 6);
			for (unsigned n = 0; n < 2; n++)
			{
				same(at(0), first, n, FIELD_C);
				if (at(1) != at(0))
					same(at(1), second, n, FIELD_C);
			}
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
			for (unsigned k = 1; k < 5; k++)
				if (k == 4 || at(k + 1) != at(k))
					same(at(k), words[k], 1, FIELD_ERAM);
			for (unsigned k = 0; k < 5; k++)
				if (k == 4 || at(k + 1) != at(k))
					put(at(k), words[k]);
		}
		break;
	case 3:
		s.mailbox = word_r(index & 0x7ff);
		break;
	}
}

s32 roland_esp_device::coefficient(u32 index, u32 transform) const
{
	s32 value = index == 6 ? s32((u32(m_s->eram.var) << 11) & 0x7fffff) : m_s->k[index == 7 ? 5 : index];
	if (transform == 0x08)
		value = ~value;
	else if (transform == 0x10)
		value = value >= 0 ? (~value & 0x7fffff) : ~(value & 0x7fffff);
	return value;
}

inline void roland_esp_device::pipeline(unsigned n)
{
	state &s = *m_s;
	const unsigned head = s.head[n];
	s.history[n][0][head] = s.acc[n][0];
	s.history[n][1][head] = s.acc[n][1];
	s.head[n] = head == 2 ? 0 : head + 1;
}

inline void roland_esp_device::condition(unsigned n, bool compare)
{
	state &s = *m_s;
	if (!(compare || s.compare_pending[n] || s.gate_positive[n] || s.gate_negative[n] || s.sign_ready[n]))
		return;
	s.gate_positive[n] >>= 1;
	s.gate_negative[n] >>= 1;
	if (BIT(s.sign_ready[n], 0))
		s.negative[n] = BIT(s.sign_value[n], 0);
	s.sign_ready[n] >>= 1;
	s.sign_value[n] >>= 1;
	if (s.compare_pending[n])
	{
		s.sign_ready[n] |= 4;
		if (s.acc[n][0] < 0)
			s.sign_value[n] |= 4;
		s.gate_positive[n] |= 0x018;
		s.gate_negative[n] |= 0x1e0;
	}
	s.compare_pending[n] = compare;
}

inline void roland_esp_device::idle(unsigned n)
{
	condition(n, false);
	m_s->last_k[n] = 0;
	m_s->last_transform[n] = 0;
	pipeline(n);
}

inline int roland_esp_device::fetch(unsigned n) const
{
	const u32 pc = m_s->pc[n];
	if (pc >= ROWS)
		return -1;
	return pc == u32(m_s->jump_at[n]) ? m_s->jump_to[n] : pc;
}

inline void roland_esp_device::publish(unsigned n, const decoded &d)
{
	if (BIT(d.k_writers, n))
		m_s->k[d.k_index] = stored(n, d.k_from_b);
}

void roland_esp_device::stall(unsigned n)
{
	state &s = *m_s;
	if (s.jump_at[n] != NO_JUMP && s.jump_at[n] > s.pc[n] + 1)
		s.jump_at[n]--;
	idle(n);
}

void roland_esp_device::step(unsigned n, u32 word, const decoded &d)
{
	state &s = *m_s;
	if (s.pc[n] == u32(s.jump_at[n]))
	{
		s.pc[n] = s.jump_to[n];
		s.jump_at[n] = NO_JUMP;
		s.jump_to[n] = 0;
	}
	s.pc[n]++;
	if (d.op == NOP)
	{
		idle(n);
		return;
	}
	static constexpr s32 CONSTANTS[] = { 0, 0x10, 0x400, 0x10000, 0x400000 };
	const u32 at = s.pos[n] + d.m;
	s32 x = (d.m >= 1 && d.m <= 4) ? CONSTANTS[d.m] : s.cells[n][at];
	s32 y = d.c;
	switch (d.op)
	{
	case STORE_SAT:
		x = stored(n, d.store_b);
		if (!s.clear[n])
			s.cells[n][at] = x;
		break;
	case SHARED_READ:
		x = s.shared[s.shared_pos + d.m];
		break;
	case SHARED_STORE:
		s.shared[s.shared_pos + d.m] = stored(n, d.store_b);
		break;
	case SHARED_STORE_ADD:
		x = s.shared[s.shared_pos + d.m] = stored(n, d.store_b);
		break;
	case MUL_K:
		{
			const u32 flags = u8(d.c);
			if (BIT(flags, 2))
			{
				x = stored(n, d.b);
				if ((flags & 0x1c) == 0x1c)
					x = x >= 0 ? 0x7fffff : -0x800000;
				if (!s.clear[n])
					s.cells[n][at] = x;
			}
			s.last_transform[n] = flags & 0x18;
			y = s8(coefficient(flags >> 5, s.last_transform[n]) >> 16);
		}
		break;
	case SPECIAL:
		switch (d.sub)
		{
		case SP_JUMP_ZERO: case SP_JUMP_NEGATIVE: case SP_JUMP_POSITIVE: case SP_JUMP:
			{
				const s32 v = s.history[n][d.b][s.head[n]];
				if (!s.conditional || d.sub == SP_JUMP || (d.sub == SP_JUMP_ZERO && !v) || (d.sub == SP_JUMP_NEGATIVE && v < 0) || (d.sub == SP_JUMP_POSITIVE && v >= 0))
				{
					s.jump_at[n] = s.pc[n] + 2;
					s.jump_to[n] = word & (s.conditional ? 0x3ff : 0xff);
				}
			}
			break;
		case SP_DINT:
			s.dint_level[n] = delayed(n, d.b) < 0;
			break;
		case SP_IRQ1:
			s.irq1_sign[n] = delayed(n, d.b) < 0;
			break;
		case SP_FINE:
			x = s.last_x[n] >> 7;
			if (s.last_k[n])
				y = (coefficient(u8(d.c) >> 5, s.last_transform[n]) >> 9) & 0x7f;
			break;
		case SP_VARIABLE:
			if (n)
				s.eram.var = s.history[n][d.b][s.head[n]];
			break;
		case SP_MAILBOX:
			s.mailbox = stored(n, d.b);
			break;
		case SP_WRITE_LATCH:
			if (n)
				s.eram.write_latch = stored(n, d.b);
			break;
		case SP_READ_LATCH:
			x = n ? eram_read_latch() : 0;
			if (!s.clear[n])
				s.cells[n][s.pos[n] + (d.m | 0xf0)] = x;
			break;
		}
		break;
	case STORE_RAW:
		x = narrow(delayed(n, 0));
		if (!s.clear[n])
			s.cells[n][at] = x;
		break;
	case STORE_RECT:
		x = std::max<s32>(0, stored(n, 0));
		if (!s.clear[n])
			s.cells[n][at] = x;
		break;
	case INVERT:
		x = ~x & 0x7fffff;
		break;
	case FOLD_POS:
		x = stored(n, 0);
		if (!s.clear[n])
			s.cells[n][at] = x;
		x = (x >= 0 ? ~x : x) & 0x7fffff;
		break;
	case FOLD_NEG:
		x = stored(n, 0);
		if (!s.clear[n])
			s.cells[n][at] = x;
		x = (x < 0 ? ~x : x) & 0x7fffff;
		break;
	}
	if (BIT(s.negative[n] ? s.gate_negative[n] : s.gate_positive[n], 0))
		x = 0;
	const s32 product = (x * y) >> d.shift;
	s.acc[n][d.b] = accumulator((d.replace ? 0 : s.acc[n][d.b]) + product);
	condition(n, d.op == COMPARE);
	s.last_x[n] = x;
	s.last_k[n] = d.op == MUL_K;
	if (!s.last_k[n])
		s.last_transform[n] = 0;
	pipeline(n);
}

void roland_esp_device::tail(unsigned n, u32 t)
{
	static constexpr u8 SHIFTS[] = { 7, 6, 5, 3 };
	state &s = *m_s;
	if (s.pc[n] < ROWS)
	{
		const u32 word = s.words[n][s.pc[n]++];
		if (t < 2)
		{
			s.last_x[n] = s.cells[n][s.pos[n] + (t && !BIT(s.reg[1], 6) ? 0xff : 0)];
			s.acc[n][0] = accumulator(s.acc[n][0] + ((s.last_x[n] * s8(word)) >> SHIFTS[(word >> 8) & 3]));
		}
		else if (s.host_tail[n] != NO_TAIL)
		{
			const u32 row = s.host_tail[n] + (t - 2) / 2;
			const u32 host = s.words[n][s.host_tail[n] < s32(ROWS) ? std::min(row, ROWS - 1) : row & 0x3ff];
			s.acc[n][0] = accumulator(s.acc[n][0] + ((s.last_x[n] * s8(host)) >> SHIFTS[(host >> 8) & 3]));
		}
	}
	idle(n);
}

void roland_esp_device::begin_frame()
{
	state &s = *m_s;
	const bool paused = BIT(s.reg[2], 6);
	s.run[0] = BIT(s.reg[4], 6) && !paused && !BIT(s.reg[2], 0);
	s.run[1] = BIT(s.reg[4], 7) && !paused;
	s.conditional = BIT(s.reg[3], 4);
	s.slots = !BIT(s.reg[2], 4);
}

void roland_esp_device::clock()
{
	static constexpr u16 INPUT_CLOCKS[][2] = { { 10, 0x62 }, { 26, 0x64 }, { 42, 0x66 }, { 378, 0x68 }, { 394, 0x6a }, { 410, 0x6c }, { 426, 0x6e } };
	state &s = *m_s;
	const u32 decode_end = m_frame - TAIL;
	const u32 cycle = s.cycle;
	if (!cycle)
	{
		if (!clocked())
		{
			const u8 level = s.dint_level[BIT(s.reg[1], 4)];
			if (level != s.dint0)
				dint0_w(level);
			s.dint0 = level;
			return;
		}
		begin_frame();
	}
	if (s.dint1_low && (cycle == 38 || cycle == 550))
		dint1_w(cycle == 38 ? 0 : 1);
	if (cycle < decode_end)
	{
		if (m_serial_connected)
		{
			if ((cycle & 15) == 2)
			{
				if (s.slots)
					receive((cycle >> 4) << 1);
			}
			else if ((cycle & 15) == 10)
			{
				for (const auto &input : INPUT_CLOCKS)
					if (input[0] == cycle)
						receive(input[1]);
			}
		}
		const int w0 = s.run[0] ? fetch(0) : -1;
		const int w1 = s.run[1] ? fetch(1) : -1;
		if (w0 >= 0)
			publish(0, s.ops[0][w0]);
		if (w1 >= 0)
			publish(1, s.ops[1][w1]);
		eram_clock(s.run[1] && s.pc[1] < ROWS ? s.ops[1][s.pc[1]].field : 0, s.run[1] && cycle < decode_end - 1, true);
		if (!s.run[0])
			s.pc[0] += s.pc[0] < ROWS;
		else if (w0 >= 0)
		{
			if (w1 >= 0 && s.ops[0][w0].shared && s.ops[1][w1].shared)
				stall(0);
			else
				step(0, s.words[0][w0], s.ops[0][w0]);
		}
		if (!s.run[1])
			s.pc[1] += s.pc[1] < ROWS;
		else if (w1 >= 0)
			step(1, s.words[1][w1], s.ops[1][w1]);
	}
	else
	{
		const u32 t = cycle - decode_end;
		if (!t && m_serial_connected)
		{
			if (s.slots)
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
			if (s.run[n])
				tail(n, t);
			else
				s.pc[n] += s.pc[n] < ROWS;
		}
	}
	if (++s.cycle == m_frame)
		end_frame();
	else if (s.cycle == m_rotation_clock)
		rotate();
}

void roland_esp_device::rotate()
{
	state &s = *m_s;
	if (!BIT(s.reg[1], 6))
	{
		move(s.cells[0], s.pos[0], s.pos[0] - 1);
		move(s.cells[1], s.pos[1], s.pos[1] - 1);
		move(s.shared, s.shared_pos, s.shared_pos - 1);
		s.eram.pos = (s.eram.pos - 1) & 0x7ffff;
	}
}

void roland_esp_device::end_frame()
{
	state &s = *m_s;
	s.cycle = 0;
	if (s.dint1_low && m_frame <= 550)
		dint1_w(1);
	const bool sign = s.irq1_sign[BIT(s.reg[1], 5)];
	s.irq1_request = sign != s.irq1_history;
	s.irq1_history = sign;
	s.dint1_low = s.irq1_request;
	const u8 level = s.dint_level[BIT(s.reg[1], 4)];
	if (level != s.dint0)
		dint0_w(level);
	s.dint0 = level;
	const bool rotated = m_rotation_clock && m_rotation_clock < m_frame && !BIT(s.reg[1], 6);
	const u32 sent = BIT(s.reg[1], 7) ? CONVERTER_OUT - 0x80 : SERIAL_WORDS;
	for (u32 word = 0; word < SERIAL_WORDS; word++)
		s.serial_out[word] = word < sent ? s.shared[s.shared_pos + 0x80 + word + rotated] : 0;
	if (m_serial_connected)
		s.shared[s.shared_pos + CONVERTER_IN + rotated] = s.serial_in[CONVERTER_IN];
	s.pc[0] = s.pc[1] = 0;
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
		m_state_pc = m_s->pc[0];
		debugger_instruction_hook(m_state_pc);
		clock();
		m_icount--;
	}
}

void roland_esp_device::interpret_frame()
{
	m_stepping = true;
	m_icount = clocked() ? m_frame - m_s->cycle : 1;
	execute_run();
	m_stepping = false;
}

void roland_esp_device::run_frame()
{
	if (!m_s->cycle)
		serve(1);
	if (!m_recompiler || !m_recompiler->run_frame())
		interpret_frame();
}

void roland_esp_device::eram_configure()
{
	m_s->ctl.format = (m_s->reg[3] >> 5) & 3;
	m_s->ctl.spacing = m_s->ctl.format ? 5 : 4;
}

void roland_esp_device::eram_write_byte(u32 address, bool high, s32 value)
{
	if (!m_eram_fitted)
		return;
	u16 &cell = m_eram[address & m_eram_mask];
	if (m_eram_log)
		m_eram_log->push_back(eram_write{ address & m_eram_mask, false, cell });
	const u16 keep = high ? 0x00ff : 0xff00;
	cell = (cell & keep) | (pack(value) & ~keep);
}

void roland_esp_device::eram_raw_write(u32 address, u32 bits, s32 value)
{
	if (!m_eram_fitted)
		return;
	s32 &cell = m_eram_raw[address & m_eram_mask];
	if (m_eram_log)
		m_eram_log->push_back(eram_write{ address & m_eram_mask, true, cell });
	cell = narrow((cell & ~bits) | (value & bits));
}

void roland_esp_device::eram_formed(u32 offset, u32 flags)
{
	eram_state &e = m_s->eram;
	const bool transfer = flags & ERAM_TRANSFER, write = flags & ERAM_WRITE, is_short = flags & ERAM_SHORT;
	const unsigned format = (flags >> ERAM_FORMAT_SHIFT) & 3;
	e.write_latch_next = e.write_latch;
	e.write_code_next = pack(e.write_latch);
	const u32 previous = e.address;
	u32 address = e.pos + (offset & 0x3ffff);
	if (flags & ERAM_VARIABLE)
	{
		u32 absolute = 0;
		for (unsigned bit = 0; bit < 20; bit += 5)
			if (BIT(offset, bit))
				absolute |= 0x1f << bit;
		address = (e.pos & ~absolute) + e.var_next + BIT(offset, 1);
	}
	if (flags & ERAM_HIGH)
		address += 0x40000;
	e.address = address & 0x7ffff;
	e.low_address = transfer ? e.address : (previous & ~0x1ff) | (e.address & 0x1ff);
	if (format == 0)
	{
		if (transfer)
		{
			if (write)
			{
				eram_raw_write(e.address, 0xffffff, e.write_latch_next);
				e.read_raw = narrow(e.write_latch_next);
			}
			else
				e.read_raw = eram_raw(e.address);
		}
	}
	else if (format == 1)
	{
		e.raw_next = write ? e.write_latch_next : eram_raw(e.low_address);
		e.read_raw = narrow((e.read_raw & 0xfff000) | (e.raw_next & 0x000fff));
	}
	else if (write)
		e.read_code = (e.read_code & 0xff00) | (e.write_code_next & 0x00ff);
	else
	{
		e.read_code_next = eram_code(e.low_address);
		if (is_short)
			e.read_code_next = (e.read_code_next >> 8) * 0x101;
		if ((flags & ERAM_GAP) || is_short)
			e.read_code = (e.read_code & 0xff00) | (e.read_code_next & 0x00ff);
	}
	if (flags & ERAM_START)
		e.var_next = (flags & ERAM_DEFERRED) ? (u32(e.var) >> 12) & 0x1f : 0;
}

void roland_esp_device::eram_data(u32 op, u32 a, u32 b)
{
	eram_state &e = m_s->eram;
	const bool write = b & ERAM_WRITE, transfer = b & ERAM_TRANSFER;
	switch (op)
	{
	case ERAM_VAR_CLEAR:
		e.var_next = 0;
		break;
	case ERAM_VAR_ADD:
		e.var_next |= (u32(e.var) >> 12) & (0x1f << (5 * a)) & 0x3ffff;
		break;
	case ERAM_FORMED:
		eram_formed(a, b);
		break;
	case ERAM_LOW:
		if (write)
		{
			if (transfer)
				eram_write_byte(e.low_address, false, e.write_latch_next);
			e.write_code_next = (e.write_code_next & 0x00ff) | (pack(e.write_latch) & 0xff00);
			e.read_code = pack(e.write_latch);
		}
		else
			e.read_code = (e.read_code_next & 0xff) * 0x101;
		break;
	case ERAM_HIGH_BYTE:
		if (write)
		{
			if (transfer)
			{
				e.write_code_next = (e.write_code_next & 0x00ff) | (pack(e.write_latch) & 0xff00);
				eram_write_byte(e.address, true, e.write_latch);
				e.read_code = (e.read_code & 0x00ff) | (e.write_code_next & 0xff00);
			}
		}
		else if (transfer)
			e.read_code = (eram_code(e.address) & 0xff00) | (e.read_code_next & 0x00ff);
		break;
	case ERAM_RAW_DONE:
		if (write)
			e.read_raw = narrow(e.write_latch);
		break;
	case ERAM_RAW_LOW:
		if (write)
		{
			if (transfer)
				eram_raw_write(e.low_address, 0x000fff, e.write_latch_next);
			e.read_raw = narrow(e.write_latch);
		}
		else
			e.read_raw = narrow((e.raw_next & 0xfff) * 0x1001);
		break;
	case ERAM_RAW_HIGH:
		if (write)
		{
			if (transfer)
			{
				eram_raw_write(e.address, 0xfff000, e.write_latch);
				e.read_raw = narrow((e.read_raw & 0x000fff) | (e.write_latch & 0xfff000));
			}
		}
		else if (transfer)
			e.read_raw = narrow((eram_raw(e.address) & 0xfff000) | (e.raw_next & 0x000fff));
		break;
	}
}

void roland_esp_device::eram_formed_sequence(eram_control &e, u64 c, u32 field, bool accept, bool transfer, eram_sink sink, void *param)
{
	const s64 gap = s64(e.start[0] - e.start[1]);
	e.active[1] = 1;
	e.mode[1] = e.mode[0];
	e.is_short[1] = e.is_short[0];
	e.start[1] = e.start[0];
	e.commit = e.start[1] + (e.format ? 7 : 6);
	e.active[0] = 0;
	const bool variable = (e.mode[1] & 0x18) == 0x18, write = (e.mode[1] & 0x18) == 0x10;
	if (variable)
		e.high = e.offset & 0x100;
	if (!e.format && !write)
		e.active[1] = 0;
	if (!e.deferred && accept)
		sink(param, ERAM_TESTED, 0, 0);
	const bool start = e.deferred || (accept && (field & 0x18));
	const u32 flags = (transfer ? ERAM_TRANSFER : 0) | (variable ? ERAM_VARIABLE : 0) | (write ? ERAM_WRITE : 0)
			| (e.is_short[1] ? ERAM_SHORT : 0) | (gap > 12 ? ERAM_GAP : 0) | (e.high ? ERAM_HIGH : 0)
			| (start ? ERAM_START : 0) | (e.deferred ? ERAM_DEFERRED : 0) | (u32(e.format) << ERAM_FORMAT_SHIFT);
	sink(param, ERAM_FORMED, e.offset, flags);
	if (start)
	{
		const bool deferred = e.deferred != 0;
		e.active[0] = 1;
		e.is_short[0] = 1;
		e.mode[0] = deferred ? e.deferred : (field & 0x18);
		e.start[0] = c - (deferred ? 1 : 0);
		e.next_command = e.start[0] + e.spacing;
		e.offset = deferred ? field : 0;
		e.deferred = 0;
	}
}

void roland_esp_device::eram_sequence(eram_control &e, u32 field, bool accept, bool transfer, eram_sink sink, void *param)
{
	const u64 c = e.cycle++;
	accept = accept && c >= e.next_command;
	if (accept && !e.active[0])
		sink(param, ERAM_TESTED, 0, 0);
	if (!field && !e.active[0] && !e.active[1] && !e.deferred)
		return;
	s64 stage = s64(c - e.start[0]);
	if (accept && !e.active[0] && (field & 0x18))
	{
		e.active[0] = 1;
		e.is_short[0] = 0;
		e.mode[0] = field & 0x18;
		e.start[0] = c;
		e.next_command = c + e.spacing;
		e.offset = 0;
		sink(param, ERAM_VAR_CLEAR, 0, 0);
		stage = 0;
	}
	else if (e.active[0] && stage >= 1 && stage <= 4)
	{
		e.offset += field << (5 * (stage - 1));
		sink(param, ERAM_VAR_ADD, u32(stage - 1), 0);
	}
	if (e.active[0] && stage == 4 && accept)
	{
		sink(param, ERAM_TESTED, 0, 0);
		if (field & 0x18)
			e.deferred = field & 0x18;
	}
	const u32 write = (e.mode[1] & 0x18) == 0x10 ? ERAM_WRITE : 0;
	if (e.format < 2)
	{
		if (e.active[1])
		{
			if (!e.format)
			{
				if (c == e.commit)
				{
					sink(param, ERAM_RAW_DONE, 0, write);
					e.active[1] = 0;
				}
			}
			else if (c + 1 == e.commit)
				sink(param, ERAM_RAW_LOW, 0, write | (transfer && !e.is_short[1] ? ERAM_TRANSFER : 0));
			else if (c == e.commit)
			{
				sink(param, ERAM_RAW_HIGH, 0, write | (transfer ? ERAM_TRANSFER : 0));
				e.active[1] = 0;
			}
		}
	}
	else if (e.active[1] && c + 1 == e.commit)
		sink(param, ERAM_LOW, 0, write | (transfer && !e.is_short[1] ? ERAM_TRANSFER : 0));
	else if (e.active[1] && c == e.commit)
	{
		sink(param, ERAM_HIGH_BYTE, 0, write | (transfer ? ERAM_TRANSFER : 0));
		e.active[1] = 0;
	}
	if (e.active[0] && stage == 5)
		eram_formed_sequence(e, c, field, accept, transfer, sink, param);
}
