// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
/*
 * Roland CSP (Toshiba TC6088AF), microcoded effects processor
 *
 * - up to 1024 instructions a sample, the board's pass length; PRAM 24 bits and CRAM 16 bits a word
 * - two 30-bit accumulators, a 512-word internal delay ring, up to 256K words of external delay RAM
 * - audio on the SC parallel bus (32 words in) and the TR serial bus (32 channels each way)
 * - two delay slots after a taken jump
 * - an 11-bit output fader, ramped by the mute byte (0x80b)
 * - the debugger's program word: PRAM in bits 23:0, CRAM in bits 47:32
 *
 * TODO:
 * - bit 18, configuration bit 8 and the rest of the configuration word
 * - SC channel order, physical external-memory transfers, the 12-bit DRAM mode's halves
 * - the program while the host rewrites it in a load
 */

#include "emu.h"
#include "roland_csp.h"
#include "roland_cspd.h"

DEFINE_DEVICE_TYPE(ROLAND_CSP, roland_csp_device, "roland_csp", "Roland CSP")

roland_csp_device::roland_csp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: cpu_device(mconfig, ROLAND_CSP, tag, owner, clock)
	, m_program_config("program", ENDIANNESS_BIG, 64, 10, -3, address_map_constructor(FUNC(roland_csp_device::program_map), this))
	, m_coefficient_config("coefficients", ENDIANNESS_BIG, 16, 10, -1, address_map_constructor(FUNC(roland_csp_device::coefficient_map), this))
	, m_eram_mask(0x1ffff)
	, m_eram_word_mask(-1)
	, m_little_endian_host(false)
	, m_readback_window(0)
{
}

void roland_csp_device::program_map(address_map &map)
{
	map(0, 0x3ff).rw(FUNC(roland_csp_device::program_r), FUNC(roland_csp_device::program_w));
}

void roland_csp_device::coefficient_map(address_map &map)
{
	map(0, 0x3ff).rw(FUNC(roland_csp_device::coefficient_r), FUNC(roland_csp_device::coefficient_w));
}

device_memory_interface::space_config_vector roland_csp_device::memory_space_config() const
{
	return { { AS_PROGRAM, &m_program_config }, { AS_DATA, &m_coefficient_config } };
}

std::unique_ptr<util::disasm_interface> roland_csp_device::create_disassembler()
{
	return std::make_unique<roland_csp_disassembler>();
}

void roland_csp_device::device_start()
{
	m_eram = make_unique_clear<s32[]>(ERAM_SIZE);
	std::fill_n(m_program, PROGRAM_SIZE, 0);
	std::fill_n(m_coefficients, PROGRAM_SIZE, 0);
	std::fill_n(m_iram, IRAM_SIZE, 0);
	update_roles();
	set_icountptr(m_icount);
	state_add(STATE_GENPC, "GENPC", m_pc).noshow();
	state_add(STATE_GENPCBASE, "CURPC", m_pc).noshow();
	state_add(0, "PC", m_pc);
	state_add(1, "ACCA", m_acc[0]);
	state_add(2, "ACCB", m_acc[1]);
	state_add(3, "IRAMP", m_iram_pos);
	state_add(4, "ERAMP", m_eram_pos);
	state_add(5, "MUL0", m_multiplier[0]);
	state_add(6, "MUL1", m_multiplier[1]);
	state_add(7, "TAP", m_tap);
	state_add(8, "SLOT", m_slot);
	state_add(9, "FADER", m_fader);
	save_pointer(NAME(m_eram), ERAM_SIZE);
	save_item(NAME(m_program));
	save_item(NAME(m_coefficients));
	save_item(NAME(m_iram));
	save_item(NAME(m_acc));
	save_item(NAME(m_history));
	save_item(NAME(m_multiplier));
	save_item(NAME(m_tap));
	save_item(NAME(m_tap_latch));
	save_item(NAME(m_serial_in));
	save_item(NAME(m_serial_out));
	save_item(NAME(m_parallel_in));
	save_item(NAME(m_parallel_pos));
	save_item(NAME(m_iram_pos));
	save_item(NAME(m_eram_pos));
	save_item(NAME(m_eram_read));
	save_item(NAME(m_eram_write));
	save_item(NAME(m_eram_data));
	save_item(NAME(m_gate_open));
	save_item(NAME(m_gate_negative));
	save_item(NAME(m_configuration));
	save_item(NAME(m_configuration_staged));
	save_item(NAME(m_enable));
	save_item(NAME(m_fader));
	save_item(NAME(m_load_written));
	save_item(NAME(m_readback));
	save_item(NAME(m_readback_visible));
	save_item(NAME(m_readback_pending));
	save_item(NAME(m_host_read));
	save_item(NAME(m_fetch));
	save_item(NAME(m_pc));
	save_item(NAME(m_slot));
	save_item(NAME(m_halted));
}

void roland_csp_device::device_reset()
{
	std::fill_n(m_serial_in, 32, 0);
	std::fill_n(m_serial_out, 32, 0);
	std::fill_n(m_parallel_in, 32, -0x800000);
	for (auto &history : m_history)
		std::fill_n(history, 4, 0);
	m_acc[0] = m_acc[1] = 0;
	m_multiplier[0] = m_multiplier[1] = 0;
	m_tap = m_tap_latch = m_eram_read = m_eram_write = m_eram_data = 0;
	m_parallel_pos = m_iram_pos = m_eram_pos = 0;
	m_gate_open = m_gate_negative = 0;
	m_configuration = m_configuration_staged = m_enable = 0;
	m_fader = 0x7ff;
	m_readback = m_readback_visible = m_host_read = 0;
	m_readback_pending = false;
	m_load_written = false;
	m_pc = m_slot = m_icount = 0;
	for (u32 k = 0; k < DELAY_SLOTS; k++)
		m_fetch[k] = k + 1;
	m_branch = -1;
	m_halted = true;
}

void roland_csp_device::device_post_load()
{
	update_roles();
}

void roland_csp_device::update_roles()
{
	std::fill_n(m_roles, PROGRAM_SIZE, 0);
	for (u32 start = 0; start < PROGRAM_SIZE; start++)
		if (BIT(m_program[start], 19))
			for (u32 k = 1; k <= 10 && start + k < PROGRAM_SIZE; k++)
				m_roles[start + k] |= 1 << k;
}

u64 roland_csp_device::program_r(offs_t offset)
{
	return m_program[offset & 0x3ff] | (u64(m_coefficients[offset & 0x3ff]) << 32);
}

void roland_csp_device::program_w(offs_t offset, u64 data, u64 mem_mask)
{
	const u64 value = (program_r(offset) & ~mem_mask) | (data & mem_mask);
	const u32 before = m_program[offset & 0x3ff];
	m_program[offset & 0x3ff] = value & 0xffffff;
	m_coefficients[offset & 0x3ff] = value >> 32;
	if (BIT(before ^ value, 19))
		for (u32 k = 1; k <= 10 && (offset & 0x3ff) + k < PROGRAM_SIZE; k++)
			m_roles[(offset & 0x3ff) + k] ^= 1 << k;
}

u16 roland_csp_device::coefficient_r(offs_t offset)
{
	return m_coefficients[offset & 0x3ff];
}

void roland_csp_device::coefficient_w(offs_t offset, u16 data, u16 mem_mask)
{
	u16 &value = m_coefficients[offset & 0x3ff];
	value = (value & ~mem_mask) | (data & mem_mask);
}

u8 roland_csp_device::host_r(offs_t offset)
{
	offset &= 0x3fff;
	if (!offset)
		return BIT(m_enable, 7) && !m_fader;
	if (offset <= 3)
		return m_host_read >> ((3 - offset) * 8);
	return 0;
}

void roland_csp_device::host_w(offs_t offset, u8 data)
{
	offset &= 0x3fff;
	if (offset < 0x800)
	{
		const u32 shift = BIT(offset, 0) ? 0 : 8;
		const u16 before = m_coefficients[offset >> 1];
		coefficient_w(offset >> 1, u16(data) << shift, 0xff << shift);
		m_load_written |= BIT(m_configuration, 0) && m_coefficients[offset >> 1] != before;
	}
	else if (offset >= 0x805 && offset <= 0x807)
	{
		const u32 shift = (offset - 0x805) * 8;
		m_configuration_staged = (m_configuration_staged & ~(0xff << shift)) | (u32(data) << shift);
		if (offset == (m_little_endian_host ? 0x805 : 0x807))
			m_configuration = m_configuration_staged;
	}
	else if (offset == 0x80b)
		m_enable = data;
	else if (offset >= 0x1000 && offset < 0x2000 && (offset & 3))
	{
		const u32 shift = (3 - (offset & 3)) * 8;
		const u32 before = m_program[(offset - 0x1000) >> 2];
		program_w((offset - 0x1000) >> 2, u64(data) << shift, u64(0xff) << shift);
		m_load_written |= BIT(m_configuration, 0) && m_program[(offset - 0x1000) >> 2] != before;
	}
	else if (offset >= 0x2000 && offset < 0x2800)
		m_host_read = m_coefficients[(offset - 0x2000) >> 1];
	else if (offset >= 0x2800 && offset < 0x3000)
		m_host_read = m_readback_visible;
	else if (offset >= 0x3000)
		m_host_read = m_program[(offset - 0x3000) >> 2];
}

u32 roland_csp_device::eram_address(u32 start) const
{
	u32 immediate = 0;
	for (u32 k = 1; k <= 5; k++)
		immediate |= (m_program[start + k] >> 20) << ((k - 1) * 4);
	const u32 command = (m_program[start] >> 22) & 3;
	if (command < 2)
		return (m_eram_pos + (immediate & 0x3ffff)) & m_eram_mask;
	const u32 address = ((u32(m_tap_latch) & 0xffffc00) >> 10) + (immediate & 1);
	return (command == 3 ? address + m_eram_pos : address) & m_eram_mask;
}

void roland_csp_device::eram_clock(u32 pc)
{
	const u16 roles = m_roles[pc];
	if (!roles)
		return;
	if (BIT(roles, 5))
		m_tap_latch = m_tap;
	if (BIT(m_configuration, 22))
	{
		for (u32 k = 8; k <= 10; k += 2)
		{
			if (!BIT(roles, k))
				continue;
			const u32 half = k == 8 ? 0xfff : 0xfff000;
			const u32 address = eram_address(pc - k);
			if (((m_program[pc - k] >> 22) & 3) == 1)
				m_eram[address] = narrow((m_eram[address] & ~half) | (m_eram_write & m_eram_word_mask & half));
			m_eram_read = narrow((m_eram_read & ~half) | (m_eram[address] & half));
		}
		return;
	}
	if (BIT(roles, 8))
		m_eram_data = m_eram_write;
	const bool read = BIT(roles, 9) && ((m_program[pc - 9] >> 22) & 3) != 1;
	const bool write = BIT(roles, 10) && ((m_program[pc - 10] >> 22) & 3) == 1;
	if (read)
	{
		const u32 address = eram_address(pc - 9);
		if (write)
			m_eram[address] = narrow(m_eram_data) & m_eram_word_mask;
		m_eram_read = m_eram[address];
	}
	else if (write)
		m_eram[eram_address(pc - 10)] = narrow(m_eram_data) & m_eram_word_mask;
}

s32 roland_csp_device::store(u32 mode, u32 offset, u16 coefficient)
{
	const u32 address = (offset + m_iram_pos) & 0x1ff;
	if (!mode)
		return m_iram[address];
	if (mode == 1)
	{
		const s32 value = m_parallel_in[m_parallel_pos];
		m_parallel_pos = (m_parallel_pos + 1) & 31;
		return m_iram[address] = value;
	}
	const bool special = mode < 4;
	const u32 acc = special ? accb_slot(offset) : (mode & 1);
	const s32 raw = m_history[acc][2];
	const s32 value = (mode == 3 || mode >= 6) ? saturate(raw) : narrow(raw);
	if (!special)
		return m_iram[address] = value;
	if (offset >= 0x170 && offset <= 0x17f)
	{
		const bool condition[] = { false, false, true, value > 0, raw < -0x800000 || raw > 0x7fffff, value < 0, value == 0, value >= 0 };
		if (condition[offset & 7])
			m_branch = coefficient & 0x3ff;
	}
	else if (offset >= 0x180 && offset <= 0x18f)
	{
		switch (offset & 7)
		{
		case 2:
			m_readback = value & 0xffffff;
			if (!m_readback_window || m_slot < m_readback_window)
				m_host_read = m_readback_visible = m_readback;
			else
				m_readback_pending = true;
			break;
		case 3: m_eram_write = value; break;
		case 5:
			m_tap = (raw & ~0xffffff) | (value & 0xffffff);
			m_multiplier[0] = (value & 0x3ff) << 13;
			m_multiplier[1] = value;
			break;
		case 6: m_multiplier[0] = value; break;
		case 7: m_multiplier[1] = value; break;
		}
	}
	else if (offset >= 0x1b0 && offset <= 0x1ef)
		m_serial_out[(offset - 0x1b0) & 31] = value;
	if (offset < 0x170)
		return m_iram[address];
	if (offset >= 0x190 && offset <= 0x1af)
		return m_serial_in[offset - 0x190];
	if (offset >= 0x1f0)
		return m_iram[address] = m_eram_read;
	if ((offset & 0x1f7) == 0x174)
		return narrow(raw);
	return value;
}

void roland_csp_device::multiply(u32 opcode, u32 shift, s32 operand, u16 coefficient, bool blank)
{
	s32 factor = s16(coefficient);
	bool invert = false;
	if (opcode >= 12 && (coefficient & 7))
	{
		const s32 reg = m_multiplier[coefficient & 1];
		switch (coefficient & 7)
		{
		case 1: factor = m_fader << 4; break;
		case 2: case 3:
			factor = 0x8000 + (~(reg < 0 ? ~reg : reg) >> 8) + (reg < 0);
			invert = reg < 0;
			break;
		case 4: case 5: factor = ~(reg >> 8); break;
		case 6: case 7: factor = reg >> 8; break;
		}
	}
	const bool negative = operand < 0;
	if (blank)
		operand = factor = 0;
	s64 product = s64(operand) * factor;
	if (invert)
		product = -product;
	const bool sign = negative != (factor < 0);
	if (opcode == 4 || opcode == 5 || opcode == 8 || opcode == 9)
		product = sign ? ~product : product;
	else if (opcode == 6 || opcode == 7)
	{
		if (!product)
			product = sign ? -s64(0x4000000000) : s64(0x3fffffffff);
		else
			product = (product < 0 ? product : ~product) & 0x3fffffffff;
	}
	product >>= shift;
	if (opcode == 10 || opcode == 11)
		product >>= 15;
	const u32 dest = opcode == 1 || opcode == 3 || opcode == 11 || opcode == 13 || opcode == 15;
	const bool replace = opcode == 2 || opcode == 3 || opcode == 4 || opcode == 6 || opcode == 8 || opcode == 12 || opcode == 13;
	m_acc[dest] = accumulator(product + (replace ? 0 : m_acc[dest]));
	if (opcode == 4 || opcode == 5)
	{
		m_gate_open |= 1;
		m_gate_negative = (m_gate_negative & ~1) | (m_acc[dest] < 0);
	}
}

void roland_csp_device::start_sample()
{
	if (m_readback_pending)
	{
		m_host_read = m_readback_visible = m_readback;
		m_readback_pending = false;
	}
	const s32 rate = (m_enable & 0x7f) - (BIT(m_enable, 7) ? 0x80 : 0);
	m_fader = std::clamp<s32>(m_fader + rate, 0, 0x7ff);
}

void roland_csp_device::step()
{
	if (!m_slot)
		start_sample();
	const u32 word = m_program[m_pc];
	const u16 coefficient = m_coefficients[m_pc];
	const u32 mode = (word >> 9) & 7, offset = word & 0x1ff;
	m_gate_open = (m_gate_open << 1) & 0x1ff;
	m_gate_negative = (m_gate_negative << 1) & 0x1ff;
	eram_clock(m_pc);
	m_branch = -1;
	s32 operand = store(mode, offset, coefficient);
	if (offset == 1)
		operand = 0x8000;
	else if (offset == 2)
		operand = 0x400000;
	if (mode >= 2 && BIT(m_gate_open, 3))
	{
		const s32 raw = m_history[mode >= 4 ? (mode & 1) : accb_slot(offset)][2];
		const s32 stored = (mode == 3 || mode >= 6) ? saturate(raw) : narrow(raw);
		m_gate_negative = (m_gate_negative & ~8) | ((stored < 0) << 3);
	}
	const bool blank = (m_gate_open & ~m_gate_negative & 0x18) || (m_gate_open & m_gate_negative & 0x1e0);
	static constexpr u8 SHIFTS[] = { 15, 14, 13, 11 };
	multiply((word >> 12) & 15, SHIFTS[(word >> 16) & 3], operand, coefficient, blank);
	for (int n = 0; n < 2; n++)
	{
		for (int h = 3; h; h--)
			m_history[n][h] = m_history[n][h - 1];
		m_history[n][0] = m_acc[n];
	}
	const u16 fetch = std::min<u32>(m_branch >= 0 ? m_branch : m_fetch[DELAY_SLOTS - 1] + 1, PROGRAM_SIZE);
	m_pc = m_fetch[0];
	for (u32 k = 1; k < DELAY_SLOTS; k++)
		m_fetch[k - 1] = m_fetch[k];
	m_fetch[DELAY_SLOTS - 1] = fetch;
	if (++m_slot == PROGRAM_SIZE || m_pc >= PROGRAM_SIZE)
		finish_sample();
}

void roland_csp_device::finish_sample()
{
	if (BIT(m_configuration, 0))
		std::fill_n(m_serial_out, 32, 0);
	m_iram_pos = (m_iram_pos - 1) & 0x1ff;
	m_eram_pos = (m_eram_pos - 1) & (ERAM_SIZE - 1);
	m_pc = m_slot = m_parallel_pos = 0;
	for (u32 k = 0; k < DELAY_SLOTS; k++)
		m_fetch[k] = k + 1;
}

void roland_csp_device::execute_run()
{
	while (m_icount > 0)
	{
		if (m_halted)
		{
			m_icount = 0;
			return;
		}
		debugger_instruction_hook(m_pc);
		step();
		m_icount--;
	}
}

void roland_csp_device::run_once(u32 slots)
{
	const bool written = std::exchange(m_load_written, false);
	if (BIT(m_configuration, 8))
		return;
	if (BIT(m_configuration, 0) && written)
	{
		start_sample();
		std::fill_n(m_serial_out, 32, 0);
		return;
	}
	m_halted = false;
	for (u32 n = 0; n < std::min(slots, PROGRAM_SIZE); n++)
	{
		m_icount = 1;
		execute_run();
		if (!m_slot)
			break;
	}
	if (m_slot)
		finish_sample();
	m_halted = true;
}
