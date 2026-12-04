// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
#ifndef MAME_SOUND_ROLAND_CSP_H
#define MAME_SOUND_ROLAND_CSP_H

#pragma once

#include <algorithm>

class roland_csp_device : public cpu_device
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }
	static constexpr u32 PROGRAM_SIZE = 1024;
	static constexpr u32 IRAM_SIZE = 512;
	static constexpr u32 ERAM_SIZE = 0x40000;
	static constexpr u32 DELAY_SLOTS = 2;

	roland_csp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	u8 host_r(offs_t offset);
	void host_w(offs_t offset, u8 data);
	void ser_w(u32 channel, s32 sample) { m_serial_in[channel & 31] = narrow(sample); }
	s32 ser_r(u32 channel) const { return m_serial_out[channel & 31]; }
	void sc_w(u32 channel, s32 sample) { m_parallel_in[channel & 31] = narrow(sample); }
	void set_eram_size(u32 words) { m_eram_mask = (words - 1) & (ERAM_SIZE - 1); }
	void set_eram_bits(u32 bits) { m_eram_word_mask = s32(~u32(0) << (24 - std::clamp<u32>(bits, 1, 24))); }
	void set_little_endian_host(bool little) { m_little_endian_host = little; }
	void set_readback_window(u32 slots) { m_readback_window = slots; }
	void run_once(u32 slots = PROGRAM_SIZE);

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

	// device_execute_interface implementation
	virtual u64 execute_clocks_to_cycles(u64 clocks) const noexcept override { return (clocks + 1) / 2; }
	virtual u64 execute_cycles_to_clocks(u64 cycles) const noexcept override { return cycles * 2; }
	virtual u32 execute_min_cycles() const noexcept override { return 1; }
	virtual u32 execute_max_cycles() const noexcept override { return 1; }
	virtual void execute_run() override;

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override ATTR_COLD;

	// device_disasm_interface implementation
	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	static s32 narrow(s64 value) { return s32(u32(value) << 8) >> 8; }
	static s32 accumulator(s64 value) { return s32(u32(value) << 2) >> 2; }
	static s32 saturate(s32 value) { return std::clamp<s32>(value, -0x800000, 0x7fffff); }
	static bool accb_slot(u32 offset) { return (offset >= 0x178 && offset <= 0x17f) || (offset >= 0x188 && offset <= 0x18f) || (offset >= 0x1d0 && offset <= 0x1ef); }
	void program_map(address_map &map) ATTR_COLD;
	void coefficient_map(address_map &map) ATTR_COLD;
	u64 program_r(offs_t offset);
	void program_w(offs_t offset, u64 data, u64 mem_mask = ~u64(0));
	u16 coefficient_r(offs_t offset);
	void coefficient_w(offs_t offset, u16 data, u16 mem_mask = 0xffff);
	void update_roles();
	void start_sample();
	void step();
	void finish_sample();
	u32 eram_address(u32 start) const;
	void eram_clock(u32 pc);
	s32 store(u32 mode, u32 offset, u16 coefficient);
	void multiply(u32 opcode, u32 shift, s32 operand, u16 coefficient, bool blank);

	address_space_config m_program_config;
	address_space_config m_coefficient_config;
	std::unique_ptr<s32[]> m_eram;
	u32 m_program[PROGRAM_SIZE];
	u16 m_coefficients[PROGRAM_SIZE];
	u16 m_roles[PROGRAM_SIZE];
	s32 m_iram[IRAM_SIZE];
	s32 m_acc[2];
	s32 m_history[2][4];
	s32 m_multiplier[2];
	s32 m_tap;
	s32 m_tap_latch;
	s32 m_serial_in[32];
	s32 m_serial_out[32];
	s32 m_parallel_in[32];
	u8 m_parallel_pos;
	u16 m_iram_pos;
	u32 m_eram_pos;
	u32 m_eram_mask;
	s32 m_eram_word_mask;
	s32 m_eram_read;
	s32 m_eram_write;
	s32 m_eram_data;
	u16 m_gate_open;
	u16 m_gate_negative;
	u32 m_configuration;
	u32 m_configuration_staged;
	bool m_little_endian_host;
	u8 m_enable;
	u16 m_fader;
	bool m_load_written;
	u32 m_readback;
	u32 m_readback_visible;
	bool m_readback_pending;
	u32 m_readback_window;
	u32 m_host_read;
	u16 m_fetch[DELAY_SLOTS];
	s32 m_branch;
	u16 m_pc;
	u16 m_slot;
	bool m_halted;
	int m_icount;
};

DECLARE_DEVICE_TYPE(ROLAND_CSP, roland_csp_device)

#endif // MAME_SOUND_ROLAND_CSP_H
