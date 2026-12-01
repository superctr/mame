// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
#ifndef MAME_SOUND_ROLAND_ESP_H
#define MAME_SOUND_ROLAND_ESP_H

#pragma once

#include <algorithm>

class roland_esp_device : public cpu_device
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }
	static constexpr u32 PROGRAM_SIZE = 1024;
	static constexpr u32 ROWS = 768;
	static constexpr u32 TAIL = 12;
	static constexpr u32 MEMORY_SIZE = 256;
	static constexpr u32 ERAM_SIZE = 0x80000;
	static constexpr u32 SERIAL_WORDS = 0x70;
	static constexpr u32 CONVERTER_OUT = 0xe0;

	roland_esp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	auto dint0_callback() { return m_dint0_cb.bind(); }
	auto dint1_callback() { return m_dint1_cb.bind(); }
	void set_frame_clocks(u32 clocks) { m_frame = std::clamp<u32>(clocks, TAIL + 1, ROWS); }
	void set_eram_size(u32 words) { m_eram_mask = words ? (words - 1) & (ERAM_SIZE - 1) : 0; m_eram_fitted = words != 0; }
	void set_external_sync(bool sync) { m_external_sync = sync; }
	void set_rotation_clock(u32 clock) { m_rotation_clock = clock; }
	void set_serial_input(bool connected) { m_serial_connected = connected; }

	u8 host_r(offs_t offset);
	void host_w(offs_t offset, u8 data);
	void ser_w(u32 word, s32 sample) { if (word < SERIAL_WORDS) m_serial_in[word] = narrow(sample); }
	s32 ser_r(u32 word) const { return word >= 0x80 && word < 0x80 + SERIAL_WORDS ? m_serial_out[word - 0x80] : 0; }
	void run_frame();

protected:
	roland_esp_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock);

	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

	// device_execute_interface implementation
	virtual u32 execute_min_cycles() const noexcept override { return 1; }
	virtual u32 execute_max_cycles() const noexcept override { return 1; }
	virtual void execute_run() override;

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override ATTR_COLD;

	// device_disasm_interface implementation
	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	enum kind : u8
	{
		NOP, MAC, STORE_SAT, SHARED_READ, SHARED_STORE, SHARED_STORE_ADD, MUL_K, SPECIAL,
		STORE_RAW, STORE_RECT, COMPARE, INVERT, FOLD_POS, FOLD_NEG
	};

	enum special : u8
	{
		SP_NONE = 0xff, SP_JUMP_ZERO = 0, SP_JUMP_NEGATIVE, SP_JUMP_POSITIVE, SP_JUMP,
		SP_DINT, SP_IRQ1, SP_FINE, SP_VARIABLE, SP_MAILBOX = 10, SP_WRITE_LATCH, SP_READ_LATCH
	};

	struct decoded
	{
		u8 op;
		u8 m;
		s8 c;
		u8 shift;
		u8 sub;
		u8 field;
		u8 k_index;
		u8 k_writers;
		bool b;
		bool replace;
		bool store_b;
		bool shared;
		bool k_from_b;
	};

	static constexpr s16 NO_JUMP = -1;
	static constexpr s16 NO_TAIL = -1;

	static s32 narrow(s32 value) { return s32(u32(value) << 8) >> 8; }
	static s32 accumulator(s32 value) { return s32(u32(value) << 2) >> 2; }
	static s32 saturate(s32 value) { return std::clamp<s32>(value, -0x800000, 0x7fffff); }
	static decoded decode(u32 word);
	static u16 pack(s32 value);
	static s32 unpack(u16 code) { return s32(s16(code << 2) >> 2) << (4 + 2 * (code >> 14)); }
	static u32 hold_position(u32 position, u32 mask);

	void program_map(address_map &map) ATTR_COLD;
	u32 program_r(offs_t offset);
	void program_w(offs_t offset, u32 data, u32 mem_mask = ~u32(0));
	u32 word_r(u32 index) const { return m_words[BIT(index, 10)][index & 0x3ff]; }
	void word_w(u32 index, u32 data);
	void register_w(u32 index, u8 data);
	void commit(u32 index);
	u32 host_value() const;

	bool clocked() const { return m_external_sync || BIT(m_reg[2], 7); }
	void clock();
	void begin_frame();
	void end_frame();
	void rotate();
	void receive(u32 word) { m_shared[u8(word + m_shared_pos)] = m_serial_in[word]; }
	int fetch(unsigned n) const;
	void publish(unsigned n, const decoded &d);
	void step(unsigned n, u32 word, const decoded &d);
	void stall(unsigned n);
	void tail(unsigned n, u32 t);
	void idle(unsigned n);
	void condition(unsigned n, bool compare);
	void pipeline(unsigned n);
	s32 delayed(unsigned n, unsigned b) const { return m_clear[n] ? 0 : m_history[n][b][m_head[n]]; }
	s32 stored(unsigned n, unsigned b) const { return saturate(delayed(n, b)); }
	s32 coefficient(u32 index, u32 transform) const;

	void eram_configure();
	void eram_clock(u32 field, bool accept, bool transfer);
	void eram_address_formed(u64 c, u32 field, bool accept, bool transfer);
	void eram_raw_clock(u64 c, bool write, bool transfer);
	void eram_raw_start(bool transfer);
	u16 eram_code(u32 address) const { return m_eram_fitted ? m_eram[address & m_eram_mask] : 0; }
	void eram_write_byte(u32 address, bool high, s32 value);
	s32 eram_raw(u32 address) const { return m_eram_fitted ? m_eram_raw[address & m_eram_mask] : 0; }
	void eram_raw_write(u32 address, u32 bits, s32 value);
	s32 eram_read_latch() const { return m_eram_format >= 2 ? unpack(m_eram_read_code) : m_eram_read_raw; }

	address_space_config m_program_config;
	devcb_write_line m_dint0_cb;
	devcb_write_line m_dint1_cb;
	std::unique_ptr<u16[]> m_eram;
	std::unique_ptr<s32[]> m_eram_raw;
	std::unique_ptr<decoded[]> m_ops;
	u32 m_frame;
	u32 m_rotation_clock;
	u32 m_eram_mask;
	bool m_eram_fitted;
	bool m_external_sync;
	bool m_serial_connected;

	u32 m_words[2][PROGRAM_SIZE];
	s32 m_cells[2][MEMORY_SIZE];
	s32 m_shared[MEMORY_SIZE];
	s32 m_k[8];
	s32 m_acc[2][2];
	s32 m_history[2][2][3];
	u8 m_head[2];
	u8 m_pos[2];
	u8 m_shared_pos;
	u16 m_pc[2];
	s16 m_jump_at[2];
	u16 m_jump_to[2];
	s32 m_last_x[2];
	u8 m_last_transform[2];
	bool m_last_k[2];
	u16 m_gate_positive[2];
	u16 m_gate_negative[2];
	u8 m_sign_ready[2];
	u8 m_sign_value[2];
	bool m_compare_pending[2];
	bool m_negative[2];
	bool m_clear[2];
	u8 m_dint_level[2];
	bool m_irq1_sign[2];
	s16 m_host_tail[2];

	u32 m_mailbox;
	u8 m_reg[8];
	u8 m_staging[4];
	s32 m_serial_in[SERIAL_WORDS];
	s32 m_serial_out[SERIAL_WORDS];
	u8 m_dint0;
	bool m_irq1_history;
	bool m_irq1_request;
	bool m_dint1_low;

	u16 m_cycle;
	bool m_run[2];
	bool m_conditional;
	bool m_slots;

	u32 m_eram_pos;
	s32 m_eram_var;
	s32 m_eram_write_latch;
	u16 m_eram_read_code;
	s32 m_eram_read_raw;
	u64 m_eram_cycle;
	u64 m_eram_next_command;
	u64 m_eram_start[2];
	u64 m_eram_commit;
	bool m_eram_active[2];
	bool m_eram_short[2];
	u8 m_eram_mode[2];
	u8 m_eram_deferred;
	u32 m_eram_offset;
	u32 m_eram_var_next;
	u32 m_eram_high;
	u32 m_eram_address;
	u32 m_eram_low_address;
	s32 m_eram_write_latch_next;
	u16 m_eram_write_code_next;
	u16 m_eram_read_code_next;
	s32 m_eram_raw_next;
	u8 m_eram_format;
	u8 m_eram_spacing;

	u16 m_state_pc;
	bool m_stepping;
	int m_icount;
};

class roland_esp4_device : public roland_esp_device
{
public:
	roland_esp4_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);
};

DECLARE_DEVICE_TYPE(ROLAND_ESP, roland_esp_device)
DECLARE_DEVICE_TYPE(ROLAND_ESP4, roland_esp4_device)

#endif // MAME_SOUND_ROLAND_ESP_H
