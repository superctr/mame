// license:BSD-3-Clause
// copyright-holders:superctr
// thanks-to: giulioz
#ifndef MAME_SOUND_ROLAND_ESP_H
#define MAME_SOUND_ROLAND_ESP_H

#pragma once

#include <algorithm>
#include <memory>
#include <vector>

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
	static constexpr u32 AD_LINES = 4;
	static constexpr u32 DA_LINES = 8;
	static constexpr u32 CONVERTER_IN = 0x5f;
	static constexpr u32 CONVERTER_OUT = 0xe0;

	roland_esp_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);
	virtual ~roland_esp_device();

	auto dint0_callback() { return m_dint0_cb.bind(); }
	auto dint1_callback() { return m_dint1_cb.bind(); }
	void set_frame_clocks(u32 clocks) { m_frame = std::clamp<u32>(clocks, TAIL + 1, ROWS); }
	void set_eram_size(u32 words) { m_eram_mask = words ? (words - 1) & (ERAM_SIZE - 1) : 0; m_eram_fitted = words != 0; }
	void set_external_sync(bool sync) { m_external_sync = sync; }
	void set_rotation_clock(u32 clock) { m_rotation_clock = clock; }
	void set_serial_input(bool connected) { m_serial_connected = connected; }

	u8 host_r(offs_t offset);
	void host_w(offs_t offset, u8 data);
	void tr_w(u32 word, s32 sample) { if (word < CONVERTER_IN) m_s->serial_in[word] = narrow(sample); }
	s32 tr_r(u32 word) const { return word >= 0x80 && word < CONVERTER_OUT ? m_s->serial_out[word - 0x80] : 0; }
	void ad_w(u32 line, u32 slot, s32 sample) { if (line < AD_LINES && slot < 2) m_s->serial_in[slot ? 0x68 + 2 * line : line ? 0x60 + 2 * line : CONVERTER_IN] = narrow(sample); }
	s32 da_r(u32 line, u32 slot) const { return line < DA_LINES && BIT(line, 0) && slot < 2 ? m_s->serial_out[CONVERTER_OUT - 0x80 + 2 * (line & ~1) + 2 * slot] : 0; }
	void run_frame();

protected:
	roland_esp_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock);

	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

	void set_host_deferred(bool deferred) { m_host_deferred = deferred; }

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

	// the external memory's data operations, called for by the controller's sequencing
	enum eram_op : u8
	{
		ERAM_VAR_CLEAR, ERAM_VAR_ADD, ERAM_FORMED, ERAM_LOW, ERAM_HIGH_BYTE, ERAM_RAW_DONE, ERAM_RAW_LOW, ERAM_RAW_HIGH, ERAM_TESTED
	};
	static constexpr u32 ERAM_TRANSFER = 0x001;
	static constexpr u32 ERAM_VARIABLE = 0x002;
	static constexpr u32 ERAM_WRITE = 0x004;
	static constexpr u32 ERAM_SHORT = 0x008;
	static constexpr u32 ERAM_GAP = 0x010;
	static constexpr u32 ERAM_HIGH = 0x020;
	static constexpr u32 ERAM_START = 0x040;
	static constexpr u32 ERAM_DEFERRED = 0x080;
	static constexpr unsigned ERAM_FORMAT_SHIFT = 8;

	// the fields of a word the host rewrites alone: its coefficient, shift, cell address and memory field
	static constexpr u8 FIELD_C = 1;
	static constexpr u8 FIELD_SHIFT = 2;
	static constexpr u8 FIELD_M = 4;
	static constexpr u8 FIELD_ERAM = 8;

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
		u8 pad[3];
	};

	// the external-memory controller's sequencing, which depends on no data
	struct eram_control
	{
		u64 cycle;
		u64 next_command;
		u64 start[2];
		u64 commit;
		u32 offset;
		u32 high;
		u8 active[2];
		u8 is_short[2];
		u8 mode[2];
		u8 deferred;
		u8 format;
		u8 spacing;
	};

	struct eram_state
	{
		u32 pos;
		s32 var;
		s32 write_latch;
		s32 read_raw;
		u32 var_next;
		u32 address;
		u32 low_address;
		s32 write_latch_next;
		s32 raw_next;
		u16 read_code;
		u16 write_code_next;
		u16 read_code_next;
	};

	struct state
	{
		u32 words[2][PROGRAM_SIZE];
		decoded ops[2][PROGRAM_SIZE];
		s32 cells[2][2 * MEMORY_SIZE];
		s32 shared[2 * MEMORY_SIZE];
		s32 k[8];
		s32 acc[2][2];
		s32 history[2][2][3];
		s32 last_x[2];
		s32 serial_in[SERIAL_WORDS];
		s32 serial_out[SERIAL_WORDS];
		u32 mailbox;
		eram_control ctl;
		eram_state eram;
		u16 pc[2];
		s16 jump_at[2];
		u16 jump_to[2];
		u16 gate_positive[2];
		u16 gate_negative[2];
		s16 host_tail[2];
		u16 cycle;
		u8 head[2];
		u8 pos[2];
		u8 shared_pos;
		u8 last_transform[2];
		u8 last_k[2];
		u8 sign_ready[2];
		u8 sign_value[2];
		u8 compare_pending[2];
		u8 negative[2];
		u8 clear[2];
		u8 dint_level[2];
		u8 irq1_sign[2];
		u8 reg[8];
		u8 staging[4];
		u8 dint0;
		u8 irq1_history;
		u8 irq1_request;
		u8 dint1_low;
		u8 run[2];
		u8 conditional;
		u8 slots;
	};

	class recompiler
	{
	public:
		static std::unique_ptr<recompiler> create(roland_esp_device &device);
		virtual ~recompiler();
		virtual void *alloc_near(size_t bytes, size_t align) = 0;
		virtual void reset() = 0;
		virtual void word_changed(u32 index, u32 old, u32 data) = 0;
		virtual void patched(u32 index, u8 fields) = 0;
		virtual void registers_changed() = 0;
		virtual bool run_frame() = 0;
	};
	class recompiler_impl;
	struct eram_write
	{
		u32 address;
		bool raw;
		s32 old;
	};
	using eram_sink = void (*)(void *param, u32 op, u32 a, u32 b);

	static constexpr s16 NO_JUMP = -1;
	static constexpr s16 NO_TAIL = -1;
	static constexpr u32 PENDING = 256;

	static s32 narrow(s32 value) { return s32(u32(value) << 8) >> 8; }
	static s32 accumulator(s32 value) { return s32(u32(value) << 2) >> 2; }
	static s32 saturate(s32 value) { return std::clamp<s32>(value, -0x800000, 0x7fffff); }
	static decoded decode(u32 word);
	static u16 pack(s32 value);
	static s32 unpack(u16 code) { return s32(s16(code << 2) >> 2) << (4 + 2 * (code >> 14)); }
	static u32 hold_position(u32 position, u32 mask);
	static void move(s32 *memory, u8 &position, u8 to);
	static void eram_sequence(eram_control &e, u32 field, bool accept, bool transfer, eram_sink sink, void *param);
	static void eram_formed_sequence(eram_control &e, u64 c, u32 field, bool accept, bool transfer, eram_sink sink, void *param);

	void *alloc_near(size_t bytes, size_t align);
	void program_map(address_map &map) ATTR_COLD;
	u32 program_r(offs_t offset);
	void program_w(offs_t offset, u32 data, u32 mem_mask = ~u32(0));
	u32 word_r(u32 index) const { return m_s->words[BIT(index, 10)][index & 0x3ff]; }
	void word_w(u32 index, u32 data);
	void register_w(u32 index, u8 data);
	void commit(u32 index);
	void apply(u32 index, u8 mode, const u8 *b);
	bool decoding() const { return clocked() && !BIT(m_s->reg[2], 6) && (m_s->reg[4] & 0xc0); }
	void serve(u32 count);
	u32 host_value() const;

	bool clocked() const { return m_external_sync || BIT(m_s->reg[2], 7); }
	void clock();
	void begin_frame();
	void end_frame();
	void rotate();
	void receive(u32 word) { m_s->shared[m_s->shared_pos + word] = m_s->serial_in[word]; }
	int fetch(unsigned n) const;
	void publish(unsigned n, const decoded &d);
	void step(unsigned n, u32 word, const decoded &d);
	void stall(unsigned n);
	void tail(unsigned n, u32 t);
	void idle(unsigned n);
	void condition(unsigned n, bool compare);
	void pipeline(unsigned n);
	s32 delayed(unsigned n, unsigned b) const { return m_s->clear[n] ? 0 : m_s->history[n][b][m_s->head[n]]; }
	s32 stored(unsigned n, unsigned b) const { return saturate(delayed(n, b)); }
	s32 coefficient(u32 index, u32 transform) const;
	void interpret_frame();
	void dint0_w(int level) { if (m_dint_log) m_dint_log->push_back(level); else m_dint0_cb(level); }
	void dint1_w(int level) { if (m_dint_log) m_dint_log->push_back(2 | level); else m_dint1_cb(level); }

	void eram_configure();
	void eram_clock(u32 field, bool accept, bool transfer) { eram_sequence(m_s->ctl, field, accept, transfer, &roland_esp_device::eram_data_sink, this); }
	static void eram_data_sink(void *param, u32 op, u32 a, u32 b) { static_cast<roland_esp_device *>(param)->eram_data(op, a, b); }
	void eram_data(u32 op, u32 a, u32 b);
	void eram_formed(u32 offset, u32 flags);
	u16 eram_code(u32 address) const { return m_eram_fitted ? m_eram[address & m_eram_mask] : 0; }
	void eram_write_byte(u32 address, bool high, s32 value);
	s32 eram_raw(u32 address) const { return m_eram_fitted ? m_eram_raw[address & m_eram_mask] : 0; }
	void eram_raw_write(u32 address, u32 bits, s32 value);
	s32 eram_read_latch() const { return m_s->ctl.format >= 2 ? unpack(m_s->eram.read_code) : m_s->eram.read_raw; }

	address_space_config m_program_config;
	devcb_write_line m_dint0_cb;
	devcb_write_line m_dint1_cb;
	std::unique_ptr<u16[]> m_eram;
	std::unique_ptr<s32[]> m_eram_raw;
	std::unique_ptr<recompiler> m_recompiler;
	std::vector<std::unique_ptr<u8[]>> m_heap;
	std::vector<u8> *m_dint_log;
	std::vector<eram_write> *m_eram_log;
	state *m_s;
	u32 m_frame;
	u32 m_rotation_clock;
	u32 m_eram_mask;
	bool m_eram_fitted;
	bool m_external_sync;
	bool m_serial_connected;
	bool m_host_deferred;

	u16 m_pending_index[PENDING];
	u8 m_pending_mode[PENDING];
	u8 m_pending_bytes[PENDING][4];
	u32 m_pending_head;
	u32 m_pending_count;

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
