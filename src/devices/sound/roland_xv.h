// license:BSD-3-Clause
// copyright-holders:superctr
#ifndef MAME_SOUND_ROLAND_XV_H
#define MAME_SOUND_ROLAND_XV_H

#pragma once

#include "machine/tc200e1005.h"

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

class roland_xv_device : public device_t, public device_memory_interface, public device_sound_interface
{
public:
	static constexpr feature_type imperfect_features() { return feature::SOUND; }

	enum { AS_WAVE = 0 };

	static constexpr int OBJECTS = 64;
	static constexpr int MAX_OBJECTS = 128;
	static constexpr int FIFO_DEPTH = 512;
	static constexpr int IRQ_REASONS = 16;
	static constexpr int BUSES = 64;
	static constexpr int SENDS = 6;
	static constexpr int CACHE_CELLS = 16;
	static constexpr int CACHE_AHEAD = 12;
	static constexpr u16 ENDED = 0x00c0;
	static constexpr u16 ENDED_AT_LOOP = 0x0040;
	static constexpr u16 DECODER = 0xff00;
	static constexpr u32 PHASE_MASK = 0x1f'ffff;
	static constexpr u32 PHASE_LAP = 1 << 21;
	static constexpr u32 CLOCKS_PER_SAMPLE = 768;
	static constexpr int RATE_CODES = 16;
	static constexpr int CELL_BITS = 24;
	static constexpr int DSP_ROWS = 0x400;
	static constexpr int DSP_ROWS_MAPPED = 0x380;
	static constexpr int DSP_ROW_BUDGET = 768;
	static constexpr int RING_CELLS = 0x200;
	static constexpr int LINK_RING = 0x40;
	static constexpr int LINK_CELLS = 0x80;
	static constexpr int WORK_CELLS = 0x100;
	static constexpr int RECORDS = 192;
	static constexpr int MAX_RECORDS = 256;
	static constexpr int ERAM_CELLS = 1 << 19;
	static constexpr int TAPS = 2 * 768;
	static constexpr int SHARED_RETURN_LAG = 2;
	static constexpr int IORAM_WORDS = 0x100;
	static constexpr int HIGH_CELLS = 0x40;
	static constexpr int HIGH_QUARTER = 0x15, HIGH_HALF = 0x16;
	static constexpr int HIGH_POWERS = 24, HIGH_CURSOR = 0x18, HIGH_REVERSED = 0x19, HIGH_PI = 0x1c, HIGH_E = 0x1d, HIGH_ONES = 0x1f;
	static constexpr s32 PI_CELL = 0x6487ed, E_CELL = 0x56fc2a;
	static constexpr int SERIAL_OUTS = 5;
	static constexpr int OUTPUTS = 2 * SERIAL_OUTS;
	static constexpr int SERIAL_INS = 2;
	static constexpr u32 ADDRESS_MASK = 0x0fff'ffff;
	static constexpr u32 PAGE_MASK = 0x000f'ffff;
	static constexpr u32 INDEX_MASK = 0x01ff'ffff;
	static constexpr int BANK_BYTE_WIDE = 1;
	static constexpr int BANK_WORD_WIDE_BIT = 13;

	enum register_word
	{
		IDENTITY = 0x00, MODE = 0x02, DATA_HIGH = 0x04, DATA_LOW = 0x05, ADDRESS = 0x06, FIFO = 0x08, FIFO_CONTROL = 0x09,
		RUN_MASK = 0x0a, RUN_COMMIT = 0x0e, IRQ_MASK = 0x0f, IRQ_ACK = 0x10, IRQ_VOICE = 0x10, STATUS = 0x1b, SWITCH_INDEX = 0x1c,
		XFER_COMMAND = 0x25, WRITE_ADDRESS = 0x26, WRITE_LENGTH = 0x2a, READ_GO = 0x2d, READ_ADDRESS = 0x2e,
		BANK_ONE_CONFIG = 0x17, READ_LENGTH = 0x32, COMMAND_STROBE = 0x36,
		OBJECT_BASE = 0x60, OBJECT_END = 0x100
	};

	enum voice_word
	{
		VOICE_CONTROL = 0x60, VOICE_CONTROL2 = 0x61, ACCUMULATOR = 0x62, EXPONENTS = 0x63,
		PHASE = 0x70, PITCH_STEP = 0x72, LOOP_FRACTION = 0x74, WAVE_SCALE = 0x76,
		SAMPLE_COUNT = 0x78, PITCH_SLOPE = 0x7c, START = 0x80, LOOP_START = 0x82, END = 0x84,
		FILTER_BAND = 0xb0, FILTER_LOW = 0xb2, PAIR_SMOOTH = 0xb4, FILTER_OUTPUT = 0xb4,
		CUTOFF_RAMP = 0x90, RESONANCE_RAMP = 0x92, AMPLITUDE_RAMP = 0x94, BLOCK_CONTROL = 0x96,
		SEND_PORT_A = 0x98, SEND_PORT_B = 0x9a, PITCH_RAMP = 0x9c,
		CUTOFF_SLOPE = 0xa0, RESONANCE_SLOPE = 0xa2, AMPLITUDE_SLOPE = 0xa4, PARAMETER_SLOPE = 0xa6,
		SEND_SLOPE_A = 0xa8, SEND_SLOPE_B = 0xaa,
		CUTOFF = 0xc0, RESONANCE = 0xc1, AMPLITUDE = 0xc2, PAIR_BOOST = 0xc3, FILTER_TYPE = 0xc4,
		VOICE_OUTPUT = 0xe4, SEND_BASE = 0xf0
	};

	enum irq_reason
	{
		IRQ_FINISHED = 0, IRQ_PITCH_LANDED = 1, IRQ_CUTOFF_LANDED = 2, IRQ_RESONANCE_LANDED = 3,
		IRQ_AMPLITUDE_LANDED = 4, IRQ_PARAMETER_LANDED = 5, IRQ_SEND_A_LANDED = 6, IRQ_SEND_B_LANDED = 7, IRQ_VOICE_MARKER = 8, IRQ_HOST = 10, IRQ_SWITCH = 14
	};

	enum ramp_control : u16
	{
		RAMP_CURVE = 0x10, RAMP_EVENT = 0x20, RAMP_REUSE = 0x40, RAMP_HOLD = 0x380,
		PITCH_EVENT = 0x80, PITCH_REUSE = 0x100, PITCH_HOLD = 0x200
	};

	enum ramp_use { USE_PARAMETER, USE_COEFFICIENT, USE_SEND };

	enum filter_type
	{
		FILTER_LPF = 0, FILTER_BPF = 1, FILTER_HPF = 2, FILTER_PKG = 3, FILTER_NOTCH = 4,
		FILTER_LOW_SHELF = 5, FILTER_PEAK = 6, FILTER_HIGH_SHELF = 7,
		FILTER_HIGH_POLE = 8, FILTER_LOW_POLE = 9, FILTER_TYPES = 10
	};

	enum structure_case
	{
		STRUCTURE_NONE = 0, STRUCTURE_SUM = 1, STRUCTURE_BOOST = 2, STRUCTURE_BOOST_FILTERED = 3,
		STRUCTURE_RING = 7, STRUCTURE_RING_CARRIER = 8, STRUCTURE_RING_FILTERED = 9, STRUCTURE_RING_FILTERED_CARRIER = 10,
		STRUCTURE_RING_BOTH = 11, STRUCTURE_RING_BOTH_CARRIER = 12
	};

	enum sample_format { FORMAT_WIDE = 0, FORMAT_DPCM = 1, FORMAT_IDLE = 2, FORMAT_FULL = 3 };

	enum mode_bits : u16 { MODE_CLEAR = 0x0040, MODE_READ_STEP = 0x2000, MODE_WRITE_STEP = 0x4000, MODE_STEP_DOWN = 0x8000 };

	enum loop_mode { LOOP_NONE = 0, LOOP_FORWARD = 1, LOOP_ALTERNATE = 2, LOOP_FORWARD_WX = 3 };
	static constexpr int LOOP_START_LAG = 3;

	enum end_condition { END_NEVER = 0, END_AT_END = 2 };

	enum region { REGION_END = 1, REGION_LOOP = 0, REGION_BEFORE = 2 };

	enum host_space { SPACE_IRAM = 0x0000, SPACE_PRAM = 0x1000, SPACE_IORAM = 0x2000, SPACE_RECORDS = 0x3000, SPACE_CACHE = 0x3400, SPACE_CACHE_END = 0x3800 };

	enum serial_out { OUT_SDO4 = 0, OUT_SDO5 = 1, OUT_SDO6 = 2, OUT_SDO7 = 3, OUT_SDO3 = 4 };

	enum ibus
	{
		IBUS_STATIC = 0x200, IBUS_LINK_STATIC = 0x240, IBUS_IRAM_END = 0x280, IBUS_MIX = 0x280, IBUS_TRANSPORT = 0x2c0, IBUS_STAGING = 0x300,
		IBUS_BANK = 0x380, IBUS_BANK_END = 0x3c0, IBUS_SERIAL_CELLS = 0x40
	};

	enum io_word
	{
		IO_FAMILY = 0x300, IO_SET_TRANSMIT = 0x100, IO_SET_RECEIVE = 0x200,
		IO_TRANSMIT = 0x080, IO_RECEIVE = 0x090, IO_RECEIVE_AUX = 0x0a0, IO_SDO3 = 0x0b0,
		IO_SDO4 = 0x0c0, IO_SDO7 = 0x0f0, IO_END = 0x3ff
	};

	enum memory_mode { MEM_NONE = 0, MEM_STORE_P = 1, MEM_STORE_A = 2, MEM_STORE_B = 3, MEM_READ_R = 4, MEM_READ_S = 5, MEM_READ_M = 6, MEM_READ_C = 7 };

	enum alu_left { LEFT_ZERO = 0, LEFT_R = 1, LEFT_S = 2, LEFT_M = 3, LEFT_A = 4, LEFT_B = 5, LEFT_MAG_A = 6, LEFT_MAG_B = 7 };
	enum alu_right { RIGHT_ZERO = 0, RIGHT_A = 1, RIGHT_B = 2, RIGHT_R = 3, RIGHT_K23 = 4, RIGHT_K19 = 5, RIGHT_K15 = 6, RIGHT_P = 7 };

	enum multiplier_source { SOURCE_R = 0, SOURCE_S = 1, SOURCE_M = 2, SOURCE_C = 3, SOURCE_A = 4, SOURCE_B = 5, SOURCE_P = 6, SOURCE_ZERO = 7 };

	enum row_kind { ROW_PLAIN = 0, ROW_PREDICATED = 1, ROW_BRANCH = 2, ROW_JUMP = 3, ROW_FAR_JUMP = 4 };

	enum predicate_mode
	{
		PREDICATE_WRITE = 0, PREDICATE_LEFT = 1, PREDICATE_RIGHT = 2, PREDICATE_SHIFT = 3, PREDICATE_SPECIAL = 4, PREDICATE_HOST = 5,
		PREDICATE_SOURCE = 6, PREDICATE_COEFFICIENT = 7, PREDICATE_PARAMETER = 8, PREDICATE_PARAMETER_STORE = 11
	};

	static constexpr int FAR_JUMP_ARGUMENT = 3;

	enum special_op { SPECIAL_MAX = 0, SPECIAL_MIN = 1, SPECIAL_FEEDBACK = 2, SPECIAL_NORMALIZE = 3, SPECIAL_AND = 4, SPECIAL_OR = 5, SPECIAL_XOR = 6, SPECIAL_COPY = 7 };

	struct dsp_state
	{
		s32 acc[2];
		s64 product;
		s32 latch[4];
		s32 flag;
		s32 last;
		u8 flag_carry;
		u8 last_carry;
		u8 last_hold;
		u8 product_shift;
		u32 steps;
		u32 tap_count;
		u32 late_count;
		u32 cursor;
		u32 work_phase;

		void settle() { if (!last_hold) { flag = last; flag_carry = last_carry; last_hold = 1; } }
	};

	class dsp_recompiler
	{
	public:
		static std::unique_ptr<dsp_recompiler> create(roland_xv_device &device);
		virtual ~dsp_recompiler();

		virtual void *alloc_near(size_t bytes, size_t align) = 0;
		virtual void reset() = 0;
		virtual void touched(int row) = 0;
		virtual void run() = 0;
	};

	struct dsp_fields
	{
		u8 left = 0;
		u8 right = 0;
		u8 source = 0;
		u8 shift = 0;
		bool negate_left = false;
		bool negate_right = false;
		bool clamp = false;
		bool multiply = false;
		bool cell_coefficient = false;
		s32 immediate = 0;
	};

	struct dsp_row
	{
		u16 w0 = 0;
		u16 w1 = 0;
		u16 operand = 0;
		u8 kind = ROW_PLAIN;
		u8 condition = 0;
		u8 predicate = 0;
		u8 argument = 0;
		u16 target = 0;
		s16 displacement = 0;
		bool gated = false;
		bool special = false;
		bool hold = true;
		bool wrap = false;
		bool to_b = false;
		bool inert = true;
		u8 mode = 0;
		u16 address = 0;
		bool second = false;
		u8 mode2 = 0;
		u16 address2 = 0;
		s32 coefficient = 0;
		dsp_fields fields[2];
	};

	roland_xv_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	static constexpr int MAX_ROWS = 0x800;

	auto int_callback() { return m_int_callback.bind(); }

	auto switch_callback() { return m_switch_callback.bind(); }
	auto led_callback() { return m_led_callback.bind(); }

	auto lcd_callback() { return m_lcd_callback.bind(); }

	template <typename T> void set_link(T &&tag) { m_link.set_tag(std::forward<T>(tag)); }

	auto link_out_callback() { return m_link_out_cb.bind(); }
	auto link_in_callback() { return m_link_in_cb.bind(); }
	auto sync_callback() { return m_sync_cb.bind(); }

	u32 internal_clock() const { return clock() * 2; }
	u32 sample_rate() const { return internal_clock() / CLOCKS_PER_SAMPLE; }

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);

protected:
	roland_xv_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock);

	struct voice
	{
		bool backward = false;
		bool fetching = true;
		bool lap = false;
		u8 region = REGION_BEFORE;
		bool scaled = false;
		s8 scale_cell = -1;
		s8 end_cell = -1;
		bool parked = false;
		bool stops_at_scale = false;
		s32 filter_low = 0;
		s32 filter_band = 0;
		s32 pair_smooth = 0;
		s32 pair_ceiling = 1 << 19;
	};

	struct wave_cell
	{
		s32 mantissa;
		int exponent;
	};

	struct address_step
	{
		u32 address;
		bool backward;
		bool wrapped;
	};

	enum transfer_kind : u8 { XFER_WRITE, XFER_READ, XFER_RETURN, XFER_TAP_FIRST, XFER_TAP_SECOND, XFER_TAP_FRACTION, XFER_TAP_FIRST_RETURN, XFER_TAP_SECOND_RETURN };

	struct transfer
	{
		u16 slot;
		u8 kind;
		u16 cell;
		u16 shared;
		u32 offset;
	};

	struct io_receive
	{
		u16 cell;
		s16 index;
	};

	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_clock_changed() override;
	virtual void device_post_load() override ATTR_COLD;

	// device_memory_interface implementation
	virtual space_config_vector memory_space_config() const override ATTR_COLD;

	// device_sound_interface implementation
	virtual void sound_stream_update(sound_stream &stream) override;

	u16 object_word(int voice, int word) const { return m_object_regs[voice][word - OBJECT_BASE]; }
	u16 &object_ref(int voice, int word) { return m_object_regs[voice][word - OBJECT_BASE]; }
	u32 object_long(int voice, int word) const { return (u32(object_word(voice, word)) << 16) | object_word(voice, word + 1); }
	bool running(int voice) const { return BIT(m_run_mask[voice >> 6], voice & 63); }

	virtual void frame();
	void voices(s64 *mix, u64 &claimed);
	void run_dsp(const s64 *mix, u64 claimed);
	void decode_io();
	virtual void serial_out();
	virtual void before_frames() { }
	bool in_pram(u16 address) const { return address >= SPACE_PRAM && address < m_pram_end; }
	u16 reg(int word) const { return m_regs[word]; }
	void serial_in(const s32 *words, int count);
	void exchange();
	s32 cell_r(u16 address) const;
	void cell_w(u16 address, s32 value);
	TIMER_CALLBACK_MEMBER(scan_switches);

	static u16 ramp(u16 current, u16 target, u16 &control, s32 &slope, int use, bool event_free, u8 threshold);
	static u8 ramp_threshold(u8 phase) { return bitswap<8>(phase, 0, 1, 2, 3, 4, 5, 6, 7); }

	// the geometry a derived core changes; the XV's own by default
	int m_rows_mapped;
	int m_row_budget;
	u16 m_pc_mask;
	u16 m_pram_end;
	u32 m_eram_mask;
	u32 m_address_mask;
	bool m_wide_records;
	bool m_narrow_bank;
	bool m_voice_from_mix;
	bool m_static_linked;
	bool m_shared_link;
	bool m_cell_records;
	bool m_far_jumps;
	bool m_wx_lineage;
	u64 m_high_stores;
	int m_records;
	int m_objects;
	u16 m_mix_base;
	u16 m_stage_base;
	u16 m_tap_base;
	int m_inputs;
	s32 *m_eram_cells;
	s32 *m_high_cells;
	// the mode-5 rows whose condition held in the sample, a bit a row, and those waiting for reason 10; the row
	// presented, which word 0x1a reads
	static constexpr int HOST_WORDS = MAX_ROWS / 32;
	// whether a mode-5 predicated row's argument (W1 bits 7:4) raises interrupt reason 10: 2 and 6 do
	static bool host_argument(u16 w1) { const int argument = (w1 >> 4) & 0xf; return argument == 2 || argument == 6; }
	bool parameter_alternative(const dsp_row &r) const { return r.kind == ROW_PREDICATED && (m_wx_lineage ? r.predicate <= PREDICATE_SHIFT : r.predicate >= PREDICATE_PARAMETER); }
	bool parameter_store(const dsp_row &r) const { return !m_wx_lineage && r.predicate == PREDICATE_PARAMETER_STORE; }
	void wx_lineage() { m_wx_lineage = true; }
	int loop_mode(u16 control) const { const int mode = (control >> 10) & 3; return mode == LOOP_FORWARD_WX && m_wx_lineage ? LOOP_FORWARD : mode; }
	static constexpr s32 FLAG_ZERO = 1 << 30;
	static bool zero_tagged(s32 flag) { return BIT(flag, 30) != BIT(flag, 29); }
	void fill_constants();
	u32 *m_host_fired;
	u32 m_host_waiting[HOST_WORDS];
	u32 *m_host_any;
	u16 m_host_row;
	u16 m_host_tag; // bit 10 of word 0x1a: set on the WX's second core
	s32 *m_static_link;
	u32 *m_link_cells;
	u32 *m_link_next;

	optional_device<roland_xv_device> m_link;
	std::unique_ptr<u32[]> m_space;
	u32 *m_iram;
	s32 *m_work;
	s32 *m_bus;
	s32 *m_bus_other;
	s32 m_out[OUTPUTS];
	s32 m_in[SERIAL_INS];
	dsp_state *m_dsp;
	u8 m_ramp_phase;

	class dsp_recompiler_impl;

	void *alloc_near(size_t bytes, size_t align);
	u16 word_peek(int word);
	void word_taken(int word, u16 data);
	void word_w(int word, u16 data);
	void object_w(int voice, int word, u16 data);
	void fifo_rewind();
	void fifo_push(u16 data);
	void transfer_read();
	void transfer_write();
	void update_irq();
	void raise_irq(int reason, int voice);
	void host_fired(int row);
	void host_events();
	void present_host();
	TIMER_CALLBACK_MEMBER(stream_tick);
	void present_switch();
	void run_mask_w(int word, u16 data);

	void service_coefficient(int n, int i);
	void service_send(int n, int i);
	void service_pitch(int n);
	void service_parameters();
	void hold_parameters();
	static u32 bank_slot(int index) { return (12 * index + DSP_ROW_BUDGET - 42) % DSP_ROW_BUDGET; }
	s32 bank_r(int index) const { return m_dsp->steps >= bank_slot(index) ? m_bank_next[index] : m_bank[index]; }

	bool byte_wide(u32 sample) const { return m_narrow_bank && ((sample >> 25) & 7) == BANK_BYTE_WIDE && !BIT(m_regs[BANK_ONE_CONFIG], BANK_WORD_WIDE_BIT); }
	u32 cell_of(u32 sample, bool wide) const;
	static u32 in_page(u32 address, u32 index) { return (address & ~PAGE_MASK) | (index & PAGE_MASK); }
	static u32 in_bank(u32 address, u32 index) { return (address & ~INDEX_MASK) | (index & INDEX_MASK); }
	u8 sample_byte(u32 sample);
	wave_cell cell_at(u32 address, bool wide);
	static s32 delta_of(wave_cell c);
	u16 exponent_word(u32 address);
	void launch(int n);
	address_step advance(int n, address_step s, int mode) const;
	u32 seam(int n, u32 phase) const;
	void cross(int n, u32 address);
	void fill(int n, int consumer);
	s32 interpolate(int n, u32 phase, int gain) const;
	static s32 source_gain(s32 quarters, int gain);
	s32 source(int n, int gain);
	s32 filter(int n, int type, s32 sample);
	void service_ramps(int n);
	s32 amplitude(int n, s32 sample);
	void emit(int n, s32 output, s64 *mix, u64 &claimed) const;
	int structure(int n) const;
	void run_voice(int n, s64 *mix, u64 &claimed);
	void run_pair(int n, int kind, s64 *mix, u64 &claimed);
	void set_long(int n, int word, u32 value);
	void clear_memories();
	static bool write_only(int word);
	static bool answers_latch(int word);
	void pram_w(u16 data);
	u16 pram_r();
	void pram_step(bool write);

	int object() const { return m_regs[MODE] & (OBJECTS - 1); }

	void sync();
	static bool sixteen_bit(u16 address);
	void space_w(u16 address, u32 data);
	u32 space_r(u16 address) const;
	void row_changed(int n);
	void decode_row(int n);
	void decode_transfers();
	u32 ring_index(u16 address) const { return (m_dsp->cursor + address) & (RING_CELLS - 1); }
	u32 link_index(u16 address) const { return address < IBUS_LINK_STATIC ? (m_dsp->cursor + address) & (LINK_RING - 1) : address - IBUS_STATIC; }
	u32 eram_index(s32 offset) const { return (m_dsp->cursor + offset) & m_eram_mask; }
	void swap_work();
	void run_transfers();
	void return_w(u16 cell, s32 value, int order, bool later);
	void share_returns();
	s32 forwarded(const transfer &t, s32 value) const;
	void interpret();
	void interpret(int pc, int pending);
	void execute(const dsp_row &row, bool commit, bool predicate);
	bool condition(int code) const;

	static s32 clamp24(s64 value) { return s32(std::clamp<s64>(value, -0x80'0000, 0x7f'ffff)); }
	static s64 clamp28(s64 value) { return std::clamp<s64>(value, -0x800'0000, 0x7ff'ffff); }

	address_space_config m_wave_config;
	memory_access<32, 1, -1, ENDIANNESS_LITTLE>::specific m_wave;
	devcb_write_line m_int_callback;
	devcb_read64 m_switch_callback;
	devcb_write8 m_led_callback;
	devcb_write8 m_lcd_callback;
	devcb_write32 m_link_out_cb;
	devcb_read32 m_link_in_cb;
	devcb_write_line m_sync_cb;
	sound_stream *m_stream;
	emu_timer *m_scan_timer;
	emu_timer *m_stream_timer;

	u16 m_regs[0x100];
	u16 m_object_regs[MAX_OBJECTS][OBJECT_END - OBJECT_BASE];
	u32 m_cache[MAX_OBJECTS][CACHE_CELLS];
	u16 m_address;
	u16 m_high_latch;
	u16 m_bus_latch;
	u32 m_read_latch;
	bool m_run_pending;
	u16 m_row_stage[2];
	u16 m_fifo[FIFO_DEPTH];
	s32 m_fifo_write;
	s32 m_fifo_read;
	s32 m_scan_select;
	s32 m_scan_read;
	s32 m_scan_write;
	s32 m_led_select;
	u16 m_led[16];
	u16 m_scan[16];
	u64 m_switch_state;
	u64 m_switch_changed;
	u8 m_switch_index;
	u16 m_irq_enable;
	u16 m_irq_pending;
	u8 m_irq_voice[IRQ_REASONS];
	u64 m_irq_waiting[IRQ_REASONS][2];
	bool m_int_state;
	u64 m_run_mask[2];
	voice m_voices[MAX_OBJECTS];

	roland_xv_device *m_master;
	dsp_row m_rows[MAX_ROWS];
	int m_rows_end;
	std::unique_ptr<s32[]> m_eram;
	s32 *m_bank;
	s32 *m_bank_next;
	u64 m_bank_live;
	u8 m_threshold;
	u16 *m_tap_cell;
	s32 *m_tap_delay;
	u16 *m_tap_slot;
	u16 *m_late_cell;
	transfer m_transfers[2 * MAX_RECORDS];
	int m_transfer_count;
	bool m_transfers_stale;
	transfer m_tap_events[5 * TAPS];
	s32 m_fetched[MAX_RECORDS];
	s32 m_tap_fetched[TAPS][2];
	s16 m_return_order[2][WORK_CELLS];
	u16 m_io_transmit[IORAM_WORDS];
	int m_io_transmit_count;
	io_receive m_io_receive[IORAM_WORDS];
	int m_io_receive_count;
	int m_io_primary_count;
	s16 m_io_out[OUTPUTS];
	bool m_io_stale;
	std::unique_ptr<dsp_recompiler> m_recompiler;
	std::vector<std::unique_ptr<u8[]>> m_heap;
	s16 m_interp_weights[3][128];
};


class roland_wx_core_device : public roland_xv_device
{
public:
	static constexpr feature_type imperfect_features() { return feature::NONE; }

	static constexpr int ERAM_BITS = 21;
	static constexpr int WX_ADDRESS_BITS = 30;
	static constexpr u32 WX_ADDRESS_MASK = (u32(1) << WX_ADDRESS_BITS) - 1;
	static constexpr int DAC_PAIRS = 4;
	static constexpr int PINS = 5;
	static constexpr int INPUT_PIN = 4;
	static constexpr int RECORD_FRAMES = 32;
	static constexpr int RECORD_WORDS = 2 * RECORD_FRAMES;
	static constexpr int RECORD_UNITS = RECORD_WORDS / 4;
	static constexpr int RECORD_BLOCKS = 4;
	static constexpr int RECORD_CELL = 0x3e0;
	static constexpr int RECORD_CONTROLS = 6;
	static constexpr u32 RECORD_ENABLE = 1U << 29;
	static constexpr int OUTPUT_ENABLE = 0x44;

	roland_wx_core_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	auto record_callback() { return m_record_cb.bind(); }

	void set_shared(s32 *eram, u32 *link_next, roland_wx_core_device *peer, bool front) { m_eram_cells = eram; m_link_next = link_next; m_peer = peer; m_front = front; m_host_tag = front ? 0 : 0x400; }
	u32 record_word(offs_t offset, bool side_effects);
	u32 record_control_r(int reg) const { return m_record_control[reg]; }
	void record_control_w(int reg, u32 data);
	void synced_write(offs_t offset, u8 data) { sync(); write(offset, data); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void frame() override;
	virtual void serial_out() override;

private:
	void decode_pins();
	void record();

	roland_wx_core_device *m_peer;
	bool m_front;
	s16 m_pin_cell[PINS][2];
	u32 m_record_fill[RECORD_WORDS];
	u32 m_record_fifo[RECORD_BLOCKS][RECORD_WORDS];
	int m_record_count;
	int m_record_head;
	int m_record_blocks;
	int m_record_units;
	u32 m_record_control[RECORD_CONTROLS];
	devcb_write_line m_record_cb;
};

class roland_wx_device : public device_t, public device_memory_interface, public device_mixer_interface
{
public:
	enum { AS_WAVE = 0 };

	static constexpr int CORES = 2;
	static constexpr int WINDOW_BYTES = 0x200;

	roland_wx_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	auto int_callback() { return m_int_cb.bind(); }
	auto dreq_callback() { return m_dreq_cb.bind(); }

	// the sample SDRAM on the WX's bus, ending where a module begins
	void set_sample_sdram(u32 bytes) { subdevice<tc200e1005_device>("ba")->set_sdram(0x6000'0000 - bytes, bytes); }

	// the DIMM's storage, which the BA's registers 1 and 4 size and place
	void set_module(u32 *storage, u32 bytes) { m_ba->set_module(storage, bytes); }

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);

	// the 32-bit port on CS32: the BA's registers, the record port's control and the record port
	void cs32_map(address_map &map) ATTR_COLD;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual space_config_vector memory_space_config() const override ATTR_COLD;

private:
	static constexpr u32 SAMPLE_CELLS = 0x2000'0000;
	static constexpr u32 SAMPLE_BYTES = 0x4000'0000;

	static bool shared_word(int word);
	static bool arbitrated_word(int word);
	void core_wave_map(address_map &map) ATTR_COLD;
	u16 wave_r(offs_t offset) { return m_wave.read_word(offset); }
	void wave_w(offs_t offset, u16 data) { m_wave.write_word(offset, data); }
	u16 sample_r(offs_t offset);
	u32 record_r(offs_t offset);
	u32 record_control_r(offs_t offset);
	void record_control_w(offs_t offset, u32 data, u32 mem_mask = ~0);
	void core_int(int c, int state);
	u16 core_r(int c, int word);
	void core_w(int c, int word, u16 data);
	u16 front_r(int word);
	void acknowledge(u16 reasons);

	required_device_array<roland_wx_core_device, CORES> m_core;
	required_device<tc200e1005_device> m_ba;
	address_space_config m_wave_config;
	memory_access<32, 1, -1, ENDIANNESS_LITTLE>::specific m_wave;
	devcb_write_line m_int_cb;
	devcb_write_line m_dreq_cb;
	std::unique_ptr<s32[]> m_eram;
	std::unique_ptr<u32[]> m_link_next;
	bool m_int[CORES];
	s8 m_presented[roland_xv_device::IRQ_REASONS];
	u16 m_read_word;
	u8 m_write_high;
};

class roland_ssc_device : public roland_xv_device
{
public:
	static constexpr int SSC_ROWS = 0x800;
	static constexpr int SSC_ROW_BUDGET = 0x600;
	static constexpr int SSC_VOICES = 128;
	static constexpr int SSC_ERAM_BITS = 21;
	static constexpr u16 SSC_MIX = 0x240;
	static constexpr u16 SSC_STAGING = 0x280;
	static constexpr u16 SSC_OUT = 0x340;
	static constexpr int SSC_OUT_CELLS = 6;
	static constexpr u64 SSC_HIGH_STORES = (u64(1) << 0x1a) | (u64(1) << 0x1b);

	roland_ssc_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	u32 read(offs_t offset, u32 mem_mask = ~0);
	void write(offs_t offset, u32 data, u32 mem_mask = ~0);

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void serial_out() override;
	virtual void frame() override;

private:
	static int cell_word(int cell, bool &pair);
	u32 control_r(u32 off);
	void control_w(u32 off, u32 data);
	u32 port_r();
	void port_w(u32 data);

	std::unique_ptr<u32[]> m_control;
	std::unique_ptr<u32[]> m_extra;
	std::unique_ptr<u32[]> m_high;
	std::unique_ptr<u32[]> m_port_mem;
	u32 m_mask_long[4];
	bool m_mask_pending;
	u32 m_frames;
};

DECLARE_DEVICE_TYPE(ROLAND_XV, roland_xv_device)
DECLARE_DEVICE_TYPE(ROLAND_WX_CORE, roland_wx_core_device)
DECLARE_DEVICE_TYPE(ROLAND_WX, roland_wx_device)
DECLARE_DEVICE_TYPE(ROLAND_SSC, roland_ssc_device)

#endif // MAME_SOUND_ROLAND_XV_H
