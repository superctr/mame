// license:BSD-3-Clause
// copyright-holders:superctr
// Roland ESP, frames recompiled through UML

#include "emu.h"
#include "roland_esp.h"

#include "cpu/drcuml.h"
#include "cpu/drcumlsh.h"

#include "emuopts.h"

#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>


/*
 * The sequencing of both cores and of the external-memory controller does not depend on the data, so a frame is
 * planned from the state it starts in, clock by clock, a conditional jump forking the plan and ways reaching the same
 * state joining again, and the data is compiled along the plan.  What is compiled is a key: the program's words with
 * the fields the host rewrites left out, read at run time.  The open key leaves out every coefficient, shift and memory
 * field; the close key only those seen rewritten.  Frames with no code kept for them run on the interpreter.
 */

namespace {

using namespace uml;

constexpr size_t CACHE_SIZE = 16 * 1024 * 1024;
constexpr unsigned PROGRAMS = 12;
constexpr unsigned VARIANTS = 4;
constexpr unsigned EXITS = 4;
constexpr u32 SETTLE = 256;
constexpr u32 SETTLE_CLEARED = 1024;
constexpr u32 SETTLE_CLOSE = 8192;
enum { CLOSE, OPEN, KEYS };
constexpr unsigned RETRIES = 64;
constexpr int MAX_PATHS = 64;
constexpr int MAX_BLOCKS = 2048;
constexpr int MAX_EXITS = 256;
constexpr u32 MAX_CLOCKS = 32768;

constexpr u32 C_BITS = 0xff;
constexpr u32 SHIFT_BITS = 0x300;
constexpr u32 M_BITS = 0x3fc00;
constexpr u32 FIELD_BITS = 0xf800000;
constexpr u32 NONZERO = 0x80000000;

constexpr u8 LIVE_C = 1;
constexpr u8 LIVE_SHIFT = 2;
constexpr u8 LIVE_M = 4;
constexpr u8 LIVE_FIELD = 8;
constexpr u8 LIVE_ALL = 15;
constexpr u8 KEY_NOP = 0x10;
constexpr u8 KEY_MAYBE = 0x20;
constexpr unsigned SEEN_SHIFT = 4;

constexpr u64 BIAS = 4096;
constexpr u64 DEAD = BIAS - 1024;

enum : u16 { X_READ = 1, X_WRITE = 4, X_STORE = 16, X_MAYBE = 64, H_STORE = 256 };

constexpr s32 CONSTANTS[5] = { 0, 0x10, 0x400, 0x10000, 0x400000 };
constexpr u16 INPUT_CLOCKS[7][2] = { { 10, 0x62 }, { 26, 0x64 }, { 42, 0x66 }, { 378, 0x68 }, { 394, 0x6a }, { 410, 0x6c }, { 426, 0x6e } };
constexpr u8 SHIFTS[4] = { 7, 6, 5, 3 };

const uml::parameter T0 = I0;
const uml::parameter T1 = I1;
const uml::parameter T3 = I5;
const uml::parameter ACC_REGS[3] = { I2, I3, I4 };

// a 16-bit word's bytes in memory
constexpr unsigned LOW_BYTE = ENDIANNESS_NATIVE == ENDIANNESS_LITTLE ? 0 : 1;
constexpr unsigned HIGH_BYTE = 1 - LOW_BYTE;

constexpr u32 LABEL_BLOCK = 0x10000;
constexpr u32 LABEL_EXIT = 0x20000;
constexpr u32 LABEL_LOCAL = 0x30000;

} // anonymous namespace


class roland_esp_device::recompiler_impl : public roland_esp_device::recompiler
{
public:
	recompiler_impl(roland_esp_device &device);
	virtual ~recompiler_impl();

	virtual void *alloc_near(size_t bytes, size_t align) override;
	virtual void reset() override;
	virtual void word_changed(u32 index, u32 old, u32 data) override;
	virtual void patched(u32 index, u8 fields) override;
	virtual void registers_changed() override { m_stale = true; }
	virtual bool run_frame() override;

private:
	using dev = roland_esp_device;

	struct key_t
	{
		u32 word[2][PROGRAM_SIZE];
		u8 flags[2][PROGRAM_SIZE];
		u32 config[5];
	};

	// the sequencing state at a clock, compared as bytes
	struct sigma_t
	{
		u64 cycle;
		u64 next_command;
		u64 start[2];
		u64 commit;
		u8 active[2];
		u8 is_short[2];
		u8 mode[2];
		u8 deferred;
		u8 format;
		u16 pc[2];
		s16 jump_at[2];
		u16 jump_to[2];
		u16 gate_positive[2];
		u16 gate_negative[2];
		u8 head[2];
		u8 last_k[2];
		u8 last_transform[2];
		u8 sign_ready[2];
		u8 compare_pending[2];
		u8 spacing;
		// the controller's times set since the frame began: next_command, start[0], start[1], commit
		u8 set;
	};
	static_assert(sizeof(sigma_t) == 80, "sigma_t has no padding");

	struct entry_t
	{
		sigma_t s;
		u8 run[2];
		u8 clear[2];
		u8 conditional;
		u8 slots;
		u8 hold;
		u8 pad;
	};
	static_assert(sizeof(entry_t) == 88, "entry_t has no padding");

	struct exit_t
	{
		sigma_t s;
		u32 t;
	};

	struct variant_t;
	struct link_t
	{
		variant_t *to = nullptr;
		u32 gen = 0;
	};

	struct variant_t
	{
		code_handle *handle = nullptr;
		bool valid = false;
		u32 cache_gen = 0;
		entry_t entry{};
		u32 age = 0;
		u32 born = 0;
		std::vector<exit_t> exits;
		link_t link[EXITS];
	};

	struct program_t
	{
		std::unique_ptr<key_t> key;
		u32 hash = 0;
		u32 age = 0;
		bool failed = false;
		variant_t variant[VARIANTS];
	};

	// what the compiled code reads that is not the chip's state, near the cache
	struct near_state
	{
		u32 pos[2];
		u32 shared_pos;
		s32 tail_c[2][5];
		u32 tail_shift[2][5];
		u32 taken[2];
		u32 op;
		u32 a;
		u32 b;
	};

	struct lines_t
	{
		s32 ptick[2];
		s32 lastw[2][2];
		s16 clock[2][3];
	};

	struct block_t
	{
		sigma_t s;
		u16 t0;
		u16 t1;
		u8 sites;
		u8 x_out;
		u8 slot;
		s16 site_at[2];
		u16 site_to[2];
		s16 next[4];
	};

	struct path_t
	{
		sigma_t s;
		lines_t l;
		s16 block;
		u8 slot;
	};

	struct candidate_t
	{
		sigma_t s;
		s16 path;
		u8 outcome;
		s16 same;
		s16 count;
	};

	struct stub_t
	{
		code_label enter_high;
		code_label enter_low;
		code_label back;
		uml::parameter reg;
	};

	struct val_t
	{
		bool constant;
		s32 value;
		uml::parameter reg;
	};

	struct sink
	{
		drcuml_block *block = nullptr;
		instruction dummy;
		u32 count = 0;
		instruction &append() { count++; return block ? block->append() : dummy; }
	};

	static val_t constant(s32 v) { return val_t{ true, v, uml::parameter() }; }
	static val_t in(uml::parameter reg) { return val_t{ false, 0, reg }; }
	static uml::parameter operand(const val_t &v) { return v.constant ? uml::parameter(u64(u32(v.value))) : v.reg; }

	// the key
	static u32 mix(unsigned index, u32 word, u8 flags) { return u32(((u64(index) << 40 | u64(flags) << 32 | word) * 0x9e3779b97f4a7c15ULL) >> 32); }
	static u8 data_fields(unsigned n, const decoded &d);
	static u32 key_word(unsigned n, u32 word, u8 live, u8 &flags);
	static decoded key_decode(u32 word, u8 flags) { return (flags & KEY_NOP) ? dev::decode(0) : dev::decode(word | NONZERO); }
	void key_row(unsigned n, unsigned row);
	void key_all();
	void key_config(u32 config[5]) const;
	bool running(unsigned n) const;
	u8 rewritten(unsigned n, unsigned row, u8 fields);

	// a compile
	state &st() const { return *m_device.m_s; }
	uml::parameter acc(unsigned n, unsigned b) const { return m_acc_reg[n][b] >= 0 ? ACC_REGS[m_acc_reg[n][b]] : mem(&st().acc[n][b]); }
	code_label local() { return m_label++; }
	void load8(uml::parameter dst, const void *ptr) { UML_LOAD(m_b, dst, ptr, 0, SIZE_BYTE, SCALE_x1); }
	void loads8(uml::parameter dst, const void *ptr) { UML_LOADS(m_b, dst, ptr, 0, SIZE_BYTE, SCALE_x1); }
	void store8(void *ptr, uml::parameter src) { UML_STORE(m_b, ptr, 0, src, SIZE_BYTE, SCALE_x1); }
	void own(const val_t &v, uml::parameter reg);
	void saturate(uml::parameter reg);
	void emit_stubs();
	void settle(unsigned n, unsigned b);
	val_t delayed(unsigned n, unsigned b, bool real, uml::parameter tmp);
	val_t stored(unsigned n, unsigned b, uml::parameter tmp);
	void pipeline(unsigned n);
	void condition(unsigned n, bool compare);
	void idle(unsigned n);
	void place(unsigned n, unsigned row, unsigned m, bool live, bool shared, s32 *&base, uml::parameter &index);
	val_t read_cell(unsigned n, unsigned row, unsigned m, bool live, uml::parameter dst);
	void store_cell(unsigned n, unsigned row, unsigned m, bool live, const val_t &v);
	void x_write(unsigned n, unsigned row, const val_t &x, bool maybe);
	void x_read(unsigned n) { if (m_plan) m_x |= X_READ << n; }
	void coefficient(u32 index, u32 kind, uml::parameter reg);
	void publish(unsigned n, const decoded &d);
	bool field_live() const;
	u32 field_value() const;
	static void eram_event(void *param, u32 op, u32 a, u32 b);
	static void tested_event(void *param, u32 op, u32 a, u32 b);
	void eram_emit(u32 op, u32 a, u32 b);
	void pack();
	void offset_flush();
	void var_settle();
	void eram_cell(uml::parameter address);
	void formed(u32 flags);
	void low_byte(u32 flags);
	void high_byte(u32 flags);
	void control(bool accept, bool transfer);
	static int fetch(const sigma_t &s, unsigned n);
	void stall(unsigned n);
	val_t multiply(const val_t &x, bool y_live, s32 y, bool shift_live, const void *shift_at, unsigned shift, uml::parameter dst);
	void accumulate(unsigned n, unsigned b, bool replace, const val_t &p);
	void jump(unsigned n, u32 word, const decoded &d);
	void execute(unsigned n, unsigned row, u32 word, const decoded &d, u8 flags);
	void step(unsigned n, unsigned row);
	void tail(unsigned n, u32 t);
	void receive(u32 word);
	void clock();
	static void lines_begin(lines_t &l);
	int find_exit(const sigma_t &s, u32 t);
	int new_block(const sigma_t &s, u32 t, unsigned slot);
	bool plan(const entry_t &entry);
	void emit(code_handle &handle);
	void go(const block_t &b, unsigned outcome, int index, bool last);
	enum { COMPILED, RETRY, FAILED };
	int compile_variant(unsigned which, variant_t &v, const entry_t &entry);

	// the programs kept
	void flush();
	void drop_variant(variant_t &v);
	void drop_program(program_t &p);
	void current_entry(entry_t &e) const;
	bool select_program(unsigned which, bool add);
	variant_t *select_variant(unsigned which, const entry_t &entry, bool add);
	variant_t *select_code();
	bool valid(const variant_t &v) const { return v.valid && v.cache_gen == m_cache_gen; }
	void apply_exit(const variant_t &v, const exit_t &x);
	void turn_lines(unsigned n, unsigned by);
	bool compiled_frame();
	bool verify_frame();

	// called from the code
	static void rotate_callback(void *param);
	static void formed_callback(void *param);
	static void data_callback(void *param);

	roland_esp_device &m_device;
	std::unique_ptr<drcuml_state> m_drcuml;
	near_state *m_near;
	bool m_verify;
	bool m_eager;
	u32 m_cache_gen;

	// the keys and the fields the host rewrites
	std::unique_ptr<key_t> m_key[KEYS];
	decoded m_row[KEYS][2][PROGRAM_SIZE];
	u8 m_patched[2][PROGRAM_SIZE];
	u8 m_fixed[2][PROGRAM_SIZE];
	u32 m_hash[KEYS];
	u32 m_changed_at[KEYS];
	u32 m_registers_at;
	u8 m_registers[8];
	int m_live[KEYS];
	u32 m_clock;
	u32 m_gen;
	variant_t *m_next;
	variant_t *m_last;
	u8 m_last_exit;
	bool m_better;
	u32 m_better_at;
	bool m_dirty;
	bool m_stale;
	u32 m_frames;
	program_t m_program[PROGRAMS];
	program_t m_idle;
	std::vector<code_handle *> m_free_handles;
	u64 m_entry_cycle;
	u8 m_entry_head[2];

	// counts
	u32 m_compiles;
	u32 m_frames_compiled;
	u32 m_frames_left;
	u32 m_frames_interpreted;

	// the compile under way
	sink m_b;
	bool m_plan;
	const decoded (*m_rows)[PROGRAM_SIZE];
	const u8 (*m_flags)[PROGRAM_SIZE];
	const u32 (*m_words)[PROGRAM_SIZE];
	sigma_t m_sigma;
	u32 m_t;
	u32 m_frame;
	u32 m_decode_end;
	u32 m_rotation_clock;
	bool m_serial;
	u8 m_run[2];
	u8 m_clear[2];
	u8 m_conditional;
	u8 m_slots;
	u8 m_hold;
	int m_acc_reg[2][2];
	lines_t m_l;
	bool m_wide[2][2];
	u32 m_t1;
	unsigned m_slot;
	int m_ctl_row;
	bool m_ctl_tested;
	u16 m_x;
	u8 m_site;
	s16 m_site_at[2];
	u16 m_site_to[2];
	bool m_feedback;
	bool m_offset_known;
	u32 m_offset;
	bool m_var_fresh;
	u32 m_var_mask;
	code_label m_label;
	std::vector<block_t> m_blocks;
	std::vector<exit_t> m_exits;
	u32 m_clocks;
	path_t m_paths[MAX_PATHS];
	int m_path_count;
	candidate_t m_cand[4 * MAX_PATHS];
	std::vector<u16> m_xrec;
	std::vector<stub_t> m_stubs;

	// the verify mode
	std::unique_ptr<state> m_before;
	std::unique_ptr<state> m_expect;
	std::vector<u8> m_dint_interpreted;
	std::vector<u8> m_dint_compiled;
	std::vector<eram_write> m_eram_interpreted;
	std::vector<eram_write> m_eram_compiled;
	std::vector<std::pair<size_t, const char *>> m_fields;
	std::vector<u16> m_shadow;
	std::vector<s32> m_shadow_raw;
	u32 m_verified;
	void describe_fields();
	[[noreturn]] void verify_failed(const char *what, u32 index, s64 got, s64 want, bool compiled);
};


std::unique_ptr<roland_esp_device::recompiler> roland_esp_device::recompiler::create(roland_esp_device &device)
{
	if (!device.machine().options().drc())
		return nullptr;
	return std::make_unique<recompiler_impl>(device);
}


roland_esp_device::recompiler_impl::recompiler_impl(roland_esp_device &device)
	: m_device(device)
	, m_near(nullptr)
	, m_verify(getenv("ESP_DRC_VERIFY") != nullptr)
	, m_eager(getenv("ESP_DRC_EAGER") != nullptr)
	, m_cache_gen(0)
	, m_hash{ 0, 0 }
	, m_changed_at{ 0, 0 }
	, m_registers_at(0)
	, m_registers{ 0 }
	, m_live{ -1, -1 }
	, m_clock(0)
	, m_gen(1)
	, m_next(nullptr)
	, m_last(nullptr)
	, m_last_exit(0)
	, m_better(false)
	, m_better_at(0)
	, m_dirty(true)
	, m_stale(true)
	, m_frames(0)
	, m_entry_cycle(0)
	, m_compiles(0)
	, m_frames_compiled(0)
	, m_frames_left(0)
	, m_frames_interpreted(0)
	, m_plan(false)
	, m_label(LABEL_LOCAL)
{
	m_drcuml = std::make_unique<drcuml_state>(device, CACHE_SIZE);
	m_drcuml->initialize(0, 1, 1, 0, 0);
	m_near = m_drcuml->cache_alloc_near<near_state>();
	*m_near = near_state();
	for (unsigned i = 0; i < KEYS; i++)
	{
		m_key[i] = std::make_unique<key_t>();
		memset(m_key[i]->word, 0, sizeof(m_key[i]->word));
		memset(m_key[i]->flags, 0xff, sizeof(m_key[i]->flags));
		memset(m_key[i]->config, 0, sizeof(m_key[i]->config));
	}
	memset(m_patched, 0, sizeof(m_patched));
	memset(m_fixed, 0, sizeof(m_fixed));
	for (program_t &p : m_program)
	{
		p.key = std::make_unique<key_t>();
		for (variant_t &v : p.variant)
			v.handle = m_drcuml->handle_alloc("esp_frame");
	}
	for (variant_t &v : m_idle.variant)
		v.handle = m_drcuml->handle_alloc("esp_idle");
	m_xrec.resize(MAX_PATHS * ROWS);
	m_blocks.reserve(MAX_BLOCKS);
	m_exits.reserve(MAX_EXITS);
}

roland_esp_device::recompiler_impl::~recompiler_impl()
{
	if (getenv("ESP_DRC_STATS"))
		osd_printf_info("%s: %u compiles, %u frames compiled (%u left early), %u interpreted\n", m_device.tag(), m_compiles, m_frames_compiled, m_frames_left, m_frames_interpreted);
}

//-------------------------------------------------
//  the key
//-------------------------------------------------

u8 roland_esp_device::recompiler_impl::data_fields(unsigned n, const decoded &d)
{
	const u8 field = n ? LIVE_FIELD : 0;
	const bool constant_m = d.m >= 1 && d.m <= 4;
	switch (d.op)
	{
	case MAC: case COMPARE: case INVERT:
		return field | LIVE_C | LIVE_SHIFT | (constant_m ? 0 : LIVE_M);
	case STORE_SAT: case STORE_RAW: case STORE_RECT: case FOLD_POS: case FOLD_NEG: case SHARED_STORE_ADD:
		return field | LIVE_C | LIVE_SHIFT | LIVE_M;
	case SHARED_READ:
		return field | LIVE_C | LIVE_M;
	case SHARED_STORE:
		return field | LIVE_C | (constant_m ? 0 : LIVE_M);
	case MUL_K:
		return field | LIVE_SHIFT | (((u8(d.c) & 4) || !constant_m) ? LIVE_M : 0);
	case SPECIAL:
		return field | (d.sub <= SP_JUMP ? 0 : LIVE_C | LIVE_SHIFT);
	default:
		return field;
	}
}

u32 roland_esp_device::recompiler_impl::key_word(unsigned n, u32 word, u8 live, u8 &flags)
{
	const decoded d = dev::decode(word | NONZERO);
	u32 mask = ~u32(0);
	live &= data_fields(n, d);
	if (live & LIVE_C)
		mask &= ~C_BITS;
	if (live & LIVE_SHIFT)
		mask &= ~SHIFT_BITS;
	if (live & LIVE_M)
		mask &= ~M_BITS;
	if (live & LIVE_FIELD)
		mask &= ~FIELD_BITS;
	flags = live | ((word & mask) ? 0 : live ? KEY_MAYBE : KEY_NOP);
	return word & mask;
}

void roland_esp_device::recompiler_impl::key_row(unsigned n, unsigned row)
{
	const unsigned index = n * PROGRAM_SIZE + row;
	const u8 seen = m_patched[n][row] & LIVE_ALL;
	for (unsigned i = 0; i < KEYS; i++)
	{
		key_t &key = *m_key[i];
		u8 flags;
		const u8 live = (i == OPEN ? seen | LIVE_C | LIVE_SHIFT | LIVE_FIELD : seen) & ~m_fixed[n][row];
		const u32 word = key_word(n, st().words[n][row], live, flags);
		if (word == key.word[n][row] && flags == key.flags[n][row])
			continue;
		m_hash[i] ^= mix(index, key.word[n][row], key.flags[n][row]) ^ mix(index, word, flags);
		key.word[n][row] = word;
		key.flags[n][row] = flags;
		m_row[i][n][row] = key_decode(word, flags);
		m_changed_at[i] = m_frames;
		m_live[i] = -1;
		m_gen++;
		m_next = m_last = nullptr;
	}
}

void roland_esp_device::recompiler_impl::key_all()
{
	for (unsigned n = 0; n < 2; n++)
		for (unsigned row = 0; row < PROGRAM_SIZE; row++)
			key_row(n, row);
}

void roland_esp_device::recompiler_impl::key_config(u32 config[5]) const
{
	config[0] = m_device.m_frame;
	config[1] = m_device.m_rotation_clock;
	config[2] = m_device.m_serial_connected | (u32(m_device.m_eram_fitted) << 1);
	config[3] = m_device.m_eram_mask;
	config[4] = 0;
}

bool roland_esp_device::recompiler_impl::running(unsigned n) const
{
	const state &s = st();
	const bool runs = n ? BIT(s.reg[4], 7) : BIT(s.reg[4], 6) && !BIT(s.reg[2], 0);
	return runs && !BIT(s.reg[2], 6) && !BIT(s.reg[5], 5 + n);
}

u8 roland_esp_device::recompiler_impl::rewritten(unsigned n, unsigned row, u8 fields)
{
	u8 &p = m_patched[n][row];
	const u8 now = fields & (p >> SEEN_SHIFT) & ~p;
	p |= now | (fields << SEEN_SHIFT);
	return now;
}

void roland_esp_device::recompiler_impl::word_changed(u32 index, u32 old, u32 data)
{
	const unsigned n = BIT(index, 10), row = index & 0x3ff;
	const u32 diff = old ^ data;
	if (diff & ~(C_BITS | SHIFT_BITS | M_BITS | FIELD_BITS))
		m_patched[n][row] = 0;
	else if (old && data && running(n))
		rewritten(n, row, ((diff & C_BITS) ? LIVE_C : 0) | ((diff & SHIFT_BITS) ? LIVE_SHIFT : 0)
				| ((diff & M_BITS) ? LIVE_M : 0) | ((diff & FIELD_BITS) ? LIVE_FIELD : 0));
	key_row(n, row);
}

void roland_esp_device::recompiler_impl::patched(u32 index, u8 fields)
{
	const unsigned n = BIT(index, 10), row = index & 0x3ff;
	if (running(n) && rewritten(n, row, fields))
		key_row(n, row);
}

//-------------------------------------------------
//  values and the delay lines
//-------------------------------------------------

void roland_esp_device::recompiler_impl::own(const val_t &v, uml::parameter reg)
{
	if (v.constant)
		UML_MOV(m_b, reg, u32(v.value));
	else if (!(v.reg == reg))
		UML_MOV(m_b, reg, v.reg);
}

// reg = clamp(reg, -2^23, 2^23 - 1), the clamp out of the way
void roland_esp_device::recompiler_impl::saturate(uml::parameter reg)
{
	const stub_t stub{ local(), local(), local(), reg };
	UML_CMP(m_b, reg, 0x7fffff);
	UML_JMPc(m_b, COND_G, stub.enter_high);
	UML_CMP(m_b, reg, u32(-0x800000));
	UML_JMPc(m_b, COND_L, stub.enter_low);
	UML_LABEL(m_b, stub.back);
	m_stubs.push_back(stub);
}

void roland_esp_device::recompiler_impl::emit_stubs()
{
	for (const stub_t &stub : m_stubs)
	{
		UML_LABEL(m_b, stub.enter_high);
		UML_MOV(m_b, stub.reg, 0x7fffff);
		UML_JMP(m_b, stub.back);
		UML_LABEL(m_b, stub.enter_low);
		UML_MOV(m_b, stub.reg, u32(-0x800000));
		UML_JMP(m_b, stub.back);
	}
	m_stubs.clear();
}

// an accumulator's register to its 30 bits
void roland_esp_device::recompiler_impl::settle(unsigned n, unsigned b)
{
	if (m_wide[n][b])
	{
		UML_SHL(m_b, acc(n, b), acc(n, b), 2);
		UML_SAR(m_b, acc(n, b), acc(n, b), 2);
	}
	m_wide[n][b] = false;
}

// the accumulator as it was three steps ago: zero where the core's outputs are cleared (unless `real`)
roland_esp_device::recompiler_impl::val_t roland_esp_device::recompiler_impl::delayed(unsigned n, unsigned b, bool real, uml::parameter tmp)
{
	if (!real && m_clear[n])
		return constant(0);
	if (m_l.lastw[n][b] <= m_l.ptick[n] - 3)
	{
		settle(n, b);
		return in(acc(n, b));
	}
	const int stored_at = m_l.clock[n][m_l.ptick[n] % 3];
	if (m_plan && stored_at >= 0)
		m_xrec[m_slot * ROWS + stored_at] |= H_STORE << (n * 2 + b);
	UML_MOV(m_b, tmp, mem(&st().history[n][b][m_sigma.head[n]]));
	return in(tmp);
}

roland_esp_device::recompiler_impl::val_t roland_esp_device::recompiler_impl::stored(unsigned n, unsigned b, uml::parameter tmp)
{
	const val_t v = delayed(n, b, false, tmp);
	if (v.constant)
		return constant(dev::saturate(v.value));
	own(v, tmp);
	saturate(tmp);
	return in(tmp);
}

// a step's end: an accumulator goes into its line where a read three steps on takes it from there, and in a block's
// last clocks, so the lines in memory are whole at its end
void roland_esp_device::recompiler_impl::pipeline(unsigned n)
{
	const unsigned h = m_sigma.head[n];
	for (unsigned b = 0; b < 2; b++)
		if (!m_plan && ((m_x & (H_STORE << (n * 2 + b))) || m_t + 3 >= m_t1))
		{
			settle(n, b);
			UML_MOV(m_b, mem(&st().history[n][b][h]), acc(n, b));
		}
	m_sigma.head[n] = h == 2 ? 0 : h + 1;
	m_l.clock[n][m_l.ptick[n] % 3] = m_t;
	m_l.ptick[n]++;
}

// the compare's windows are the plan's; the sign it takes is the code's
void roland_esp_device::recompiler_impl::condition(unsigned n, bool compare)
{
	sigma_t &s = m_sigma;
	if (!(compare || s.compare_pending[n] || s.gate_positive[n] || s.gate_negative[n] || s.sign_ready[n]))
		return;
	s.gate_positive[n] >>= 1;
	s.gate_negative[n] >>= 1;
	const u8 ready = s.sign_ready[n];
	if (ready & 1)
	{
		load8(T0, &st().sign_value[n]);
		UML_AND(m_b, T0, T0, 1);
		store8(&st().negative[n], T0);
	}
	s.sign_ready[n] >>= 1;
	if (ready)
	{
		load8(T0, &st().sign_value[n]);
		UML_SHR(m_b, T0, T0, 1);
		store8(&st().sign_value[n], T0);
	}
	if (s.compare_pending[n])
	{
		s.sign_ready[n] |= 4;
		// bit 29 is the sign whether or not the register is wrapped
		UML_SHR(m_b, T0, acc(n, 0), 27);
		UML_AND(m_b, T0, T0, 4);
		load8(T1, &st().sign_value[n]);
		UML_OR(m_b, T0, T0, T1);
		store8(&st().sign_value[n], T0);
		s.gate_positive[n] |= 0x018;
		s.gate_negative[n] |= 0x1e0;
	}
	s.compare_pending[n] = compare;
}

void roland_esp_device::recompiler_impl::idle(unsigned n)
{
	condition(n, false);
	m_sigma.last_k[n] = 0;
	pipeline(n);
}

//-------------------------------------------------
//  the memories
//-------------------------------------------------

// a cell's or shared word's index into T1: at m, or at the m `ops` holds for the row
void roland_esp_device::recompiler_impl::place(unsigned n, unsigned row, unsigned m, bool live, bool shared, s32 *&base, uml::parameter &index)
{
	const uml::parameter pos = mem(shared ? &m_near->shared_pos : &m_near->pos[n]);
	s32 *const memory = shared ? st().shared : st().cells[n];
	if (live)
	{
		load8(T1, &st().ops[n][row].m);
		UML_ADD(m_b, T1, T1, pos);
		base = memory;
		index = T1;
	}
	else
	{
		base = memory + m;
		index = pos;
	}
}

// the operand a word takes from its cell, or the constant m 1-4 names
roland_esp_device::recompiler_impl::val_t roland_esp_device::recompiler_impl::read_cell(unsigned n, unsigned row, unsigned m, bool live, uml::parameter dst)
{
	if (!live && m >= 1 && m <= 4)
		return constant(CONSTANTS[m]);
	s32 *base;
	uml::parameter index;
	place(n, row, m, live, false, base, index);
	UML_LOAD(m_b, dst, base, index, SIZE_DWORD, SCALE_x4);
	return in(dst);
}

void roland_esp_device::recompiler_impl::store_cell(unsigned n, unsigned row, unsigned m, bool live, const val_t &v)
{
	if (m_clear[n])
		return;
	s32 *base;
	uml::parameter index;
	place(n, row, m, live, false, base, index);
	UML_STORE(m_b, base, index, operand(v), SIZE_DWORD, SCALE_x4);
}

// a write of the last operand: stored where a read, or the code's end, comes before the next write; by a word that
// may be a NOP (`maybe`), only while it is not one
void roland_esp_device::recompiler_impl::x_write(unsigned n, unsigned row, const val_t &x, bool maybe)
{
	if (!m_plan && (m_x & (X_STORE << n)))
	{
		code_label nop = 0;
		if (maybe)
		{
			nop = local();
			load8(T3, &st().ops[n][row].op);
			UML_CMP(m_b, T3, NOP);
			UML_JMPc(m_b, COND_E, nop);
		}
		UML_MOV(m_b, mem(&st().last_x[n]), operand(x));
		if (maybe)
			UML_LABEL(m_b, nop);
	}
	if (m_plan)
		m_x |= (maybe ? X_MAYBE : X_WRITE) << n;
}

//-------------------------------------------------
//  the coefficient registers
//-------------------------------------------------

// register `index` with a transform, into `reg`
void roland_esp_device::recompiler_impl::coefficient(u32 index, u32 kind, uml::parameter reg)
{
	if (index == 6)
	{
		UML_SHL(m_b, reg, mem(&st().eram.var), 11);
		UML_AND(m_b, reg, reg, 0x7fffff);
	}
	else
		UML_MOV(m_b, reg, mem(&st().k[index == 7 ? 5 : index]));
	if (kind == 0x08)
		UML_XOR(m_b, reg, reg, ~u32(0));
	else if (kind == 0x10)
	{
		// v >= 0 ? ~v & 7fffff : ~(v & 7fffff)
		UML_MOV(m_b, T3, reg);
		UML_AND(m_b, reg, reg, 0x7fffff);
		UML_XOR(m_b, reg, reg, ~u32(0));
		UML_TEST(m_b, T3, 0x80000000);
		const code_label negative = local();
		UML_JMPc(m_b, COND_NZ, negative);
		UML_AND(m_b, reg, reg, 0x7fffff);
		UML_LABEL(m_b, negative);
	}
}

void roland_esp_device::recompiler_impl::publish(unsigned n, const decoded &d)
{
	if (!BIT(d.k_writers, n))
		return;
	const val_t v = stored(n, d.k_from_b, T0);
	UML_MOV(m_b, mem(&st().k[d.k_index]), operand(v));
}

//-------------------------------------------------
//  the external memory
//-------------------------------------------------

// whether the field the controller takes this clock is read at run time
bool roland_esp_device::recompiler_impl::field_live() const
{
	return m_ctl_row >= 0 && (m_flags[1][m_ctl_row] & LIVE_FIELD) && !m_ctl_tested;
}

u32 roland_esp_device::recompiler_impl::field_value() const
{
	if (m_ctl_row < 0 || field_live())
		return 0;
	return m_ctl_tested ? st().ops[1][m_ctl_row].field : m_rows[1][m_ctl_row].field;
}

void roland_esp_device::recompiler_impl::eram_event(void *param, u32 op, u32 a, u32 b)
{
	static_cast<recompiler_impl *>(param)->eram_emit(op, a, b);
}

void roland_esp_device::recompiler_impl::tested_event(void *param, u32 op, u32 a, u32 b)
{
	if (op == ERAM_TESTED)
		*static_cast<bool *>(param) = true;
}

void roland_esp_device::recompiler_impl::eram_emit(u32 op, u32 a, u32 b)
{
	state &s = st();
	switch (op)
	{
	case ERAM_TESTED:
		return;
	case ERAM_VAR_CLEAR:
		m_offset_known = true;
		m_offset = 0;
		m_var_fresh = true;
		m_var_mask = 0;
		return;
	case ERAM_VAR_ADD:
		m_var_mask |= (u32(0x1f) << (5 * a)) & 0x3ffff;
		if (!field_live())
		{
			if (m_offset_known)
				m_offset += field_value() << (5 * a);
			else if (field_value())
				UML_ADD(m_b, mem(&s.ctl.offset), mem(&s.ctl.offset), field_value() << (5 * a));
			return;
		}
		offset_flush();
		load8(T0, &s.ops[1][m_ctl_row].field);
		if (a)
			UML_SHL(m_b, T0, T0, 5 * a);
		UML_ADD(m_b, mem(&s.ctl.offset), mem(&s.ctl.offset), T0);
		return;
	case ERAM_FORMED:
		if (((b >> ERAM_FORMAT_SHIFT) & 3) >= 2)
			formed(b);
		else
		{
			offset_flush();
			var_settle();
			UML_MOV(m_b, mem(&m_near->b), b);
			UML_CALLC(m_b, formed_callback, this);
		}
		if (b & ERAM_START)
		{
			m_offset_known = true;
			m_offset = 0;
			if (b & ERAM_DEFERRED)
			{
				if (field_live())
				{
					m_offset_known = false;
					load8(T0, &s.ops[1][m_ctl_row].field);
					UML_MOV(m_b, mem(&s.ctl.offset), T0);
				}
				else
					m_offset = field_value();
			}
			m_var_fresh = true;
			m_var_mask = (b & ERAM_DEFERRED) ? 0x1f : 0;
		}
		return;
	case ERAM_LOW:
		low_byte(b);
		return;
	case ERAM_HIGH_BYTE:
		high_byte(b);
		return;
	default:
		UML_MOV(m_b, mem(&m_near->op), op);
		UML_MOV(m_b, mem(&m_near->a), a);
		UML_MOV(m_b, mem(&m_near->b), b);
		UML_CALLC(m_b, data_callback, this);
		return;
	}
}

// the block-float code of the value in T0 (changed) into T1
void roland_esp_device::recompiler_impl::pack()
{
	UML_SHL(m_b, T0, T0, 8);
	UML_SAR(m_b, T0, T0, 8);
	UML_SAR(m_b, T1, T0, 31);
	UML_XOR(m_b, T1, T1, T0);
	UML_LZCNT(m_b, T1, T1);
	UML_SUB(m_b, T1, 16, T1);
	UML_SAR(m_b, T1, T1, 1);
	UML_CMP(m_b, T1, 0);
	UML_MOVc(m_b, COND_L, T1, 0);
	UML_ADD(m_b, T3, T1, T1);
	UML_ADD(m_b, T3, T3, 4);
	UML_SAR(m_b, T0, T0, T3);
	UML_AND(m_b, T0, T0, 0x3fff);
	UML_SHL(m_b, T1, T1, 14);
	UML_OR(m_b, T1, T1, T0);
}

// an external memory address in `address` to the word's index
void roland_esp_device::recompiler_impl::eram_cell(uml::parameter address)
{
	UML_AND(m_b, address, address, m_device.m_eram_mask);
}

// the offset into ctl.offset, where it is known only to the compile
void roland_esp_device::recompiler_impl::offset_flush()
{
	if (!m_offset_known)
		return;
	UML_MOV(m_b, mem(&st().ctl.offset), m_offset);
	m_offset_known = false;
}

// the variable offset's bits owed into var_next
void roland_esp_device::recompiler_impl::var_settle()
{
	state &s = st();
	if (m_var_mask)
	{
		UML_SHR(m_b, T0, mem(&s.eram.var), 12);
		UML_AND(m_b, T0, T0, m_var_mask);
		if (m_var_fresh)
			UML_MOV(m_b, mem(&s.eram.var_next), T0);
		else
			UML_OR(m_b, mem(&s.eram.var_next), mem(&s.eram.var_next), T0);
	}
	else if (m_var_fresh)
		UML_MOV(m_b, mem(&s.eram.var_next), 0);
	m_var_fresh = false;
	m_var_mask = 0;
}

// the address formed, block-float formats
void roland_esp_device::recompiler_impl::formed(u32 flags)
{
	state &s = st();
	u16 *const eram = m_device.m_eram.get();
	const bool fitted = m_device.m_eram_fitted;
	// the write latch's copy and its code
	UML_MOV(m_b, T0, mem(&s.eram.write_latch));
	UML_MOV(m_b, mem(&s.eram.write_latch_next), T0);
	pack();
	UML_STORE(m_b, &s.eram.write_code_next, 0, T1, SIZE_WORD, SCALE_x1);
	if (flags & ERAM_WRITE)
	{
		UML_LOAD(m_b, T0, &s.eram.read_code, 0, SIZE_WORD, SCALE_x1);
		UML_AND(m_b, T0, T0, 0xff00);
		UML_AND(m_b, T1, T1, 0x00ff);
		UML_OR(m_b, T0, T0, T1);
		UML_STORE(m_b, &s.eram.read_code, 0, T0, SIZE_WORD, SCALE_x1);
	}
	// the address from the offset, the high flag and the variable offset, into T1
	if (flags & ERAM_VARIABLE)
		var_settle();
	if (m_offset_known)
	{
		const u32 offset = m_offset;
		if (flags & ERAM_VARIABLE)
		{
			u32 absolute = 0;
			for (unsigned bit = 0; bit < 20; bit += 5)
				if (BIT(offset, bit))
					absolute |= 0x1f << bit;
			UML_AND(m_b, T1, mem(&s.eram.pos), ~absolute);
			UML_ADD(m_b, T1, T1, mem(&s.eram.var_next));
			UML_ADD(m_b, T1, T1, BIT(offset, 1) + ((offset & 0x100) << 10));
			UML_MOV(m_b, mem(&s.ctl.high), offset & 0x100);
		}
		else
		{
			UML_SHL(m_b, T1, mem(&s.ctl.high), 10);
			UML_ADD(m_b, T1, T1, mem(&s.eram.pos));
			if (offset & 0x3ffff)
				UML_ADD(m_b, T1, T1, offset & 0x3ffff);
		}
	}
	else
	{
		UML_MOV(m_b, T0, mem(&s.ctl.offset));
		if (flags & ERAM_VARIABLE)
		{
			UML_AND(m_b, T1, T0, 0x100);
			UML_MOV(m_b, mem(&s.ctl.high), T1);
			UML_AND(m_b, T1, T0, 0x8421);
			UML_MULSLW(m_b, T1, T1, 0x1f);
			UML_XOR(m_b, T1, T1, ~u32(0));
			UML_AND(m_b, T1, T1, mem(&s.eram.pos));
			UML_ADD(m_b, T1, T1, mem(&s.eram.var_next));
			UML_SHR(m_b, T0, T0, 1);
			UML_AND(m_b, T0, T0, 1);
			UML_ADD(m_b, T1, T1, T0);
		}
		else
		{
			UML_AND(m_b, T1, T0, 0x3ffff);
			UML_ADD(m_b, T1, T1, mem(&s.eram.pos));
		}
		UML_SHL(m_b, T0, mem(&s.ctl.high), 10);
		UML_ADD(m_b, T1, T1, T0);
	}
	UML_AND(m_b, T1, T1, 0x7ffff);
	if (flags & ERAM_TRANSFER)
	{
		UML_MOV(m_b, mem(&s.eram.address), T1);
		UML_MOV(m_b, mem(&s.eram.low_address), T1);
	}
	else
	{
		UML_AND(m_b, T0, mem(&s.eram.address), ~u32(0x1ff));
		UML_MOV(m_b, mem(&s.eram.address), T1);
		UML_AND(m_b, T1, T1, 0x1ff);
		UML_OR(m_b, T1, T1, T0);
		UML_MOV(m_b, mem(&s.eram.low_address), T1);
	}
	if (!(flags & ERAM_WRITE))
	{
		if (fitted)
		{
			eram_cell(T1);
			UML_LOAD(m_b, T0, eram, T1, SIZE_WORD, SCALE_x2);
		}
		else
			UML_MOV(m_b, T0, 0);
		if (flags & ERAM_SHORT)
		{
			UML_SHR(m_b, T0, T0, 8);
			UML_MULSLW(m_b, T0, T0, 0x101);
		}
		UML_STORE(m_b, &s.eram.read_code_next, 0, T0, SIZE_WORD, SCALE_x1);
		if ((flags & ERAM_GAP) || (flags & ERAM_SHORT))
		{
			UML_LOAD(m_b, T1, &s.eram.read_code, 0, SIZE_WORD, SCALE_x1);
			UML_AND(m_b, T1, T1, 0xff00);
			UML_AND(m_b, T0, T0, 0x00ff);
			UML_OR(m_b, T1, T1, T0);
			UML_STORE(m_b, &s.eram.read_code, 0, T1, SIZE_WORD, SCALE_x1);
		}
	}
}

void roland_esp_device::recompiler_impl::low_byte(u32 flags)
{
	state &s = st();
	u16 *const eram = m_device.m_eram.get();
	if (!(flags & ERAM_WRITE))
	{
		UML_LOAD(m_b, T0, &s.eram.read_code_next, 0, SIZE_WORD, SCALE_x1);
		UML_AND(m_b, T0, T0, 0xff);
		UML_MULSLW(m_b, T0, T0, 0x101);
		UML_STORE(m_b, &s.eram.read_code, 0, T0, SIZE_WORD, SCALE_x1);
		return;
	}
	if ((flags & ERAM_TRANSFER) && m_device.m_eram_fitted)
	{
		UML_MOV(m_b, T1, mem(&s.eram.low_address));
		eram_cell(T1);
		UML_LOAD(m_b, T0, eram, T1, SIZE_WORD, SCALE_x2);
		UML_AND(m_b, T0, T0, 0xff00);
		UML_LOAD(m_b, T3, &s.eram.write_code_next, LOW_BYTE, SIZE_BYTE, SCALE_x1);
		UML_OR(m_b, T0, T0, T3);
		UML_STORE(m_b, eram, T1, T0, SIZE_WORD, SCALE_x2);
	}
	UML_MOV(m_b, T0, mem(&s.eram.write_latch));
	pack();
	UML_STORE(m_b, &s.eram.read_code, 0, T1, SIZE_WORD, SCALE_x1);
	UML_SHR(m_b, T1, T1, 8);
	UML_STORE(m_b, &s.eram.write_code_next, HIGH_BYTE, T1, SIZE_BYTE, SCALE_x1);
}

void roland_esp_device::recompiler_impl::high_byte(u32 flags)
{
	if (!(flags & ERAM_TRANSFER))
		return;
	state &s = st();
	u16 *const eram = m_device.m_eram.get();
	const bool fitted = m_device.m_eram_fitted;
	if (!(flags & ERAM_WRITE))
	{
		if (fitted)
		{
			UML_MOV(m_b, T1, mem(&s.eram.address));
			eram_cell(T1);
			UML_LOAD(m_b, T0, eram, T1, SIZE_WORD, SCALE_x2);
			UML_AND(m_b, T0, T0, 0xff00);
		}
		else
			UML_MOV(m_b, T0, 0);
		UML_LOAD(m_b, T1, &s.eram.read_code_next, LOW_BYTE, SIZE_BYTE, SCALE_x1);
		UML_OR(m_b, T0, T0, T1);
		UML_STORE(m_b, &s.eram.read_code, 0, T0, SIZE_WORD, SCALE_x1);
		return;
	}
	UML_MOV(m_b, T0, mem(&s.eram.write_latch));
	pack();
	UML_SHR(m_b, T1, T1, 8);
	UML_STORE(m_b, &s.eram.write_code_next, HIGH_BYTE, T1, SIZE_BYTE, SCALE_x1);
	UML_STORE(m_b, &s.eram.read_code, HIGH_BYTE, T1, SIZE_BYTE, SCALE_x1);
	if (fitted)
	{
		UML_MOV(m_b, T0, mem(&s.eram.address));
		eram_cell(T0);
		UML_STORE(m_b, reinterpret_cast<u8 *>(eram) + HIGH_BYTE, T0, T1, SIZE_BYTE, SCALE_x2);
	}
}

// the controller's clock: its sequencing the plan's, its data the code's
void roland_esp_device::recompiler_impl::control(bool accept, bool transfer)
{
	eram_control k{};
	k.cycle = m_sigma.cycle;
	k.next_command = m_sigma.next_command;
	k.start[0] = m_sigma.start[0];
	k.start[1] = m_sigma.start[1];
	k.commit = m_sigma.commit;
	for (unsigned i = 0; i < 2; i++)
	{
		k.active[i] = m_sigma.active[i];
		k.is_short[i] = m_sigma.is_short[i];
		k.mode[i] = m_sigma.mode[i];
	}
	k.deferred = m_sigma.deferred;
	k.format = m_sigma.format;
	k.spacing = m_sigma.spacing;
	m_ctl_tested = false;
	if (field_live())
	{
		// whether the start bits are looked at does not depend on them: where they are, the key must hold the field
		eram_control probe = k;
		dev::eram_sequence(probe, 0, accept, transfer, &recompiler_impl::tested_event, &m_ctl_tested);
		if (m_ctl_tested)
		{
			m_fixed[1][m_ctl_row] |= LIVE_FIELD;
			m_feedback = true;
		}
	}
	dev::eram_sequence(k, field_value(), accept, transfer, &recompiler_impl::eram_event, this);
	m_sigma.set |= (k.next_command != m_sigma.next_command) | ((k.start[0] != m_sigma.start[0]) << 1)
			| ((k.start[1] != m_sigma.start[1]) << 2) | ((k.commit != m_sigma.commit) << 3);
	m_sigma.cycle = k.cycle;
	m_sigma.next_command = k.next_command;
	m_sigma.start[0] = k.start[0];
	m_sigma.start[1] = k.start[1];
	m_sigma.commit = k.commit;
	for (unsigned i = 0; i < 2; i++)
	{
		m_sigma.active[i] = k.active[i];
		m_sigma.is_short[i] = k.is_short[i];
		m_sigma.mode[i] = k.mode[i];
	}
	m_sigma.deferred = k.deferred;
}

//-------------------------------------------------
//  a core's step
//-------------------------------------------------

int roland_esp_device::recompiler_impl::fetch(const sigma_t &s, unsigned n)
{
	const u32 pc = s.pc[n];
	if (pc >= ROWS)
		return -1;
	return pc == u32(s.jump_at[n]) ? s.jump_to[n] : int(pc);
}

void roland_esp_device::recompiler_impl::stall(unsigned n)
{
	if (m_sigma.jump_at[n] != NO_JUMP && m_sigma.jump_at[n] > m_sigma.pc[n] + 1)
		m_sigma.jump_at[n]--;
	idle(n);
}

// x times y, shifted, into dst: y a constant or in T1 (`y_live`), the shift a constant or the byte at `shift_at`
roland_esp_device::recompiler_impl::val_t roland_esp_device::recompiler_impl::multiply(const val_t &x, bool y_live, s32 y, bool shift_live, const void *shift_at, unsigned shift, uml::parameter dst)
{
	if ((!y_live && !y) || (x.constant && !x.value))
		return constant(0);
	if (x.constant && !y_live && !shift_live)
		return constant((x.value * y) >> shift);
	if (y_live)
		UML_MULSLW(m_b, dst, T1, operand(x));
	else if (x.constant)
		UML_MOV(m_b, dst, u32(x.value * y));
	else
		UML_MULSLW(m_b, dst, x.reg, u32(y));
	if (shift_live)
	{
		load8(T1, shift_at);
		UML_SAR(m_b, dst, dst, T1);
	}
	else
		UML_SAR(m_b, dst, dst, shift);
	return in(dst);
}

void roland_esp_device::recompiler_impl::accumulate(unsigned n, unsigned b, bool replace, const val_t &p)
{
	const uml::parameter a = acc(n, b);
	if (replace)
	{
		if (p.constant)
			UML_MOV(m_b, a, u32(accumulator(p.value)));
		else if (!(p.reg == a))
			UML_MOV(m_b, a, p.reg);
		m_wide[n][b] = !p.constant;
	}
	else
	{
		if (!(p.constant && !p.value))
		{
			UML_ADD(m_b, a, a, operand(p));
			m_wide[n][b] = true;
		}
	}
	m_l.lastw[n][b] = m_l.ptick[n];
}

// a jump: its target and the row it is due at; a conditional one notes its outcome, which ends the clock's block
void roland_esp_device::recompiler_impl::jump(unsigned n, u32 word, const decoded &d)
{
	const u16 to = word & (m_conditional ? 0x3ff : 0xff);
	const bool always = !m_conditional || d.sub == SP_JUMP;
	if (!always)
	{
		const val_t v = delayed(n, d.b, true, T0);
		UML_CMP(m_b, v.reg, 0);
		UML_SETc(m_b, d.sub == SP_JUMP_ZERO ? COND_Z : d.sub == SP_JUMP_NEGATIVE ? COND_L : COND_GE, T0);
		UML_MOV(m_b, mem(&m_near->taken[n]), T0);
		m_site |= 1 << n;
		m_site_at[n] = m_sigma.pc[n] + 2;
		m_site_to[n] = to;
		return;
	}
	m_sigma.jump_at[n] = m_sigma.pc[n] + 2;
	m_sigma.jump_to[n] = to;
}

// a word that is not a NOP, after its fetch
void roland_esp_device::recompiler_impl::execute(unsigned n, unsigned row, u32 word, const decoded &d, u8 flags)
{
	sigma_t &s = m_sigma;
	state &st_ = st();
	const bool live_m = flags & LIVE_M;
	const bool live_shift = flags & LIVE_SHIFT;
	val_t x = constant(0);
	bool x_loaded = false;
	s32 *base;
	uml::parameter index;
	bool y_live = flags & LIVE_C;
	int y_register = -1;
	u32 y_kind = 0;
	bool fine = false;
	switch (d.op)
	{
	case STORE_SAT:
		x = stored(n, d.store_b, T0);
		store_cell(n, row, d.m, live_m, x);
		x_loaded = true;
		break;
	case SHARED_READ:
		place(n, row, d.m, live_m, true, base, index);
		UML_LOAD(m_b, T0, base, index, SIZE_DWORD, SCALE_x4);
		x = in(T0);
		x_loaded = true;
		break;
	case SHARED_STORE:
		{
			const val_t v = stored(n, d.store_b, T0);
			place(n, row, d.m, live_m, true, base, index);
			UML_STORE(m_b, base, index, operand(v), SIZE_DWORD, SCALE_x4);
		}
		break;
	case SHARED_STORE_ADD:
		x = stored(n, d.store_b, T0);
		place(n, row, d.m, live_m, true, base, index);
		UML_STORE(m_b, base, index, operand(x), SIZE_DWORD, SCALE_x4);
		x_loaded = true;
		break;
	case MUL_K:
		{
			const u32 k = u8(d.c);
			if (k & 4)
			{
				x = stored(n, d.b, T0);
				if ((k & 0x1c) == 0x1c)
				{
					if (x.constant)
						x = constant(x.value >= 0 ? 0x7fffff : -0x800000);
					else
					{
						UML_SAR(m_b, T0, T0, 31);
						UML_XOR(m_b, T0, T0, 0x7fffff);
					}
				}
				store_cell(n, row, d.m, live_m, x);
				x_loaded = true;
			}
			s.last_transform[n] = k & 0x18;
			y_register = k >> 5;
			y_kind = k & 0x18;
			y_live = true;
		}
		break;
	case SPECIAL:
		switch (d.sub)
		{
		case SP_JUMP_ZERO: case SP_JUMP_NEGATIVE: case SP_JUMP_POSITIVE: case SP_JUMP:
			jump(n, word, d);
			break;
		case SP_DINT:
		case SP_IRQ1:
			{
				const val_t v = delayed(n, d.b, false, T0);
				u8 *const at = d.sub == SP_DINT ? &st_.dint_level[n] : &st_.irq1_sign[n];
				if (v.constant)
					store8(at, v.value < 0);
				else
				{
					UML_SHR(m_b, T0, v.reg, 31);
					store8(at, T0);
				}
			}
			break;
		case SP_FINE:
			UML_SAR(m_b, T0, mem(&st_.last_x[n]), 7);
			x = in(T0);
			x_loaded = true;
			fine = true;
			if (s.last_k[n])
			{
				// its coefficient names a register here: the program's, not a parameter
				if (flags & LIVE_C)
				{
					m_fixed[n][row] |= LIVE_C;
					m_feedback = true;
				}
				y_register = u8(d.c) >> 5;
				y_kind = s.last_transform[n];
				y_live = true;
			}
			break;
		case SP_VARIABLE:
			if (n)
			{
				var_settle();
				const val_t v = delayed(n, d.b, true, T0);
				UML_MOV(m_b, mem(&st_.eram.var), v.reg);
			}
			break;
		case SP_MAILBOX:
			{
				const val_t v = stored(n, d.b, T0);
				UML_MOV(m_b, mem(&st_.mailbox), operand(v));
			}
			break;
		case SP_WRITE_LATCH:
			if (n)
			{
				const val_t v = stored(n, d.b, T0);
				UML_MOV(m_b, mem(&st_.eram.write_latch), operand(v));
			}
			break;
		case SP_READ_LATCH:
			if (!n)
				x = constant(0);
			else if (s.format >= 2)
			{
				UML_LOAD(m_b, T0, &st_.eram.read_code, 0, SIZE_WORD, SCALE_x1);
				UML_SHR(m_b, T1, T0, 14);
				UML_SHL(m_b, T1, T1, 1);
				UML_ADD(m_b, T1, T1, 4);
				UML_SHL(m_b, T0, T0, 18);
				UML_SAR(m_b, T0, T0, 18);
				UML_SHL(m_b, T0, T0, T1);
				x = in(T0);
			}
			else
			{
				UML_MOV(m_b, T0, mem(&st_.eram.read_raw));
				x = in(T0);
			}
			store_cell(n, row, d.m | 0xf0, false, x);
			x_loaded = true;
			break;
		}
		break;
	case STORE_RAW:
		{
			const val_t v = delayed(n, 0, false, T0);
			if (v.constant)
				x = constant(narrow(v.value));
			else
			{
				own(v, T0);
				UML_SHL(m_b, T0, T0, 8);
				UML_SAR(m_b, T0, T0, 8);
				x = in(T0);
			}
			store_cell(n, row, d.m, live_m, x);
			x_loaded = true;
		}
		break;
	case STORE_RECT:
		x = stored(n, 0, T0);
		if (x.constant)
			x = constant(std::max<s32>(0, x.value));
		else
		{
			UML_CMP(m_b, T0, 0);
			UML_MOVc(m_b, COND_L, T0, 0);
		}
		store_cell(n, row, d.m, live_m, x);
		x_loaded = true;
		break;
	case FOLD_POS:
	case FOLD_NEG:
		x = stored(n, 0, T0);
		store_cell(n, row, d.m, live_m, x);
		if (x.constant)
		{
			const s32 v = x.value;
			x = constant(((d.op == FOLD_POS) == (v >= 0) ? ~v : v) & 0x7fffff);
		}
		else
		{
			UML_SAR(m_b, T1, T0, 31);
			if (d.op == FOLD_POS)
				UML_XOR(m_b, T1, T1, ~u32(0));
			UML_XOR(m_b, T0, T0, T1);
			UML_AND(m_b, T0, T0, 0x7fffff);
		}
		x_loaded = true;
		break;
	default:
		break;
	}
	if (!x_loaded)
		x = read_cell(n, row, d.m, live_m, T0);
	if (d.op == INVERT)
	{
		if (x.constant)
			x = constant(~x.value & 0x7fffff);
		else
		{
			UML_XOR(m_b, T0, x.reg, ~u32(0));
			UML_AND(m_b, T0, T0, 0x7fffff);
			x = in(T0);
		}
	}
	const bool gate_positive = BIT(s.gate_positive[n], 0), gate_negative = BIT(s.gate_negative[n], 0);
	if (gate_positive && gate_negative)
		x = constant(0);
	else if ((gate_positive || gate_negative) && !(x.constant && !x.value))
	{
		own(x, T0);
		x = in(T0);
		load8(T1, &st_.negative[n]);
		UML_CMP(m_b, T1, 0);
		UML_MOVc(m_b, gate_negative ? COND_NE : COND_E, T0, 0);
	}
	if (fine)
		x_read(n);
	x_write(n, row, x, flags & KEY_MAYBE);
	if (y_register >= 0)
	{
		coefficient(y_register, y_kind, T1);
		if (d.op == MUL_K)
		{
			UML_SAR(m_b, T1, T1, 16);
			UML_SEXT(m_b, T1, T1, SIZE_BYTE);
		}
		else
		{
			UML_SAR(m_b, T1, T1, 9);
			UML_AND(m_b, T1, T1, 0x7f);
		}
	}
	else if (y_live)
		loads8(T1, &st_.ops[n][row].c);
	const val_t p = multiply(x, y_live, d.c, live_shift, &st_.ops[n][row].shift, d.shift, T0);
	accumulate(n, d.b, d.replace, p);
	condition(n, d.op == COMPARE);
	s.last_k[n] = d.op == MUL_K;
	pipeline(n);
}

void roland_esp_device::recompiler_impl::step(unsigned n, unsigned row)
{
	sigma_t &s = m_sigma;
	if (s.pc[n] == u32(s.jump_at[n]))
	{
		s.pc[n] = s.jump_to[n];
		s.jump_at[n] = NO_JUMP;
	}
	s.pc[n]++;
	if (m_rows[n][row].op == NOP)
		idle(n);
	else
		execute(n, row, m_words[n][row], m_rows[n][row], m_flags[n][row]);
}

// clocks 756-767: a row's coefficient and shift on the cell at 00 or ff, then the host's rows on the last operand
void roland_esp_device::recompiler_impl::tail(unsigned n, u32 t)
{
	sigma_t &s = m_sigma;
	if (s.pc[n] < ROWS)
	{
		const unsigned row = s.pc[n]++;
		if (t < 2)
		{
			const u8 flags = m_flags[n][row];
			const u32 word = m_words[n][row];
			UML_LOAD(m_b, T0, st().cells[n] + ((t && !m_hold) ? 0xff : 0), mem(&m_near->pos[n]), SIZE_DWORD, SCALE_x4);
			x_write(n, row, in(T0), false);
			if (flags & LIVE_C)
				loads8(T1, &st().ops[n][row].c);
			accumulate(n, 0, false, multiply(in(T0), flags & LIVE_C, s8(word), flags & LIVE_SHIFT, &st().ops[n][row].shift, SHIFTS[(word >> 8) & 3], T0));
		}
		else
		{
			x_read(n);
			const unsigned k = (t - 2) / 2;
			UML_MOV(m_b, T0, mem(&st().last_x[n]));
			UML_MULSLW(m_b, T0, T0, mem(&m_near->tail_c[n][k]));
			UML_MOV(m_b, T1, mem(&m_near->tail_shift[n][k]));
			UML_SAR(m_b, T0, T0, T1);
			accumulate(n, 0, false, in(T0));
		}
	}
	idle(n);
}

void roland_esp_device::recompiler_impl::receive(u32 word)
{
	UML_MOV(m_b, T0, mem(&st().serial_in[word]));
	UML_STORE(m_b, st().shared + word, mem(&m_near->shared_pos), T0, SIZE_DWORD, SCALE_x4);
}

//-------------------------------------------------
//  a clock
//-------------------------------------------------

void roland_esp_device::recompiler_impl::clock()
{
	sigma_t &s = m_sigma;
	const u32 cycle = m_t;
	m_ctl_row = -1;
	m_site = 0;
	if (cycle < m_decode_end)
	{
		if (m_serial)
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
		const int w0 = m_run[0] ? fetch(s, 0) : -1;
		const int w1 = m_run[1] ? fetch(s, 1) : -1;
		if (w0 >= 0)
			publish(0, m_rows[0][w0]);
		if (w1 >= 0)
			publish(1, m_rows[1][w1]);
		if (m_run[1] && s.pc[1] < ROWS)
			m_ctl_row = s.pc[1];
		control(m_run[1] && cycle < m_decode_end - 1, true);
		if (!m_run[0])
			s.pc[0] += s.pc[0] < ROWS;
		else if (w0 >= 0)
		{
			if (w1 >= 0 && m_rows[0][w0].shared && m_rows[1][w1].shared)
				stall(0);
			else
				step(0, w0);
		}
		if (!m_run[1])
			s.pc[1] += s.pc[1] < ROWS;
		else if (w1 >= 0)
			step(1, w1);
	}
	else
	{
		const u32 t = cycle - m_decode_end;
		if (!t && m_serial)
		{
			if (m_slots)
				for (u32 k = 0; k < 48; k++)
					if (2 + 16 * k >= m_decode_end)
						receive(2 * k);
			for (const auto &input : INPUT_CLOCKS)
				if (input[0] >= m_decode_end)
					receive(input[1]);
		}
		control(false, t != 1);
		for (unsigned n = 0; n < 2; n++)
		{
			if (m_run[n])
				tail(n, t);
			else
				s.pc[n] += s.pc[n] < ROWS;
		}
	}
	for (unsigned n = 0; n < 2; n++)
	{
		if (s.jump_at[n] == NO_JUMP)
			s.jump_to[n] = 0;
		if (!s.last_k[n])
			s.last_transform[n] = 0;
	}
	if (++m_t != m_frame && m_t == m_rotation_clock)
		UML_CALLC(m_b, rotate_callback, this);
}

//-------------------------------------------------
//  the plan
//-------------------------------------------------

void roland_esp_device::recompiler_impl::lines_begin(lines_t &l)
{
	l.ptick[0] = l.ptick[1] = 0;
	for (unsigned n = 0; n < 2; n++)
	{
		l.lastw[n][0] = l.lastw[n][1] = -1;
		l.clock[n][0] = l.clock[n][1] = l.clock[n][2] = -1;
	}
}

int roland_esp_device::recompiler_impl::find_exit(const sigma_t &s, u32 t)
{
	for (int i = 0; i < int(m_exits.size()); i++)
		if (m_exits[i].t == t && !memcmp(&m_exits[i].s, &s, sizeof(s)))
			return i;
	if (int(m_exits.size()) >= MAX_EXITS)
		return -1;
	m_exits.push_back(exit_t{ s, t });
	return m_exits.size() - 1;
}

int roland_esp_device::recompiler_impl::new_block(const sigma_t &s, u32 t, unsigned slot)
{
	if (int(m_blocks.size()) >= MAX_BLOCKS)
		return -1;
	block_t b;
	memset(&b, 0, sizeof(b));
	b.s = s;
	b.t0 = b.t1 = t;
	b.slot = slot;
	m_blocks.push_back(b);
	return m_blocks.size() - 1;
}

// every way through the frame from the entry: blocks of clocks with one way in and one way on, the last clock of each
// deciding a jump or meeting another way; where there are too many, the ways left end and the interpreter goes on
bool roland_esp_device::recompiler_impl::plan(const entry_t &entry)
{
	m_blocks.clear();
	m_exits.clear();
	m_clocks = 0;
	m_path_count = 1;
	m_paths[0].s = entry.s;
	m_paths[0].slot = 0;
	lines_begin(m_paths[0].l);
	m_paths[0].block = new_block(entry.s, 0, 0);
	for (u32 t = 0; t < m_frame && m_path_count; t++)
	{
		int count = 0;
		for (int p = 0; p < m_path_count; p++)
		{
			path_t &path = m_paths[p];
			block_t &b = m_blocks[path.block];
			m_sigma = path.s;
			m_l = path.l;
			m_slot = path.slot;
			m_t = t;
			m_x = 0;
			clock();
			path.l = m_l;
			m_xrec[path.slot * ROWS + t] = m_x;
			m_clocks++;
			b.t1 = t + 1;
			b.sites = m_site;
			for (unsigned k = 0; k < 4; k++)
			{
				if (k & ~m_site)
					continue;
				candidate_t &cand = m_cand[count++];
				cand.s = m_sigma;
				cand.path = p;
				cand.outcome = k;
				for (unsigned n = 0; n < 2; n++)
				{
					b.site_at[n] = m_site_at[n];
					b.site_to[n] = m_site_to[n];
					if (BIT(k, n))
					{
						cand.s.jump_at[n] = m_site_at[n];
						cand.s.jump_to[n] = m_site_to[n];
					}
				}
			}
		}
		const u32 next = t + 1;
		if (next == m_frame)
		{
			for (int i = 0; i < count; i++)
			{
				const int x = find_exit(m_cand[i].s, next);
				if (x < 0)
					return false;
				m_blocks[m_paths[m_cand[i].path].block].next[m_cand[i].outcome] = -1 - x;
			}
			break;
		}
		// the states that are the same go on as one
		u8 kept[MAX_PATHS];
		memset(kept, 0, sizeof(kept));
		for (int i = 0; i < count; i++)
		{
			candidate_t &cand = m_cand[i];
			cand.same = i;
			cand.count = 0;
			if (count > 1)
				for (int j = 0; j < i; j++)
					if (m_cand[j].same == j && !memcmp(&m_cand[j].s, &cand.s, sizeof(sigma_t)))
					{
						cand.same = j;
						break;
					}
			m_cand[cand.same].count++;
		}
		path_t paths[MAX_PATHS];
		s32 target[4 * MAX_PATHS];
		int path_count = 0;
		const bool full = m_clocks + u32(count) >= MAX_CLOCKS;
		// a way with no jump decided and no other way joining it stays in its block
		for (int i = 0; i < count; i++)
		{
			candidate_t &cand = m_cand[i];
			target[i] = INT32_MIN;
			if (cand.same != i || cand.count != 1 || m_blocks[m_paths[cand.path].block].sites || full)
				continue;
			path_t &path = paths[path_count];
			path.s = cand.s;
			path.l = m_paths[cand.path].l;
			path.block = m_paths[cand.path].block;
			path.slot = m_paths[cand.path].slot;
			kept[path.slot] = 1;
			target[i] = MAX_BLOCKS + path_count++;
		}
		for (int i = 0; i < count; i++)
		{
			candidate_t &cand = m_cand[i];
			if (cand.same != i || target[i] != INT32_MIN)
				continue;
			int b = -1;
			if (!full && path_count < MAX_PATHS)
			{
				unsigned slot = 0;
				while (kept[slot])
					slot++;
				b = new_block(cand.s, next, slot);
				if (b >= 0)
				{
					kept[slot] = 1;
					paths[path_count].s = cand.s;
					lines_begin(paths[path_count].l);
					paths[path_count].block = b;
					paths[path_count].slot = slot;
					path_count++;
				}
			}
			if (b < 0)
			{
				const int x = find_exit(cand.s, next);
				if (x < 0)
					return false;
				b = -1 - x;
			}
			target[i] = b;
		}
		for (int i = 0; i < count; i++)
		{
			const candidate_t &cand = m_cand[i];
			const int to = target[cand.same];
			if (to < MAX_BLOCKS)
				m_blocks[m_paths[cand.path].block].next[cand.outcome] = to;
		}
		memcpy(m_paths, paths, path_count * sizeof(path_t));
		m_path_count = path_count;
	}
	if (m_feedback)
		return false;
	// which writes of the last operand are read: from the frame's end backwards
	for (int i = m_blocks.size() - 1; i >= 0; i--)
	{
		block_t &b = m_blocks[i];
		u8 live = 0;
		for (unsigned k = 0; k < 4; k++)
		{
			if (k & ~b.sites)
				continue;
			live |= b.next[k] < 0 ? 3 : m_blocks[b.next[k]].x_out;
		}
		for (int t = b.t1 - 1; t >= int(b.t0); t--)
		{
			u16 &x = m_xrec[b.slot * ROWS + t];
			for (unsigned n = 0; n < 2; n++)
			{
				if ((x & ((X_WRITE | X_MAYBE) << n)) && BIT(live, n))
					x |= X_STORE << n;
				if (x & (X_WRITE << n))
					live &= ~(1 << n);
				if (x & (X_READ << n))
					live |= 1 << n;
			}
		}
		b.x_out = live;
	}
	return true;
}

//-------------------------------------------------
//  the code
//-------------------------------------------------

void roland_esp_device::recompiler_impl::go(const block_t &b, unsigned outcome, int index, bool last)
{
	const int to = b.next[outcome];
	if (last && to == index + 1)
		return;
	UML_JMP(m_b, to < 0 ? LABEL_EXIT + (-1 - to) : LABEL_BLOCK + to);
}

void roland_esp_device::recompiler_impl::emit(code_handle &handle)
{
	m_label = LABEL_LOCAL;
	m_stubs.clear();
	UML_HANDLE(m_b, handle);
	for (unsigned n = 0; n < 2; n++)
		for (unsigned b = 0; b < 2; b++)
			if (m_acc_reg[n][b] >= 0)
				UML_MOV(m_b, acc(n, b), mem(&st().acc[n][b]));
	for (int i = 0; i < int(m_blocks.size()); i++)
	{
		const block_t &b = m_blocks[i];
		UML_LABEL(m_b, LABEL_BLOCK + i);
		m_sigma = b.s;
		lines_begin(m_l);
		memset(m_wide, 0, sizeof(m_wide));
		m_slot = b.slot;
		m_t1 = b.t1;
		m_offset_known = m_var_fresh = false;
		m_var_mask = 0;
		for (m_t = b.t0; m_t < b.t1; )
		{
			m_x = m_xrec[b.slot * ROWS + m_t];
			clock();
		}
		offset_flush();
		var_settle();
		for (unsigned n = 0; n < 2; n++)
			for (unsigned k = 0; k < 2; k++)
				settle(n, k);
		if (!b.sites)
			go(b, 0, i, true);
		else if (b.sites == 3)
		{
			const code_label first = local(), second = local(), third = local();
			UML_CMP(m_b, mem(&m_near->taken[0]), 0);
			UML_JMPc(m_b, COND_NZ, first);
			UML_CMP(m_b, mem(&m_near->taken[1]), 0);
			UML_JMPc(m_b, COND_NZ, second);
			go(b, 0, i, false);
			UML_LABEL(m_b, second);
			go(b, 2, i, false);
			UML_LABEL(m_b, first);
			UML_CMP(m_b, mem(&m_near->taken[1]), 0);
			UML_JMPc(m_b, COND_NZ, third);
			go(b, 1, i, false);
			UML_LABEL(m_b, third);
			go(b, 3, i, true);
		}
		else
		{
			const code_label taken = local();
			UML_CMP(m_b, mem(&m_near->taken[b.sites >> 1]), 0);
			UML_JMPc(m_b, COND_NZ, taken);
			go(b, 0, i, false);
			UML_LABEL(m_b, taken);
			go(b, b.sites, i, true);
		}
	}
	for (int i = 0; i < int(m_exits.size()); i++)
	{
		UML_LABEL(m_b, LABEL_EXIT + i);
		for (unsigned n = 0; n < 2; n++)
			for (unsigned b = 0; b < 2; b++)
				if (m_acc_reg[n][b] >= 0)
					UML_MOV(m_b, mem(&st().acc[n][b]), acc(n, b));
		UML_EXIT(m_b, i);
	}
	emit_stubs();
}

// the key's code for one starting state
int roland_esp_device::recompiler_impl::compile_variant(unsigned which, variant_t &v, const entry_t &entry)
{
	m_rows = m_row[which];
	m_flags = m_key[which]->flags;
	m_words = m_key[which]->word;
	m_frame = m_device.m_frame;
	m_decode_end = m_frame - TAIL;
	m_rotation_clock = m_device.m_rotation_clock;
	m_serial = m_device.m_serial_connected;
	m_conditional = entry.conditional;
	m_slots = entry.slots;
	m_hold = entry.hold;
	m_feedback = false;
	unsigned uses[2][2] = { { 0, 0 }, { 0, 0 } };
	for (unsigned n = 0; n < 2; n++)
	{
		m_run[n] = entry.run[n];
		m_clear[n] = entry.clear[n];
		if (m_run[n])
			for (unsigned row = 0; row < ROWS; row++)
				if (m_rows[n][row].op != NOP)
					uses[n][m_rows[n][row].b] += 2;
		if (m_run[n])
			uses[n][0]++;
	}
	for (unsigned n = 0; n < 2; n++)
		m_acc_reg[n][0] = m_acc_reg[n][1] = -1;
	for (int r = 0; r < 3; r++)
	{
		unsigned best = 0;
		int bn = -1, bb = -1;
		for (unsigned n = 0; n < 2; n++)
			for (unsigned b = 0; b < 2; b++)
				if (m_acc_reg[n][b] < 0 && uses[n][b] > best)
				{
					best = uses[n][b];
					bn = n;
					bb = b;
				}
		if (bn >= 0)
			m_acc_reg[bn][bb] = r;
	}

	m_plan = true;
	m_offset_known = m_var_fresh = false;
	m_var_mask = 0;
	m_b.block = nullptr;
	const bool planned = plan(entry);
	m_plan = false;
	if (!planned)
		return m_feedback ? RETRY : FAILED;
	m_b.count = 0;
	emit(*v.handle);
	const u32 count = m_b.count;
	for (int attempt = 0; attempt < 2; attempt++)
	{
		try
		{
			*v.handle->codeptr_addr() = nullptr;
			drcuml_block &block = m_drcuml->begin_block(count + 16);
			m_b.block = &block;
			emit(*v.handle);
			m_b.block = nullptr;
			block.end();
			v.exits = m_exits;
			return COMPILED;
		}
		catch (drcuml_block::abort_compilation &)
		{
			m_b.block = nullptr;
			flush();
		}
	}
	return FAILED;
}

//-------------------------------------------------
//  the programs kept
//-------------------------------------------------

void roland_esp_device::recompiler_impl::flush()
{
	m_drcuml->reset();
	m_cache_gen++;
	m_gen++;
	m_next = m_last = nullptr;
}

void roland_esp_device::recompiler_impl::drop_variant(variant_t &v)
{
	if (!v.valid)
		return;
	v.valid = false;
	for (link_t &l : v.link)
		l = link_t();
	m_gen++;
	m_next = m_last = nullptr;
}

void roland_esp_device::recompiler_impl::drop_program(program_t &p)
{
	for (variant_t &v : p.variant)
		drop_variant(v);
	p.age = 0;
	p.failed = false;
}

// the state the frame's code is entered in, in the one form variants are found by
void roland_esp_device::recompiler_impl::current_entry(entry_t &e) const
{
	const state &st_ = st();
	const eram_control &k = st_.ctl;
	const s64 now = s64(k.cycle);
	sigma_t &s = e.s;
	memset(&e, 0, sizeof(e));
	const u64 base = BIAS;
	s.cycle = base;
	s.next_command = s64(k.next_command) > now ? base + u64(s64(k.next_command) - now) : DEAD;
	s.start[0] = DEAD;
	s.commit = DEAD;
	// a transaction's address is formed with the last one more than twelve clocks before it, or how many
	s64 before = -13;
	if (k.active[0])
	{
		s64 start = s64(k.start[0]) - now;
		start = start < -64 ? -64 : start;
		before += start < 0 ? start : 0;
		s.start[0] = u64(s64(base) + start);
		s.active[0] = 1;
	}
	const s64 start1 = s64(k.start[1]) - now;
	s.start[1] = u64(s64(base) + (start1 < before ? before : start1));
	if (k.active[1])
	{
		const s64 commit = s64(k.commit) - now;
		s.commit = u64(s64(base) + (commit < -64 ? -64 : commit));
		s.active[1] = 1;
	}
	for (unsigned i = 0; i < 2; i++)
		if (k.active[i])
		{
			s.is_short[i] = k.is_short[i];
			s.mode[i] = k.mode[i] & 0x18;
		}
	s.deferred = k.deferred & 0x18;
	s.format = k.format;
	s.spacing = k.spacing;
	for (unsigned n = 0; n < 2; n++)
	{
		e.run[n] = st_.run[n];
		s.pc[n] = st_.pc[n];
		s.jump_at[n] = NO_JUMP;
		if (!st_.run[n])
			continue;
		e.clear[n] = st_.clear[n];
		s.jump_at[n] = st_.jump_at[n];
		s.jump_to[n] = st_.jump_at[n] == NO_JUMP ? 0 : st_.jump_to[n];
		s.gate_positive[n] = st_.gate_positive[n];
		s.gate_negative[n] = st_.gate_negative[n];
		s.last_k[n] = st_.last_k[n];
		s.last_transform[n] = st_.last_k[n] ? st_.last_transform[n] : 0;
		s.sign_ready[n] = st_.sign_ready[n];
		s.compare_pending[n] = st_.compare_pending[n];
	}
	e.conditional = st_.conditional;
	e.slots = st_.slots;
	e.hold = BIT(st_.reg[1], 6);
}

// the key among the programs kept, or with `add` in the place of the one used longest ago
bool roland_esp_device::recompiler_impl::select_program(unsigned which, bool add)
{
	if (m_live[which] >= 0)
		return true;
	int oldest = 0;
	for (int i = 0; i < int(PROGRAMS); i++)
	{
		program_t &p = m_program[i];
		if (p.age && p.hash == m_hash[which] && !memcmp(p.key.get(), m_key[which].get(), sizeof(key_t)))
		{
			m_live[which] = i;
			return true;
		}
		if (p.age < m_program[oldest].age)
			oldest = i;
	}
	if (!add)
		return false;
	program_t &p = m_program[oldest];
	drop_program(p);
	for (unsigned i = 0; i < KEYS; i++)
		if (m_live[i] == oldest)
			m_live[i] = -1;
	*p.key = *m_key[which];
	p.hash = m_hash[which];
	p.age = ++m_clock;
	m_live[which] = oldest;
	return true;
}

// a key's code for the starting state: kept, or with `add` compiled
roland_esp_device::recompiler_impl::variant_t *roland_esp_device::recompiler_impl::select_variant(unsigned which, const entry_t &entry, bool add)
{
	const bool idle = !(entry.run[0] | entry.run[1]);
	for (unsigned attempt = 0; attempt < RETRIES; attempt++)
	{
		if (!idle && !select_program(which, add))
			return nullptr;
		program_t &p = idle ? m_idle : m_program[m_live[which]];
		variant_t *into = &p.variant[0];
		p.age = ++m_clock;
		for (variant_t &v : p.variant)
		{
			if (valid(v) && !memcmp(&v.entry, &entry, sizeof(entry)))
				return &v;
			if (valid(*into) && (!valid(v) || v.age < into->age))
				into = &v;
		}
		if (!add || p.failed)
			return nullptr;
		// starting states that come faster than code can be compiled for them
		if (valid(*into) && !m_eager && m_frames - into->born < SETTLE)
			return nullptr;
		drop_variant(*into);
		const u32 at[KEYS] = { m_changed_at[CLOSE], m_changed_at[OPEN] };
		switch (compile_variant(idle ? OPEN : which, *into, entry))
		{
		case COMPILED:
			into->valid = true;
			into->cache_gen = m_cache_gen;
			into->entry = entry;
			into->born = m_frames;
			into->age = ++m_clock;
			for (link_t &l : into->link)
				l = link_t();
			m_compiles++;
			return into;
		case RETRY:
			// the keys take the fields found fixed back in: no change of the host's, and they may be kept already
			key_all();
			m_changed_at[CLOSE] = at[CLOSE];
			m_changed_at[OPEN] = at[OPEN];
			if (idle || m_live[which] >= 0)
			{
				p.failed = true;
				return nullptr;
			}
			break;
		default:
			p.failed = true;
			return nullptr;
		}
	}
	return nullptr;
}

// the code for the frame about to run, or none: the close key's where it is kept, or its parameters have stood long
// enough to compile it; else the open key's, compiled once the program's operations and the registers have stood
roland_esp_device::recompiler_impl::variant_t *roland_esp_device::recompiler_impl::select_code()
{
	const state &s = st();
	entry_t entry;
	current_entry(entry);
	const u32 registers = m_frames - m_registers_at;
	m_better = false;
	if (!(s.run[0] | s.run[1]))
		return select_variant(OPEN, entry, true);
	const bool cleared = (s.run[0] && s.clear[0]) || (s.run[1] && s.clear[1]);
	variant_t *v = select_variant(CLOSE, entry, m_eager || (!cleared && registers >= SETTLE && m_frames - m_changed_at[CLOSE] >= SETTLE_CLOSE));
	if (!v)
	{
		const u32 settle = cleared ? SETTLE_CLEARED : SETTLE;
		v = select_variant(OPEN, entry, m_eager || (registers >= SETTLE && m_frames - m_changed_at[OPEN] >= settle));
		if (v && !cleared)
		{
			const u32 close = m_changed_at[CLOSE] + SETTLE_CLOSE - m_frames, stood = m_registers_at + SETTLE - m_frames;
			m_better = true;
			m_better_at = m_frames + (s32(close) > s32(stood) ? close : stood);
		}
	}
	return v;
}

// the delay lines turned so that their head is at `by`: the code is compiled for a head at zero
void roland_esp_device::recompiler_impl::turn_lines(unsigned n, unsigned by)
{
	state &s = st();
	for (unsigned b = 0; b < 2; b++)
	{
		s32 turned[3];
		for (unsigned i = 0; i < 3; i++)
			turned[(i + by) % 3] = s.history[n][b][i];
		std::copy_n(turned, 3, s.history[n][b]);
	}
}

void roland_esp_device::recompiler_impl::apply_exit(const variant_t &v, const exit_t &x)
{
	state &s = st();
	const sigma_t &k = x.s;
	eram_control &e = s.ctl;
	if (BIT(k.set, 0))
		e.next_command = m_entry_cycle + (k.next_command - BIAS);
	if (BIT(k.set, 1))
		e.start[0] = m_entry_cycle + (k.start[0] - BIAS);
	if (BIT(k.set, 2))
		e.start[1] = m_entry_cycle + (k.start[1] - BIAS);
	if (BIT(k.set, 3))
		e.commit = m_entry_cycle + (k.commit - BIAS);
	e.cycle = m_entry_cycle + x.t;
	for (unsigned i = 0; i < 2; i++)
	{
		e.active[i] = k.active[i];
		if (BIT(k.set, 1 + i))
		{
			e.is_short[i] = k.is_short[i];
			e.mode[i] = k.mode[i];
		}
	}
	e.deferred = k.deferred;
	for (unsigned n = 0; n < 2; n++)
	{
		s.pc[n] = k.pc[n];
		if (!v.entry.run[n])
			continue;
		s.jump_at[n] = k.jump_at[n];
		s.jump_to[n] = k.jump_to[n];
		s.gate_positive[n] = k.gate_positive[n];
		s.gate_negative[n] = k.gate_negative[n];
		s.sign_ready[n] = k.sign_ready[n];
		s.compare_pending[n] = k.compare_pending[n];
		s.last_k[n] = k.last_k[n];
		s.last_transform[n] = k.last_transform[n];
		if (m_entry_head[n])
			turn_lines(n, m_entry_head[n]);
		s.head[n] = (k.head[n] + m_entry_head[n]) % 3;
	}
	s.cycle = x.t;
}

bool roland_esp_device::recompiler_impl::compiled_frame()
{
	state &s = st();
	m_device.begin_frame();
	for (unsigned n = 0; n < 2; n++)
	{
		const s32 at = s.host_tail[n];
		for (unsigned k = 0; k < 5; k++)
		{
			u32 word = 0;
			if (at != NO_TAIL)
			{
				const u32 row = at + k;
				word = s.words[n][at < s32(ROWS) ? std::min(row, ROWS - 1) : row & 0x3ff];
			}
			m_near->tail_c[n][k] = at == NO_TAIL ? 0 : s8(word);
			m_near->tail_shift[n][k] = SHIFTS[(word >> 8) & 3];
		}
		m_near->pos[n] = s.pos[n];
	}
	m_near->shared_pos = s.shared_pos;

	u32 config[5];
	key_config(config);
	if (m_dirty || memcmp(config, m_key[0]->config, sizeof(config)))
	{
		m_dirty = false;
		for (unsigned i = 0; i < KEYS; i++)
		{
			memcpy(m_key[i]->config, config, sizeof(config));
			m_changed_at[i] = m_frames;
			m_live[i] = -1;
		}
		drop_program(m_idle);
		m_gen++;
		m_next = m_last = nullptr;
	}
	const u8 registers[8] = { s.run[0], s.run[1], s.clear[0], s.clear[1], s.conditional, s.slots, u8(s.reg[1] & 0x40), s.ctl.format };
	if (memcmp(registers, m_registers, sizeof(registers)))
	{
		memcpy(m_registers, registers, sizeof(registers));
		m_registers_at = m_frames;
	}
	variant_t *v;
	if (!m_stale && m_next && !(m_better && s32(m_frames - m_better_at) >= 0))
		v = m_next;
	else
	{
		v = select_code();
		if (v && !m_stale && m_last)
		{
			m_last->link[m_last_exit].to = v;
			m_last->link[m_last_exit].gen = m_gen;
		}
	}
	m_stale = false;
	m_next = m_last = nullptr;
	m_frames++;
	if (!v)
	{
		m_frames_interpreted++;
		m_device.interpret_frame();
		m_stale = true;
		return true;
	}
	v->age = ++m_clock;
	m_entry_cycle = s.ctl.cycle;
	for (unsigned n = 0; n < 2; n++)
	{
		m_entry_head[n] = s.run[n] ? s.head[n] : 0;
		if (m_entry_head[n])
		{
			turn_lines(n, 3 - m_entry_head[n]);
			s.head[n] = 0;
		}
	}
	const u8 dint1_low = s.dint1_low;
	const int id = m_drcuml->execute(*v->handle);
	const exit_t &x = v->exits[id];
	apply_exit(*v, x);
	m_frames_compiled++;
	if (dint1_low)
	{
		if (38 < x.t)
			m_device.dint1_w(0);
		if (550 < x.t)
			m_device.dint1_w(1);
	}
	if (x.t == m_device.m_frame)
	{
		if (id < int(EXITS))
		{
			const link_t &link = v->link[id];
			if (link.to && link.gen == m_gen && valid(*link.to))
				m_next = link.to;
			else
			{
				m_last = v;
				m_last_exit = id;
			}
		}
		m_device.end_frame();
	}
	else
	{
		m_frames_left++;
		m_device.interpret_frame();
		m_stale = true;
	}
	return true;
}

//-------------------------------------------------
//  a frame
//-------------------------------------------------

bool roland_esp_device::recompiler_impl::run_frame()
{
	if (st().cycle || !m_device.clocked() || (m_device.machine().debug_flags & DEBUG_FLAG_ENABLED))
	{
		m_stale = true;
		return false;
	}
	return m_verify ? verify_frame() : compiled_frame();
}

void *roland_esp_device::recompiler_impl::alloc_near(size_t bytes, size_t align)
{
	struct alignas(16) chunk { u8 bytes[16]; };
	assert(align <= alignof(chunk));
	return m_drcuml->cache_alloc_near<chunk []>((bytes + sizeof(chunk) - 1) / sizeof(chunk));
}

void roland_esp_device::recompiler_impl::reset()
{
	memset(m_patched, 0, sizeof(m_patched));
	memset(m_fixed, 0, sizeof(m_fixed));
	key_all();
	m_dirty = m_stale = true;
	m_gen++;
	m_next = m_last = nullptr;
}

void roland_esp_device::recompiler_impl::rotate_callback(void *param)
{
	recompiler_impl &r = *static_cast<recompiler_impl *>(param);
	r.m_device.rotate();
	const state &s = r.st();
	r.m_near->pos[0] = s.pos[0];
	r.m_near->pos[1] = s.pos[1];
	r.m_near->shared_pos = s.shared_pos;
}

void roland_esp_device::recompiler_impl::formed_callback(void *param)
{
	recompiler_impl &r = *static_cast<recompiler_impl *>(param);
	eram_control &e = r.st().ctl;
	const u32 flags = r.m_near->b;
	if (flags & ERAM_VARIABLE)
		e.high = e.offset & 0x100;
	r.m_device.eram_formed(e.offset, (flags & ~ERAM_HIGH) | (e.high ? ERAM_HIGH : 0));
}

void roland_esp_device::recompiler_impl::data_callback(void *param)
{
	recompiler_impl &r = *static_cast<recompiler_impl *>(param);
	r.m_device.eram_data(r.m_near->op, r.m_near->a, r.m_near->b);
}

//-------------------------------------------------
//  the verify mode: each frame interpreted, then
//  compiled from the same state, and compared
//-------------------------------------------------

void roland_esp_device::recompiler_impl::describe_fields()
{
#define FIELD(f) m_fields.emplace_back(offsetof(state, f), #f)
	FIELD(words); FIELD(ops); FIELD(cells); FIELD(shared); FIELD(k); FIELD(acc); FIELD(history); FIELD(last_x);
	FIELD(serial_in); FIELD(serial_out); FIELD(mailbox); FIELD(ctl.cycle); FIELD(ctl.next_command); FIELD(ctl.start);
	FIELD(ctl.commit); FIELD(ctl.offset); FIELD(ctl.high); FIELD(ctl.active); FIELD(ctl.is_short); FIELD(ctl.mode);
	FIELD(ctl.deferred); FIELD(ctl.format); FIELD(ctl.spacing); FIELD(eram.pos); FIELD(eram.var); FIELD(eram.write_latch);
	FIELD(eram.read_raw); FIELD(eram.var_next); FIELD(eram.address); FIELD(eram.low_address); FIELD(eram.write_latch_next);
	FIELD(eram.raw_next); FIELD(eram.read_code); FIELD(eram.write_code_next); FIELD(eram.read_code_next); FIELD(pc);
	FIELD(jump_at); FIELD(jump_to); FIELD(gate_positive); FIELD(gate_negative); FIELD(host_tail); FIELD(cycle); FIELD(head);
	FIELD(pos); FIELD(shared_pos); FIELD(last_transform); FIELD(last_k); FIELD(sign_ready); FIELD(sign_value);
	FIELD(compare_pending); FIELD(negative); FIELD(clear); FIELD(dint_level); FIELD(irq1_sign); FIELD(reg); FIELD(staging);
	FIELD(dint0); FIELD(irq1_history); FIELD(irq1_request); FIELD(dint1_low); FIELD(run); FIELD(conditional); FIELD(slots);
#undef FIELD
	std::sort(m_fields.begin(), m_fields.end());
}

void roland_esp_device::recompiler_impl::verify_failed(const char *what, u32 index, s64 got, s64 want, bool compiled)
{
	const state &s = *m_before;
	fatalerror("%s: ESP recompiler disagrees with the interpreter in frame %u on %s %x: %x, not %x (%s; run %d%d clear %d%d conditional %d format %d hold %d, %u compiles)\n",
			m_device.tag(), m_frames - 1, what, index, u64(got), u64(want), compiled ? "compiled" : "interpreted",
			s.reg[4] >> 6 & 1, s.reg[4] >> 7, s.clear[0], s.clear[1], BIT(s.reg[3], 4), (s.reg[3] >> 5) & 3, BIT(s.reg[1], 6), m_compiles);
}

bool roland_esp_device::recompiler_impl::verify_frame()
{
	state &s = st();
	if (!m_before)
	{
		m_before = std::make_unique<state>();
		m_expect = std::make_unique<state>();
		describe_fields();
		m_shadow.assign(m_device.m_eram.get(), m_device.m_eram.get() + ERAM_SIZE);
		m_shadow_raw.assign(m_device.m_eram_raw.get(), m_device.m_eram_raw.get() + ERAM_SIZE);
		m_verified = 0;
	}
	memcpy(m_before.get(), &s, sizeof(state));
	m_dint_interpreted.clear();
	m_dint_compiled.clear();
	m_eram_interpreted.clear();
	m_eram_compiled.clear();

	m_device.m_dint_log = &m_dint_interpreted;
	m_device.m_eram_log = &m_eram_interpreted;
	m_device.interpret_frame();
	memcpy(m_expect.get(), &s, sizeof(state));
	std::vector<std::pair<u32, s32>> expected;
	for (const eram_write &w : m_eram_interpreted)
		expected.emplace_back(w.address, w.raw ? m_device.m_eram_raw[w.address] : m_device.m_eram[w.address]);
	for (const eram_write &w : m_eram_interpreted)
	{
		if (w.raw)
			m_shadow_raw[w.address] = m_device.m_eram_raw[w.address];
		else
			m_shadow[w.address] = m_device.m_eram[w.address];
	}
	for (auto w = m_eram_interpreted.rbegin(); w != m_eram_interpreted.rend(); ++w)
	{
		if (w->raw)
			m_device.m_eram_raw[w->address] = w->old;
		else
			m_device.m_eram[w->address] = w->old;
	}
	memcpy(&s, m_before.get(), sizeof(state));

	const u32 compiled_before = m_frames_compiled;
	m_device.m_dint_log = &m_dint_compiled;
	m_device.m_eram_log = &m_eram_compiled;
	compiled_frame();
	m_device.m_dint_log = nullptr;
	m_device.m_eram_log = nullptr;
	const bool compiled = m_frames_compiled != compiled_before;

	if (memcmp(&s, m_expect.get(), sizeof(state)))
	{
		const u8 *const got = reinterpret_cast<const u8 *>(&s), *const want = reinterpret_cast<const u8 *>(m_expect.get());
		size_t at = 0;
		while (got[at] == want[at])
			at++;
		const char *name = "?";
		size_t base = 0;
		for (const auto &[offset, field] : m_fields)
			if (offset <= at)
			{
				name = field;
				base = offset;
			}
		const size_t word = (at - base) & ~size_t(3);
		u32 g, w;
		memcpy(&g, got + base + word, 4);
		memcpy(&w, want + base + word, 4);
		verify_failed(name, (at - base) / 4, g, w, compiled);
	}
	for (const eram_write &w : m_eram_interpreted)
	{
		const s32 now = w.raw ? m_device.m_eram_raw[w.address] : m_device.m_eram[w.address];
		s32 want = 0;
		for (size_t i = 0; i < m_eram_interpreted.size(); i++)
			if (m_eram_interpreted[i].address == w.address && m_eram_interpreted[i].raw == w.raw)
				want = expected[i].second;
		if (now != want)
			verify_failed(w.raw ? "external memory (raw)" : "external memory", w.address, now, want, compiled);
	}
	for (const eram_write &w : m_eram_compiled)
	{
		bool known = false;
		for (const eram_write &i : m_eram_interpreted)
			known = known || (i.address == w.address && i.raw == w.raw);
		if (!known)
		{
			s32 first = w.old;
			for (const eram_write &c : m_eram_compiled)
				if (c.address == w.address && c.raw == w.raw)
				{
					first = c.old;
					break;
				}
			const s32 now = w.raw ? m_device.m_eram_raw[w.address] : m_device.m_eram[w.address];
			if (now != first)
				verify_failed(w.raw ? "external memory (raw), written only compiled," : "external memory, written only compiled,", w.address, now, first, compiled);
		}
	}
	if (!(++m_verified & 1023))
	{
		for (u32 i = 0; i < ERAM_SIZE; i++)
		{
			if (m_device.m_eram[i] != m_shadow[i])
				verify_failed("external memory, checked whole,", i, m_device.m_eram[i], m_shadow[i], compiled);
			if (m_device.m_eram_raw[i] != m_shadow_raw[i])
				verify_failed("external memory (raw), checked whole,", i, m_device.m_eram_raw[i], m_shadow_raw[i], compiled);
		}
	}
	if (m_dint_compiled != m_dint_interpreted)
		verify_failed("interrupt events", m_dint_compiled.size(), m_dint_compiled.empty() ? -1 : m_dint_compiled.back(), m_dint_interpreted.empty() ? -1 : m_dint_interpreted.back(), compiled);
	for (u8 e : m_dint_compiled)
	{
		if (BIT(e, 1))
			m_device.m_dint1_cb(BIT(e, 0));
		else
			m_device.m_dint0_cb(BIT(e, 0));
	}
	return true;
}
