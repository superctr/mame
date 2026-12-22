// license:BSD-3-Clause
// copyright-holders:superctr
// Roland XV effect DSP, recompiled through UML

#include "emu.h"
#include "roland_xv.h"

#include "cpu/drcuml.h"
#include "cpu/drcumlsh.h"

#include "emuopts.h"

#include <algorithm>
#include <bitset>
#include <cstdlib>
#include <memory>
#include <new>
#include <vector>


namespace {

using namespace uml;

constexpr int PAGE = 64;
constexpr int MODES = 2;
constexpr size_t CACHE_SIZE = 16 * 1024 * 1024;
constexpr u32 MAX_INSTRUCTIONS = 32'768;

enum { EXECUTE_DONE = 0, EXECUTE_MISSING_CODE = 1, EXECUTE_INTERPRET = 2 };

const parameter REG_T = I0;
const parameter REG_X = I1;
const parameter REG_Y = I2;
const parameter REG_A = I3;
const parameter REG_B = I4;

constexpr u32 LABEL_ROW = 1;
constexpr u32 LABEL_LOCAL = 0x1000;

constexpr s64 MASK29 = 0x1fff'ffff;

struct sink
{
	drcuml_block *block;
	instruction *dummy;
	instruction &append() { return block ? block->append() : *dummy; }
};

} // anonymous namespace


class roland_xv_device::dsp_recompiler_impl : public roland_xv_device::dsp_recompiler
{
public:
	dsp_recompiler_impl(roland_xv_device &device);

	virtual void *alloc_near(size_t bytes, size_t align) override;
	virtual void reset() override;
	virtual void touched(int row) override;
	virtual void run() override;

private:
	using dev = roland_xv_device;
	using dsp_row = roland_xv_device::dsp_row;
	using dsp_fields = roland_xv_device::dsp_fields;
	using dsp_state = roland_xv_device::dsp_state;

	static constexpr int ROWS = dev::MAX_ROWS;
	static constexpr int PAGES = ROWS / PAGE;

	struct near_state
	{
		u32 pc;
		u32 mode;
		u32 row;
		u32 commit;
		u32 taken;
		s32 scratch[4];
		s32 immediate[ROWS][2];
		s32 coefficient[ROWS];
		s32 raw[ROWS];
		u32 carry[ROWS];
	};

	struct chain_value
	{
		enum kind_t : u8 { ROW, IN_FLAG, IN_LAST };
		kind_t kind;
		u16 row;
		bool operator==(const chain_value &v) const { return kind == v.kind && (kind != ROW || row == v.row); }
	};

	enum { HOLD_CLEAR = 0, HOLD_SET = 1, HOLD_DYNAMIC = 2 };
	enum { DYNAMIC = -1 };

	struct context
	{
		chain_value flag = { chain_value::IN_FLAG, 0 };
		chain_value last = { chain_value::IN_LAST, 0 };
		int last_hold = HOLD_DYNAMIC;
		int product_shift = DYNAMIC;
		bool narrow[2] = { false, false };
	};

	struct clamp_stub
	{
		code_label high_label;
		code_label low_label;
		code_label back;
		uml::parameter reg;
		s64 low;
		s64 high;
	};

	void flush();
	void refresh();
	void compile(int page, int mode);
	void walk(int page, int mode, drcuml_block *block);
	int emit_branch(sink &b, context &c, int n, int mode, int start, int end, bool &reachable);
	void emit_any_row(sink &b, context &c, int n, int mode);
	void emit_row(sink &b, context &c, int n, int mode, int commit, int predicate);
	void emit_access(sink &b, const context &c, int mode, u16 address, int bus_mode, u8 consumed, u8 &deferred);
	void emit_alternative(sink &b, const context &c, const dsp_row &r, int bus_mode, u8 consumed, u8 &deferred);
	void emit_cell_read(sink &b, u16 address, int bus_mode);
	void emit_cell_write(sink &b, u16 address, int bus_mode);
	void emit_clamp(sink &b, uml::parameter reg, s64 low, s64 high);
	void emit_stubs(sink &b);
	condition_t emit_condition(sink &b, const context &c, int code);
	void emit_merge(sink &b, context &c);
	void emit_materialize(sink &b, const context &c);
	void emit_store_flag(sink &b, const context &c);
	void emit_charge(sink &b);
	void emit_goto(sink &b, int target, int mode, int start, int end);
	void emit_handback(sink &b, const context &c, int n);
	bool after_cancel(int n) const { return n && m_device.cancels(m_device.m_rows[n - 1]); }
	static bool flow(const dsp_row &r) { return r.kind == dev::ROW_BRANCH || r.kind == dev::ROW_JUMP || (r.kind == dev::ROW_FAR_JUMP && r.condition); }
	bool high_store(u16 address) const { return address >= dev::IBUS_BANK_END && BIT(m_device.m_high_stores, address - dev::IBUS_BANK_END); }
	void open_segment(sink &b, const context &c, int n);
	void close_segment();
	void save_registers(sink &b);
	void load_registers(sink &b);
	void demand_raw(const chain_value &v) { if (v.kind == chain_value::ROW) m_demand_raw[v.row] = true; }
	void demand_carry(const chain_value &v) { if (v.kind == chain_value::ROW) m_demand_carry[v.row] = true; }
	u8 consumed_latches(const dsp_row &r, const dsp_fields &f) const;
	static bool same_fields(const dsp_fields &a, const dsp_fields &b);
	u64 code_key(int n) const;
	u64 signature(int page) const;

	static void run_row_callback(void *param);
	void run_row();
	void execute();
	void verify();
	void dump_program();

	roland_xv_device &m_device;
	const int m_rows_mapped;
	const int m_last_row;
	const u32 m_budget;
	const u16 m_pc_mask;
	std::unique_ptr<drcuml_state> m_drcuml;
	code_handle *m_entry_handle;
	code_handle *m_nocode;
	code_handle *m_exit;
	code_handle *m_handback;
	near_state *m_near;
	instruction m_dummy;
	bool m_dirty;
	bool m_guard_stores = false;
	bool m_verify;
	bool m_dry;
	u32 m_label;
	int m_steps_pending;
	u32 m_counted;
	int m_segment;
	std::vector<u32> m_segment_start;
	std::vector<u32> m_segment_length;
	std::vector<clamp_stub> m_stubs;
	std::bitset<ROWS> m_entry;
	u64 m_code[ROWS];
	int m_rows_end;
	std::bitset<ROWS> m_demand_raw;
	std::bitset<ROWS> m_demand_carry;
	u64 m_signature[MODES][PAGES];
	bool m_compiled[MODES][PAGES];
};


std::unique_ptr<roland_xv_device::dsp_recompiler> roland_xv_device::dsp_recompiler::create(roland_xv_device &device)
{
	if (!device.machine().options().drc())
		return nullptr;
	return std::make_unique<dsp_recompiler_impl>(device);
}

roland_xv_device::dsp_recompiler_impl::dsp_recompiler_impl(roland_xv_device &device)
	: m_device(device)
	, m_rows_mapped(device.m_rows_mapped)
	, m_last_row(device.m_rows_mapped - 1)
	, m_budget(device.m_row_budget)
	, m_pc_mask(device.m_pc_mask)
	, m_entry_handle(nullptr)
	, m_nocode(nullptr)
	, m_exit(nullptr)
	, m_handback(nullptr)
	, m_dirty(true)
	, m_verify(getenv("XV_DSP_VERIFY") != nullptr)
	, m_dry(false)
	, m_label(LABEL_LOCAL)
	, m_steps_pending(0)
	, m_counted(0)
	, m_segment(-1)
	, m_code{ 0 }
	, m_rows_end(-1)
{
	m_drcuml = std::make_unique<drcuml_state>(device, CACHE_SIZE);
	m_drcuml->initialize(0, MODES, 11, 0, 0);
	m_near = m_drcuml->cache_alloc_near<near_state>();
	*m_near = near_state();
	std::fill(&m_compiled[0][0], &m_compiled[0][0] + MODES * PAGES, false);
	std::fill(&m_signature[0][0], &m_signature[0][0] + MODES * PAGES, 0);
}

void *roland_xv_device::dsp_recompiler_impl::alloc_near(size_t bytes, size_t align)
{
	struct alignas(16) chunk { u8 bytes[16]; };
	assert(align <= alignof(chunk));
	return m_drcuml->cache_alloc_near<chunk []>((bytes + sizeof(chunk) - 1) / sizeof(chunk));
}

void roland_xv_device::dsp_recompiler_impl::reset()
{
	m_dirty = true;
	flush();
}

//-------------------------------------------------
//  the static code
//-------------------------------------------------

void roland_xv_device::dsp_recompiler_impl::flush()
{
	m_drcuml->reset();
	std::fill(&m_compiled[0][0], &m_compiled[0][0] + MODES * PAGES, false);

	if (!m_entry_handle)
	{
		m_entry_handle = m_drcuml->handle_alloc("entry");
		m_nocode = m_drcuml->handle_alloc("nocode");
		m_exit = m_drcuml->handle_alloc("exit");
		m_handback = m_drcuml->handle_alloc("handback");
	}
	{
		drcuml_block &block = m_drcuml->begin_block(32);
		sink b{ &block, &m_dummy };
		UML_HANDLE(b, *m_entry_handle);
		load_registers(b);
		UML_HASHJMP(b, mem(&m_near->mode), mem(&m_near->pc), *m_nocode);
		block.end();
	}
	{
		drcuml_block &block = m_drcuml->begin_block(32);
		sink b{ &block, &m_dummy };
		UML_HANDLE(b, *m_nocode);
		UML_GETEXP(b, REG_X);
		UML_MOV(b, mem(&m_near->pc), REG_X);
		save_registers(b);
		UML_EXIT(b, EXECUTE_MISSING_CODE);
		block.end();
	}
	{
		drcuml_block &block = m_drcuml->begin_block(32);
		sink b{ &block, &m_dummy };
		UML_HANDLE(b, *m_handback);
		UML_GETEXP(b, REG_X);
		UML_MOV(b, mem(&m_near->pc), REG_X);
		save_registers(b);
		UML_EXIT(b, EXECUTE_INTERPRET);
		block.end();
	}
	{
		drcuml_block &block = m_drcuml->begin_block(32);
		sink b{ &block, &m_dummy };
		UML_HANDLE(b, *m_exit);
		save_registers(b);
		UML_EXIT(b, EXECUTE_DONE);
		block.end();
	}
}

void roland_xv_device::dsp_recompiler_impl::load_registers(sink &b)
{
	dsp_state &s = *m_device.m_dsp;
	UML_DSEXT(b, REG_A, mem(&s.acc[0]), SIZE_DWORD);
	UML_DSEXT(b, REG_B, mem(&s.acc[1]), SIZE_DWORD);
}

void roland_xv_device::dsp_recompiler_impl::save_registers(sink &b)
{
	dsp_state &s = *m_device.m_dsp;
	UML_MOV(b, mem(&s.acc[0]), REG_A);
	UML_MOV(b, mem(&s.acc[1]), REG_B);
}

//-------------------------------------------------
//  the sample
//-------------------------------------------------

void roland_xv_device::dsp_recompiler_impl::run()
{
	if (m_dirty)
		refresh();
	if (m_verify)
		verify();
	else
		execute();
}

void roland_xv_device::dsp_recompiler_impl::execute()
{
	dsp_state &s = *m_device.m_dsp;
	s.steps = 0;
	m_near->pc = 0;
	m_near->mode = s.work_phase & 1;
	for (;;)
	{
		const int result = m_drcuml->execute(*m_entry_handle);
		if (result == EXECUTE_MISSING_CODE && m_near->pc <= u32(m_last_row))
			compile(m_near->pc / PAGE, m_near->mode);
		else
		{
			if (result != EXECUTE_DONE)
				m_device.interpret(m_near->pc, -1);
			break;
		}
	}
}

void roland_xv_device::dsp_recompiler_impl::run_row_callback(void *param)
{
	static_cast<dsp_recompiler_impl *>(param)->run_row();
}

void roland_xv_device::dsp_recompiler_impl::run_row()
{
	roland_xv_device &d = m_device;
	const dsp_row &row = d.m_rows[m_near->row];
	const bool commit = d.condition(row.condition);
	const bool predicate = commit || !row.condition;
	if (row.predicate == dev::PREDICATE_HOST && dev::host_argument(row.w1) && predicate)
		d.host_fired(m_near->row);
	d.execute(row, commit, predicate);
	if (predicate && d.cancels(row))
		d.m_dsp->cancel = 1;
	d.m_dsp->steps++;
}

void roland_xv_device::dsp_recompiler_impl::verify()
{
	roland_xv_device &d = m_device;
	dsp_state &s = *d.m_dsp;
	constexpr int WORK = 2 * dev::WORK_CELLS;
	const dsp_state before = s;
	const std::vector<u32> iram_before(d.m_iram, d.m_iram + dev::IBUS_IRAM_END);
	const std::vector<s32> work_before(d.m_work, d.m_work + WORK);
	const std::vector<u16> late_before(d.m_late_cell, d.m_late_cell + 2);
	const std::vector<s32> high_before(d.m_high_cells, d.m_high_cells + dev::HIGH_CELLS);
	const std::vector<u32> host_before(d.m_host_fired, d.m_host_fired + dev::HOST_WORDS);
	const int links = d.m_link_cells ? dev::LINK_CELLS : 0;
	const std::vector<u32> link_before(d.m_link_cells, d.m_link_cells + links);
	const std::vector<u32> next_before(d.m_link_next, d.m_link_next + links);

	d.interpret();
	const dsp_state expected = s;
	const std::vector<u32> iram_expected(d.m_iram, d.m_iram + dev::IBUS_IRAM_END);
	const std::vector<s32> work_expected(d.m_work, d.m_work + WORK);
	const std::vector<u16> tap_cell_expected(d.m_tap_cell, d.m_tap_cell + dev::TAPS);
	const std::vector<s32> tap_delay_expected(d.m_tap_delay, d.m_tap_delay + dev::TAPS);
	const std::vector<u16> tap_slot_expected(d.m_tap_slot, d.m_tap_slot + dev::TAPS);
	const std::vector<u16> late_expected(d.m_late_cell, d.m_late_cell + 2);
	const std::vector<s32> high_expected(d.m_high_cells, d.m_high_cells + dev::HIGH_CELLS);
	const std::vector<u32> host_expected(d.m_host_fired, d.m_host_fired + dev::HOST_WORDS);
	const std::vector<u32> link_expected(d.m_link_cells, d.m_link_cells + links);
	const std::vector<u32> next_expected(d.m_link_next, d.m_link_next + links);

	s = before;
	std::copy(iram_before.begin(), iram_before.end(), d.m_iram);
	std::copy(work_before.begin(), work_before.end(), d.m_work);
	std::copy(late_before.begin(), late_before.end(), d.m_late_cell);
	std::copy(high_before.begin(), high_before.end(), d.m_high_cells);
	std::copy(host_before.begin(), host_before.end(), d.m_host_fired);
	std::copy(link_before.begin(), link_before.end(), d.m_link_cells);
	std::copy(next_before.begin(), next_before.end(), d.m_link_next);
	execute();

	auto fail = [&] (const char *what, int index, s64 got, s64 want)
	{
		dump_program();
		fatalerror("%s: DSP recompiler disagrees with the interpreter on %s %d: %x, not %x (rows_end %d, cursor %x, phase %d)\n",
				d.tag(), what, index, got, want, d.m_rows_end, before.cursor, before.work_phase);
	};
	for (int n = 0; n < dev::IBUS_IRAM_END; n++)
	{
		if (d.m_iram[n] != iram_expected[n])
			fail("IRAM cell", n, d.m_iram[n], iram_expected[n]);
	}
	for (int n = 0; n < links; n++)
	{
		if (d.m_link_cells[n] != link_expected[n])
			fail("link cell", n, d.m_link_cells[n], link_expected[n]);
		if (d.m_link_next[n] != next_expected[n])
			fail("next link cell", n, d.m_link_next[n], next_expected[n]);
	}
	for (int n = 0; n < WORK; n++)
	{
		if (d.m_work[n] != work_expected[n])
			fail("work cell", n, d.m_work[n], work_expected[n]);
	}
	for (int n = 0; n < dev::HIGH_CELLS; n++)
	{
		if (d.m_high_cells[n] != high_expected[n])
			fail("high cell", n, d.m_high_cells[n], high_expected[n]);
	}
	for (int n = 0; n < int(host_expected.size()); n++)
	{
		if (d.m_host_fired[n] != host_expected[n])
			fail("mode-5 row word", n, d.m_host_fired[n], host_expected[n]);
	}
	if (s.acc[0] != expected.acc[0])
		fail("A", 0, s.acc[0], expected.acc[0]);
	if (s.acc[1] != expected.acc[1])
		fail("B", 0, s.acc[1], expected.acc[1]);
	if (s.product != expected.product)
		fail("P", 0, s.product, expected.product);
	if (s.product_shift != expected.product_shift)
		fail("product shift", 0, s.product_shift, expected.product_shift);
	for (int n = 0; n < 4; n++)
	{
		if (s.latch[n] != expected.latch[n])
			fail("latch", n, s.latch[n], expected.latch[n]);
	}
	if (s.flag != expected.flag)
		fail("flag", 0, s.flag, expected.flag);
	if (s.flag_carry != expected.flag_carry)
		fail("flag carry", 0, s.flag_carry, expected.flag_carry);
	if (s.last_hold != expected.last_hold)
		fail("hold", 0, s.last_hold, expected.last_hold);
	if (!s.last_hold && s.last != expected.last)
		fail("last", 0, s.last, expected.last);
	if (!s.last_hold && s.last_carry != expected.last_carry)
		fail("last carry", 0, s.last_carry, expected.last_carry);
	if (s.steps != expected.steps)
		fail("steps", 0, s.steps, expected.steps);
	if (s.cursor != expected.cursor)
		fail("cursor", 0, s.cursor, expected.cursor);
	if (s.work_phase != expected.work_phase)
		fail("work phase", 0, s.work_phase, expected.work_phase);
	if (s.tap_count != expected.tap_count)
		fail("tap count", 0, s.tap_count, expected.tap_count);
	for (u32 n = 0; n < s.tap_count; n++)
	{
		if (d.m_tap_cell[n] != tap_cell_expected[n])
			fail("tap cell", n, d.m_tap_cell[n], tap_cell_expected[n]);
		if (d.m_tap_delay[n] != tap_delay_expected[n])
			fail("tap delay", n, d.m_tap_delay[n], tap_delay_expected[n]);
		if (d.m_tap_slot[n] != tap_slot_expected[n])
			fail("tap slot", n, d.m_tap_slot[n], tap_slot_expected[n]);
	}
	if (s.late_count != expected.late_count)
		fail("late count", 0, s.late_count, expected.late_count);
	for (u32 n = 0; n < s.late_count; n++)
	{
		if (d.m_late_cell[n] != late_expected[n])
			fail("late cell", n, d.m_late_cell[n], late_expected[n]);
	}
}

void roland_xv_device::dsp_recompiler_impl::dump_program()
{
	FILE *f = fopen("xv_dsp_fail.txt", "w");
	if (!f)
		return;
	fprintf(f, "cursor %x phase %d\n", m_device.m_dsp->cursor, m_device.m_dsp->work_phase);
	for (int n = 0; n <= m_device.m_rows_end; n++)
		fprintf(f, "%03x %04x %04x %04x%s\n", n, m_device.m_rows[n].w0, m_device.m_rows[n].w1, m_device.m_rows[n].operand, m_entry[n] ? " entry" : "");
	fclose(f);
}

//-------------------------------------------------
//  what a page is compiled from
//-------------------------------------------------

u64 roland_xv_device::dsp_recompiler_impl::code_key(int n) const
{
	const dsp_row &r = m_device.m_rows[n];
	const u64 far = r.kind == dev::ROW_FAR_JUMP ? u64(r.target >> 10) << 48 : 0;
	return u64(r.w0) | (u64(r.w1) << 16) | (u64(r.mode2) << 32) | (u64(r.address2) << 35) | (u64(r.second) << 45) | far;
}

void roland_xv_device::dsp_recompiler_impl::touched(int n)
{
	const dsp_row &r = m_device.m_rows[n];
	m_near->immediate[n][0] = r.fields[0].immediate;
	m_near->immediate[n][1] = r.fields[1].immediate;
	m_near->coefficient[n] = r.coefficient;
	if (code_key(n) != m_code[n] || m_device.m_rows_end != m_rows_end)
		m_dirty = true;
}

u64 roland_xv_device::dsp_recompiler_impl::signature(int page) const
{
	u64 hash = 0xcbf2'9ce4'8422'2325ULL;
	for (int n = std::max(page * PAGE - 1, 0); n <= page * PAGE + PAGE && n < ROWS; n++)
	{
		const u64 key = m_code[n] | (u64(n <= m_rows_end) << 46) | (u64(m_entry[n]) << 47);
		for (int byte = 0; byte < 8; byte++)
			hash = (hash ^ ((key >> (8 * byte)) & 0xff)) * 0x100'0000'01b3ULL;
	}
	return hash;
}

void roland_xv_device::dsp_recompiler_impl::refresh()
{
	roland_xv_device &d = m_device;
	m_dirty = false;
	m_rows_end = d.m_rows_end;
	for (int n = 0; n < ROWS; n++)
	{
		const dsp_row &r = d.m_rows[n];
		m_near->immediate[n][0] = r.fields[0].immediate;
		m_near->immediate[n][1] = r.fields[1].immediate;
		m_near->coefficient[n] = r.coefficient;
		m_code[n] = code_key(n);
	}

	m_entry.reset();
	for (int n = 0; n < ROWS; n += PAGE)
		m_entry[n] = true;
	for (int n = 0; n <= d.m_rows_end && n < ROWS; n++)
	{
		const dsp_row &r = d.m_rows[n];
		if (r.kind == dev::ROW_BRANCH)
			m_entry[(n + 1 + r.displacement) & m_pc_mask] = true;
		else if (flow(r))
			m_entry[r.target] = true;
	}
	for (int n = 0; n + 2 < ROWS; n++)
	{
		const dsp_row &r = d.m_rows[n];
		if (flow(r) && n <= d.m_rows_end && m_entry[n + 1])
			m_entry[n + 2] = true;
	}

	for (int page = 0; page < PAGES; page++)
	{
		const u64 sig = signature(page);
		for (int mode = 0; mode < MODES; mode++)
		{
			if (m_compiled[mode][page] && sig != m_signature[mode][page])
			{
				m_drcuml->hash_invalidate_range(page * PAGE, page * PAGE + PAGE - 1);
				m_compiled[0][page] = m_compiled[1][page] = false;
			}
		}
	}
}

void roland_xv_device::dsp_recompiler_impl::compile(int page, int mode)
{
	if (m_compiled[mode][page])
	{
		dump_program();
		fatalerror("%s: DSP recompiler has no code for row %x of a compiled page\n", m_device.tag(), m_near->pc);
	}
	for (int attempt = 0; ; attempt++)
	{
		try
		{
			m_demand_raw.reset();
			m_demand_carry.reset();
			m_segment_start.clear();
			m_segment_length.clear();
			m_dry = true;
			walk(page, mode, nullptr);
			m_dry = false;
			drcuml_block &block = m_drcuml->begin_block(MAX_INSTRUCTIONS);
			walk(page, mode, &block);
			block.end();
			m_signature[mode][page] = signature(page);
			m_compiled[mode][page] = true;
			return;
		}
		catch (drcuml_block::abort_compilation &)
		{
			m_dry = false;
			if (attempt)
				fatalerror("%s: DSP recompiler cannot compile page %d\n", m_device.tag(), page);
			flush();
		}
	}
}

//-------------------------------------------------
//  a page
//-------------------------------------------------

void roland_xv_device::dsp_recompiler_impl::walk(int page, int mode, drcuml_block *block)
{
	sink b{ block, &m_dummy };
	const int start = page * PAGE;
	const int end = start + PAGE;
	const int rows_end = m_device.m_rows_end;
	context c;
	bool reachable = false;
	m_label = LABEL_LOCAL;
	m_steps_pending = 0;
	m_counted = 0;
	m_segment = -1;
	m_stubs.clear();

	int n = start;
	while (n < end)
	{
		if (m_entry[n])
		{
			if (reachable)
			{
				emit_charge(b);
				emit_materialize(b, c);
			}
			UML_HASH(b, mode, n);
			UML_LABEL(b, LABEL_ROW + n);
			c = context();
			reachable = true;
			open_segment(b, c, n);
		}
		if (!reachable)
		{
			n++;
			continue;
		}

		if (n > rows_end)
		{
			emit_merge(b, c);
			c.last_hold = HOLD_SET;
			emit_materialize(b, c);
			dsp_state &s = *m_device.m_dsp;
			UML_ADD(b, REG_X, mem(&s.steps), m_steps_pending + m_rows_mapped - n);
			UML_CMP(b, REG_X, m_budget);
			UML_MOVc(b, COND_A, REG_X, m_budget);
			UML_MOV(b, mem(&s.steps), REG_X);
			m_steps_pending = 0;
			UML_EXH(b, *m_exit, 0);
			reachable = false;
			n++;
			continue;
		}

		const dsp_row &r = m_device.m_rows[n];
		if (flow(r))
		{
			const int next = emit_branch(b, c, n, mode, start, end, reachable);
			if (reachable && next < end && !m_entry[next])
				open_segment(b, c, next);
			n = next;
			continue;
		}

		emit_any_row(b, c, n, mode);
		if (n == m_last_row)
		{
			emit_merge(b, c);
			c.last_hold = HOLD_SET;
			emit_charge(b);
			emit_materialize(b, c);
			UML_EXH(b, *m_exit, 0);
			reachable = false;
		}
		n++;
	}
	if (reachable)
	{
		emit_charge(b);
		emit_materialize(b, c);
		emit_goto(b, n, mode, start, end);
	}
	close_segment();
	emit_stubs(b);
}

void roland_xv_device::dsp_recompiler_impl::open_segment(sink &b, const context &c, int n)
{
	close_segment();
	m_segment = m_dry ? int(m_segment_start.size()) : m_segment + 1;
	if (m_dry)
	{
		m_segment_start.push_back(m_counted);
		m_segment_length.push_back(0);
	}
	const u32 length = m_dry ? 0 : m_segment_length[m_segment];
	if (m_dry || length)
	{
		dsp_state &s = *m_device.m_dsp;
		const code_label ok = m_label++;
		UML_CMP(b, mem(&s.steps), m_budget - 1 - length);
		UML_JMPc(b, COND_BE, ok);
		emit_materialize(b, c);
		UML_EXH(b, *m_handback, n);
		UML_LABEL(b, ok);
	}
}

void roland_xv_device::dsp_recompiler_impl::close_segment()
{
	if (m_dry && m_segment >= 0)
		m_segment_length[m_segment] = m_counted - m_segment_start[m_segment];
	if (m_dry)
		m_segment = -1;
}

int roland_xv_device::dsp_recompiler_impl::emit_branch(sink &b, context &c, int n, int mode, int start, int end, bool &reachable)
{
	roland_xv_device &d = m_device;
	dsp_state &s = *d.m_dsp;
	const dsp_row &r = d.m_rows[n];
	const int slot = n + 1;

	if (slot >= m_last_row || flow(d.m_rows[slot]))
	{
		emit_handback(b, c, n);
		reachable = false;
		return slot;
	}

	const int target = r.kind == dev::ROW_BRANCH ? (n + 1 + r.displacement) & m_pc_mask : r.target;
	const bool dynamic = r.kind != dev::ROW_JUMP && r.condition > 1;
	if (dynamic)
	{
		const condition_t cond = emit_condition(b, c, r.condition);
		UML_SETc(b, cond, mem(&m_near->taken));
	}

	const dsp_row &slot_row = d.m_rows[slot];
	if (r.inert && target == n && slot_row.inert && slot_row.kind == dev::ROW_PLAIN && c.last_hold != HOLD_CLEAR)
	{
		const code_label go = m_label++;
		if (dynamic)
		{
			UML_TEST(b, mem(&m_near->taken), 1);
			UML_JMPc(b, COND_Z, go);
		}
		if (c.last_hold == HOLD_DYNAMIC)
		{
			UML_LOAD(b, REG_X, &s.last_hold, 0, SIZE_BYTE, SCALE_x1);
			UML_TEST(b, REG_X, 1);
			UML_JMPc(b, COND_Z, go);
		}
		emit_materialize(b, c);
		UML_MOV(b, mem(&s.steps), m_budget);
		m_steps_pending = 0;
		UML_EXH(b, *m_exit, 0);
		UML_LABEL(b, go);
		if (!dynamic && c.last_hold == HOLD_SET)
		{
			reachable = false;
			return slot;
		}
	}

	emit_row(b, c, n, mode, 1, 1);
	m_steps_pending++;
	m_counted++;
	emit_any_row(b, c, slot, mode);
	emit_charge(b);

	const code_label fall = m_label++;
	if (dynamic)
	{
		UML_TEST(b, mem(&m_near->taken), 1);
		UML_JMPc(b, COND_Z, fall);
	}
	emit_materialize(b, c);
	emit_goto(b, target, mode, start, end);
	if (!dynamic)
	{
		reachable = false;
		return (slot < end && m_entry[slot]) ? slot : slot + 1;
	}
	UML_LABEL(b, fall);

	if (slot >= end || m_entry[slot])
	{
		emit_materialize(b, c);
		emit_goto(b, slot + 1, mode, start, end);
		reachable = false;
		return slot < end ? slot : slot + 1;
	}
	return slot + 1;
}

void roland_xv_device::dsp_recompiler_impl::emit_any_row(sink &b, context &c, int n, int mode)
{
	const dsp_row &r = m_device.m_rows[n];
	if (r.kind == dev::ROW_PREDICATED && (r.special || r.predicate == dev::PREDICATE_HOST))
	{
		emit_charge(b);
		emit_materialize(b, c);
		save_registers(b);
		UML_MOV(b, mem(&m_near->row), n);
		UML_CALLC(b, run_row_callback, this);
		load_registers(b);
		c = context();
		m_counted++;
		return;
	}

	if (r.kind != dev::ROW_PREDICATED || r.condition <= 1)
		emit_row(b, c, n, mode, r.kind != dev::ROW_PREDICATED || r.condition == 1, 1);
	else if (!same_fields(r.fields[0], r.fields[1]))
	{
		const code_label other = m_label++;
		const code_label join = m_label++;
		const condition_t cond = emit_condition(b, c, r.condition ^ 1);
		UML_JMPc(b, cond, other);
		context taken = c;
		emit_row(b, taken, n, mode, 1, 1);
		UML_JMP(b, join);
		UML_LABEL(b, other);
		emit_row(b, c, n, mode, 0, 0);
		UML_LABEL(b, join);
		if (!(taken.flag == c.flag) || !(taken.last == c.last) || taken.last_hold != c.last_hold)
			fatalerror("%s: DSP recompiler: the predicate's two field sets leave row %x's flag chain apart\n", m_device.tag(), n);
		if (taken.product_shift != c.product_shift)
			c.product_shift = DYNAMIC;
		c.narrow[0] = c.narrow[0] && taken.narrow[0];
		c.narrow[1] = c.narrow[1] && taken.narrow[1];
	}
	else if (r.gated || (r.second && m_device.parameter_alternative(r)))
		emit_row(b, c, n, mode, DYNAMIC, DYNAMIC);
	else
		emit_row(b, c, n, mode, 1, 1);
	m_steps_pending++;
	m_counted++;
}

bool roland_xv_device::dsp_recompiler_impl::same_fields(const dsp_fields &a, const dsp_fields &b)
{
	return a.left == b.left && a.right == b.right && a.source == b.source && a.shift == b.shift
			&& a.negate_left == b.negate_left && a.negate_right == b.negate_right && a.clamp == b.clamp
			&& a.multiply == b.multiply && a.cell_coefficient == b.cell_coefficient;
}

u8 roland_xv_device::dsp_recompiler_impl::consumed_latches(const dsp_row &r, const dsp_fields &f) const
{
	u8 consumed = 0;
	if (!r.hold)
	{
		if (f.left >= dev::LEFT_R && f.left <= dev::LEFT_M)
			consumed |= 1 << (f.left - dev::LEFT_R);
		if (f.right == dev::RIGHT_R)
			consumed |= 1 << 0;
	}
	const bool product = f.multiply || f.cell_coefficient || f.source >= dev::SOURCE_S;
	if (product && f.source <= dev::SOURCE_C)
		consumed |= 1 << f.source;
	if (f.cell_coefficient || f.source == dev::SOURCE_S)
		consumed |= 1 << 3;
	return consumed;
}

//-------------------------------------------------
//  a row, in the order execute() takes it
//-------------------------------------------------

void roland_xv_device::dsp_recompiler_impl::emit_row(sink &b, context &c, int n, int mode, int commit, int predicate)
{
	roland_xv_device &d = m_device;
	dsp_state &s = *d.m_dsp;
	const dsp_row &r = d.m_rows[n];
	const int field = predicate == 0 ? 1 : 0;
	const dsp_fields &f = r.fields[field];
	m_guard_stores = after_cancel(n);

	if (r.inert)
	{
		if (m_guard_stores)
			UML_MOV(b, mem(&s.cancel), 0);
		emit_merge(b, c);
		c.last_hold = HOLD_SET;
		return;
	}

	if (commit == DYNAMIC)
	{
		const condition_t cond = emit_condition(b, c, r.condition);
		UML_SETc(b, cond, mem(&m_near->commit));
	}

	const u8 consumed = consumed_latches(r, f);
	u8 deferred = 0;
	if (r.mode != dev::MEM_NONE || r.address)
		emit_access(b, c, r.mode, r.address, mode, consumed, deferred);
	if (r.second)
	{
		if (predicate == 1 || !d.parameter_alternative(r))
			emit_access(b, c, r.mode2, r.address2, mode, consumed, deferred);
		else if (predicate == 0)
			emit_alternative(b, c, r, mode, consumed, deferred);
		else if (r.mode2 < dev::MEM_READ_R && d.parameter_store(r))
			emit_access(b, c, r.mode2, r.address2, mode, consumed, deferred);
		else
		{
			const u8 maybe = consumed & ((r.mode2 >= dev::MEM_READ_R) ? (1 << (r.mode2 - dev::MEM_READ_R)) : 0);
			for (int latch = 0; latch < 4; latch++)
			{
				if (BIT(maybe, latch) && !BIT(deferred, latch))
					UML_MOV(b, mem(&m_near->scratch[latch]), mem(&s.latch[latch]));
			}
			const code_label other = m_label++;
			const code_label join = m_label++;
			UML_TEST(b, mem(&m_near->commit), 1);
			UML_JMPc(b, COND_Z, other);
			emit_access(b, c, r.mode2, r.address2, mode, consumed, deferred);
			UML_JMP(b, join);
			UML_LABEL(b, other);
			emit_alternative(b, c, r, mode, consumed, deferred);
			UML_LABEL(b, join);
		}
	}

	if (!r.hold)
	{
		bool have_left = true, have_right = true;
		switch (f.left)
		{
		case dev::LEFT_ZERO:
			have_left = false;
			break;
		case dev::LEFT_R:
		case dev::LEFT_S:
		case dev::LEFT_M:
			UML_DSEXT(b, REG_X, mem(&s.latch[f.left - dev::LEFT_R]), SIZE_DWORD);
			UML_DSHL(b, REG_X, REG_X, 4);
			break;
		case dev::LEFT_A:
		case dev::LEFT_B:
			UML_DMOV(b, REG_X, f.left == dev::LEFT_A ? REG_A : REG_B);
			if (!c.narrow[f.left - dev::LEFT_A])
				emit_clamp(b, REG_X, -0x800'0000, 0x7ff'ffff);
			break;
		default:
			UML_DMOV(b, REG_X, f.left == dev::LEFT_MAG_A ? REG_A : REG_B);
			if (!c.narrow[f.left - dev::LEFT_MAG_A])
				emit_clamp(b, REG_X, -0x800'0000, 0x7ff'ffff);
			UML_DSAR(b, REG_T, REG_X, 63);
			UML_DXOR(b, REG_X, REG_X, REG_T);
			UML_DSUB(b, REG_X, REG_X, REG_T);
			break;
		}
		switch (f.right)
		{
		case dev::RIGHT_ZERO:
			have_right = false;
			break;
		case dev::RIGHT_A:
		case dev::RIGHT_B:
			UML_DMOV(b, REG_Y, f.right == dev::RIGHT_A ? REG_A : REG_B);
			if (!c.narrow[f.right - dev::RIGHT_A])
				emit_clamp(b, REG_Y, -0x800'0000, 0x7ff'ffff);
			break;
		case dev::RIGHT_R:
			UML_DSEXT(b, REG_Y, mem(&s.latch[0]), SIZE_DWORD);
			UML_DSHL(b, REG_Y, REG_Y, 4);
			break;
		case dev::RIGHT_P:
			UML_DMOV(b, REG_Y, mem(&s.product));
			emit_clamp(b, REG_Y, -0x800'0000, 0x7ff'ffff);
			if (c.product_shift == DYNAMIC)
			{
				UML_LOAD(b, REG_T, &s.product_shift, 0, SIZE_BYTE, SCALE_x1);
				UML_DSAR(b, REG_Y, REG_Y, REG_T);
			}
			else if (c.product_shift)
				UML_DSAR(b, REG_Y, REG_Y, c.product_shift);
			break;
		default:
			UML_DSEXT(b, REG_Y, mem(&m_near->immediate[n][field]), SIZE_DWORD);
			break;
		}

		if (have_left && have_right)
		{
			if (f.negate_left && f.negate_right)
			{
				UML_DADD(b, REG_T, REG_X, REG_Y);
				UML_DSUB(b, REG_T, 0, REG_T);
			}
			else if (f.negate_left)
				UML_DSUB(b, REG_T, REG_Y, REG_X);
			else if (f.negate_right)
				UML_DSUB(b, REG_T, REG_X, REG_Y);
			else
				UML_DADD(b, REG_T, REG_X, REG_Y);
		}
		else if (have_left)
		{
			if (f.negate_left)
				UML_DSUB(b, REG_T, 0, REG_X);
			else
				UML_DMOV(b, REG_T, REG_X);
		}
		else if (have_right)
		{
			if (f.negate_right)
				UML_DSUB(b, REG_T, 0, REG_Y);
			else
				UML_DMOV(b, REG_T, REG_Y);
		}
		else
			UML_DMOV(b, REG_T, 0);
		UML_DBFXS(b, REG_T, REG_T, 0, 29);
		if (m_demand_raw[n])
			UML_MOV(b, mem(&m_near->raw[n]), REG_T);

		if (m_demand_carry[n])
		{
			s64 constant = int(f.negate_left) + int(f.negate_right);
			if (have_left)
			{
				if (f.negate_left)
					UML_DXOR(b, REG_X, REG_X, MASK29);
				UML_DAND(b, REG_X, REG_X, MASK29);
			}
			else if (f.negate_left)
				constant += MASK29;
			if (have_right)
			{
				if (f.negate_right)
					UML_DXOR(b, REG_Y, REG_Y, MASK29);
				UML_DAND(b, REG_Y, REG_Y, MASK29);
			}
			else if (f.negate_right)
				constant += MASK29;
			if (!have_left && !have_right)
				UML_MOV(b, mem(&m_near->carry[n]), constant > MASK29 ? 1 : 0);
			else
			{
				const uml::parameter sum = have_left ? REG_X : REG_Y;
				if (have_left && have_right)
					UML_DADD(b, REG_X, REG_X, REG_Y);
				if (constant)
					UML_DADD(b, sum, sum, constant);
				UML_DCMP(b, sum, MASK29);
				UML_SETc(b, COND_A, mem(&m_near->carry[n]));
			}
		}

		if (r.wrap)
		{
			UML_DBFXS(b, REG_T, REG_T, 0, 28);
		}
		else if (f.clamp)
			emit_clamp(b, REG_T, -0x800'0000, 0x7ff'ffff);
	}

	enum { COEFFICIENT_NONE, COEFFICIENT_LOW, COEFFICIENT_OPERAND, COEFFICIENT_CELL, COEFFICIENT_A, COEFFICIENT_S } coefficient;
	if (f.multiply)
		coefficient = f.cell_coefficient ? COEFFICIENT_LOW : COEFFICIENT_OPERAND;
	else if (f.cell_coefficient)
		coefficient = COEFFICIENT_CELL;
	else if (f.source >= dev::SOURCE_M)
		coefficient = COEFFICIENT_A;
	else if (f.source == dev::SOURCE_S)
		coefficient = COEFFICIENT_S;
	else
		coefficient = COEFFICIENT_NONE;
	if (coefficient != COEFFICIENT_NONE)
	{
		if (f.source == dev::SOURCE_ZERO)
			UML_DMOV(b, mem(&s.product), 0);
		else
		{
			switch (f.source)
			{
			case dev::SOURCE_R:
			case dev::SOURCE_S:
			case dev::SOURCE_M:
			case dev::SOURCE_C:
				UML_DSEXT(b, REG_X, mem(&s.latch[f.source]), SIZE_DWORD);
				break;
			case dev::SOURCE_A:
			case dev::SOURCE_B:
				UML_DSAR(b, REG_X, f.source == dev::SOURCE_A ? REG_A : REG_B, 4);
				if (!c.narrow[f.source - dev::SOURCE_A])
					emit_clamp(b, REG_X, -0x80'0000, 0x7f'ffff);
				break;
			default:
				UML_DMOV(b, REG_X, mem(&s.product));
				UML_DSAR(b, REG_X, REG_X, 4);
				UML_DSEXT(b, REG_X, REG_X, SIZE_DWORD);
				emit_clamp(b, REG_X, -0x80'0000, 0x7f'ffff);
				break;
			}
			switch (coefficient)
			{
			case COEFFICIENT_LOW:
				UML_DSEXT(b, REG_Y, mem(&s.latch[3]), SIZE_DWORD);
				UML_DAND(b, REG_Y, REG_Y, 0xff);
				UML_DSHL(b, REG_Y, REG_Y, 15);
				break;
			case COEFFICIENT_OPERAND:
				UML_DSEXT(b, REG_Y, mem(&m_near->coefficient[n]), SIZE_DWORD);
				break;
			case COEFFICIENT_CELL:
				UML_DSEXT(b, REG_Y, mem(&s.latch[3]), SIZE_DWORD);
				UML_DAND(b, REG_Y, REG_Y, ~u64(0xff));
				break;
			case COEFFICIENT_A:
				UML_DSAR(b, REG_Y, REG_A, 4);
				if (!c.narrow[0])
					emit_clamp(b, REG_Y, -0x80'0000, 0x7f'ffff);
				UML_DAND(b, REG_Y, REG_Y, ~u64(0xff));
				break;
			default:
				UML_DSEXT(b, REG_Y, mem(&s.latch[3]), SIZE_DWORD);
				UML_DSAR(b, REG_Y, REG_Y, 8);
				UML_DOR(b, REG_Y, REG_Y, 0x8000);
				UML_DSEXT(b, REG_Y, REG_Y, SIZE_WORD);
				UML_DSHL(b, REG_Y, REG_Y, 8);
				break;
			}
			UML_DMULSLW(b, REG_X, REG_X, REG_Y);
			UML_DSAR(b, REG_X, REG_X, 19 - f.shift);
			UML_DMOV(b, mem(&s.product), REG_X);
		}
		const int shift = f.multiply && f.cell_coefficient ? 15 : 0;
		if (c.product_shift != shift)
		{
			UML_STORE(b, &s.product_shift, 0, shift, SIZE_BYTE, SCALE_x1);
			c.product_shift = shift;
		}
	}

	if (!r.hold)
	{
		const uml::parameter acc = r.to_b ? REG_B : REG_A;
		const bool narrow = r.wrap || f.clamp;
		if (!r.gated || commit == 1)
		{
			UML_DMOV(b, acc, REG_T);
			c.narrow[r.to_b] = narrow;
		}
		else if (commit == DYNAMIC)
		{
			UML_TEST(b, mem(&m_near->commit), 1);
			UML_DMOVc(b, COND_NZ, acc, REG_T);
			c.narrow[r.to_b] = c.narrow[r.to_b] && narrow;
		}
	}

	for (int latch = 0; latch < 4; latch++)
	{
		if (BIT(deferred, latch))
			UML_MOV(b, mem(&s.latch[latch]), mem(&m_near->scratch[latch]));
	}
	if (m_guard_stores)
	{
		UML_MOV(b, mem(&s.cancel), 0);
		m_guard_stores = false;
	}

	emit_merge(b, c);
	if (r.hold)
		c.last_hold = HOLD_SET;
	else
	{
		c.last = { chain_value::ROW, u16(n) };
		if (!r.gated || !r.condition || commit == 1)
			c.last_hold = HOLD_CLEAR;
		else if (commit == 0)
			c.last_hold = HOLD_SET;
		else
		{
			UML_MOV(b, REG_X, mem(&m_near->commit));
			UML_XOR(b, REG_X, REG_X, 1);
			UML_STORE(b, &s.last_hold, 0, REG_X, SIZE_BYTE, SCALE_x1);
			c.last_hold = HOLD_DYNAMIC;
		}
	}
}

void roland_xv_device::dsp_recompiler_impl::emit_access(sink &b, const context &c, int mode, u16 address, int bus_mode, u8 consumed, u8 &deferred)
{
	roland_xv_device &d = m_device;
	dsp_state &s = *d.m_dsp;
	const bool guarded = m_guard_stores && mode >= dev::MEM_STORE_P && mode <= dev::MEM_STORE_B;
	code_label guard_skip(0);
	if (guarded)
	{
		guard_skip = m_label++;
		UML_TEST(b, mem(&s.cancel), 1);
		UML_JMPc(b, COND_NZ, guard_skip);
	}
	switch (mode)
	{
	case dev::MEM_NONE:
		if (BIT(address, 9))
		{
			const code_label skip = m_label++;
			UML_MOV(b, REG_X, mem(&s.tap_count));
			UML_CMP(b, REG_X, dev::TAPS);
			UML_JMPc(b, COND_AE, skip);
			UML_DSAR(b, REG_Y, BIT(address, 8) ? REG_B : REG_A, 4);
			UML_STORE(b, d.m_tap_delay, REG_X, REG_Y, SIZE_DWORD, SCALE_x4);
			UML_STORE(b, d.m_tap_cell, REG_X, d.m_tap_base ? d.m_tap_base + (address & 0xff) : address | 0x100, SIZE_WORD, SCALE_x2);
			UML_ADD(b, REG_Y, mem(&s.steps), m_steps_pending);
			UML_STORE(b, d.m_tap_slot, REG_X, REG_Y, SIZE_WORD, SCALE_x2);
			UML_ADD(b, mem(&s.tap_count), REG_X, 1);
			UML_LABEL(b, skip);
		}
		break;
	case dev::MEM_STORE_P:
		if (address < dev::IBUS_BANK || high_store(address))
		{
			UML_DMOV(b, REG_X, mem(&s.product));
			UML_DSAR(b, REG_X, REG_X, 4);
			UML_DSEXT(b, REG_X, REG_X, SIZE_DWORD);
			emit_clamp(b, REG_X, -0x80'0000, 0x7f'ffff);
			emit_cell_write(b, address, bus_mode);
		}
		break;
	case dev::MEM_STORE_A:
	case dev::MEM_STORE_B:
		if (address < dev::IBUS_BANK || high_store(address))
		{
			UML_DSAR(b, REG_X, mode == dev::MEM_STORE_A ? REG_A : REG_B, 4);
			if (!c.narrow[mode - dev::MEM_STORE_A])
				emit_clamp(b, REG_X, -0x80'0000, 0x7f'ffff);
			emit_cell_write(b, address, bus_mode);
		}
		break;
	default:
	{
		const int latch = mode - dev::MEM_READ_R;
		emit_cell_read(b, address, bus_mode);
		if (BIT(consumed, latch))
		{
			UML_MOV(b, mem(&m_near->scratch[latch]), REG_X);
			deferred |= 1 << latch;
		}
		else
			UML_MOV(b, mem(&s.latch[latch]), REG_X);
		break;
	}
	}
	if (guarded)
		UML_LABEL(b, guard_skip);
}

void roland_xv_device::dsp_recompiler_impl::emit_alternative(sink &b, const context &c, const dsp_row &r, int bus_mode, u8 consumed, u8 &deferred)
{
	if (r.mode2 >= dev::MEM_READ_R)
		emit_access(b, c, r.mode2, dev::IBUS_BANK + r.argument, bus_mode, consumed, deferred);
	else if (m_device.parameter_store(r))
		emit_access(b, c, r.mode2, r.address2, bus_mode, consumed, deferred);
}

void roland_xv_device::dsp_recompiler_impl::emit_cell_read(sink &b, u16 address, int bus_mode)
{
	roland_xv_device &d = m_device;
	if (address < dev::IBUS_STATIC)
	{
		UML_ADD(b, REG_Y, mem(&d.m_dsp->cursor), address);
		UML_AND(b, REG_Y, REG_Y, dev::RING_CELLS - 1);
		UML_LOAD(b, REG_X, d.m_iram, REG_Y, SIZE_DWORD, SCALE_x4);
		UML_BFXS(b, REG_X, REG_X, 0, 24);
	}
	else if (address < dev::IBUS_MIX && d.m_link_cells && address < dev::IBUS_LINK_STATIC)
	{
		UML_ADD(b, REG_Y, mem(&d.m_dsp->cursor), address);
		UML_AND(b, REG_Y, REG_Y, dev::LINK_RING - 1);
		UML_LOAD(b, REG_X, d.m_link_cells, REG_Y, SIZE_DWORD, SCALE_x4);
		UML_BFXS(b, REG_X, REG_X, 0, 24);
	}
	else if (address < dev::IBUS_MIX && d.m_link_cells)
		UML_BFXS(b, REG_X, mem(&d.m_link_cells[address - dev::IBUS_STATIC]), 0, 24);
	else if (address < dev::IBUS_MIX)
	{
		if (d.m_static_link && BIT(address, 0))
			UML_MOV(b, REG_X, mem(&d.m_static_link[(address - dev::IBUS_STATIC) >> 1]));
		else
			UML_BFXS(b, REG_X, mem(&d.m_iram[address]), 0, 24);
	}
	else if (address < dev::IBUS_BANK)
		UML_MOV(b, REG_X, mem(&d.m_work[bus_mode * dev::WORK_CELLS + address - dev::IBUS_MIX]));
	else if (address < dev::IBUS_BANK_END)
	{
		const int index = address - dev::IBUS_BANK;
		UML_ADD(b, REG_Y, mem(&d.m_dsp->steps), m_steps_pending);
		UML_MOV(b, REG_X, mem(&d.m_bank[index]));
		UML_CMP(b, REG_Y, dev::bank_slot(index));
		UML_MOVc(b, COND_AE, REG_X, mem(&d.m_bank_next[index]));
	}
	else
		UML_MOV(b, REG_X, mem(&d.m_high_cells[address - dev::IBUS_BANK_END]));
}

void roland_xv_device::dsp_recompiler_impl::emit_cell_write(sink &b, u16 address, int bus_mode)
{
	roland_xv_device &d = m_device;
	if (address < dev::IBUS_STATIC)
	{
		UML_ADD(b, REG_Y, mem(&d.m_dsp->cursor), address);
		UML_AND(b, REG_Y, REG_Y, dev::RING_CELLS - 1);
		UML_STORE(b, d.m_iram, REG_Y, REG_X, SIZE_DWORD, SCALE_x4);
	}
	else if (address < dev::IBUS_MIX && d.m_link_cells && address < dev::IBUS_LINK_STATIC)
	{
		UML_ADD(b, REG_Y, mem(&d.m_dsp->cursor), address);
		UML_AND(b, REG_Y, REG_Y, dev::LINK_RING - 1);
		UML_STORE(b, d.m_link_cells, REG_Y, REG_X, SIZE_DWORD, SCALE_x4);
		UML_STORE(b, d.m_link_next, REG_Y, REG_X, SIZE_DWORD, SCALE_x4);
	}
	else if (address < dev::IBUS_MIX && d.m_link_cells)
	{
		UML_MOV(b, mem(&d.m_link_cells[address - dev::IBUS_STATIC]), REG_X);
		UML_STORE(b, d.m_link_next, address - dev::IBUS_STATIC, REG_X, SIZE_DWORD, SCALE_x4);
	}
	else if (address < dev::IBUS_MIX)
		UML_MOV(b, mem(&d.m_iram[address]), REG_X);
	else if (address < dev::IBUS_BANK)
		UML_MOV(b, mem(&d.m_work[bus_mode * dev::WORK_CELLS + address - dev::IBUS_MIX]), REG_X);
	else if (high_store(address))
		UML_MOV(b, mem(&d.m_high_cells[address - dev::IBUS_BANK_END]), REG_X);
}

void roland_xv_device::dsp_recompiler_impl::emit_clamp(sink &b, uml::parameter reg, s64 low, s64 high)
{
	const clamp_stub stub{ m_label++, m_label++, m_label++, reg, low, high };
	UML_DCMP(b, reg, high);
	UML_JMPc(b, COND_G, stub.high_label);
	UML_DCMP(b, reg, low);
	UML_JMPc(b, COND_L, stub.low_label);
	UML_LABEL(b, stub.back);
	m_stubs.push_back(stub);
}

void roland_xv_device::dsp_recompiler_impl::emit_stubs(sink &b)
{
	for (const clamp_stub &stub : m_stubs)
	{
		UML_LABEL(b, stub.high_label);
		UML_DMOV(b, stub.reg, stub.high);
		UML_JMP(b, stub.back);
		UML_LABEL(b, stub.low_label);
		UML_DMOV(b, stub.reg, stub.low);
		UML_JMP(b, stub.back);
	}
	m_stubs.clear();
}

//-------------------------------------------------
//  the flag chain
//-------------------------------------------------

condition_t roland_xv_device::dsp_recompiler_impl::emit_condition(sink &b, const context &c, int code)
{
	dsp_state &s = *m_device.m_dsp;
	const chain_value &v = c.flag;
	uml::parameter value = v.kind == chain_value::ROW ? mem(&m_near->raw[v.row]) : v.kind == chain_value::IN_LAST ? mem(&s.last) : mem(&s.flag);
	const bool wants_value = code != 4 && code != 5;
	const bool wants_carry = code == 4 || code == 5 || code >= 0xc;
	if (wants_value)
		demand_raw(v);
	if (wants_carry)
	{
		demand_carry(v);
		if (v.kind == chain_value::ROW)
			UML_MOV(b, REG_X, mem(&m_near->carry[v.row]));
		else
			UML_LOAD(b, REG_X, v.kind == chain_value::IN_LAST ? &s.last_carry : &s.flag_carry, 0, SIZE_BYTE, SCALE_x1);
	}
	if (m_device.m_wx_lineage && wants_value && v.kind != chain_value::ROW)
	{
		UML_MOV(b, REG_Y, value);
		UML_SHL(b, REG_T, REG_Y, 1);
		UML_XOR(b, REG_T, REG_T, REG_Y);
		UML_AND(b, REG_T, REG_T, dev::FLAG_ZERO);
		UML_XOR(b, REG_Y, REG_Y, REG_T);
		if (code < 6 || code > 9)
		{
			UML_SHR(b, REG_T, REG_T, 30);
			UML_SUB(b, REG_T, REG_T, 1);
			UML_AND(b, REG_Y, REG_Y, REG_T);
		}
		value = REG_Y;
	}
	switch (code)
	{
	case 0x2: UML_TEST(b, value, 0xffff'ffff); return COND_Z;
	case 0x3: UML_TEST(b, value, 0xffff'ffff); return COND_NZ;
	case 0x4: UML_TEST(b, REG_X, 1); return COND_NZ;
	case 0x5: UML_TEST(b, REG_X, 1); return COND_Z;
	case 0x6:
	case 0x7:
		UML_ADD(b, REG_Y, value, 0x800'0000);
		UML_CMP(b, REG_Y, 0x1000'0000);
		return code == 0x6 ? COND_AE : COND_B;
	case 0x8: UML_CMP(b, value, 0); return COND_GE;
	case 0x9: UML_CMP(b, value, 0); return COND_L;
	case 0xa: UML_CMP(b, value, 0); return COND_G;
	case 0xb: UML_CMP(b, value, 0); return COND_LE;
	case 0xc:
	case 0xd:
		UML_CMP(b, value, 0);
		UML_SETc(b, COND_E, REG_Y);
		UML_OR(b, REG_X, REG_X, REG_Y);
		UML_TEST(b, REG_X, 1);
		return code == 0xc ? COND_NZ : COND_Z;
	default:
		UML_CMP(b, value, 0);
		UML_SETc(b, COND_NE, REG_Y);
		UML_AND(b, REG_X, REG_X, REG_Y);
		UML_TEST(b, REG_X, 1);
		return code == 0xe ? COND_NZ : COND_Z;
	}
}

void roland_xv_device::dsp_recompiler_impl::emit_merge(sink &b, context &c)
{
	dsp_state &s = *m_device.m_dsp;
	if (c.last_hold == HOLD_CLEAR)
		c.flag = c.last;
	else if (c.last_hold == HOLD_DYNAMIC)
	{
		emit_store_flag(b, c);
		demand_raw(c.last);
		demand_carry(c.last);
		const code_label skip = m_label++;
		UML_LOAD(b, REG_X, &s.last_hold, 0, SIZE_BYTE, SCALE_x1);
		UML_TEST(b, REG_X, 1);
		UML_JMPc(b, COND_NZ, skip);
		if (c.last.kind == chain_value::ROW)
		{
			UML_MOV(b, mem(&s.flag), mem(&m_near->raw[c.last.row]));
			UML_MOV(b, REG_X, mem(&m_near->carry[c.last.row]));
		}
		else
		{
			UML_MOV(b, mem(&s.flag), mem(&s.last));
			UML_LOAD(b, REG_X, &s.last_carry, 0, SIZE_BYTE, SCALE_x1);
		}
		UML_STORE(b, &s.flag_carry, 0, REG_X, SIZE_BYTE, SCALE_x1);
		UML_LABEL(b, skip);
		c.flag = { chain_value::IN_FLAG, 0 };
	}
}

void roland_xv_device::dsp_recompiler_impl::emit_materialize(sink &b, const context &c)
{
	dsp_state &s = *m_device.m_dsp;
	emit_store_flag(b, c);
	if (c.last_hold != HOLD_SET && c.last.kind == chain_value::ROW)
	{
		demand_raw(c.last);
		demand_carry(c.last);
		UML_MOV(b, mem(&s.last), mem(&m_near->raw[c.last.row]));
		UML_MOV(b, REG_X, mem(&m_near->carry[c.last.row]));
		UML_STORE(b, &s.last_carry, 0, REG_X, SIZE_BYTE, SCALE_x1);
	}
	if (c.last_hold != HOLD_DYNAMIC)
		UML_STORE(b, &s.last_hold, 0, c.last_hold, SIZE_BYTE, SCALE_x1);
}

void roland_xv_device::dsp_recompiler_impl::emit_store_flag(sink &b, const context &c)
{
	dsp_state &s = *m_device.m_dsp;
	if (c.flag.kind == chain_value::ROW)
	{
		demand_raw(c.flag);
		demand_carry(c.flag);
		UML_MOV(b, mem(&s.flag), mem(&m_near->raw[c.flag.row]));
		UML_MOV(b, REG_X, mem(&m_near->carry[c.flag.row]));
		UML_STORE(b, &s.flag_carry, 0, REG_X, SIZE_BYTE, SCALE_x1);
	}
	else if (c.flag.kind == chain_value::IN_LAST)
	{
		UML_MOV(b, mem(&s.flag), mem(&s.last));
		UML_LOAD(b, REG_X, &s.last_carry, 0, SIZE_BYTE, SCALE_x1);
		UML_STORE(b, &s.flag_carry, 0, REG_X, SIZE_BYTE, SCALE_x1);
	}
}

void roland_xv_device::dsp_recompiler_impl::emit_charge(sink &b)
{
	if (!m_steps_pending)
		return;
	dsp_state &s = *m_device.m_dsp;
	UML_ADD(b, mem(&s.steps), mem(&s.steps), m_steps_pending);
	m_steps_pending = 0;
}

void roland_xv_device::dsp_recompiler_impl::emit_goto(sink &b, int target, int mode, int start, int end)
{
	if (target > m_last_row)
		UML_EXH(b, *m_handback, target);
	else if (target >= start && target < end)
		UML_JMP(b, LABEL_ROW + target);
	else
		UML_HASHJMP(b, mode, target, *m_nocode);
}

void roland_xv_device::dsp_recompiler_impl::emit_handback(sink &b, const context &c, int n)
{
	emit_charge(b);
	emit_materialize(b, c);
	UML_EXH(b, *m_handback, n);
}
