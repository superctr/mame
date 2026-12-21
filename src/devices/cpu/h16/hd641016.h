// license:BSD-3-Clause
// copyright-holders:AJR
/****************************************************************************
                                     Vss
     A11/D10 -----------------------+ | +---------------------- A10/D9
     A12/D11 ---------------------+ | | | +-------------------- A9/D8
     A13/D12 -------------------+ | | | | | +------------------ A8/D7
     A14/D13 -----------------+ | | | | | | | +---------------- A7/D6
     A15/D14 ---------------+ | | | | | | | | | +-------------- A6/D5
     A16/D15 -------------+ | | | | | | | | | | | +------------ A5/D4
         A17 -----------+ | | | | | | | | | | | | | +---------- A4/D3
         A18 ---------+ | | | | | | | | | | | | | | | +-------- A3/D2
         A19 -------+ | | | | | | | | | | | | | | | | | +------ A2/D1
         A20 -----+ | | | | | | | | | | | | | | | | | | | +---- A1/D0
                 _1_1_|_|_|_|_|_|_|_|_|_8_8_8_8_8_7_7_7_7_7_
                / 1 0 9 8 7 6 5 4 3 2 1 4 3 2 1 0 9 8 7 6 5 \
               /--------------------------------------------|
         A21 --| 12                   *                  74 |-- _IRQ1
         A22 --| 13                                      73 |-- _IRQ0
         A23 --| 14                                      72 |-- _NMI
         Vss --| 15                                      71 |-- _BRTRY
         _AS --| 16                                      70 |-- _RES
       _WAIT --| 17                                      69 |-- Vss
         Vcc --| 18                                      68 |-- EXTAL
        _HDS --| 19                                      67 |-- (NC)
        _LDS --| 20                                      66 |-- XTAL
        R/_W --| 21                                      65 |-- _BREQ
        S/_U --| 22               HD641016CP             64 |-- (NC)
         Vss --| 23                                      63 |-- Vcc
          PF --| 24                                      62 |-- E
        (NC) --| 25                                      61 |-- ϕ
        (NC) --| 26                                      60 |-- _BACK
       TIOB2 --| 27                                      59 |-- _IACK
       TIOA2 --| 28                                      58 |-- PCS1
       TIOB1 --| 29                                      57 |-- PCS0
       TIOA1 --| 30                                      56 |-- ST2
        (NC) --| 31                                      55 |-- ST1
        RXD0 --| 32                                      54 |-- ST0
               |--------------------------------------------|
               \  3 3 3 3 3 3 3 4 4 4 4 4 4 4 4 4 4 5 5 5 5 /
                --3-4-5-6-7-8-9-0-1-2-3-4-5-6-7-8-9-0-1-2-3-
        TXD0 -----+ | | | | | | | | | | | | | | | | | | | +---- _DONE
        RXC0 -------+ | | | | | | | | | | | | | | | | | +------ _DACK0
        TXC0 ---------+ | | | | | | | | | | | | | | | +-------- _DREQ0
       _CTS0 -----------+ | | | | | | | | | | | | | +---------- _DACK1
       _DCD0 -------------+ | | | | | | | | | | | +------------ _DREQ1
       _RTS0 ---------------+ | | | | | | | | | +-------------- _DACK2
        RXD1 -----------------+ | | | | | | | +---------------- _DREQ2
        TXD1 -------------------+ | | | | | +------------------ _RTS1/_DACK3
        RXC1 ---------------------+ | | | +-------------------- _DCD1/_DREQ3
        TXC1 -----------------------+ | +---------------------- Vss
                                    _CTS1

****************************************************************************/

#ifndef MAME_CPU_H16_HD641016_H
#define MAME_CPU_H16_HD641016_H

#pragma once

#include <bitset>

class hd641016_device : public cpu_device
{
public:
	enum
	{
		H16_PC,
		H16_SSP,
		H16_BSP,
		H16_EBR,
		H16_RBR,
		H16_IBR,
		H16_CBNR,
		H16_SR,
		H16_CCR,
		H16_BMR,
		H16_GBNR,
		H16_VBNR,
		H16_R0, H16_R1, H16_R2, H16_R3, H16_R4, H16_R5, H16_R6, H16_R7,
		H16_R8, H16_R9, H16_R10, H16_R11, H16_R12, H16_R13, H16_R14,
		H16_USP,
		H16_CR0, H16_CR1, H16_CR2, H16_CR3, H16_CR4, H16_CR5, H16_CR6, H16_CR7,
		H16_CR8, H16_CR9, H16_CR10, H16_CR11, H16_CR12, H16_CR13, H16_CR14, H16_CR15,
		H16_PR0, H16_PR1, H16_PR2, H16_PR3, H16_PR4, H16_PR5, H16_PR6, H16_PR7,
		H16_PR8, H16_PR9, H16_PR10, H16_PR11, H16_PR12, H16_PR13, H16_PR14, H16_PR15
	};

	enum
	{
		IRQ0_LINE = 0,
		IRQ1_LINE,
		DREQ0_LINE,
		DREQ1_LINE,
		DREQ2_LINE,
		DREQ3_LINE
	};

	// device type constructor
	hd641016_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// serial ports
	auto txd0_handler() { return m_txd_cb[0].bind(); }
	auto txd1_handler() { return m_txd_cb[1].bind(); }
	auto rts0_handler() { return m_rts_cb[0].bind(); }
	auto rts1_handler() { return m_rts_cb[1].bind(); }
	void rxd0_w(int state) { asci_rxd_w(0, state); }
	void rxd1_w(int state) { asci_rxd_w(1, state); }
	void cts0_w(int state) { asci_cts_w(0, state); }
	void cts1_w(int state) { asci_cts_w(1, state); }
	void dcd0_w(int state) { asci_dcd_w(0, state); }
	void dcd1_w(int state) { asci_dcd_w(1, state); }

	// timer outputs
	auto tout1_handler() { return m_tout_cb[0].bind(); }
	auto tout2_handler() { return m_tout_cb[1].bind(); }

	// external interrupt acknowledge vector
	auto iack_handler() { return m_iack_cb.bind(); }

protected:
	// device-level overrides
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	// device_execute_interface overrides
	virtual u64 execute_clocks_to_cycles(u64 clocks) const noexcept override { return (clocks + 2 - 1) / 2; }
	virtual u64 execute_cycles_to_clocks(u64 cycles) const noexcept override { return (cycles * 2); }
	virtual u32 execute_min_cycles() const noexcept override { return 2; }
	virtual u32 execute_max_cycles() const noexcept override { return 400; }
	virtual bool execute_input_edge_triggered(int inputnum) const noexcept override { return inputnum == INPUT_LINE_NMI; }
	virtual void execute_run() override;
	virtual void execute_set_input(int inputnum, int state) override;

	// device_disasm_interface overrides
	virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

	// device_memory_interface overrides
	virtual space_config_vector memory_space_config() const override;

	// device_state_interface overrides
	virtual void state_string_export(const device_state_entry &entry, std::string &str) const override;

private:
	struct operand
	{
		enum : u8 { REG, MEM, IMM };
		u8 type;
		u32 *reg;
		u32 value;
	};

	struct exception_abort
	{
		u8 vector;
		u8 access;
		u32 pc;
	};

	struct timer_state
	{
		u16 ucr;
		u16 ccra;
		u16 ccrb;
		u16 cntr;
		u16 str;
		u8 str_read;
		u32 prescale;
		bool output;
		u8 matches;
	};

	struct asci_state
	{
		u8 st[4];
		u8 ie[3];
		u8 md[3];
		u8 ctl;
		u8 tmc;
		u8 rxs;
		u8 txs;
		u8 rx_buffer;
		u8 tx_buffer;
		bool tx_full;
		bool tx_enabled;
		bool rx_enabled;
		u16 tx_shift;
		u8 tx_bits;
		bool tx_active;
		u8 tx_mp;
		u32 tx_clock;
		u16 rx_shift;
		u8 rx_bits;
		u8 rx_state;
		u32 rx_clock;
		bool rxd;
		bool cts;
		bool dcd;
		u8 mp_search;
	};

	struct dmac_state
	{
		u32 madr;
		u32 dadr;
		u16 etcr;
		u16 ntcr;
		u16 chcra;
		u16 chcrb;
		bool request;
		bool chcra_read;
		bool end_flag;
	};

	enum : u8
	{
		VEC_ILLEGAL = 4,
		VEC_ZERO_DIVIDE = 5,
		VEC_TRAP = 7,
		VEC_PRIVILEGE = 8,
		VEC_TRACE = 9,
		VEC_UNIMPL_C0 = 10,
		VEC_UNIMPL_C8 = 11,
		VEC_ACCESS_LEVEL = 12,
		VEC_BANK_MODE = 13,
		VEC_DMA_BUS_ERROR = 18,
		VEC_DMA_ACCESS_LEVEL = 19,
		VEC_ACK_ERROR = 24,
		VEC_IRQ1 = 29,
		VEC_IRQ0 = 30,
		VEC_NMI = 31,
		VEC_TRAPA = 32
	};

	// register helpers
	u8 global_bank_mask() const { return BIT(m_bmr, 4) ? 7 : (2 << (m_bmr & 3)) - 1; }
	bool ring_mode() const { return (m_bmr & 0x13) == 0x10; }
	bool supervisor() const { return BIT(m_sr, 13); }
	bool privileged_access() const { return BIT(m_sr, 13) || m_in_dma; }
	u32 global_base() const { return 0xf0 - ((m_gbnr & global_bank_mask()) << 4); }
	u32 ring_base(u32 n) const { return 0x70 - ((n & 7) << 4); }
	u32 &greg(int n) { return (n == 15 && supervisor()) ? m_ssp : m_ram[global_base() + n]; }
	u32 &bank_reg(int bank, int n);
	u32 &usp() { return m_ram[global_base() + 15]; }

	// memory helpers
	int area_of(u32 addr) const;
	u8 read8(u32 addr);
	u16 read16(u32 addr);
	u32 read32(u32 addr);
	void write8(u32 addr, u8 data);
	void write16(u32 addr, u16 data);
	void write32(u32 addr, u32 data);
	u32 read_sz(int sz, u32 addr);
	void write_sz(int sz, u32 addr, u32 data);
	u8 ram_read8(u32 offs);
	void ram_write8(u32 offs, u8 data);
	bool ram_bank_area(u32 offs) const;
	void access_violation(bool read);

	u8 fetch8() { return m_cache.read_byte(m_pc++ & 0xffffff); }
	u16 fetch16() { u16 d = fetch8() << 8; return d | fetch8(); }
	u32 fetch32() { u32 d = fetch16() << 16; return d | fetch16(); }
	u32 fetch_sz(int sz);
	void push16(u16 data);
	void push32(u32 data);
	u16 pop16();
	u32 pop32();

	// effective addresses
	operand decode_ea(u8 ea, int sz, int bank, bool &abit);
	operand decode_ea(u8 ea, int sz) { bool a; return decode_ea(ea, sz, 0, a); }
	operand decode_dst(int sz, bool abit);
	u32 get_op(const operand &op, int sz);
	void set_op(const operand &op, int sz, u32 data);
	u32 ea_address(const operand &op);
	[[noreturn]] void illegal();
	[[noreturn]] void illegal_at(u32 pc);
	[[noreturn]] void privilege();
	[[noreturn]] void bank_mode_violation();
	void require_supervisor() { if (!supervisor()) privilege(); }

	// flags
	static u32 sz_mask(int sz) { return sz == 0 ? 0xff : sz == 1 ? 0xffff : 0xffffffff; }
	static u32 sz_sign(int sz) { return sz == 0 ? 0x80 : sz == 1 ? 0x8000 : 0x80000000; }
	static u32 sext(int sz, u32 v) { return sz == 0 ? u32(s32(s8(v))) : sz == 1 ? u32(s32(s16(v))) : v; }
	void set_nz(int sz, u32 r);
	u32 do_add(int sz, u32 s, u32 d, u32 c, bool x);
	u32 do_sub(int sz, u32 s, u32 d, u32 c, bool x, bool cmp);
	bool condition(int cc) const;

	// execution
	void execute_one();
	void execute_two_operand(u8 op);
	void op_shift(int sz, int kind, u32 count, const operand &dst);
	void op_bit(int sz, int kind, u32 bitno, const operand &dst);
	void op_string(u8 op);
	void op_bitfield(u8 op);
	void op_muldiv(u8 op);
	void op_cr(u8 op);
	void op_decimal(u8 op);
	void op_cgbn(u8 op);
	void op_pgbn(u8 op);
	void op_icbn();
	void op_dcbn();
	void take_exception(u8 vector, u32 pc);
	void take_bus_exception(u8 vector, u32 pc, u8 access);
	void check_interrupts();
	void set_gbnr(u8 data);
	void set_sr(u16 data);
	u32 read_cr(u8 cr);
	void write_cr(u8 cr, u32 data);
	int cr_size(u8 cr) const;

	// internal maps
	void ram_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	// on-chip peripherals
	void peripherals_reset();
	void advance_peripherals(u32 cycles);
	u32 cycles_to_next_event() const;
	void update_interrupts();
	void dma_service();
	bool dma_transfer(int ch);
	void dma_request(int ch);
	void dma_end(int ch);
	void timer_advance(int ch, u32 ticks);
	void timer_match(int ch, bool a);
	u32 timer_divider(int ch) const;
	u32 asci_bit_cycles(int ch) const;
	u32 asci_brg_cycles(int ch) const;
	void asci_advance(int ch, u32 cycles);
	void asci_tx_start(int ch);
	void asci_tx_bit(int ch);
	void asci_rx_bit(int ch, bool bit);
	void asci_rx_char(int ch);
	void asci_command(int ch, u8 data);
	void asci_reset(int ch);
	void asci_rxd_w(int ch, int state);
	void asci_cts_w(int ch, int state);
	void asci_dcd_w(int ch, int state);
	bool asci_sync(int ch) const { return (m_asci[ch].md[0] & 0xe0) == 0xc0; }
	bool asci_rxint(int ch) const;
	bool asci_txint(int ch) const;

	u16 io_r(offs_t offset, u16 mem_mask);
	void io_w(offs_t offset, u16 data, u16 mem_mask);
	u16 unknown_r(offs_t offset, u16 mem_mask);
	void unknown_w(offs_t offset, u16 data, u16 mem_mask);
	u16 abr_r(offs_t offset);
	void abr_w(offs_t offset, u16 data, u16 mem_mask);
	u16 ipr_r(offs_t offset);
	void ipr_w(offs_t offset, u16 data, u16 mem_mask);
	u16 pcr0_r();
	void pcr0_w(offs_t offset, u16 data, u16 mem_mask);
	u8 asci_r(offs_t offset);
	void asci_w(offs_t offset, u8 data);
	u16 timer_r(offs_t offset);
	void timer_w(offs_t offset, u16 data, u16 mem_mask);
	u16 dmac_r(offs_t offset);
	void dmac_w(offs_t offset, u16 data, u16 mem_mask);
	u16 opcr_r();
	void opcr_w(offs_t offset, u16 data, u16 mem_mask);
	u16 mcr_r();
	void mcr_w(offs_t offset, u16 data, u16 mem_mask);

	// address spaces
	address_space_config m_program_config;
	address_space_config m_data_config;
	address_space_config m_io_config;
	memory_access<24, 1, 0, ENDIANNESS_BIG>::specific m_program;
	memory_access<24, 1, 0, ENDIANNESS_BIG>::cache m_cache;
	memory_access<10, 2, 0, ENDIANNESS_BIG>::cache m_data;
	memory_access<9, 2, 0, ENDIANNESS_BIG>::specific m_io;

	devcb_write_line::array<2> m_txd_cb;
	devcb_write_line::array<2> m_rts_cb;
	devcb_write_line::array<2> m_tout_cb;
	devcb_read8 m_iack_cb;

	u32 *m_ram;

	u32 m_pc;
	u32 m_ppc;
	u32 m_ssp;
	u32 m_bsp;
	u32 m_ebr;
	u32 m_rbr;
	u32 m_ibr;
	u32 m_cbnr;
	u16 m_sr;
	u8 m_bmr;
	u8 m_gbnr;
	u8 m_vbnr;
	s32 m_icount;
	bool m_sleep;
	bool m_reset_pending;
	bool m_trace_pending;
	u8 m_last_access;
	bool m_in_dma;

	// interrupt controller
	u16 m_ipr[3];
	u16 m_icr;
	u8 m_irq_pins;
	u8 m_irq_latch;
	bool m_nmi_pending;
	u8 m_int_level;
	u8 m_int_vector;

	// chip select, wait state, peripheral and refresh controllers
	u16 m_abr[12];
	u16 m_pcr0;
	u16 m_mcr;

	timer_state m_timer[2];
	asci_state m_asci[2];
	dmac_state m_dmac[4];
	u16 m_opcr;
	u8 m_dma_requests;

	std::bitset<0x100> m_unknown_logged;
};

// device type declaration
DECLARE_DEVICE_TYPE(HD641016, hd641016_device)

#endif // MAME_CPU_H16_HD641016_H
