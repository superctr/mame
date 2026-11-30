// license:BSD-3-Clause
// copyright-holders:superctr
/***************************************************************************

    Akai S5000/S6000 samplers

    Hardware:
        CPU: Intel 386EX (KU80386EXTC-33), CLK2 65.52 MHz
        Memory: 2 MB CPU DRAM, 1 MB boot-block flash (E28F800B5), 32 KB panel SRAM
        Voices: L6044 VM ("32 voice DSP"), two per VOX64 board, each with an L6029 DFL
        Effects: EB20 (L7A1414 DFX)
        SCSI: CXD1185AQ; Floppy: uPD72068; RTC: RTC-6593
        LCD: 320x240, refreshed from the panel SRAM by a MACH211 PLD

    TODO:
    - The 386EX's on-chip peripherals beyond the chip selects, interrupt
      controllers, timers and serial ports
    - L6044 VM (register file only), DFX, SCSI, floppy, RTC, panel and LCD
      format, wave memory and SIMMs, digital audio

***************************************************************************/

#include "emu.h"

#include "cpu/i386/i386.h"
#include "machine/ins8250.h"
#include "machine/pic8259.h"
#include "machine/pit8253.h"
#include "sound/l6029.h"

#include "emupal.h"
#include "screen.h"

#define LOG_PERIPH  (1U << 1)
#define LOG_BOARD   (1U << 2)

#define VERBOSE (0)
#include "logmacro.h"

namespace {

class s5000_state : public driver_device
{
public:
	s5000_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_pic(*this, "pic%u", 0U)
		, m_pit(*this, "pit")
		, m_sio(*this, "sio%u", 0U)
		, m_dfl(*this, "dfl%u", 0U)
		, m_flash(*this, "flash")
	{ }

	void s5000(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	static constexpr unsigned CS_CHANNELS = 8;
	static constexpr unsigned CS_UCS = 7;

	void mem_map(address_map &map) ATTR_COLD;
	void io_map(address_map &map) ATTR_COLD;

	u16 csu_r(offs_t offset);
	void csu_w(offs_t offset, u16 data, u16 mem_mask);
	void remap();

	u16 periph_r(offs_t offset, u16 mem_mask);
	void periph_w(offs_t offset, u16 data, u16 mem_mask);

	u16 vm_r(offs_t offset);
	void vm_w(offs_t offset, u16 data);

	u16 board_r(offs_t offset, u16 mem_mask);
	void board_w(offs_t offset, u16 data, u16 mem_mask);

	u32 screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect);

	required_device<i386sx_device> m_maincpu;
	required_device_array<pic8259_device, 2> m_pic;
	required_device<pit8254_device> m_pit;
	required_device_array<ns16450_device, 2> m_sio;
	required_device_array<l6029_device, 4> m_dfl;
	required_region_ptr<u16> m_flash;

	std::unique_ptr<u16[]> m_dram;
	std::unique_ptr<u16[]> m_panel;
	u16 m_csu[CS_CHANNELS][4];
	u16 m_periph[0x900 / 2];
	u16 m_vm_addr[4];
	std::unique_ptr<u16[]> m_vm_regs;
};

void s5000_state::machine_start()
{
	m_dram = std::make_unique<u16[]>(0x200000 / 2);
	m_panel = std::make_unique<u16[]>(0x8000 / 2);
	m_vm_regs = std::make_unique<u16[]>(4 * 0x400);

	save_pointer(NAME(m_dram), 0x200000 / 2);
	save_pointer(NAME(m_panel), 0x8000 / 2);
	save_pointer(NAME(m_vm_regs), 4 * 0x400);
	save_item(NAME(m_csu));
	save_item(NAME(m_periph));
	save_item(NAME(m_vm_addr));
}

void s5000_state::machine_reset()
{
	for (unsigned i = 0; i < CS_CHANNELS; i++)
		m_csu[i][0] = m_csu[i][1] = m_csu[i][2] = m_csu[i][3] = 0;
	m_csu[CS_UCS][0] = 0xff6f;
	m_csu[CS_UCS][1] = 0xffff;
	m_csu[CS_UCS][2] = 0xffff;
	m_csu[CS_UCS][3] = 0xffff;
	std::fill(std::begin(m_periph), std::end(m_periph), 0);
	std::fill(std::begin(m_vm_addr), std::end(m_vm_addr), 0);
	remap();
}

void s5000_state::remap()
{
	address_space &space = m_maincpu->space(AS_PROGRAM);
	space.unmap_readwrite(0x000000, 0xffffff);

	auto install = [&space] (unsigned ch, const u16 *regs, u32 size, u16 *base, bool rom)
	{
		if (!BIT(regs[2], 0) || !BIT(regs[0], 8))
			return;
		const u32 ca = ((regs[1] & 0x3ff) << 5) | (regs[0] >> 11);
		const u32 cm = ((regs[3] & 0x3ff) << 5) | (regs[2] >> 11);
		const u32 full = ((cm << 11) | 0x7ff) & 0xffffff;
		u32 low = 0x7ff;
		while ((low << 1 | 1) <= 0xffffff && (full & (low << 1 | 1)) == (low << 1 | 1))
			low = low << 1 | 1;
		const u32 inside = low & (size - 1);
		const u32 mirror = full & ~inside;
		const u32 start = (ca << 11) & ~full & 0xffffff;
		u16 *const ptr = base + ((start & (size - 1) & ~inside) >> 1);
		if (rom)
			space.install_rom(start, start | inside, mirror, ptr);
		else
			space.install_ram(start, start | inside, mirror, ptr);
	};

	install(CS_UCS, m_csu[CS_UCS], 0x100000, &m_flash[0], true);
	install(1, m_csu[1], 0x8000, m_panel.get(), false);
	install(0, m_csu[0], 0x200000, m_dram.get(), false);
}

u16 s5000_state::csu_r(offs_t offset)
{
	return m_csu[offset >> 2][offset & 3];
}

void s5000_state::csu_w(offs_t offset, u16 data, u16 mem_mask)
{
	COMBINE_DATA(&m_csu[offset >> 2][offset & 3]);
	remap();
}

u16 s5000_state::periph_r(offs_t offset, u16 mem_mask)
{
	LOGMASKED(LOG_PERIPH, "%s: periph r %04x\n", machine().describe_context(), 0xf000 + offset * 2);
	return m_periph[offset];
}

void s5000_state::periph_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOGMASKED(LOG_PERIPH, "%s: periph w %04x = %04x & %04x\n", machine().describe_context(), 0xf000 + offset * 2, data, mem_mask);
	COMBINE_DATA(&m_periph[offset]);
}

u16 s5000_state::vm_r(offs_t offset)
{
	const unsigned chip = offset >> 4;
	switch (offset & 0xf)
	{
	case 2:
		return m_vm_regs[chip * 0x400 + ((m_vm_addr[chip] >> 1) & 0x3ff)];
	case 3:
		return m_vm_addr[chip];
	default:
		return 0;
	}
}

void s5000_state::vm_w(offs_t offset, u16 data)
{
	const unsigned chip = offset >> 4;
	switch (offset & 0xf)
	{
	case 2:
		m_vm_regs[chip * 0x400 + ((m_vm_addr[chip] >> 1) & 0x3ff)] = data;
		break;
	case 3:
		m_vm_addr[chip] = data;
		break;
	default:
		LOGMASKED(LOG_BOARD, "%s: vm%u w %02x = %04x\n", machine().describe_context(), chip, (offset & 0xf) * 2, data);
		break;
	}
}

u16 s5000_state::board_r(offs_t offset, u16 mem_mask)
{
	LOGMASKED(LOG_BOARD, "%s: board r %03x\n", machine().describe_context(), 0x100 + offset * 2);
	return 0;
}

void s5000_state::board_w(offs_t offset, u16 data, u16 mem_mask)
{
	LOGMASKED(LOG_BOARD, "%s: board w %03x = %04x & %04x\n", machine().describe_context(), 0x100 + offset * 2, data, mem_mask);
}

u32 s5000_state::screen_update(screen_device &screen, bitmap_ind16 &bitmap, const rectangle &cliprect)
{
	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
		{
			const unsigned byte = y * 40 + x / 8;
			const u16 word = m_panel[byte >> 1];
			const u8 bits = BIT(byte, 0) ? (word >> 8) : (word & 0xff);
			bitmap.pix(y, x) = BIT(bits, 7 - (x & 7));
		}
	return 0;
}

void s5000_state::mem_map(address_map &map)
{
}

void s5000_state::io_map(address_map &map)
{
	map(0x0000, 0x007f).rw(FUNC(s5000_state::vm_r), FUNC(s5000_state::vm_w));
	for (unsigned i = 0; i < 4; i++)
		map(0x0080 + 0x20 * i, 0x008f + 0x20 * i).rw(m_dfl[i], FUNC(l6029_device::read), FUNC(l6029_device::write));
	map(0x0100, 0x02ff).rw(FUNC(s5000_state::board_r), FUNC(s5000_state::board_w));

	map(0xf000, 0xf8ff).rw(FUNC(s5000_state::periph_r), FUNC(s5000_state::periph_w));
	map(0xf020, 0xf021).rw(m_pic[0], FUNC(pic8259_device::read), FUNC(pic8259_device::write));
	map(0xf040, 0xf043).rw(m_pit, FUNC(pit8254_device::read), FUNC(pit8254_device::write));
	map(0xf0a0, 0xf0a1).rw(m_pic[1], FUNC(pic8259_device::read), FUNC(pic8259_device::write));
	map(0xf400, 0xf43f).rw(FUNC(s5000_state::csu_r), FUNC(s5000_state::csu_w));
	map(0xf4f8, 0xf4ff).rw(m_sio[0], FUNC(ns16450_device::ins8250_r), FUNC(ns16450_device::ins8250_w));
	map(0xf8f8, 0xf8ff).rw(m_sio[1], FUNC(ns16450_device::ins8250_r), FUNC(ns16450_device::ins8250_w));
}

static INPUT_PORTS_START(s5000)
INPUT_PORTS_END

void s5000_state::s5000(machine_config &config)
{
	I386SX(config, m_maincpu, 65'520'000 / 2);
	m_maincpu->set_addrmap(AS_PROGRAM, &s5000_state::mem_map);
	m_maincpu->set_addrmap(AS_IO, &s5000_state::io_map);
	m_maincpu->set_irq_acknowledge_callback(m_pic[0], FUNC(pic8259_device::inta_cb));

	PIC8259(config, m_pic[0]);
	m_pic[0]->out_int_callback().set_inputline(m_maincpu, 0);
	m_pic[0]->in_sp_callback().set_constant(1);
	m_pic[0]->read_slave_ack_callback().set(m_pic[1], FUNC(pic8259_device::acknowledge));

	PIC8259(config, m_pic[1]);
	m_pic[1]->out_int_callback().set(m_pic[0], FUNC(pic8259_device::ir2_w));
	m_pic[1]->in_sp_callback().set_constant(0);

	PIT8254(config, m_pit);
	m_pit->set_clk<0>(65'520'000 / 16);
	m_pit->set_clk<1>(65'520'000 / 16);
	m_pit->set_clk<2>(14'112'000);
	m_pit->out_handler<0>().set(m_pic[0], FUNC(pic8259_device::ir0_w));

	NS16450(config, m_sio[0], 65'520'000 / 4);
	NS16450(config, m_sio[1], 65'520'000 / 4);

	for (auto &dfl : m_dfl)
		L6029(config, dfl, 33.8688_MHz_XTAL);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(320, 240);
	screen.set_visarea_full();
	screen.set_screen_update(FUNC(s5000_state::screen_update));
	screen.set_palette("palette");

	PALETTE(config, "palette", palette_device::MONOCHROME_INVERTED);
}

ROM_START( s5000 )
	ROM_REGION16_LE(0x100000, "flash", 0)
	ROM_LOAD( "s56v214.bin", 0x000000, 0x100000, CRC(b93b9b72) SHA1(c6e9c6ddcc8abb3f982034444017cffed7cd45da) )
ROM_END

} // anonymous namespace

SYST( 1998, s5000, 0, 0, s5000, s5000, s5000_state, empty_init, "Akai", "S5000 MIDI Stereo Digital Sampler", MACHINE_NOT_WORKING | MACHINE_NO_SOUND )
