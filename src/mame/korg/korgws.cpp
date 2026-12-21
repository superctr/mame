// license:BSD-3-Clause
// copyright-holders:AJR, superctr
/****************************************************************************

    Skeleton driver for Korg WaveStation vector synthesizer.

****************************************************************************/

#include "emu.h"
#include "cpu/h16/hd641016.h"
#include "cpu/m6502/m3745x.h"
#include "machine/nvram.h"
#include "sound/korg_df88.h"
#include "sound/korg_mde.h"
#include "sound/korg_tg88.h"
#include "video/t6963c.h"

#include "emupal.h"
#include "screen.h"
#include "speaker.h"

#define LOG_UNMAPPED (1U << 1)

#define VERBOSE (LOG_UNMAPPED)
#include "logmacro.h"


namespace {

class korgws_state : public driver_device
{
public:
	korgws_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_ksp(*this, "ksp")
		, m_lcdc(*this, "lcdc")
		, m_tg(*this, "tg")
		, m_df(*this, "df")
		, m_mde(*this, "mde")
		, m_waves(*this, "exroms")
		, m_boot_view(*this, "boot")
	{
	}

	void korgws(machine_config &config);
	void korgwssr(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

private:
	u16 unmapped_r(offs_t offset, u16 mem_mask);
	void unmapped_w(offs_t offset, u16 data, u16 mem_mask);

	void common_map(address_map &map) ATTR_COLD;
	void h16_map(address_map &map) ATTR_COLD;
	void wssr_map(address_map &map) ATTR_COLD;
	void lcd_map(address_map &map) ATTR_COLD;
	void tg_map(address_map &map) ATTR_COLD;

	void palette_init(palette_device &palette) const;

	required_device<hd641016_device> m_maincpu;
	required_device<m3745x_device> m_ksp;
	optional_device<t6963c_device> m_lcdc;
	required_device<korg_tg88_device> m_tg;
	required_device<korg_df88_device> m_df;
	required_device<korg_mde_device> m_mde;
	optional_region_ptr<u8> m_waves;
	memory_view m_boot_view;

	std::unique_ptr<u16[]> m_ram;
	memory_passthrough_handler m_boot_tap;
	std::set<offs_t> m_unmapped_logged;
};

void korgws_state::machine_start()
{
	m_ram = make_unique_clear<u16[]>(0x20000 / 2);
	subdevice<nvram_device>("nvram")->set_base(m_ram.get(), 0x20000);
	m_boot_view[1].install_ram(0x000000, 0x01ffff, m_ram.get());
	m_boot_view.select(0);
}

void korgws_state::machine_reset()
{
	m_boot_view.select(0);
	m_boot_tap.remove();
	m_boot_tap = m_maincpu->space(AS_PROGRAM).install_read_tap(0xc00000, 0xc7ffff, "boot",
			[this] (offs_t offset, u16 &data, u16 mem_mask)
			{
				if (!machine().side_effects_disabled())
				{
					m_boot_view.select(1);
					m_boot_tap.remove();
				}
			},
			&m_boot_tap);
}

u16 korgws_state::unmapped_r(offs_t offset, u16 mem_mask)
{
	if (!machine().side_effects_disabled() && m_unmapped_logged.insert(offset).second)
		LOGMASKED(LOG_UNMAPPED, "%s: unmapped read from %06X & %04X\n", machine().describe_context(), offset * 2, mem_mask);
	return 0;
}

void korgws_state::unmapped_w(offs_t offset, u16 data, u16 mem_mask)
{
	if (m_unmapped_logged.insert(offset | 0x800000).second)
		LOGMASKED(LOG_UNMAPPED, "%s: unmapped write %04X & %04X to %06X\n", machine().describe_context(), data, mem_mask, offset * 2);
}


void korgws_state::common_map(address_map &map)
{
	map(0x000000, 0xffffff).rw(FUNC(korgws_state::unmapped_r), FUNC(korgws_state::unmapped_w));
	map(0x000000, 0x01ffff).view(m_boot_view);
	m_boot_view[0](0x000000, 0x01ffff).rom().region("sysroms", 0);
}

void korgws_state::h16_map(address_map &map)
{
	common_map(map);
	map(0xc00000, 0xc3ffff).rom().region("sysroms", 0);
	map(0x080000, 0x0803ff).rw(m_df, FUNC(korg_df88_device::read), FUNC(korg_df88_device::write));
	map(0x0c0000, 0x0c03ff).rw(m_tg, FUNC(korg_tg88_device::read), FUNC(korg_tg88_device::write));
	map(0x140000, 0x14000f).w(m_mde, FUNC(korg_mde_device::write)).umask16(0x00ff);
	map(0x100000, 0x100000).rw(m_lcdc, FUNC(t6963c_device::read), FUNC(t6963c_device::write));
	map(0x104000, 0x104000).lrw8(
			NAME([this] () { return m_lcdc->read(1); }),
			NAME([this] (u8 data) { m_lcdc->write(1, data); }));
}

void korgws_state::wssr_map(address_map &map)
{
	common_map(map);
	map(0xc00000, 0xc7ffff).rom().region("sysroms", 0);
}


void korgws_state::lcd_map(address_map &map)
{
	map.global_mask(0x1fff);
	map(0x0000, 0x1fff).ram();
}

void korgws_state::tg_map(address_map &map)
{
	map(0x000000, 0x1fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_waves ? m_waves[offset] << 8 : 0; }));
	map(0x200000, 0x2fffff).lr16(NAME([this] (offs_t offset) -> u16 { return m_waves ? m_waves[0x100000 + offset * 2] << 8 | m_waves[0x100001 + offset * 2] : 0; }));
}

void korgws_state::palette_init(palette_device &palette) const
{
	palette.set_pen_color(0, rgb_t(0x33, 0xca, 0xbd));
	palette.set_pen_color(1, rgb_t(0x0c, 0x4a, 0x50));
}


static INPUT_PORTS_START(korgws)
INPUT_PORTS_END

void korgws_state::korgws(machine_config &config)
{
	HD641016(config, m_maincpu, 20_MHz_XTAL); // HD641016CP10
	m_maincpu->set_addrmap(AS_PROGRAM, &korgws_state::h16_map);

	NVRAM(config, "nvram", nvram_device::DEFAULT_ALL_0); // 128K battery-backed RAM

	M37450(config, m_ksp, 20_MHz_XTAL / 2).set_disable(); // M37450M4-233FP

	T6963C(config, m_lcdc);
	m_lcdc->set_addrmap(0, &korgws_state::lcd_map);
	m_lcdc->set_md(4);
	m_lcdc->set_fs(2);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	screen.set_refresh_hz(60);
	screen.set_size(240, 64);
	screen.set_visarea_full();
	screen.set_screen_update(m_lcdc, FUNC(t6963c_device::screen_update));
	screen.set_palette("palette");
	PALETTE(config, "palette", FUNC(korgws_state::palette_init), 2);

	SPEAKER(config, "speaker", 2).front();

	KORG_TG88(config, m_tg, 32_MHz_XTAL);
	m_tg->set_addrmap(0, &korgws_state::tg_map);
	KORG_DF88(config, m_df, 32_MHz_XTAL);
	KORG_MDE(config, m_mde, 32_MHz_XTAL);
	for (unsigned i = 0; i < 32; i++)
		m_tg->add_route(i, m_df, 1.0, i);
	for (unsigned i = 0; i < 4; i++)
		m_df->add_route(i, m_mde, 1.0, i);
	m_mde->add_route(0, "speaker", 1.0, 0);
	m_mde->add_route(1, "speaker", 1.0, 1);
}

void korgws_state::korgwssr(machine_config &config)
{
	korgws(config);
	m_maincpu->set_addrmap(AS_PROGRAM, &korgws_state::wssr_map);
	config.device_remove("lcdc");
	config.device_remove("screen");
	config.device_remove("palette");
}

ROM_START(korgwsex)
	ROM_REGION16_BE(0x40000, "sysroms", 0) // original EPROM type is NEC D27C1000A-12
	ROM_LOAD16_BYTE("wsex_319_u18.bin", 0x00000, 0x20000, CRC(623eba63) SHA1(5c5e0842d74a9fefbdea01817325a3349f6f9dd6))
	ROM_LOAD16_BYTE("wsex_319_u19.bin", 0x00001, 0x20000, CRC(c7b00f02) SHA1(196e4e403cbae728ec21d27d7b5762963e559028))

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4-233fp.ic34", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x200000, "exroms", 0)
	ROM_LOAD("ws3p7.bin", 0x000000, 0x80000, CRC(ac2e21e3) SHA1(57cd4701a5ca91a74536d7f7ead4074cfe605607))
	ROM_LOAD("ws3p8.bin", 0x080000, 0x80000, CRC(7480bacf) SHA1(8d6e61c11ba909767413df2cae09259e6d8b1476))
	ROM_LOAD16_BYTE("ws3p9.bin", 0x100000, 0x80000, CRC(80a23b7b) SHA1(10b1831b1c2d5d63dd9f4e74cfcfb73c2862f59e))
	ROM_LOAD16_BYTE("ws4p0.bin", 0x100001, 0x80000, CRC(adf239cf) SHA1(a2236f1b0f63c3f854f8ec8751aeb9e167ea0f47))

	ROM_REGION(0x400, "lcdc:cgrom", 0)
	ROM_LOAD("t6963c_0101.bin", 0x000, 0x400, CRC(547d118b) SHA1(0dd3e3acd3d47e6ece644c98c390fc86587373e9))
ROM_END

ROM_START(korgwsad)
	ROM_REGION16_BE(0x40000, "sysroms", 0)
	ROM_SYSTEM_BIOS(0, "v125", "v1.25 Firmware")
	ROMX_LOAD("wsad_1p25_910205l.ic41", 0x00000, 0x20000, CRC(22e5631e) SHA1(ea51e2f2e9effc3985d547d60b109c40e93d4d33), ROM_BIOS(0) | ROM_SKIP(1)) // 27C1000-15
	ROMX_LOAD("wsad_1p25_910305r.ic40", 0x00001, 0x20000, CRC(6a201cbe) SHA1(ee4194baec787d112795b2f34fb21d752c592179), ROM_BIOS(0) | ROM_SKIP(1)) // MBM27C1000-15z
	ROM_SYSTEM_BIOS(1, "v118", "v1.18 Firmware")
	ROMX_LOAD("wsad_118_ic204", 0x00000, 0x20000, CRC(ee3fd19e) SHA1(726c7c3cc201d3360d6274118c13871f8aa46fbd), ROM_BIOS(1) | ROM_SKIP(1))
	ROMX_LOAD("wsad_118_ic304", 0x00001, 0x20000, CRC(4ad559a6) SHA1(f0db05586e7c7be0ce93edd1e07e83d27b69b661), ROM_BIOS(1) | ROM_SKIP(1))

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4-233fp.bin", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x400, "lcdc:cgrom", 0)
	ROM_LOAD("t6963c_0101.bin", 0x000, 0x400, CRC(547d118b) SHA1(0dd3e3acd3d47e6ece644c98c390fc86587373e9))
ROM_END

ROM_START(korgwssr)
	ROM_REGION16_BE(0x80000, "sysroms", 0)
	ROM_LOAD16_BYTE("920305.ic22", 0x00000, 0x40000, CRC(8307a5da) SHA1(31ce491afb74ac1dfa20ae7320b8d1370fa93698))
	ROM_LOAD16_BYTE("920405.ic23", 0x00001, 0x40000, CRC(2d367253) SHA1(c0f8a104a036dd39d220491cc15713158ab3d62a))

	ROM_REGION(0x2000, "ksp", 0)
	ROM_LOAD("m37450m4-233fp.bin", 0x0000, 0x2000, NO_DUMP)

	ROM_REGION(0x400000, "wavedata", 0)
	ROM_LOAD("814.ic1", 0x000000, 0x100000, CRC(b41506f3) SHA1(89647e5f9eb08079853aa549e5cb5ccb3d5a9ea4) )
	ROM_LOAD("815.ic2", 0x100000, 0x100000, CRC(9acf8ed1) SHA1(d4bc613cf2c9a7b2405b224622ab6309a88a867f) )
	ROM_LOAD("816.ic3", 0x200000, 0x100000, CRC(6c5987b3) SHA1(6f530860253cfbc37ed04196f11089945f0d56fe) )
	ROM_LOAD("817.ic4", 0x300000, 0x100000, CRC(78765e22) SHA1(ee40823175a58d14f33ec16c5029bab670154ccb) )
ROM_END

} // anonymous namespace


SYST(1992, korgwsex, 0, 0, korgws,   korgws, korgws_state, empty_init, "Korg", "WaveStation EX", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
SYST(1991, korgwsad, 0, 0, korgws,   korgws, korgws_state, empty_init, "Korg", "WaveStation A/D", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
SYST(1992, korgwssr, 0, 0, korgwssr, korgws, korgws_state, empty_init, "Korg", "WaveStation SR", MACHINE_NO_SOUND | MACHINE_NOT_WORKING)
