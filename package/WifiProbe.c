// SPDX-License-Identifier: MIT
// cas-wifi=1: stage 1 of the QCA6390 Wi-Fi path, reads only. What the boot loader left of the Wi-Fi's PCIe0 controller, its
// pads and the application SMMU, so the later stages start from measured state instead of assumed state.
// cas-wifi=2: stage 2, the controller's own power: the PCIe0 GDSC, its clocks, the core reset, the PARF setup and the PHY's
// own sequence, then whether the PHY reports ready. The endpoint is not touched (WLAN_EN and PERST# stay low) and nothing
// reaches the DBI, ELBI, iATU or configuration windows. No PMIC write: the PHY's two supplies (pm8150_l5 0.88 V, pm8150_l9
// 1.2 V, the live FDT's vreg-0p9/vreg-1p8 of qcom,pcie@1c00000) are the UFS PHY's (ufsphy_mem vdda-phy/vdda-pll), which runs.
// cas-wifi=3: stage 2, then stage 3 (below): WLAN_EN, PERST#, link training and the endpoint's id.
// cas-wifi=4: stages 2 and 3, then stage 4: BAR0 placed and the chip's MHI/BHI registers read.
// cas-wifi=5: stages 2-4, then stage 5: the endpoint's SMMU stream, bus mastering and MHI's first image load (PBL -> SBL).
// cas-wifi=6: stage 5 behind SMMU page tables, then stage 6: MHI's contexts, M0 and the full image over BHIe (SBL -> AMSS).
// cas-wifi=7: stages 2-4 and stage 5's stream, then stage 7: a 128 MiB DMA window behind the tables, and the Wi-Fi module's
// ath11k (WifiAth11k.c) on the endpoint.
//
// The addresses are UniXNU-alioth's (package/alioth_pcie.c, from gcc-kona.c and its own device tree); cas's live FDT has the
// same qcom,pcie@1c00000 node, pads and SMMU. Only blocks that answer while the controller is collapsed are read: the clock
// controller, the TLMM's NORTH tile (pins 20, 21, 79, 80 and 81 are all NORTH, pinctrl-sm8250.c) and the SMMU's global
// space. PARF, the PHY and the core are NOT read: with the controller's clocks off an access there never returns (alioth's
// step 1 records that hang).
//
// Banner rows 8-10 (BootProgressMin.c copies cas_wifi_short when cas-banner=1):
//   WGC g<pcie_0_gdscr> m<axi_misc votes> o<CLK_OFF bits> r<core bcr>/<phy bcr> k<wifi clkref>
//       o: bit set = that branch reports its clock off: 0 slv_q2a 1 slv_axi 2 mstr_axi 3 cfg_ahb 4 aux 5 pipe 6 phy_aux
//          7 phy_refgen 8 aggre_noc_pcie_tbu
//   G20:<cfg>/<io> 21 (BT_EN) 79 (PERST#) 80 (CLKREQ) 81 (WAKE)        cfg: TLMM_GPIO_CFG, io: bit 0 in, bit 1 out
//   SM c<sCR0> n<SMRs> v<valid> f<free FAULT> b<free BYPASS> t<free TRANSLATE> m<slot of 0x1c00>/<slot of 0x1c01>
//       a free slot is one no stream matches; its S2CR type is what the boot loader left (apps_smmu has qcom,skip-init).
//       m: ff = no SMR matches that stream yet.
// With cas-wifi=2 the rows become, once the stage starts (20 s after the banner, so the home screen is up first):
//   W2 s<step> g<gdscr> o<CLK_OFF bits> m<votes> k<clkref>     s: the step reached, ">n" while step n is under way
//   PHY p<PCS status> n<polls> R<refgen cmd>/<cfg> A<aux cmd>/<cfg> b<phy bcr>   p: bit 6 (PHYSTATUS) clear = ready
//   PF t<device type> s<sys ctrl> l<ltssm> d<dbi base> z<slave size> i<int mask>
// Steps: 1 snapshot, 2 GDSC on, 3 clock sources, 4 clock votes, 5 core reset and PARF, 6 PHY reset and sequence, 7 PHY ready,
// 8 PHY not ready after 200 ms. Negative: -2 the GDSC did not come on, -4 a branch PARF or the PHY needs stayed off (the
// block is then not accessed), -1 mapping failed.
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "qbt_transport.h"   // QcaBluetooth's transport interface (BSD-2-Clause-Patent), QbtTransport.c

// Built with BootProgressMin.c's osfmk flags, where the BSD headers clash; declared as BootProgressMin.c does.
typedef uintptr_t vm_offset_t;
typedef uintptr_t vm_size_t;
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern int PE_parse_boot_argn(const char *name, void *value, int size);
extern int snprintf(char *buffer, unsigned long size, const char *format, ...);
extern int printf(const char *format, ...);
extern int kernel_thread_start(void (*entry)(void *, int), void *argument, void **thread);
extern void thread_deallocate(void *thread);
extern void IOSleep(unsigned milliseconds);
extern void IODelay(unsigned microseconds);
extern void *memcpy(void *destination, const void *source, size_t bytes);
extern void *memset(void *destination, int value, size_t bytes);
extern int memcmp(const void *a, const void *b, size_t bytes);
extern size_t strlen(const char *string);

char cas_wifi_short[3][48];
volatile uint32_t cas_wifi_state[32];
volatile int32_t cas_wifi_step;
volatile uint32_t cas_wifi_s2[176];

enum {
	kGcc = 0x00100000, kTlmmNorth = 0x0f900000, kSmmu = 0x15000000, kParf = 0x01c00000, kPhy = 0x01c06000,
	kGdscr = 0x6b004, kMisc = 0x52008, kCoreBcr = 0x6b000, kPhyBcr = 0x6c01c, kClkref = 0x8c004,
	kStreamWlan0 = 0x1c00, kStreamWlan1 = 0x1c01,
};
static const uint32_t branches[9] = {0x6b010, 0x6b014, 0x6b01c, 0x6b024, 0x6b028, 0x6b02c, 0x6f004, 0x6f02c, 0x9000c};
static const unsigned pads[5] = {20, 21, 79, 80, 81};

static vm_offset_t gcc, tlmm, smmu;

static uint32_t rd(vm_offset_t base, uint32_t offset) {return *(volatile uint32_t *)(base + offset);}
static void wr(vm_offset_t base, uint32_t offset, uint32_t value) {
	*(volatile uint32_t *)(base + offset) = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t clocks_off(void) {
	uint32_t off = 0;
	for (unsigned i = 0; i < 9; ++i) {
		const uint32_t v = rd(gcc, branches[i]);
		cas_wifi_state[8 + i] = v;
		if (v & 0x80000000u) off |= 1u << i;           // CBCR CLK_OFF
	}
	return off;
}

static void snapshot(void) {
	const uint32_t off = clocks_off();
	const uint32_t gdscr = rd(gcc, kGdscr), misc = rd(gcc, kMisc), bcr = rd(gcc, kCoreBcr), pbcr = rd(gcc, kPhyBcr),
	    clkref = rd(gcc, kClkref);
	cas_wifi_state[0] = gdscr; cas_wifi_state[1] = misc; cas_wifi_state[2] = bcr; cas_wifi_state[3] = pbcr;
	cas_wifi_state[4] = clkref;
	snprintf(cas_wifi_short[0], 48, "WGC g%x m%x o%x r%x/%x k%x", gdscr, misc & 0x3f, off, bcr, pbcr, clkref);

	char *p = cas_wifi_short[1];
	size_t left = 48;
	for (unsigned i = 0; i < 5; ++i) {
		const uint32_t cfg = rd(tlmm, pads[i] * 0x1000u), io = rd(tlmm, pads[i] * 0x1000u + 4);
		cas_wifi_state[17 + i] = cfg | io << 16;
		const int n = snprintf(p, left, "%s%u:%x/%x", i ? " " : "G", pads[i], cfg & 0x3ff, io & 3);
		if (n < 0 || (size_t)n >= left) break;
		p += n; left -= (size_t)n;
	}

	// SMMUv2 global space 0: sCR0 at 0, ID0 at 0x20 (NUMSMRG in bits 7:0), SMR n at 0x800, S2CR n at 0xc00. With
	// sCR0.EXIDENABLE (bit 3) the valid bit is S2CR.EXIDVALID (bit 10) instead of SMR bit 31.
	const uint32_t scr0 = rd(smmu, 0), id0 = rd(smmu, 0x20);
	const unsigned count = id0 & 0xff, exid = (scr0 >> 3) & 1;
	unsigned valid = 0, freeType[3] = {0, 0, 0}, match0 = 0xff, match1 = 0xff;
	for (unsigned i = 0; i < count && i < 128; ++i) {
		const uint32_t smr = rd(smmu, 0x800 + 4 * i), s2cr = rd(smmu, 0xc00 + 4 * i);
		const bool on = exid ? (s2cr >> 10) & 1 : smr >> 31;
		if (!on) {const unsigned type = (s2cr >> 16) & 3; if (type < 3) ++freeType[type]; continue;}
		++valid;
		const uint32_t id = smr & 0x7fff, mask = exid ? 0 : (smr >> 16) & 0x7fff;
		if (((id ^ kStreamWlan0) & 0x7fff & ~mask) == 0) match0 = i;
		if (((id ^ kStreamWlan1) & 0x7fff & ~mask) == 0) match1 = i;
	}
	cas_wifi_state[24] = scr0; cas_wifi_state[25] = id0; cas_wifi_state[26] = valid;
	snprintf(cas_wifi_short[2], 48, "SM c%x n%u v%u f%u b%u t%u m%x/%x", scr0, count, valid, freeType[2], freeType[1],
	    freeType[0], match0, match1);
	printf("cas-wifi: %s | %s | %s\n", cas_wifi_short[0], cas_wifi_short[1], cas_wifi_short[2]);
}

// ---- stage 2 ----------------------------------------------------------------------------------------------------------
// The order is the vendor's and mainline's (pcie-qcom.c qcom_pcie_host_init with init_2_7_0, then phy-qcom-qmp-pcie power on):
// clocks on, core reset pulsed, PARF set up, then the PHY reset pulsed and its table written, then PCS_STATUS polled until
// PHYSTATUS (bit 6) clears. The PARF values are alioth's, the ones its link trained with (alioth_pcie.c step_parf_init,
// evidence 2026-11-08-pc4-link-up.md); the PHY table is cas's own qcom,phy-sequence (identical to alioth's, 99 pairs, no
// delays). gcc-sm8250.c gives every clock register: the six PCIe0 branch votes in 0x52008 (0 slv_axi, 1 mstr_axi, 2
// cfg_ahb, 3 aux, 4 pipe, 5 slv_q2a), the PHY's aux 0x6f004, refgen 0x6f02c and clkref 0x8c004 branches, ddrss_pcie_sf_tbu
// 0x8d058, and the two RCGs (CMD at +0: bit 0 UPDATE, bit 1 ROOT_EN; CFG at +4: source in 10:8, half-integer divider 2d-1
// in 4:0): aux 0x6b038 from the 19.2 MHz crystal (qcom,use-19p2mhz-aux-clk), refgen 0x6f014 from GPLL0 600 MHz / 6 = 100 MHz
// (ftbl_gcc_pcie_phy_refgen_clk_src, source 1; the live FDT's max-clock-frequency 100 MHz). alioth wrote 0x105 there, a
// divider of 3, without the UPDATE bit, so its value never took; this writes the table's 0x10b and latches it.
static const uint16_t phy_sequence[99][2] = {
	{0x840, 0x03}, {0x094, 0x08}, {0x154, 0x34}, {0x16c, 0x08}, {0x058, 0x0f}, {0x0a4, 0x42}, {0x110, 0x24}, {0x11c, 0x03},
	{0x118, 0xb4}, {0x10c, 0x02}, {0x1bc, 0x11}, {0x0bc, 0x82}, {0x0d4, 0x03}, {0x0d0, 0x55}, {0x0cc, 0x55}, {0x0b0, 0x1a},
	{0x0ac, 0x0a}, {0x0c4, 0x68}, {0x0e0, 0x02}, {0x0dc, 0xaa}, {0x0d8, 0xab}, {0x0b8, 0x34}, {0x0b4, 0x14}, {0x158, 0x01},
	{0x074, 0x06}, {0x07c, 0x16}, {0x084, 0x36}, {0x078, 0x06}, {0x080, 0x16}, {0x088, 0x36}, {0x1b0, 0x1e}, {0x1ac, 0xca},
	{0x1b8, 0x18}, {0x1b4, 0xa2}, {0x050, 0x07}, {0x010, 0x01}, {0x01c, 0x31}, {0x020, 0x01}, {0x024, 0xde}, {0x028, 0x07},
	{0x030, 0x4c}, {0x034, 0x06}, {0x29c, 0x12}, {0x284, 0x35}, {0x23c, 0x11}, {0x51c, 0x03}, {0x518, 0x1c}, {0x524, 0x1e},
	{0x4e8, 0x00}, {0x4ec, 0x0e}, {0x4f0, 0x4a}, {0x4f4, 0x0f}, {0x5b4, 0x04}, {0x434, 0x7f}, {0x444, 0x70}, {0x510, 0x17},
	{0x4d4, 0x04}, {0x4d8, 0x07}, {0x598, 0xd4}, {0x59c, 0x54}, {0x5a0, 0xdb}, {0x5a4, 0x3b}, {0x5a8, 0x31}, {0x584, 0x24},
	{0x588, 0xe4}, {0x58c, 0xec}, {0x590, 0x3b}, {0x594, 0x36}, {0x570, 0x3f}, {0x574, 0x3f}, {0x578, 0xff}, {0x57c, 0x7f},
	{0x580, 0x14}, {0x4fc, 0x00}, {0x4f8, 0xc0}, {0x460, 0x30}, {0x464, 0x00}, {0x5bc, 0x0c}, {0x4dc, 0x1b}, {0x408, 0x0c},
	{0x414, 0x03}, {0x5b8, 0x30}, {0x9a4, 0x01}, {0xc90, 0x00}, {0xc40, 0x01}, {0xc48, 0x01}, {0xc50, 0x00}, {0xcb4, 0x33},
	{0xcbc, 0x00}, {0xce0, 0x58}, {0xca4, 0x0f}, {0x048, 0x90}, {0xc1c, 0xc1}, {0x988, 0x77}, {0x998, 0x0b}, {0x8dc, 0x0d},
	{0x9ec, 0x12}, {0x800, 0x00}, {0x844, 0x03},
};

enum {
	kPhyStatus = 0x814, kPhyPowerDown = 0x840, kAuxRcg = 0x6b038, kRefgenRcg = 0x6f014, kPhyAux = 0x6f004, kRefgen = 0x6f02c,
	kSfTbu = 0x8d058, kVotes = 0x3f,
	// CLK_OFF bits of clocks_off() a block needs before it is accessed: PARF cfg_ahb, aux, mstr_axi, slv_axi; the PHY also
	// its aux and refgen branches (the QMP PHY's "aux", "cfg_ahb", "refgen" clocks; clkref is checked on its own).
	kParfClocks = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4), kPhyClocks = kParfClocks | (1u << 6) | (1u << 7),
};

static void s3_rows(void);
static void s4_rows(void);
static void s5_rows(void);
static void s6_rows(void);

static void s2_rows(void) {
	const int step = cas_wifi_step, n = step >= 100 ? step - 100 : step;
	if (n >= 24 || n <= -24) {s6_rows(); return;}
	if (n >= 17 || n <= -17) {s5_rows(); return;}
	if (n >= 15 || n <= -15) {s4_rows(); return;}
	if (n >= 9 || n <= -9) {s3_rows(); return;}
	snprintf(cas_wifi_short[0], 48, "W2 s%s%d g%x o%x m%x k%x", step >= 100 ? ">" : "", step >= 100 ? step - 100 : step,
	    cas_wifi_s2[0], cas_wifi_s2[1], cas_wifi_s2[2], cas_wifi_s2[3]);
	snprintf(cas_wifi_short[1], 48, "PHY p%x n%u R%x/%x A%x/%x b%x", cas_wifi_s2[4], cas_wifi_s2[5], cas_wifi_s2[6],
	    cas_wifi_s2[7], cas_wifi_s2[8], cas_wifi_s2[9], cas_wifi_s2[10]);
	snprintf(cas_wifi_short[2], 48, "PF t%x s%x l%x d%x z%x i%x", cas_wifi_s2[11], cas_wifi_s2[12], cas_wifi_s2[13],
	    cas_wifi_s2[14], cas_wifi_s2[15], cas_wifi_s2[16]);
}

static void s2_gcc_read(void) {
	cas_wifi_s2[0] = rd(gcc, kGdscr);
	cas_wifi_s2[1] = clocks_off();
	cas_wifi_s2[2] = rd(gcc, kMisc) & 0x3f;
	cas_wifi_s2[3] = rd(gcc, kClkref);
	cas_wifi_s2[6] = rd(gcc, kRefgenRcg); cas_wifi_s2[7] = rd(gcc, kRefgenRcg + 4);
	cas_wifi_s2[8] = rd(gcc, kAuxRcg); cas_wifi_s2[9] = rd(gcc, kAuxRcg + 4);
	cas_wifi_s2[10] = rd(gcc, kPhyBcr);
}

// Announce the step on the banner and give it a tick to draw before the step's first access: a write that stops this core
// leaves ">n" on the screen.
static void s2_enter(int step) {
	cas_wifi_step = 100 + step;
	s2_rows();
	IOSleep(1200);
}

static void s2_done(int step) {
	cas_wifi_step = step;
	s2_gcc_read();
	s2_rows();
	printf("cas-wifi: step %d: %s | %s | %s\n", step, cas_wifi_short[0], cas_wifi_short[1], cas_wifi_short[2]);
}

// clk-rcg2 update_config: the configuration only takes once UPDATE is set and the RCG clears it.
static void rcg_set(uint32_t cmd, uint32_t cfg) {
	wr(gcc, cmd + 4, cfg);
	wr(gcc, cmd, rd(gcc, cmd) | 3u);                   // ROOT_EN | UPDATE
	for (unsigned i = 0; i < 500 && (rd(gcc, cmd) & 1u); ++i) IODelay(1);
}

// ---- stage 3 ----------------------------------------------------------------------------------------------------------
// cas-wifi=3 runs stage 2 and, once the PHY is ready, powers the QCA6390 and trains the link: alioth's order (alioth_pcie.c
// step_endpoint and step_train, link up in its evidence 2026-11-08-pc4-link-up.md), then one configuration read of the
// endpoint. The pads take the live FDT's states: cnss_wlan_en_active (gpio20, gpio function, 16 mA, pull-up, output high)
// and pcie0_perst_default (gpio79, gpio function, 2 mA, pull-down), PERST# held low as an output until the release. The
// chip's own supplies (pm8150_s4/s5/s6, pm8150a_s8, the cnss node's vdd-wlan-*) are not voted: alioth trained the link
// without that vote. The endpoint's command register is never written, so its bus mastering stays off and it cannot DMA.
// Rows once the stage is under way:
//   W3 s<step> t<link ms> l<PARF ltssm> e<ELBI SYS_STTS>      e: bit 10 XMLH_LINK_UP, bits 17:12 the LTSSM state
//   LK d<DBI 0x80 link control/status> r<root port id> w<gpio20 cfg/io> q<gpio79 cfg/io>     d: bit 29 data link active
//   EP i<endpoint vendor/device> c<class/revision> b<BAR0> a<iATU region 0 CTRL2>
// Steps: 9 WLAN_EN high, 10 PERST# released, 11 link up, 12 root port header and iATU set, 13 configuration read returned
// something other than Qualcomm's id, 14 the endpoint answered as Qualcomm (17cb). -9 a window did not map, -11 no link
// in 1 s.
enum {
	kDbi = 0x60000000, kAtu = 0x60001000, kConf = 0x60100000, kWlanEn = 20, kPerst = 79,
	kTlmmOut = 2u, kTlmmOe = 1u << 9, kElbiStatus = 0xf28, kLinkStatus = 0x80,
};

static void s3_pads(void) {
	cas_wifi_s2[21] = (rd(tlmm, kWlanEn * 0x1000u) & 0x3ff) | (rd(tlmm, kWlanEn * 0x1000u + 4) & 3) << 16;
	cas_wifi_s2[22] = (rd(tlmm, kPerst * 0x1000u) & 0x3ff) | (rd(tlmm, kPerst * 0x1000u + 4) & 3) << 16;
}

static void s3_rows(void) {
	const int step = cas_wifi_step;
	snprintf(cas_wifi_short[0], 48, "W3 s%s%d t%u l%x e%x", step >= 100 ? ">" : "", step >= 100 ? step - 100 : step,
	    cas_wifi_s2[17], cas_wifi_s2[23], cas_wifi_s2[18]);
	snprintf(cas_wifi_short[1], 48, "LK d%x r%x w%x/%x q%x/%x", cas_wifi_s2[19], cas_wifi_s2[20], cas_wifi_s2[21] & 0xffff,
	    cas_wifi_s2[21] >> 16, cas_wifi_s2[22] & 0xffff, cas_wifi_s2[22] >> 16);
	snprintf(cas_wifi_short[2], 48, "EP i%x c%x b%x a%x", cas_wifi_s2[24], cas_wifi_s2[25], cas_wifi_s2[26], cas_wifi_s2[27]);
}

// ---- stage 4 ----------------------------------------------------------------------------------------------------------
// cas-wifi=4 runs stages 2 and 3 and then reads the QCA6390's own registers: BAR0 sized and placed at the start of the live
// FDT's memory range (0x60300000), the root port's memory window opened over it, outbound iATU region 1 as memory TLPs,
// and the endpoint's memory decoding on (its bus mastering stays off). A BAR read with no window behind it stops the CPU
// (alioth's in24/in25), so the reads run only when every one of those reads back. Then MHI's registers at the start of
// BAR0 and BHI's at the offset MHI reports, all below ath11k's window start (0x80000), so 0x310c (the window select) is
// only read. alioth read the same block (BHI 0x100, BHIe 0x224): 0x224 is BHIe's MSMSOCID, which ath11k reads as
// TCSR_SOC_HW_VERSION, major in bits 11:8 (2 for the hw2.0 parts ath11k drives).
// Rows once the stage is under way:
//   W4 s<step> z<BAR0 bytes> m<endpoint command/status> b<BAR0> a<iATU region 1 CTRL2>
//   MHI l<MHIREGLEN> v<MHIVER> c<MHICFG> b<BHIOFF> e<BHIEOFF>
//   SOC <0x224> x<BHI EXECENV> t<BHI STATUS> s<MHISTATUS> w<0x310c>    x: 0 PBL, 1 SBL, 2 AMSS; s: bits 15:8 MHI state
// Steps: 15 BAR0 and the windows set, 16 registers read. -15 BAR0 is not a 64-bit memory BAR of 64 KiB..16 MiB, -16 a
// window did not read back (no BAR read is made).
enum {kMem = 0x60300000};

static void s4_rows(void) {
	const int step = cas_wifi_step;
	snprintf(cas_wifi_short[0], 48, "W4 s%s%d z%x m%x b%x a%x", step >= 100 ? ">" : "", step >= 100 ? step - 100 : step,
	    cas_wifi_s2[28], cas_wifi_s2[29], cas_wifi_s2[30], cas_wifi_s2[31]);
	snprintf(cas_wifi_short[1], 48, "MHI l%x v%x c%x b%x e%x", cas_wifi_s2[32], cas_wifi_s2[33], cas_wifi_s2[34],
	    cas_wifi_s2[35], cas_wifi_s2[36]);
	snprintf(cas_wifi_short[2], 48, "SOC %x x%x t%x s%x w%x", cas_wifi_s2[37], cas_wifi_s2[38], cas_wifi_s2[39],
	    cas_wifi_s2[40], cas_wifi_s2[41]);
}

static void stage5(vm_offset_t parf, vm_offset_t dbi, vm_offset_t conf, vm_offset_t bar, unsigned mode);

static void stage4(vm_offset_t parf, vm_offset_t dbi, vm_offset_t atu, vm_offset_t conf, unsigned mode) {
	s2_enter(15);
	wr(conf, 0x10, 0xffffffffu);
	wr(conf, 0x14, 0xffffffffu);
	const uint32_t mask = rd(conf, 0x10), maskHigh = rd(conf, 0x14), size = ~(mask & ~0xfu) + 1;
	cas_wifi_s2[28] = size;
	if ((mask & 0xf) != 0x4 || maskHigh != 0xffffffffu || size < 0x10000 || size > 0x1000000) {
		cas_wifi_s2[30] = mask; cas_wifi_s2[29] = maskHigh;
		s2_done(-15);
		return;
	}
	wr(conf, 0x10, kMem);
	wr(conf, 0x14, 0);
	// Type 1 header memory base and limit: address bits 31:20 in bits 15:4 and 31:20.
	wr(dbi, 0x20, ((kMem + size - 1) & 0xfff00000u) | (kMem >> 16));
	wr(atu, 0x204, 0);
	wr(atu, 0x200, 0);                                                           // MEM
	wr(atu, 0x208, kMem);
	wr(atu, 0x20c, 0);
	wr(atu, 0x210, kMem + size - 1);
	wr(atu, 0x214, kMem);
	wr(atu, 0x218, 0);
	wr(atu, 0x204, 1u << 31);
	for (unsigned i = 0; i < 5 && !(rd(atu, 0x204) & (1u << 31)); ++i) IODelay(10);
	// The status half is write-one-to-clear, so it is written as zeros.
	wr(conf, 0x04, ((rd(conf, 0x04) & 0xffffu) & ~0x4u) | 0x2u);
	cas_wifi_s2[29] = rd(conf, 0x04); cas_wifi_s2[30] = rd(conf, 0x10); cas_wifi_s2[31] = rd(atu, 0x204);
	if (!(cas_wifi_s2[29] & 0x2u) || (cas_wifi_s2[29] & 0x4u) || (cas_wifi_s2[30] & ~0xfu) != kMem ||
	    !(cas_wifi_s2[31] & (1u << 31)) || rd(conf, 0x14) != 0) {
		s2_done(-16);
		return;
	}
	s2_done(15);

	s2_enter(16);
	const vm_offset_t bar = ml_io_map(kMem, 0x4000);
	if (!bar) {s2_done(-16); return;}
	cas_wifi_s2[32] = rd(bar, 0x00); cas_wifi_s2[33] = rd(bar, 0x08); cas_wifi_s2[34] = rd(bar, 0x10);
	const uint32_t bhi = rd(bar, 0x28), bhie = rd(bar, 0x2c);
	cas_wifi_s2[35] = bhi; cas_wifi_s2[36] = bhie;
	cas_wifi_s2[37] = rd(bar, 0x224);
	if (bhi >= 0x40 && bhi <= 0x3000 && !(bhi & 3)) {cas_wifi_s2[38] = rd(bar, bhi + 0x28); cas_wifi_s2[39] = rd(bar, bhi + 0x2c);}
	else {cas_wifi_s2[38] = 0xeeee; cas_wifi_s2[39] = 0xeeee;}
	cas_wifi_s2[40] = rd(bar, 0x48);
	cas_wifi_s2[41] = rd(bar, 0x310c);
	s2_done(16);
	if (mode >= 5) stage5(parf, dbi, conf, bar, mode);
}

// ---- stage 5 ----------------------------------------------------------------------------------------------------------
// cas-wifi=5 runs stages 2-4 and then MHI's first image load, mhi_fw_load_bhi's order with fbc_download's SBL size: PBL takes
// the first 512 KiB of amss20.bin (build/boot-progress/amss20.bin, from local.toml's qca6390_firmware) over BHI from a
// physically contiguous buffer below 4 GiB, and the stage watches BHI_STATUS and then the execution environment until PBL
// reports SBL. Nothing is handed over past that: no BHIe vector table, no MHI rings, no MSI (its capability stays off, so the
// endpoint raises no interrupt), and PBL only reads the buffer it is given.
// The endpoint's DMA goes through apps_smmu, which faults a stream no SMR matches (sCR0.USFCFG, set on this board). PARF's
// BDF-to-SID lookup gets the endpoint's entry (start of stage 5), the stream id is still not certain: one SMR
// per PCIe0 id (0x1c00 the root port's, 0x1c01 the endpoint's in the iommu-map), each exact (mask 0, as Linux writes them: a
// masked SMR 0x80011c00 read back 0 in wifi-005b while its S2CR took), in alioth's free slots (SMR invalid and S2CR not
// TRANSLATE: this SMMU has qcom,skip-init, so idle slots are BYPASS or FAULT). A valid SMR already matching either id stops
// the stage. An S2CR of type BYPASS reads back as FAULT here (wifi-005; NativeUfs records the same), so the
// pass-through is Linux's qcom bypass_quirk, as NativeUfs's SmmuTakeover.h does it for the UFS stream: a context bank with
// stage 1 off (SCTLR 0), CBA2R VA64 and CBAR type S1_TRANS_S2_BYPASS, and the S2CR TRANSLATE to it. The bank is the highest of
// the top eight that no valid SMR's TRANSLATE S2CR names and whose SCTLR.M is clear, so the UFS's bank is never shared. Each
// write is read back before the next; the S2CR before the SMR that publishes the match. GFSR and GFSYNR0/1 are recorded
// after each step: an unmatched stream would show there with its id.
// Rows once the stage is under way:
//   W5 s<step> k<slots> r<SMRs>/<S2CRs> g<GFSR before>/<now> y<GFSYNR1> b<bank info>/<CBAR>
//       slots: 0x1c00's | 0x1c01's << 8; r: the two SMRs and S2CRs read back, 0x1c00's first (raw words 42-44, 64, 65)
//       bank info: bits 7:0 the bank (ff none), 15:8 CBA2R, 23:16 SCTLR before, 31:24 SCTLR after
//   BHI a<image PA> t<BHI_STATUS> e<BHI_ERRCODE> x<EE> m<ms to status>     t: bits 31:30 2 = success, 3 = error
//   MH s<MHISTATUS> c<endpoint command> o<root port command> d<PARF BDF_TO_SID_CFG> q<ERRDBG1>
// The image buffer must be below 4 GiB: the QCA6390 addresses 32 bits (ath11k's DMA mask; wifi-005d's buffer at 0x10e86b000 got
// BHI status 0xffffffff, error 0xef128100, ERRDBG1 its low word). XNU owns no memory there: UEFI hands it only 0x100000000 +
// 5 GiB (uefi-cas MemoryMapXnuLib), so wifi-005c/e found nothing below 4 GiB even at bsd_init. The buffer is therefore the
// first 512 KiB of 0xc0000000..0xffffffff, DDR in the live FDT's memory node that no reserved-memory node, UEFI map entry or
// XNU range covers, mapped as device memory (so no cache maintenance) and written a word at a time, then read back whole.
// Raw word 66: 1 mapped, 3 the read-back matched; 67 the first mismatching word index when it did not.
// The SoC reset before the doorbell (step 23): 76 WLAON_SOC_RESET_CAUSE (bits 27:0; bit 28 the command register and bit 29
// BAR0 had to be put back), 77 MHISTATUS right after the global reset, 78 MHISTATUS after MHICTRL reset | ms it took << 16,
// 79 WLAON_WARM_SW_ENTRY before it was cleared; 70 BHI ERRDBG2 whenever ERRDBG1 is read.
// Right after the BHI poll (stage 6: once it is done; cnss2's PBL dump): 80 TCSR_PBL_LOGGING, 81 PBL_WLAN_BOOT_CFG, 82 PBL_BOOTSTRAP_STATUS, 83 ERRDBG3,
// 84..103 PBL's SRAM log at 0x1403d58.
// cas-wifi-fault=1 (the bank faults every access instead of passing it through): 104..111, see step 19. Without it 110/111
// are QFPROM_PWR_CTRL as found and after the SoC reset, each before it is cleared.
// Raw words after the doorbell: 68 the first nonzero BHI_STATUS and 69 its ms (ffff none), 75 all-ones reads while polling;
// 10 s after the poll 71 the endpoint's command register, 72 its BAR0, 73 the root port's link control/status, 74 PARF LTSSM.
// Steps: 17 stream matched, 18 image placed and bus mastering on, 19 doorbell rung, 20 BHI success, 21 PBL reports SBL.
// -17 no free slot or bank, a conflicting SMR, extended stream ids, an unexpected geometry or a write that did not read back, -18 no image, the buffer could not be mapped or did not read back, -19 the endpoint is
// not in PBL, -20 BHI reported an error, -21 no BHI status in 20 s, -22 success but no SBL in 3 s, -23 the endpoint not
// back in PBL within 1 s of the SoC reset (23: it is; runs between 18 and 19).
enum {
	kSblBytes = 512 * 1024, kSmrValid = 1u << 31, kS2crTypeMask = 3u << 16, kCbarS1TransS2Bypass = 1u << 16,
	kBhiImgAddrLow = 0x08, kBhiImgAddrHigh = 0x0c, kBhiImgSize = 0x10, kBhiImgTxDb = 0x18, kBhiIntVec = 0x20,
	kBhiExecEnv = 0x28, kBhiStatus = 0x2c, kBhiErrCode = 0x30, kBhiErrDbg1 = 0x34, kMhiStatus = 0x48,
	kParfBdfToSidCfg = 0x2c00,
};
static const uint64_t kImagePa = 0xc0000000ull;
extern const uint32_t cas_qca6390_fw_size;
extern const uint8_t cas_qca6390_fw[];

static void s5_rows(void) {
	const int step = cas_wifi_step;
	snprintf(cas_wifi_short[0], 48, "W5 s%s%d k%x r%x,%x/%x,%x g%x/%x y%x b%x/%x", step >= 100 ? ">" : "",
	    step >= 100 ? step - 100 : step, cas_wifi_s2[42], cas_wifi_s2[43], cas_wifi_s2[64], cas_wifi_s2[44], cas_wifi_s2[65],
	    cas_wifi_s2[45], cas_wifi_s2[46], cas_wifi_s2[55], cas_wifi_s2[62], cas_wifi_s2[63]);
	snprintf(cas_wifi_short[1], 48, "BHI a%x t%x e%x x%x m%u", cas_wifi_s2[47], cas_wifi_s2[49], cas_wifi_s2[50],
	    cas_wifi_s2[51], cas_wifi_s2[53]);
	snprintf(cas_wifi_short[2], 48, "MH s%x c%x o%x d%x q%x", cas_wifi_s2[52], cas_wifi_s2[56], cas_wifi_s2[58],
	    cas_wifi_s2[57], cas_wifi_s2[61]);
}

// QCA6390 registers past BAR + 0x80000 go through its window: BAR + 0x310c takes 0x40000000 | offset bits 24:19, the register
// is then at BAR + 0x80000 + offset bits 18:0 (ath11k pcic.h, ath11k_pci_window_write32). win maps the whole 1 MiB BAR.
static uint32_t chip_window = ~0u;
static void chip_select(vm_offset_t win, uint32_t offset) {
	const uint32_t window = (offset >> 19) & 0x3fu;
	if (window != chip_window) {wr(win, 0x310c, 0x40000000u | window); (void)rd(win, 0x310c); chip_window = window;}
}
static uint32_t chip_rd(vm_offset_t win, uint32_t offset) {
	if (offset < 0x80000) return rd(win, offset);
	chip_select(win, offset);
	return rd(win, 0x80000 + (offset & 0x7ffffu));
}
static void chip_wr(vm_offset_t win, uint32_t offset, uint32_t value) {
	if (offset < 0x80000) {wr(win, offset, value); return;}
	chip_select(win, offset);
	wr(win, 0x80000 + (offset & 0x7ffffu), value);
}

static void s5_done(int step, vm_offset_t bar, uint32_t bhi) {
	cas_wifi_s2[46] = rd(smmu, 0x48); cas_wifi_s2[54] = rd(smmu, 0x50); cas_wifi_s2[55] = rd(smmu, 0x54);
	if (bhi) {
		cas_wifi_s2[49] = rd(bar, bhi + kBhiStatus); cas_wifi_s2[50] = rd(bar, bhi + kBhiErrCode);
		cas_wifi_s2[51] = rd(bar, bhi + kBhiExecEnv); cas_wifi_s2[61] = rd(bar, bhi + kBhiErrDbg1);
		cas_wifi_s2[52] = rd(bar, kMhiStatus); cas_wifi_s2[70] = rd(bar, bhi + kBhiErrDbg1 + 4);
	}
	s2_done(step);
}

// ath11k_pci_power_up's ath11k_pci_sw_reset(power_on) before MHI starts: the chip's own LTSSM and hot-reset bits, its
// interrupts left by the hot reset, the QFPROM blow supply off, the BHIe vectors cleared, the warm-boot marker cleared
// (read-clear reset cause read), the SoC global reset, then MHICTRL reset for the SYSERR the global reset leaves. All of it
// is the QCA6390's own registers through BAR0. fix_l1ss is left out (ASPM is off: link control 0x...08). Afterwards the
// endpoint must still decode its BAR with its command bits and be in PBL (step 23; false: -23).
static bool chip_sw_reset(vm_offset_t win, vm_offset_t bar, vm_offset_t conf, uint32_t bhi) {
	chip_window = ~0u;
	IOSleep(100);
	uint32_t v = chip_rd(win, 0x1e081b0);
	for (unsigned i = 0; v != 0x111 && i < 5; ++i) {
		if (v == 0xffffffffu) IOSleep(5);
		chip_wr(win, 0x1e081b0, 0x111);
		v = chip_rd(win, 0x1e081b0);
	}
	chip_wr(win, 0x1e402bc, chip_rd(win, 0x1e402bc) | 0x10u);
	IOSleep(5);
	chip_wr(win, 0x1e08228, 0xffffffffu);
	// cnss_pci_set_wlaon_pwr_ctrl(false, false): the QFPROM blow supply and its shutdown enable off. ath11k clears only the
	// blow supply; cnss sets the shutdown enable when it powers the chip down. Word 110 as found; again after the SoC reset
	// (111, before it is cleared once more).
	cas_wifi_s2[110] = chip_rd(win, 0x1f8031c);
	chip_wr(win, 0x1f8031c, cas_wifi_s2[110] & ~0x5u);
	chip_wr(win, 0x360, 0); chip_wr(win, 0x368, 0); chip_wr(win, 0x394, 0); chip_wr(win, 0x39c, 0);
	cas_wifi_s2[79] = chip_rd(win, 0x1f80504);
	IOSleep(10);
	chip_wr(win, 0x1f80504, 0);
	IOSleep(10);
	cas_wifi_s2[76] = chip_rd(win, 0x1f8060c) & 0x0fffffffu;
	v = chip_rd(win, 0x3008);
	chip_wr(win, 0x3008, v | 1u);
	IOSleep(10);
	chip_wr(win, 0x3008, v & ~1u);
	IOSleep(10);
	chip_window = ~0u;                                                          // the reset clears the window register
	cas_wifi_s2[77] = rd(bar, kMhiStatus);
	wr(bar, 0x38, 0x2);                                                         // MHICTRL reset
	unsigned settle = 0;
	for (; settle < 1000 && ((rd(bar, 0x38) & 0x2u) || rd(bar, kMhiStatus) == 0xffffffffu); ++settle) IOSleep(1);
	cas_wifi_s2[78] = (rd(bar, kMhiStatus) & 0xffffu) | settle << 16;
	cas_wifi_s2[111] = chip_rd(win, 0x1f8031c);
	chip_wr(win, 0x1f8031c, cas_wifi_s2[111] & ~0x5u);
	// The endpoint's command register and BAR0 survive a SoC reset in ath11k's view; if either did not, they go back and
	// bit 28/29 of word 76 says so.
	if ((rd(conf, 0x04) & 0x6u) != 0x6u) {wr(conf, 0x04, (rd(conf, 0x04) & 0xffffu) | 0x6u); cas_wifi_s2[76] |= 1u << 28;}
	if ((rd(conf, 0x10) & ~0xfu) != kMem) {wr(conf, 0x10, kMem); wr(conf, 0x14, 0); cas_wifi_s2[76] |= 1u << 29;}
	return settle < 1000 && rd(bar, bhi + kBhiExecEnv) == 0;
}

// cnss2's cnss_pci_dump_qca6390_sram_mem: TCSR_PBL_LOGGING (80), PBL_WLAN_BOOT_CFG (81), PBL_BOOTSTRAP_STATUS (82), BHI
// ERRDBG3 (83) and PBL's log, 80 bytes of SRAM at 0x1403d58 (84..103).
static void pbl_dump(vm_offset_t win, vm_offset_t bar, uint32_t bhi) {
	cas_wifi_s2[80] = chip_rd(win, 0x1b000f8); cas_wifi_s2[81] = chip_rd(win, 0x1e22b34);
	cas_wifi_s2[82] = chip_rd(win, 0x1910008); cas_wifi_s2[83] = rd(bar, bhi + kBhiErrDbg1 + 8);
	for (unsigned i = 0; i < 20; ++i) cas_wifi_s2[84 + i] = chip_rd(win, 0x1403d58 + 4 * i);
}

// mhi_fw_load_bhi: the image's address and size, then a nonzero session id in the doorbell; BHI_STATUS polled for 20 s.
// All ones there was taken for a dead link once; wifi-005g showed the link up and the BAR decoding throughout, so all-ones
// reads are counted (word 75) and the poll goes on. Words 68/69 the first nonzero status and its ms (ffff none), 53 the ms
// the poll took (20000: no status). Returns the last status read.
static uint32_t bhi_load(vm_offset_t bar, uint32_t bhi, uint64_t pa) {
	wr(bar, bhi + kBhiIntVec, 0);
	wr(bar, bhi + kBhiStatus, 0);
	wr(bar, bhi + kBhiImgAddrHigh, (uint32_t)(pa >> 32));
	wr(bar, bhi + kBhiImgAddrLow, (uint32_t)pa);
	wr(bar, bhi + kBhiImgSize, kSblBytes);
	wr(bar, bhi + kBhiImgTxDb, (rd(bar, bhi + kBhiImgTxDb) & ~0x3fffffffu) | 0x0ca5cafeu);   // a nonzero session id
	unsigned ms = 0, dead = 0;
	uint32_t raw = 0;
	cas_wifi_s2[68] = 0; cas_wifi_s2[69] = 0xffff;
	for (; ms < 20000; ++ms) {
		raw = rd(bar, bhi + kBhiStatus);
		if (raw && cas_wifi_s2[69] == 0xffff) {cas_wifi_s2[68] = raw; cas_wifi_s2[69] = ms;}
		if (raw == 0xffffffffu) ++dead;
		else if (raw >> 30 == 2 || raw >> 30 == 3) break;
		IOSleep(1);
	}
	cas_wifi_s2[53] = ms; cas_wifi_s2[75] = dead;
	return raw;
}

// ---- stage 6 ----------------------------------------------------------------------------------------------------------
// cas-wifi=6 runs stage 5 with two changes and then brings MHI up the way mhi_fw_load_handler and mhi_ready_state_transition
// do for ath11k's QCA6390 (fbc_download, sbl_size and seg_len 512 KiB, ath11k_mhi_config_qca6390):
//  - Step 18 places the whole amss20.bin at 0xc0000000 and, behind it in the same DDR, the BHIe vector table (0xc0500000, one
//    {address, size} entry per 512 KiB), the 128 channel contexts (0xc0510000; channels 0/1 LOOPBACK on event ring 0, 20/21
//    IPCR on ring 1, all disabled, burst mode off), the two event ring contexts (0xc0512000; ring 0 32 elements, MSI 1, ring 1
//    256 elements, 1 ms moderation, MSI 2), the command context (0xc0513000) and the rings (0xc0520000 command, 128 elements;
//    0xc0521000 and 0xc0522000 the event rings). All of it is zeroed first, mapped device memory like stage 5's image
//    (ml_io_map_unmappable, see step 18).
//  - Step 24 (after the reset, before the doorbell) turns the bank from pass-through into stage 1 translation with one table
//    of its own: level 1 at 0xc0600000, level 2 at 0xc0601000, three 2 MiB blocks mapping 0xc0000000..0xc05fffff to themselves
//    (read/write, AF, MAIR attribute 0 = normal non-cacheable, the walks non-cacheable too), so the endpoint reaches those
//    6 MiB and nothing else, not even its own tables. A stray access is a translation fault the bank records (SCTLR M, TRE,
//    AFE, CFRE; no interrupt) and terminates. The BHI load of step 19 already goes through it.
// After BHI success: 25 PBL's jump to SBL brings MHI to READY with MHICTRL.RESET clear (20 s), then mhi_init_mmio (context
// array bases, control/data windows 0..4 GiB - 1, MHICFG NER 2 / NHWER 0) and each event ring's write pointer to its last
// element with its doorbell, upper half first; 26 M0 in MHICTRL (2 s for MHISTATUS to follow; not reaching it is -26 but the
// stage goes on); 27 the execution environment SBL (20 s); 28 BHIe: the table's address and size and a sequence number in the
// doorbell, TXVECSTATUS polled 20 s for transfer complete; 29 the environment AMSS (20 s). The event rings are recycled as
// mhi_process_ctrl_ev_ring does while waiting: the write pointer to just behind the context's read pointer, then its doorbell.
// MSI is on but aimed at the window's last page (s6_msi_enable), no channel is started, no command is sent.
// Raw words: 112 MHISTATUS at READY | ms << 16, 113 CHDBOFF, 114 ERDBOFF, 115 MHICFG written back, 116 MHISTATUS after M0 |
// ms << 16, 117 EE seen | ms << 16, 118 TXVECSTATUS, 119 its ms, 120 EE after BHIe | ms << 16, 121 MHISTATUS at the last
// record, 122/123 the event ring contexts' read pointers, 124..131 ring 0's first 16 events, two a word, each event type << 8 |
// dword0 bits 31:24 (0x20 state change, 0x40 EE: the new state or environment), 132 the bank's FSR, 133 FAR, 134 CBFRSYNRA,
// 135 TLBSTATUS | polls << 16 after TLBIALL, 136 SCTLR read back, 137 TXVECSTATUS before the doorbell, 138 TCR, 139 TTBR0,
// 140 the BHIe entries, 141 event rings recycled, 142/143 step 18's progress (see there). Without cas-wifi-fault, 104..109 are
// step 24's: 104 TCR2 read back (0x38060 on cas: TBI0/1 set by themselves), 105/106 PAR after an ATS1PR of 0xc0000000 (bit 0 set: the bank's own walk faulted), 107 ATSR
// | polls << 16, 108 ID0, and at the last record 109 FSYNR0 (PLVL bits 1:0, PTWF bit 10).
//   W6 s<step> r<112> c<115> m<116> x<117>
//   BIE t<118> m<119> a<120> e<121>
//   MMU f<FSR> a<FAR> y<CBFRSYNRA> c<SCTLR> v<first events>
// Steps: 24 tables in, 25 READY and MMIO, 26 M0, 27 SBL, 28 BHIe complete, 29 AMSS. -24 a table or bank register did not read
// back or the TLB sync did not finish (the doorbell is then not rung), -25 no READY, SYSERR or a doorbell offset outside the
// BAR's first 512 KiB, -26 no M0 in 2 s (or SYSERR: then the stage stops), -27 no SBL in 20 s, SYSERR or RDDM, -28 BHIe error,
// no status in 20 s or a BHIe offset out of range, -29 no AMSS in 20 s.
enum {
	kMhiCfg = 0x10, kChDbOff = 0x18, kErDbOff = 0x20, kMhiCtrl = 0x38,
	kBhieTxVecLow = 0x2c, kBhieTxVecHigh = 0x30, kBhieTxVecSize = 0x34, kBhieTxVecDb = 0x3c, kBhieTxVecStatus = 0x44,
	kSegBytes = 0x80000, kVecAt = 0x500000, kChCtxAt = 0x510000, kEvCtxAt = 0x512000, kCmdCtxAt = 0x513000,
	kCmdRingAt = 0x520000, kEvRing0At = 0x521000, kEvRing1At = 0x522000, kL1At = 0x600000, kL2At = 0x601000,
	kWindowBytes = 0x602000, kCtx = 44,
};
static vm_offset_t s6_img, s6_win, s6_cb, s6_smmu_all;
static uint32_t s6_erdb, s6_frsyn, s6_entries, s6_acked[2];
enum {kMsiAt = 0x5ff000, kMsiData = 0x100};

// The endpoint's MSI writes land in the window's last page, not at an interrupt controller: 170 counts the nonzero words
// taken from there (each is then zeroed), 171 the last one (kMsiData + vector).
static void s6_msi(void) {
	if (!s6_img) return;
	const uint32_t v = rd(s6_img, kMsiAt);
	if (v) {++cas_wifi_s2[170]; cas_wifi_s2[171] = v; *(volatile uint32_t *)(s6_img + kMsiAt) = 0;}
}

// ath11k_pci_msi_enable before ath11k_mhi_start: the MSI capability on, as many vectors as it offers up to 32, all writing
// to 0xc05ff000 (mapped by the bank like the rest of the window) with data kMsiData + vector; INTx off. 168 the
// capability's offset | its control word read back << 16, 169 the address low word read back. False: no MSI capability.
static bool s6_msi_enable(vm_offset_t conf) {
	uint32_t at = rd(conf, 0x34) & 0xfcu;
	for (unsigned hops = 0; at && hops < 48 && (rd(conf, at) & 0xffu) != 0x05; ++hops) at = (rd(conf, at) >> 8) & 0xfcu;
	if (!at || (rd(conf, at) & 0xffu) != 0x05) return false;
	const uint32_t ctl = rd(conf, at) >> 16, mmc = (ctl >> 1) & 7u, mme = mmc < 5 ? mmc : 5;
	const bool is64 = ctl & 0x80u;
	wr(conf, at + 4, (uint32_t)(kImagePa + kMsiAt));
	if (is64) wr(conf, at + 8, 0);
	wr(conf, at + (is64 ? 12 : 8), kMsiData);                                   // data; the next 16 bits are reserved
	wr(conf, at, (rd(conf, at) & 0xffffu) | (((ctl & ~0x70u) | mme << 4 | 1u) << 16));
	wr(conf, 0x04, rd(conf, 0x04) | 0x400u);                                    // INTx disable
	cas_wifi_s2[168] = at | (rd(conf, at) >> 16) << 16;
	cas_wifi_s2[169] = rd(conf, at + 4);
	return true;
}

static void s6_rows(void) {
	const int step = cas_wifi_step;
	snprintf(cas_wifi_short[0], 48, "W6 s%s%d r%x c%x m%x x%x", step >= 100 ? ">" : "", step >= 100 ? step - 100 : step,
	    cas_wifi_s2[112], cas_wifi_s2[115], cas_wifi_s2[116], cas_wifi_s2[117]);
	snprintf(cas_wifi_short[1], 48, "BIE t%x m%u a%x e%x", cas_wifi_s2[118], cas_wifi_s2[119], cas_wifi_s2[120],
	    cas_wifi_s2[121]);
	snprintf(cas_wifi_short[2], 48, "MMU f%x a%x y%x c%x v%x", cas_wifi_s2[132], cas_wifi_s2[133], cas_wifi_s2[134],
	    cas_wifi_s2[136], cas_wifi_s2[124]);
}

static void put64(vm_offset_t base, uint32_t offset, uint64_t value) {
	*(volatile uint32_t *)(base + offset) = (uint32_t)value;
	*(volatile uint32_t *)(base + offset + 4) = (uint32_t)(value >> 32);
}

static bool s6_syserr(uint32_t status) {
	return status != 0xffffffffu && ((status & 4u) || ((status >> 8) & 0xffu) == 0xffu);
}

static uint32_t s6_event(uint32_t at) {
	return ((rd(s6_img, at + 12) >> 16) & 0xffu) << 8 | rd(s6_img, at + 8) >> 24;
}

static void s6_snap(void) {
	if (!s6_img) return;
	if (s6_win) cas_wifi_s2[121] = rd(s6_win, kMhiStatus);
	cas_wifi_s2[122] = rd(s6_img, kEvCtxAt + 28); cas_wifi_s2[123] = rd(s6_img, kEvCtxAt + kCtx + 28);
	for (unsigned i = 0; i < 8; ++i) cas_wifi_s2[124 + i] = s6_event(kEvRing0At + 32 * i) | s6_event(kEvRing0At + 32 * i + 16) << 16;
	if (s6_cb) {
		cas_wifi_s2[132] = rd(s6_cb, 0x58); cas_wifi_s2[133] = rd(s6_cb, 0x60); cas_wifi_s2[134] = rd(s6_smmu_all, s6_frsyn);
		cas_wifi_s2[109] = rd(s6_cb, 0x68);
	}
}

static void s6_done(int step, uint32_t bhi) {
	s6_snap();
	s5_done(step, s6_win, bhi);
}

static void s6_enter(int step) {
	cas_wifi_step = 100 + step;
	s2_rows();
}

// mhi_recycle_ev_ring_element for every event the device posted: the ring's write pointer just behind its read pointer.
static void s6_ack(void) {
	if (!s6_erdb) return;
	for (unsigned r = 0; r < 2; ++r) {
		const uint32_t ctx = kEvCtxAt + kCtx * r, base = rd(s6_img, ctx + 12), len = rd(s6_img, ctx + 20),
		    rp = rd(s6_img, ctx + 28);
		if (rp == s6_acked[r] || rd(s6_img, ctx + 32) || rp < base || rp >= base + len) continue;
		s6_acked[r] = rp;
		const uint32_t wp = rp == base ? base + len - 16 : rp - 16;
		put64(s6_img, ctx + 36, wp);
		__asm__ volatile("dsb sy" ::: "memory");
		wr(s6_win, s6_erdb + 8 * r + 4, 0);
		wr(s6_win, s6_erdb + 8 * r, wp);
		++cas_wifi_s2[141];
	}
}

static void s6_idle(unsigned ms) {
	for (unsigned i = 0; i < ms; ++i) {s6_ack(); s6_msi(); IOSleep(1);}
}

// Step 18's second half, on the zeroed area behind the image: everything MHI reads from the host (mhi_init_dev_ctxt,
// mhi_alloc_bhie_table).
static bool s6_place(vm_offset_t img) {
	const uint32_t size = cas_qca6390_fw_size;
	s6_entries = (size + kSegBytes - 1) / kSegBytes;
	for (unsigned i = 0; i < s6_entries; ++i) {
		const uint32_t left = size - i * kSegBytes;
		put64(img, kVecAt + 16 * i, kImagePa + i * kSegBytes);
		put64(img, kVecAt + 16 * i + 8, left < kSegBytes ? left : kSegBytes);
	}
	static const uint8_t channels[4] = {0, 1, 20, 21};
	for (unsigned i = 0; i < 4; ++i) {
		const uint32_t at = kChCtxAt + kCtx * channels[i];
		*(volatile uint32_t *)(img + at) = 2u << 8;                            // CHSTATE disabled, BRSTMODE disable
		*(volatile uint32_t *)(img + at + 4) = channels[i] & 1 ? 2 : 1;        // from / to the device
		*(volatile uint32_t *)(img + at + 8) = i >> 1;                         // event ring
	}
	const uint32_t ring[2] = {kEvRing0At, kEvRing1At}, len[2] = {32 * 16, 256 * 16};
	for (unsigned r = 0; r < 2; ++r) {
		const uint32_t at = kEvCtxAt + kCtx * r;
		*(volatile uint32_t *)(img + at) = r ? 1u << 16 : 0;                    // INTMODT ms
		*(volatile uint32_t *)(img + at + 4) = 1;                              // MHI_ER_TYPE_VALID
		*(volatile uint32_t *)(img + at + 8) = r + 1;                          // MSI vector
		put64(img, at + 12, kImagePa + ring[r]);
		put64(img, at + 20, len[r]);
		put64(img, at + 28, kImagePa + ring[r]);
		put64(img, at + 36, kImagePa + ring[r]);
	}
	put64(img, kCmdCtxAt + 12, kImagePa + kCmdRingAt);
	put64(img, kCmdCtxAt + 20, 128 * 16);
	put64(img, kCmdCtxAt + 28, kImagePa + kCmdRingAt);
	put64(img, kCmdCtxAt + 36, kImagePa + kCmdRingAt);
	__asm__ volatile("dsb sy" ::: "memory");
	cas_wifi_s2[140] = s6_entries;
	s6_img = img;
	return s6_entries && rd(img, kVecAt + 16 * (s6_entries - 1) + 8) == size - (s6_entries - 1) * kSegBytes &&
	    rd(img, kEvCtxAt + kCtx + 20) == 256 * 16 && rd(img, kCmdCtxAt + 12) == (uint32_t)(kImagePa + kCmdRingAt);
}

// Step 24, arm_smmu_init_context_bank's stage 1 fields for an AArch64-format bank: TCR2 (PASize 32 bits; SEP upstream, as
// Linux writes it: SEP 0 makes VA bit 31 the sign bit, so 0xc0000000 went to the disabled TTBR1 and faulted), TTBR0 with ASID
// 0, TTBR1 0, MAIR0, TCR (T0SZ 32: the walk starts at level 1; 4 KiB granule; T1SZ 32 with EPD1), TLBIALL and TLBSYNC, then
// SCTLR. The tables are written and read back first: level 1 at tables (physical tables_pa), level 2 the page after it, blocks
// 2 MiB blocks from 0xc0000000 up mapping to themselves.
static bool s6_tables(vm_offset_t tables, uint64_t tables_pa, unsigned blocks, vm_offset_t cb, vm_offset_t smmu_all,
    unsigned bank) {
	s2_enter(24);
	s6_cb = cb; s6_smmu_all = smmu_all; s6_frsyn = 4096 + 0x400 + 4 * bank;
	const uint32_t l1 = (uint32_t)(tables_pa + 0x1000) | 3u;
	put64(tables, 8 * 3, l1);
	for (unsigned i = 0; i < blocks; ++i) put64(tables, 0x1000 + 8 * i, (uint32_t)(kImagePa + i * 0x200000u) | 0x441u);
	__asm__ volatile("dsb sy" ::: "memory");
	bool ok = rd(tables, 24) == l1 && rd(tables, 28) == 0;
	for (unsigned i = 0; i < blocks; ++i) ok = ok && rd(tables, 0x1000 + 8 * i) == ((uint32_t)(kImagePa + i * 0x200000u) | 0x441u);
	wr(cb, 0, 0);
	wr(cb, 0x10, 7u << 15);                                                     // TCR2: SEP upstream, PASize 32 bits
	wr(cb, 0x20, (uint32_t)tables_pa); wr(cb, 0x24, 0);                        // TTBR0
	wr(cb, 0x28, 0); wr(cb, 0x2c, 0);                                           // TTBR1
	wr(cb, 0x38, 0x44u); wr(cb, 0x3c, 0);                                       // MAIR0/1: attribute 0 normal non-cacheable
	wr(cb, 0x30, 0x00a00020u);                                                  // TCR
	wr(cb, 0x58, rd(cb, 0x58));                                                 // FSR, write-one-to-clear
	wr(cb, 0x618, 0);                                                           // TLBIALL
	wr(cb, 0x7f0, 0);                                                           // TLBSYNC
	unsigned polls = 0;
	for (; polls < 1000 && (rd(cb, 0x7f4) & 1u); ++polls) IODelay(1);
	cas_wifi_s2[135] = rd(cb, 0x7f4) | polls << 16;
	cas_wifi_s2[138] = rd(cb, 0x30); cas_wifi_s2[139] = rd(cb, 0x20); cas_wifi_s2[104] = rd(cb, 0x10);
	ok = ok && polls < 1000 && cas_wifi_s2[138] == 0x00a00020u && cas_wifi_s2[139] == (uint32_t)tables_pa &&
	    (cas_wifi_s2[104] & 0x38007u) == 7u << 15;                              // SEP and PASize; TBI0/1 (bits 5, 6) read as set
	if (ok) wr(cb, 0, 0x27u);                                                   // M, TRE, AFE, CFRE
	cas_wifi_s2[136] = rd(cb, 0);
	ok = ok && cas_wifi_s2[136] == 0x27u;
	// arm_smmu_iova_to_phys_hard: the bank translates the image's first page for the CPU, so a walk that does not work shows
	// before the endpoint tries it (PAR bit 0). A bank without the operation ignores the write and PAR stays as it was.
	if (ok) {
		cas_wifi_s2[108] = rd(smmu_all, 0x20);
		*(volatile uint64_t *)(cb + 0x800) = kImagePa;                          // ATS1PR
		__asm__ volatile("dsb sy" ::: "memory");
		for (polls = 0; polls < 1000 && (rd(cb, 0x8f0) & 1u); ++polls) IODelay(1);
		cas_wifi_s2[107] = rd(cb, 0x8f0) | polls << 16;
		cas_wifi_s2[105] = rd(cb, 0x50); cas_wifi_s2[106] = rd(cb, 0x54);
		wr(cb, 0x58, rd(cb, 0x58));
	}
	s5_done(ok ? 24 : -24, 0, 0);
	return ok;
}

static void stage6(vm_offset_t win, uint32_t bhi, uint32_t bhie) {
	s6_win = win;
	s2_enter(25);
	unsigned ms = 0;
	uint32_t status = 0;
	// Until READY, BAR registers only (no window access while SBL starts): 144..167, up to 6 entries of 4 words, one each time
	// the set changes (the first at entry): ms | EXECENV << 24, BHI_ERRCODE, BHI_STATUS, MHISTATUS.
	unsigned traced = 0;
	uint32_t last[3] = {~0u, ~0u, ~0u}, last_ee = ~0u;
	for (; ms < 20000; ++ms) {
		status = rd(win, kMhiStatus);
		const uint32_t ee = rd(win, bhi + kBhiExecEnv), err = rd(win, bhi + kBhiErrCode), st = rd(win, bhi + kBhiStatus);
		if (traced < 6 && (ee != last_ee || err != last[0] || st != last[1] || status != last[2])) {
			cas_wifi_s2[144 + 4 * traced] = ms | (ee & 0xffu) << 24; cas_wifi_s2[145 + 4 * traced] = err;
			cas_wifi_s2[146 + 4 * traced] = st; cas_wifi_s2[147 + 4 * traced] = status;
			++traced; last_ee = ee; last[0] = err; last[1] = st; last[2] = status;
		}
		s6_msi();
		if (s6_syserr(status) || (status != 0xffffffffu && (status & 1u) && !(rd(win, kMhiCtrl) & 2u))) break;
		IOSleep(1);
	}
	cas_wifi_s2[112] = (status & 0xffffu) | (ms < 0xffff ? ms : 0xffff) << 16;
	if (ms == 20000 || s6_syserr(status)) {s6_done(-25, bhi); return;}
	const uint32_t chdb = rd(win, kChDbOff), erdb = rd(win, kErDbOff);
	cas_wifi_s2[113] = chdb; cas_wifi_s2[114] = erdb;
	if (erdb < 0x100 || erdb + 16 > 0x80000 || (erdb & 7)) {s6_done(-25, bhi); return;}
	wr(win, kMhiCfg, (rd(win, kMhiCfg) & 0xffffu) | 2u << 16);                 // NER 2, NHWER 0
	cas_wifi_s2[115] = rd(win, kMhiCfg);
	const uint32_t mmio[14][2] = {
		{0x5c, 0}, {0x58, (uint32_t)(kImagePa + kChCtxAt)}, {0x64, 0}, {0x60, (uint32_t)(kImagePa + kEvCtxAt)},
		{0x6c, 0}, {0x68, (uint32_t)(kImagePa + kCmdCtxAt)}, {0x84, 0}, {0x80, 0}, {0x9c, 0}, {0x98, 0},
		{0x8c, 0}, {0x88, 0xffffffffu}, {0xa4, 0}, {0xa0, 0xffffffffu},
	};
	bool ok = true;
	for (unsigned i = 0; i < 14; ++i) {wr(win, mmio[i][0], mmio[i][1]); ok = ok && rd(win, mmio[i][0]) == mmio[i][1];}
	if (!ok) {s6_done(-25, bhi); return;}
	for (unsigned r = 0; r < 2; ++r) {
		const uint32_t ctx = kEvCtxAt + kCtx * r, wp = rd(s6_img, ctx + 12) + rd(s6_img, ctx + 20) - 16;
		put64(s6_img, ctx + 36, wp);
		__asm__ volatile("dsb sy" ::: "memory");
		wr(win, erdb + 8 * r + 4, 0);
		wr(win, erdb + 8 * r, wp);
		s6_acked[r] = rd(s6_img, ctx + 12);
	}
	s6_erdb = erdb;
	s6_done(25, bhi);

	s6_enter(26);
	wr(win, kMhiCtrl, (rd(win, kMhiCtrl) & ~0xff02u) | 2u << 8);
	for (ms = 0; ms < 2000; ++ms) {
		status = rd(win, kMhiStatus);
		if (s6_syserr(status) || (status != 0xffffffffu && ((status >> 8) & 0xffu) == 2)) break;
		s6_ack(); IOSleep(1);
	}
	cas_wifi_s2[116] = (status & 0xffffu) | ms << 16;
	if (s6_syserr(status)) {s6_done(-26, bhi); return;}
	s6_done(ms < 2000 ? 26 : -26, bhi);

	s6_enter(27);
	uint32_t ee = 0;
	for (ms = 0; ms < 20000; ++ms) {
		ee = rd(win, bhi + kBhiExecEnv); status = rd(win, kMhiStatus);
		if (s6_syserr(status) || (ee >= 1 && ee <= 3)) break;
		s6_ack(); IOSleep(1);
	}
	cas_wifi_s2[117] = (ee & 0xffffu) | (ms < 0xffff ? ms : 0xffff) << 16;
	if (ee == 2) {s6_done(29, bhi); return;}
	if (ee != 1 || s6_syserr(status)) {s6_done(-27, bhi); return;}
	s6_done(27, bhi);

	s6_enter(28);
	if (bhie < 0x100 || bhie + kBhieTxVecStatus + 4 > 0x80000 || (bhie & 3)) {s6_done(-28, bhi); return;}
	const uint32_t seq = 0x0e5ca5u;
	cas_wifi_s2[137] = rd(win, bhie + kBhieTxVecStatus);
	wr(win, bhie + kBhieTxVecHigh, 0);
	wr(win, bhie + kBhieTxVecLow, (uint32_t)(kImagePa + kVecAt));
	wr(win, bhie + kBhieTxVecSize, 16 * s6_entries);
	wr(win, bhie + kBhieTxVecDb, (rd(win, bhie + kBhieTxVecDb) & ~0x3fffffffu) | seq);
	uint32_t tx = 0;
	for (ms = 0; ms < 20000; ++ms) {
		tx = rd(win, bhie + kBhieTxVecStatus); status = rd(win, kMhiStatus);
		if (s6_syserr(status) || (tx != 0xffffffffu && (tx >> 30 == 2 || tx >> 30 == 3))) break;
		s6_ack(); IOSleep(1);
	}
	cas_wifi_s2[118] = tx; cas_wifi_s2[119] = ms;
	if (ms == 20000 || tx >> 30 != 2 || s6_syserr(status)) {s6_done(-28, bhi); return;}
	s6_done(28, bhi);

	s6_enter(29);
	for (ms = 0; ms < 20000; ++ms) {
		ee = rd(win, bhi + kBhiExecEnv); status = rd(win, kMhiStatus);
		if (s6_syserr(status) || ee == 2 || ee == 3) break;
		s6_ack(); IOSleep(1);
	}
	cas_wifi_s2[120] = (ee & 0xffffu) | (ms < 0xffff ? ms : 0xffff) << 16;
	s6_done(ee == 2 && !s6_syserr(status) ? 29 : -29, bhi);
}

// ---- stage 7 ----------------------------------------------------------------------------------------------------------
// cas-wifi=7 runs stages 2-4 and stage 5's stream (step 17, after PARF's BDF-to-SID table), then hands the endpoint to the
// Wi-Fi module's ath11k (WifiAth11k.c), which does what stages 5 and 6 did by hand (SoC reset, MSI, BHI, BHIe) and the rest.
// Here only what Linux's platform gives ath11k_pci:
//  - 18 the DMA window: 128 MiB of the DDR at 0xc0000000 that nothing else uses (see stage 5), mapped normal non-cacheable
//    (ml_io_map_unmappable with VM_WIMG_WCOMB: unaligned accesses are allowed there, unlike device memory, and packet
//    bytes are copied with memcpy), with the two table pages behind it (0xc8000000, 0xc8001000) in the same mapping; the
//    root port's and the endpoint's memory decoding and bus mastering on.
//  - 23 the whole 1 MiB BAR mapped (ath11k's register window starts at 0x80000); no reset here, ath11k_pci_power_up makes its own.
//  - 24 the bank translating through its own tables, as in stage 6, now 64 blocks of 2 MiB: the endpoint reaches the window
//    and nothing else, the tables included.
// Then WifiAth11k.c runs the module on this thread and does not come back. Words and rows from then on: see there.
enum {kDmaBytes = 128u << 20, kDmaBlocks = kDmaBytes >> 21};
void cas_wifi_ath11k(vm_offset_t bar, vm_offset_t conf, vm_offset_t dma, uint64_t dma_pa, uint32_t dma_bytes, vm_offset_t cb,
    vm_offset_t frsyn);

static void stage7(vm_offset_t dbi, vm_offset_t conf, vm_offset_t bar, vm_offset_t smmu_all, vm_offset_t cb, unsigned bank) {
	s2_enter(18);
	const vm_offset_t dma = ml_io_map_unmappable(kImagePa, kDmaBytes + 0x2000, 0x6 /* VM_WIMG_WCOMB */);
	if (!dma) {s5_done(-18, bar, 0); return;}
	cas_wifi_s2[47] = (uint32_t)kImagePa; cas_wifi_s2[48] = kDmaBytes;
	for (uint32_t i = 0; i < 0x2000; i += 4) *(volatile uint32_t *)(dma + kDmaBytes + i) = 0;
	wr(dbi, 0x8bc, rd(dbi, 0x8bc) | 1u);
	wr(dbi, 0x04, (rd(dbi, 0x04) & 0xffffu) | 0x6u);                             // root port: memory, bus master
	wr(dbi, 0x8bc, rd(dbi, 0x8bc) & ~1u);
	wr(conf, 0x04, (rd(conf, 0x04) & 0xffffu) | 0x6u);                          // endpoint: memory, bus master
	cas_wifi_s2[56] = rd(conf, 0x04); cas_wifi_s2[58] = rd(dbi, 0x04);
	if ((cas_wifi_s2[56] & 0x6u) != 0x6u || (cas_wifi_s2[58] & 0x6u) != 0x6u) {s5_done(-18, bar, 0); return;}
	s5_done(18, bar, 0);

	s2_enter(23);
	const vm_offset_t win = ml_io_map_unmappable(kMem, 0x100000, 0x7 /* VM_WIMG_IO */);
	if (!win) {s5_done(-23, bar, 0); return;}
	s5_done(23, bar, 0);

	if (!s6_tables(dma + kDmaBytes, kImagePa + kDmaBytes, kDmaBlocks, cb, smmu_all, bank)) return;
	cas_wifi_ath11k(win, conf, dma, kImagePa, kDmaBytes, cb, smmu_all + s6_frsyn);
}

static void stage5(vm_offset_t parf, vm_offset_t dbi, vm_offset_t conf, vm_offset_t bar, unsigned mode) {
	const uint32_t bhi = cas_wifi_s2[35];
	cas_wifi_s2[57] = rd(parf, kParfBdfToSidCfg);
	// PARF's BDF-to-SID lookup is on (BDF_TO_SID_CFG bit 0 BYPASS reads 0) with an empty table, which Linux never leaves it
	// in: qcom_pcie_config_sid_1_9_0 fills it from iommu-map, entry crc8(BDF big-endian, poly 7) = BDF << 16 | (SID - 0x1c00)
	// << 8 | next, after zeroing the first 255 entries as it does. The root port's entry (BDF 0, offset 0, hash 0) is all zeros;
	// the endpoint's (BDF 0x100, offset 1) goes at hash 0x15. wifi-005j's fault probe saw no endpoint access reach the bank,
	// and wifi-005k found all 256 entries nonzero, entry 0x15 0xa828d429: noise nothing had written, which a lookup walks.
	// Word 57: bits 3:0 BDF_TO_SID_CFG, 12:4 the nonzero entries left after, 31:16 those found before; 60 entry 0x15.
	{
		unsigned before = 0, after = 0;
		for (unsigned i = 0; i < 256; ++i) before += rd(parf, 0x2000 + 4 * i) != 0;
		for (unsigned i = 0; i < 255; ++i) wr(parf, 0x2000 + 4 * i, 0);
		wr(parf, 0x2000 + 4 * 0x15, 0x100u << 16 | 1u << 8);
		for (unsigned i = 0; i < 255; ++i) after += rd(parf, 0x2000 + 4 * i) != 0;
		cas_wifi_s2[57] = (cas_wifi_s2[57] & 0xfu) | after << 4 | before << 16;
		cas_wifi_s2[60] = rd(parf, 0x2000 + 4 * 0x15);
	}
	cas_wifi_s2[45] = rd(smmu, 0x48);
	cas_wifi_s2[42] = 0xff;

	s2_enter(17);
	cas_wifi_s2[62] = 0xff;
	const uint32_t scr0 = rd(smmu, 0), count = rd(smmu, 0x20) & 0xff, id1 = rd(smmu, 0x24);
	const unsigned banks = id1 & 0xff, pages = 1u << (((id1 >> 28) & 7) + 1);
	if (scr0 & (1u << 3) || !count || count > 128 || (id1 >> 31) || banks < 9 || banks > 128 || pages > 128 ||
	    (pages + banks) * 4096 > 0xd0000 || bhi < 0x40 || bhi > 0x3000 || (bhi & 3)) {s5_done(-17, bar, 0); return;}
	const vm_offset_t smmu_all = ml_io_map(kSmmu, (pages + banks) * 4096);
	if (!smmu_all) {s5_done(-17, bar, 0); return;}
	unsigned slot[2] = {0xff, 0xff};
	bool conflict = false;
	uint32_t used[4] = {0};                                                  // banks a valid SMR translates through
	for (unsigned i = 0; i < count; ++i) {
		const uint32_t smr = rd(smmu, 0x800 + 4 * i), s2cr = rd(smmu, 0xc00 + 4 * i);
		if (smr & kSmrValid) {
			// Bit 0 masked off: a valid SMR matching either id overlaps it.
			if (((smr ^ kStreamWlan0) & 0x7fffu & ~((smr >> 16) & 0x7fffu) & ~1u) == 0) {cas_wifi_s2[42] = 0x10000 | i; conflict = true; break;}
			if ((s2cr & kS2crTypeMask) == 0) used[(s2cr & 0x7f) >> 5] |= 1u << (s2cr & 31);
			continue;
		}
		if ((s2cr & kS2crTypeMask) == 0) continue;
		if (slot[0] == 0xff) slot[0] = i; else if (slot[1] == 0xff) slot[1] = i;
	}
	if (conflict || slot[1] == 0xff) {s5_done(-17, bar, 0); return;}
	unsigned bank = 0xff;
	for (unsigned b = banks - 1; b >= banks - 8; --b) {
		if (!(used[b >> 5] & (1u << (b & 31))) && !(rd(smmu_all, (pages + b) * 4096) & 1u)) {bank = b; break;}
	}
	cas_wifi_s2[42] = slot[0] | slot[1] << 8;
	if (bank == 0xff) {s5_done(-17, bar, 0); return;}
	const vm_offset_t cb = smmu_all + (pages + bank) * 4096;
	const uint32_t cbar_at = 0x1000 + 4 * bank, cba2r_at = 0x1800 + 4 * bank;
	const uint32_t sctlr_before = rd(cb, 0);
	wr(cb, 0, 0);
	if (rd(smmu_all, cba2r_at) != 1) wr(smmu_all, cba2r_at, 1);
	const uint32_t cba2r = rd(smmu_all, cba2r_at);
	if (cba2r == 1) wr(smmu_all, cbar_at, kCbarS1TransS2Bypass);
	cas_wifi_s2[63] = rd(smmu_all, cbar_at);
	const uint32_t sctlr = rd(cb, 0);
	cas_wifi_s2[62] = bank | (cba2r & 0xff) << 8 | (sctlr_before & 0xff) << 16 | (sctlr & 0xff) << 24;
	if (cba2r != 1 || ((cas_wifi_s2[63] >> 16) & 3) != 1 || sctlr != 0) {s5_done(-17, bar, 0); return;}
	// Both S2CRs first (TRANSLATE, CBNDX = the bank), then the SMRs; each read back.
	static const unsigned at_s2cr[2] = {44, 65}, at_smr[2] = {43, 64};
	for (unsigned n = 0; n < 2; ++n) {
		wr(smmu, 0xc00 + 4 * slot[n], bank);
		cas_wifi_s2[at_s2cr[n]] = rd(smmu, 0xc00 + 4 * slot[n]);
		if (cas_wifi_s2[at_s2cr[n]] != bank) {s5_done(-17, bar, 0); return;}
	}
	bool matched = true;
	for (unsigned n = 0; n < 2; ++n) {
		const uint32_t smr = kSmrValid | (kStreamWlan0 + n);
		wr(smmu, 0x800 + 4 * slot[n], smr);
		cas_wifi_s2[at_smr[n]] = rd(smmu, 0x800 + 4 * slot[n]);
		matched = matched && cas_wifi_s2[at_smr[n]] == smr;
	}
	if (!matched) {s5_done(-17, bar, 0); return;}
	s5_done(17, bar, 0);
	if (mode >= 7) {stage7(dbi, conf, bar, smmu_all, cb, bank); return;}

	s2_enter(18);
	const uint64_t pa = kImagePa;
	// Stage 5 places the first 512 KiB, stage 6 the whole file and behind it what MHI reads from the host (s6_place).
	// Not through ml_io_map: that takes kernel VA from io_submap, 8 MiB for the whole system (osfmk/arm/io_map.c
	// IO_MAP_SIZE), permanently and KMA_NOFAIL, so a request that does not fit waits forever: wifi-006/006b's 6 MiB window
	// left this thread waiting while the system ran on, wifi-006c's 512 KiB pieces filled it and the next ml_io_map anywhere
	// (step 23's BAR, the log's) waited too. ml_io_map_unmappable(VM_WIMG_IO) maps the same device memory from kernel_map.
	// Word 142: 0x10 reading the embedded image, 0x11 read (143 its word sum), 0x12 mapped, 2 placed and read back, 3 zeroed
	// behind it, 4 contexts placed.
	const uint32_t size = cas_qca6390_fw_size, bytes_placed = mode >= 6 ? size : kSblBytes;
	const uint32_t *words = (const uint32_t *)cas_qca6390_fw;
	cas_wifi_s2[47] = (uint32_t)pa; cas_wifi_s2[59] = (uint32_t)(pa >> 32); cas_wifi_s2[48] = size;
	if (size < kSblBytes || size > kVecAt || (size & 3)) {s5_done(-18, bar, 0); return;}
	cas_wifi_s2[142] = 0x10;
	uint32_t sum = 0;
	for (unsigned i = 0; i < size / 4; ++i) sum += words[i];
	cas_wifi_s2[143] = sum; cas_wifi_s2[142] = 0x11;
	const vm_offset_t image = ml_io_map_unmappable(kImagePa, mode >= 6 ? kWindowBytes : kSblBytes, 0x7 /* VM_WIMG_IO */);
	if (!image) {s5_done(-18, bar, 0); return;}
	cas_wifi_s2[66] = 1; cas_wifi_s2[142] = 0x12;
	for (unsigned i = 0; i < bytes_placed / 4; ++i) *(volatile uint32_t *)(image + 4 * i) = words[i];
	__asm__ volatile("dsb sy" ::: "memory");
	unsigned bad = 0;
	while (bad < bytes_placed / 4 && rd(image, 4 * bad) == words[bad]) ++bad;
	if (bad < bytes_placed / 4) {cas_wifi_s2[67] = bad; s5_done(-18, bar, 0); return;}
	cas_wifi_s2[142] = 2;
	if (mode >= 6) {
		for (uint32_t i = kVecAt; i < kWindowBytes; i += 4) *(volatile uint32_t *)(image + i) = 0;
		__asm__ volatile("dsb sy" ::: "memory");
		cas_wifi_s2[142] = 3;
		if (!s6_place(image)) {cas_wifi_s2[67] = 0xffffffffu; s5_done(-18, bar, 0); return;}
		cas_wifi_s2[142] = 4;
	}
	cas_wifi_s2[66] = 3;
	wr(dbi, 0x8bc, rd(dbi, 0x8bc) | 1u);
	wr(dbi, 0x04, (rd(dbi, 0x04) & 0xffffu) | 0x6u);                             // root port: memory, bus master
	wr(dbi, 0x8bc, rd(dbi, 0x8bc) & ~1u);
	wr(conf, 0x04, (rd(conf, 0x04) & 0xffffu) | 0x6u);                          // endpoint: memory, bus master
	cas_wifi_s2[56] = rd(conf, 0x04); cas_wifi_s2[58] = rd(dbi, 0x04);
	if ((cas_wifi_s2[56] & 0x6u) != 0x6u || (cas_wifi_s2[58] & 0x6u) != 0x6u) {s5_done(-18, bar, 0); return;}
	s5_done(18, bar, bhi);

	// ath11k_pci_power_up's ath11k_pci_sw_reset(power_on) before MHI starts: the chip's own LTSSM and hot-reset bits, its
	// interrupts left by the hot reset, the QFPROM blow supply off, the BHIe vectors cleared, the warm-boot marker cleared
	// (read-clear reset cause read), the SoC global reset, then MHICTRL reset for the SYSERR the global reset leaves. All of it
	// is the QCA6390's own registers through BAR0. wifi-005d/f/g rang BHI on a PBL that had sat untouched for minutes after
	// PERST#, without this, and got BHI error 0xef128100 at 316 ms each time. fix_l1ss is left out (ASPM is off: link
	// control 0x...08). After it the endpoint must still decode its BAR with its command bits and be in PBL; otherwise -23.
	s2_enter(23);
	const vm_offset_t win = ml_io_map_unmappable(kMem, 0x100000, 0x7 /* VM_WIMG_IO; see step 18 */);
	if (!win || !chip_sw_reset(win, bar, conf, bhi)) {s5_done(-23, bar, bhi); return;}
	s5_done(23, bar, bhi);

	// cas-wifi-fault=1: a first load with the bank translating instead of passing through, both table walks disabled (TCR
	// EPD0/EPD1), so every endpoint read terminates with a translation fault the bank records (SCTLR M | CFRE, no interrupt):
	// whether PBL's DMA reaches apps_smmu, at which address, with which stream id. Then the chip is reset again, the bank goes
	// back to pass-through and the real load follows. Words: 104 SCTLR read back | that load's first-status ms << 16, 105 its
	// first nonzero BHI_STATUS, 106 FSR, 107/108 FAR, 109 FSYNR0, 110 CBFRSYNRA (the stream id), 111 TCR read back.
	unsigned fault_probe = 0;
	if (PE_parse_boot_argn("cas-wifi-fault", &fault_probe, sizeof(fault_probe)) && fault_probe == 1) {
		s2_enter(19);
		wr(cb, 0x30, 0x00a000a0u);                                            // T0SZ/T1SZ 32, EPD0, EPD1, 4 KiB granule
		wr(cb, 0x58, rd(cb, 0x58));                                           // FSR, write-one-to-clear
		wr(cb, 0, 0x21u);                                                     // M, CFRE
		__asm__ volatile("dsb sy" ::: "memory");
		cas_wifi_s2[104] = rd(cb, 0); cas_wifi_s2[111] = rd(cb, 0x30);
		if (rd(bar, bhi + kBhiExecEnv) != 0) {s5_done(-19, bar, bhi); return;}
		bhi_load(bar, bhi, kImagePa);
		cas_wifi_s2[104] |= cas_wifi_s2[69] << 16; cas_wifi_s2[105] = cas_wifi_s2[68];
		cas_wifi_s2[106] = rd(cb, 0x58); cas_wifi_s2[107] = rd(cb, 0x60); cas_wifi_s2[108] = rd(cb, 0x64);
		cas_wifi_s2[109] = rd(cb, 0x68); cas_wifi_s2[110] = rd(smmu_all, 4096 + 0x400 + 4 * bank);
		wr(cb, 0x58, rd(cb, 0x58));
		wr(cb, 0, 0);
		__asm__ volatile("dsb sy" ::: "memory");
		if (rd(cb, 0) != 0 || !chip_sw_reset(win, bar, conf, bhi)) {s5_done(-23, bar, bhi); return;}
	}

	if (mode >= 6 && !s6_tables(image + kL1At, kImagePa + kL1At, 3, cb, smmu_all, bank)) return;
	if (mode >= 6) {s6_img = image; if (!s6_msi_enable(conf)) cas_wifi_s2[168] = 0xffffffffu;}

	s2_enter(19);
	const uint32_t ee = rd(bar, bhi + kBhiExecEnv), state = (rd(bar, kMhiStatus) >> 8) & 0xff;
	if (ee != 0 || state == 0xff) {s5_done(-19, bar, bhi); return;}
	s5_done(19, bar, bhi);
	const uint32_t raw = bhi_load(bar, bhi, kImagePa);
	// cnss2's PBL dump (pbl_dump); stage 6 takes it after it is done instead: it goes through the register window, which
	// nothing else touches while SBL starts.
	const int bhi_step = cas_wifi_s2[53] == 20000 ? -21 : raw >> 30 == 3 ? -20 : 20;
	if (!(bhi_step == 20 && mode >= 6)) pbl_dump(win, bar, bhi);
	s5_done(bhi_step, bar, bhi);
	if (bhi_step == 20 && mode >= 6) {stage6(win, bhi, cas_wifi_s2[36]); pbl_dump(win, bar, bhi);}
	else if (bhi_step == 20) {
		unsigned wait = 0;
		for (; wait < 3000 && rd(bar, bhi + kBhiExecEnv) == 0; ++wait) IOSleep(1);
		s5_done(rd(bar, bhi + kBhiExecEnv) == 1 ? 21 : -22, bar, bhi);
	}
	// Whatever the outcome, 10 s later: the BHI and MHI state, and whether the endpoint still decodes its BAR (its command
	// register and BAR0 through the configuration window), the root port's link status and PARF's LTSSM word.
	if (mode >= 6) s6_idle(10000); else IOSleep(10000);
	s6_snap();
	cas_wifi_s2[71] = rd(conf, 0x04); cas_wifi_s2[72] = rd(conf, 0x10);
	cas_wifi_s2[73] = rd(dbi, 0x80); cas_wifi_s2[74] = rd(parf, 0x1b0);
	s5_done(cas_wifi_step, bar, bhi);
}

static void stage3(vm_offset_t parf, unsigned mode) {
	const vm_offset_t dbi = ml_io_map(kDbi, 0x1000), atu = ml_io_map(kAtu, 0x1000), conf = ml_io_map(kConf, 0x1000);
	if (!dbi || !atu || !conf) {s2_done(-9); return;}

	// Each pad takes its level before its output enable, so neither line glitches.
	s2_enter(9);
	wr(tlmm, kPerst * 0x1000u + 4, 0);
	wr(tlmm, kPerst * 0x1000u, 1u | kTlmmOe);                                   // gpio, pull-down, 2 mA, output low
	wr(tlmm, kWlanEn * 0x1000u + 4, rd(tlmm, kWlanEn * 0x1000u + 4) & ~kTlmmOut);
	wr(tlmm, kWlanEn * 0x1000u, 3u | ((16u / 2 - 1) << 6) | kTlmmOe);           // gpio, pull-up, 16 mA, output
	wr(tlmm, kWlanEn * 0x1000u + 4, kTlmmOut);
	IOSleep(100);                                                                // PCIe Tpvperl: power stable 100 ms before PERST#
	s3_pads();
	s2_done(9);

	s2_enter(10);
	wr(tlmm, kPerst * 0x1000u + 4, kTlmmOut);
	IOSleep(10);                                                                 // qcom,ep-latency
	s3_pads();
	s2_done(10);

	// pci-msm.c's training words, written after PERST# (DBI accesses before it can hang), then PARF_LTSSM LTSSM_EN.
	s2_enter(11);
	wr(dbi, 0x80c, (rd(dbi, 0x80c) & ~0x1f00u) | (1u << 8));                   // GEN3_GEN2_CTRL
	wr(dbi, 0x8a8, rd(dbi, 0x8a8) | 0x20u);                                     // GEN3_EQ_CONTROL
	wr(dbi, 0x890, rd(dbi, 0x890) & ~1u);                                       // GEN3_RELATED
	const uint32_t misc = rd(dbi, 0x8bc);
	wr(dbi, 0x8bc, misc | 1u);                                                   // MISC_CONTROL_1: DBI_RO_WR_EN
	wr(dbi, 0x154, 0x55555555u);                                                 // GEN3 lane presets
	wr(dbi, 0x8bc, misc & ~1u);
	wr(dbi, 0x78, (rd(dbi, 0x78) & ~0x7000u) | (5u << 12));                     // device control: max read request 4 KiB
	wr(parf, 0x1b0, rd(parf, 0x1b0) | (1u << 8));
	unsigned ms = 0;
	uint32_t elbi = 0, link = 0;
	for (; ms < 1000; ++ms) {
		elbi = rd(dbi, kElbiStatus); link = rd(dbi, kLinkStatus);
		if ((elbi & 0x400u) && (link & (1u << 29))) break;
		IOSleep(1);
	}
	cas_wifi_s2[17] = ms; cas_wifi_s2[18] = elbi; cas_wifi_s2[19] = link; cas_wifi_s2[20] = rd(dbi, 0);
	cas_wifi_s2[23] = rd(parf, 0x1b0);
	if (ms == 1000) {s2_done(-11); return;}
	s2_done(11);

	// dw_pcie_setup_rc's bus numbers (0, 1, 1) and memory decoding on the root port; this does not turn its bus mastering on.
// Then outbound iATU region 0 (unrolled, the live FDT's "iatu" window) turns the first 4 KiB of "conf" into type 0
	// configuration accesses to bus 1 device 0, the order msm_pcie_iatu_config writes: disabled, type, window, target, enabled.
	s2_enter(12);
	wr(dbi, 0x8bc, rd(dbi, 0x8bc) | 1u);
	wr(dbi, 0x18, (rd(dbi, 0x18) & 0xff000000u) | 0x00010100u);
	wr(dbi, 0x04, rd(dbi, 0x04) | 0x2u);
	wr(dbi, 0x8bc, rd(dbi, 0x8bc) & ~1u);
	wr(atu, 0x04, 0);
	wr(atu, 0x00, 0x4u);                                                         // CFG0
	wr(atu, 0x08, kConf);
	wr(atu, 0x0c, 0);
	wr(atu, 0x10, kConf + 0xfff);
	wr(atu, 0x14, 1u << 24);                                                     // bus 1, device 0, function 0
	wr(atu, 0x18, 0);
	wr(atu, 0x04, 1u << 31);
	for (unsigned i = 0; i < 5 && !(rd(atu, 0x04) & (1u << 31)); ++i) IODelay(10);
	cas_wifi_s2[27] = rd(atu, 0x04);
	s2_done(12);

	s2_enter(13);
	cas_wifi_s2[24] = rd(conf, 0x00);
	cas_wifi_s2[25] = rd(conf, 0x08);
	cas_wifi_s2[26] = rd(conf, 0x10);
	cas_wifi_s2[17] = ms; cas_wifi_s2[18] = rd(dbi, kElbiStatus); cas_wifi_s2[19] = rd(dbi, kLinkStatus);
	const bool qualcomm = (cas_wifi_s2[24] & 0xffff) == 0x17cb;
	s2_done(qualcomm ? 14 : 13);
	if (qualcomm && mode >= 4) stage4(parf, dbi, atu, conf, mode);
}

static void stage2(void *argument, int result) {
	(void)result;
	IOSleep(20000);
	const vm_offset_t parf = ml_io_map(kParf, 0x3000), phy = ml_io_map(kPhy, 0x1000);
	if (!parf || !phy) {cas_wifi_step = -1; s2_rows(); return;}

	s2_enter(2);
	wr(gcc, kGdscr, rd(gcc, kGdscr) & ~1u);           // SW_COLLAPSE out
	for (unsigned i = 0; i < 100 && !(rd(gcc, kGdscr) & 0x80000000u); ++i) IOSleep(1);
	if (!(rd(gcc, kGdscr) & 0x80000000u)) {s2_done(-2); return;}
	s2_done(2);

	s2_enter(3);
	rcg_set(kAuxRcg, 0);                               // XO, divider bypassed: 19.2 MHz
	rcg_set(kRefgenRcg, (1u << 8) | 11u);              // GPLL0 main / 6: 100 MHz
	s2_done(3);

	s2_enter(4);
	wr(gcc, kMisc, rd(gcc, kMisc) | kVotes);
	wr(gcc, kClkref, rd(gcc, kClkref) | 1u);
	wr(gcc, kPhyAux, rd(gcc, kPhyAux) | 1u);
	wr(gcc, kRefgen, rd(gcc, kRefgen) | 1u);
	wr(gcc, kSfTbu, rd(gcc, kSfTbu) | 1u);
	IOSleep(2);
	s2_done(4);
	if (cas_wifi_s2[1] & kParfClocks) {s2_done(-4); return;}

	s2_enter(5);
	wr(gcc, kCoreBcr, 1);                              // pcie_0_core_reset
	IOSleep(2);
	wr(gcc, kCoreBcr, 0);
	IOSleep(2);
	wr(parf, 0x1000, 4);                               // PARF_DEVICE_TYPE: root complex
	wr(parf, 0x40, rd(parf, 0x40) & ~1u);             // PARF_PHY_CTRL: PHY_TEST_PWR_DOWN out
	wr(parf, 0x4c, rd(parf, 0x4c) & ~(1u << 12));     // PARF_PHY_REFCLK: USE_PAD out
	wr(parf, 0x20, rd(parf, 0x20) & ~(1u << 5));      // PARF_PM_CTRL: REQ_NOT_ENTR_L1 out
	wr(parf, 0x350, 0);                                // PARF_DBI_BASE_ADDR_V2, as the vendor writes it
	wr(parf, 0x00, (rd(parf, 0x00) & ~(1u << 29)) | (1u << 6) | (1u << 1)); // mux off; CORE_CLK_CGC_DIS, L1_CLK_RMV_DIS
	wr(parf, 0x358, 0x4000000);                        // PARF_SLV_ADDR_SPACE_SIZE_V2: qcom,slv-addr-space-size
	wr(parf, 0x174, rd(parf, 0x174) | (1u << 4));     // PARF_MHI_CLOCK_RESET_CTRL: BYPASS
	wr(parf, 0x1a8, rd(parf, 0x1a8) | (1u << 31));    // PARF_AXI_MSTR_WR_ADDR_HALT_V2: EN
	wr(parf, 0x22c, 0);                                // PARF_INT_ALL_MASK: no owner for these yet
	wr(parf, 0x228, 0xffffffffu);                      // PARF_INT_ALL_CLEAR
	cas_wifi_s2[11] = rd(parf, 0x1000); cas_wifi_s2[12] = rd(parf, 0x00); cas_wifi_s2[13] = rd(parf, 0x1b0);
	cas_wifi_s2[14] = rd(parf, 0x350); cas_wifi_s2[15] = rd(parf, 0x358); cas_wifi_s2[16] = rd(parf, 0x22c);
	s2_done(5);
	if ((cas_wifi_s2[1] & kPhyClocks) || (cas_wifi_s2[3] & 0x80000000u)) {s2_done(-4); return;}

	s2_enter(6);
	wr(gcc, kPhyBcr, 1);                               // pcie_0_phy_reset
	IOSleep(1);
	wr(gcc, kPhyBcr, 0);
	IOSleep(1);
	for (unsigned i = 0; i < 99; ++i) wr(phy, phy_sequence[i][0], phy_sequence[i][1]);
	s2_done(6);

	uint32_t status = rd(phy, kPhyStatus), polls = 0;
	for (; polls < 200 && (status & (1u << 6)); ++polls) {IOSleep(1); status = rd(phy, kPhyStatus);}
	cas_wifi_s2[4] = status; cas_wifi_s2[5] = polls;
	cas_wifi_s2[13] = rd(parf, 0x1b0);
	s2_done(status & (1u << 6) ? 8 : 7);
	if (!(status & (1u << 6)) && (uintptr_t)argument >= 3) stage3(parf, (unsigned)(uintptr_t)argument);
}

void cas_wifi_probe(void) {
	unsigned mode = 0;
	if (!PE_parse_boot_argn("cas-wifi", &mode, sizeof(mode)) || mode < 1 || mode > 7) return;

	gcc = ml_io_map(kGcc, 0x100000);
	tlmm = ml_io_map(kTlmmNorth, 0x80000);
	smmu = ml_io_map(kSmmu, 0x1000);
	if (!gcc || !tlmm || !smmu) {snprintf(cas_wifi_short[0], 48, "WGC map failed %d%d%d", !gcc, !tlmm, !smmu); return;}
	snapshot();
	cas_wifi_step = 1;
	if (mode >= 2) {
		void *thread = NULL;
		if (kernel_thread_start(stage2, (void *)(uintptr_t)mode, &thread) == 0) thread_deallocate(thread);
	}
}

// ---- Bluetooth, stages 0/1a: what the boot loader left for the QCA6390's Bluetooth side, and its UART's engine ---------
// The live FDT's bt_qca6390 node: BT_EN (qca,bt-reset-gpio) GPIO 21, SW_CTRL GPIO 124; its UART is the high-speed GENI serial
// engine qcom,qup_uart@998000 (QUP0 SE6, SPI 607, wake on GPIO 19), pins 16-19 (CTS, RTS, TX, RX). gcc-sm8250.c: the SE6 branch
// halts at 0x1772c, wrapper 0's m/s AHB at 0x17004/0x17008, its core/core2x at 0x23000/0x23008, all voted in 0x52008 (bits
// 16, 6, 7, 8, 9). The serial engine is read only when all five report their clock on: an access to an unclocked engine never
// returns. pinctrl-sm8250.c puts pins 16-21 and 124 in the north tile (16-19 qup6). Called once at the Wi-Fi's first frame
// (cas-wifi=7).
extern void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));
static const uint32_t bt_halts[5] = {0x1772c, 0x17004, 0x17008, 0x23000, 0x23008}, bt_votes[5] = {1u << 16, 1u << 6, 1u << 7,
    1u << 8, 1u << 9};
// The five branches that are off, a bit each. A branch under hardware gating (HW_CTL, CBCR bit 1: the slave AHB) reads CLK_OFF
// while idle and wakes on an access, so voted it counts as on, as clk-branch.c's halt check does (bt-002: it read 80000002
// voted).
static uint32_t bt_clocks_off(vm_offset_t g17, vm_offset_t g23, vm_offset_t g52) {
	const uint32_t vote = rd(g52, 0x008);
	uint32_t off = 0;
	for (unsigned i = 0; i < 5; ++i) {
		const uint32_t cbcr = rd(bt_halts[i] < 0x23000 ? g17 : g23, bt_halts[i] & 0xfff);
		if (cbcr >> 31 && !(cbcr & 2 && vote & bt_votes[i])) off |= 1u << i;
	}
	return off;
}
// ---- Bluetooth, stage 1: the QCA6390's Bluetooth side answers HCI over SE6 at 115200 (FIFO mode, polled) -------------------
// bt-003 found the engine's firmware already UART (FW_REVISION 0x203), in FIFO mode, idle, TX/RX FIFOs 16/32 words. Register
// offsets and values from Linux's geni-se.h, qcom-geni-se.c, qcom_geni_serial.c, clk-rcg2.c and gcc-sm8250.c, as facts.
// The SE6 root takes 7.3728 MHz (the frequency table's GPLL0 even x 384/15625), which divides to 115200 at 16 or 32 times
// oversampling (16 from QUP 2.5 on). Pins 16-19 go to their qup6 function, BT_EN (GPIO 21) high for 100 ms, then an HCI Reset
// and Qualcomm's version request (vendor command 0xfc00, sub-command 0x19), each answer logged as bytes. The engine's line
// interrupt stays off (SE_IRQ_EN 0): the sequencers' status registers are polled. BT_EN goes low again at the end.
enum {
	kGeniForceDefault = 0x20, kGeniOutput = 0x24, kGeniCgc = 0x28, kGeniStatus = 0x40, kGeniMClk = 0x48, kGeniSClk = 0x4c,
	kGeniClkSel = 0x7c, kGeniLoopback = 0x22c, kGeniByteGran = 0x254, kGeniDmaMode = 0x258, kUartTxCfg = 0x25c,
	kUartTxPack0 = 0x260, kUartTxPack1 = 0x264, kUartTxWord = 0x268, kUartTxStop = 0x26c, kUartTxLen = 0x270,
	kUartRxCfg = 0x280, kUartRxPack0 = 0x284, kUartRxPack1 = 0x288, kUartRxWord = 0x28c, kUartRxStale = 0x294,
	kUartTxParity = 0x2a4, kUartRxParity = 0x2a8, kUartManualRfr = 0x2ac, kGeniMCmd = 0x600, kGeniMCtrl = 0x604, kGeniMIrq = 0x610,
	kGeniMIrqEn = 0x614, kGeniMClear = 0x618, kGeniSCmd = 0x630, kGeniSCtrl = 0x634, kGeniSIrq = 0x640, kGeniSIrqEn = 0x644,
	kGeniSClear = 0x648, kGeniTxFifo = 0x700, kGeniRxFifo = 0x780, kGeniTxFifoStatus = 0x800, kGeniRxFifoStatus = 0x804,
	kGeniRxWm = 0x810, kGeniRxRfrWm = 0x814, kSeGsiEvent = 0xe18, kSeIrqEn = 0xe1c, kSeDmaGeneral = 0xe30,
	// UART_MANUAL_RFR_EN | UART_RFR_NOT_READY: RTS held off until the receiver runs.
	kRfrNotReady = 0x80000002,
};
static const unsigned kBtPins[6] = {16, 17, 18, 19, 21, 124};   // CTS, RTS, TX, RX, BT_EN, SW_CTRL
static vm_offset_t bt_se, bt_g17, bt_tlmm[6];

static uint32_t bt_rx_total;   // every byte the RX FIFO gave, kept or not
// The bytes in the RX FIFO within `ms` milliseconds, ending 20 ms after the last byte; with 0 only what is there now. Bytes
// past `capacity` are read and dropped.
static unsigned bt_read(uint8_t *buffer, unsigned capacity, unsigned ms) {
	unsigned n = 0, quiet = 0;
	for (unsigned t = 0; quiet < 20; ++t) {
		const uint32_t status = rd(bt_se, kGeniRxFifoStatus), words = status & 0x1ffffff;
		if (!words) {if (t >= ms) break; if (n) ++quiet; IOSleep(1); continue;}
		quiet = 0;
		for (uint32_t w = 0; w < words; ++w) {
			const uint32_t word = rd(bt_se, kGeniRxFifo), last = status >> 28 & 7;
			const unsigned bytes = w + 1 == words && status >> 31 && last ? last : 4;
			bt_rx_total += bytes;
			for (unsigned b = 0; b < bytes; ++b) if (n < capacity) buffer[n++] = (uint8_t)(word >> 8 * b);
		}
		wr(bt_se, kGeniSClear, rd(bt_se, kGeniSIrq) & (3u << 26));
	}
	return n;
}
static void bt_dump(const char *what, const uint8_t *bytes, unsigned n) {
	char hex[3 * 24 + 1];
	unsigned at = 0;
	for (unsigned i = 0; i < n && i < 24; ++i) at += (unsigned)snprintf(hex + at, sizeof hex - at, " %02x", bytes[i]);
	hex[at] = 0;
	cas_wifi_logf(8, "bt1: %s %u bytes%s", what, n, n ? hex : "");
}
// One UART_START_TX command of n bytes; true when the primary sequencer reports done within 200 ms of the last word. The
// FIFO (16 words) is filled as it drains (TX_FIFO_STATUS 27:0 counts the words in it), for at most 2 s.
static bool bt_write(const uint8_t *bytes, unsigned n) {
	wr(bt_se, kGeniMClear, ~0u);
	wr(bt_se, kUartTxLen, n);
	wr(bt_se, kGeniMCmd, 1u << 27);
	unsigned spins = 0;
	for (unsigned i = 0; i < n; i += 4) {
		while ((rd(bt_se, kGeniTxFifoStatus) & 0xfffffff) >= 15 && spins < 200000) {IODelay(10); ++spins;}
		uint32_t word = 0;
		for (unsigned b = 0; b < 4 && i + b < n; ++b) word |= (uint32_t)bytes[i + b] << 8 * b;
		wr(bt_se, kGeniTxFifo, word);
	}
	uint32_t irq = 0;
	for (unsigned t = 0; t < 200 && !((irq = rd(bt_se, kGeniMIrq)) & 1); ++t) IOSleep(1);
	wr(bt_se, kGeniMClear, irq);
	if (!(irq & 1))
		cas_wifi_logf(8, "bt1: tx %u bytes not done: m_irq %x status %x tx fifo %x", n, irq, rd(bt_se, kGeniStatus),
		    rd(bt_se, kGeniTxFifoStatus));
	return irq & 1;
}
static uint8_t bt_answer[64];   // the last exchange's answer
static unsigned bt_exchange(const char *what, const uint8_t *command, unsigned n, unsigned ms) {
	if (!bt_write(command, n)) return 0;
	const unsigned got = bt_read(bt_answer, sizeof bt_answer, ms);
	bt_dump(what, bt_answer, got);
	return got;
}

// gcc_qupv3_wrap0_s6_clk_src from GPLL0 even (300 MHz) x m/n: M m, N register ~(n - m), D register ~(2d) with d = n
// (clamped to [m, 2(n - m)]); CFG source 6, divider field 1 (divide by 1), dual-edge MND mode; then CMD_UPDATE. The
// microseconds the update took (500: not taken).
static unsigned bt_rcg(uint32_t m, uint32_t n) {
	wr(bt_g17, 0x738, (rd(bt_g17, 0x738) & ~0xffffu) | m);
	wr(bt_g17, 0x73c, (rd(bt_g17, 0x73c) & ~0xffffu) | (~(n - m) & 0xffff));
	wr(bt_g17, 0x740, (rd(bt_g17, 0x740) & ~0xffffu) | (~n & 0xffff));
	wr(bt_g17, 0x734, (rd(bt_g17, 0x734) & ~0x371fu) | 1 | 6u << 8 | 2u << 12);
	wr(bt_g17, 0x730, rd(bt_g17, 0x730) | 1);
	unsigned updated = 0;
	while (rd(bt_g17, 0x730) & 1 && updated < 500) {IODelay(1); ++updated;}
	return updated;
}
static uint32_t bt_sample;
// ---- Bluetooth, stage 2: ROM 2.0's rampatch and NVM ------------------------------------------------------------------------
// Each file goes whole (its TLV headers included) as vendor commands 0xfc00 with sub-command 0x1e (EDL_PATCH_TLV_REQ), a
// segment of up to 243 bytes each, as btqca.c sends them. The rampatch's header names its download mode (byte 14: 1 or 3 skip
// the vendor event); the last segment, and from then on every segment (the NVM's too), is answered: the answer is read before
// the next segment goes. Unanswered segments only drain what the chip sent. Header: type/length, total and data size, format,
// signature, download mode (14), product (16), ROM (18), patch version (20). Then HCI Reset and the version request again.
extern const uint32_t cas_qca6390_bt_patch_size, cas_qca6390_bt_nvm_size;
extern const uint8_t cas_qca6390_bt_patch[], cas_qca6390_bt_nvm[];
static unsigned bt_mode;
static bool bt_download(const char *what, const uint8_t *data, uint32_t size) {
	uint8_t command[4 + 2 + 243], answer[64], first[16] = {0}, last[24] = {0};
	unsigned segments = 0, answered = 0, first_n = 0, last_n = 0;
	const uint32_t rx_before = bt_rx_total;
	for (uint32_t at = 0; at < size; ++segments) {
		const unsigned length = size - at < 243 ? size - at : 243;
		if (at + length == size || length < 243) bt_mode = 0;
		command[0] = 0x01; command[1] = 0x00; command[2] = 0xfc; command[3] = (uint8_t)(length + 2);
		command[4] = 0x1e; command[5] = (uint8_t)length;
		memcpy(command + 6, data + at, length);
		if (!bt_write(command, 6 + length)) {
			cas_wifi_logf(8, "bt2: %s segment %u (byte %u) not sent", what, segments, at);
			return false;
		}
		at += length;
		const bool acked = bt_mode != 1 && bt_mode != 3;
		const unsigned n = bt_read(answer, sizeof answer, acked ? 2000 : 0);
		if (acked) {
			++answered;
			if (!n) {cas_wifi_logf(8, "bt2: %s segment %u: no answer", what, segments); return false;}
		}
		if (n && !first_n) {first_n = n < sizeof first ? n : sizeof first; memcpy(first, answer, first_n);}
		if (n) {last_n = n < sizeof last ? n : sizeof last; memcpy(last, answer, last_n);}
	}
	cas_wifi_logf(8, "bt2: %s %u bytes, %u segments (%u answered), rx %u bytes", what, size, segments, answered,
	    bt_rx_total - rx_before);
	bt_dump("first answer", first, first_n);
	bt_dump("last answer", last, last_n);
	return true;
}
// cas-hci=1: the controller's public address (network order), the NVM's default (tag 2, ad:5a:00:00:00:00 read the other way
// round, a placeholder) replaced before the download; WifiNet.cpp publishes it as the device tree's local-mac-address.
// Locally made, as the Wi-Fi's 02:ca:5a:00:00:01.
const uint8_t cas_bt_address[6] = {0x02, 0xca, 0x5a, 0x00, 0x00, 0x02};
static unsigned bt_hci;
static uint8_t bt_nvm[8192];
// The NVM with tag 2 (6 bytes, the address lowest byte first) set to cas_bt_address; false if it has no such tag. TLV: type,
// 24-bit length, then tags of 2-byte id, 2-byte length, 8 reserved bytes and the data.
static bool bt_nvm_address(const uint8_t *nvm, uint32_t size) {
	if (size > sizeof bt_nvm) return false;
	memcpy(bt_nvm, nvm, size);
	const uint32_t end = 4 + (nvm[1] | nvm[2] << 8 | (uint32_t)nvm[3] << 16);
	for (uint32_t at = 4; at + 12 <= end && end <= size;) {
		const unsigned tag = bt_nvm[at] | bt_nvm[at + 1] << 8, length = bt_nvm[at + 2] | bt_nvm[at + 3] << 8;
		if (at + 12 + length > end) break;
		if (tag == 2 && length == 6) {
			for (unsigned i = 0; i < 6; ++i) bt_nvm[at + 12 + i] = cas_bt_address[5 - i];
			return true;
		}
		at += 12 + length;
	}
	return false;
}
// True when the patched controller answered the version request.
static bool bt_stage2(void) {
	if (cas_qca6390_bt_patch_size < 16 || cas_qca6390_bt_nvm_size < 4) {cas_wifi_logf(8, "bt2: no firmware in this build"); return false;}
	const uint8_t *patch = cas_qca6390_bt_patch;
	bt_mode = patch[14];
	cas_wifi_logf(8, "bt2: rampatch type %u length %u mode %u product %x rom %x patch %x", patch[0],
	    patch[1] | patch[2] << 8 | patch[3] << 16, bt_mode, patch[16] | patch[17] << 8, patch[18] | patch[19] << 8,
	    patch[20] | patch[21] << 8);
	if (!bt_download("rampatch", patch, cas_qca6390_bt_patch_size)) return false;
	IOSleep(10);   // btqca.c: time for the controller to get ready for the NVM
	const bool addressed = bt_hci && bt_nvm_address(cas_qca6390_bt_nvm, cas_qca6390_bt_nvm_size);
	if (bt_hci && !addressed) cas_wifi_logf(8, "bt2: the NVM has no address tag: the controller keeps its default");
	if (!bt_download("nvm", addressed ? bt_nvm : cas_qca6390_bt_nvm, cas_qca6390_bt_nvm_size)) return false;
	// The NVM's HCI tag (17) names the UART rate in its second byte for these chips: 0x11, 3.2 Mbaud, which the controller takes
	// at the next HCI Reset: it reads that reset at 115200 and answers at the new rate (bt-005: one 0xff at 115200; bt-006, the
	// host switched first: silence). The host follows: the receiver stops (cancel, then abort), the root goes to 102.4 MHz
	// (x 128/375), the engine divides by 2 (16 times oversampling), the receiver restarts.
	static const uint8_t reset[] = {0x01, 0x03, 0x0c, 0x00}, version[] = {0x01, 0x00, 0xfc, 0x01, 0x19};
	bt_exchange("reset at 115200", reset, sizeof reset, 100);
	wr(bt_se, kUartManualRfr, kRfrNotReady);
	wr(bt_se, kGeniSCtrl, 1u << 2);
	IOSleep(5);
	if (rd(bt_se, kGeniStatus) & 1u << 12) {wr(bt_se, kGeniSCtrl, 1u << 1); IOSleep(5);}
	const uint32_t stopped = rd(bt_se, kGeniStatus);
	uint8_t junk[64];
	const unsigned dropped = bt_read(junk, sizeof junk, 0);
	wr(bt_se, kGeniSClear, ~0u);
	const unsigned updated = bt_rcg(128, 375), div = 102400000 / (3200000 * bt_sample);
	wr(bt_se, kGeniMClk, div << 4 | 1); wr(bt_se, kGeniSClk, div << 4 | 1);
	wr(bt_se, kGeniSCmd, 1u << 27 | 1u << 7);
	wr(bt_se, kUartManualRfr, 0);
	cas_wifi_logf(8, "bt2: host at 3200000: stopped status %x, %u bytes dropped, rcg cfg %x after %u us, div %u", stopped,
	    dropped, rd(bt_g17, 0x734), updated, div);
	IOSleep(10);
	bt_exchange("patched reset", reset, sizeof reset, 1000);
	return bt_exchange("patched version", version, sizeof version, 300) >= 21 && bt_answer[1] == 0x0e && !bt_answer[6];
}

// ---- Bluetooth, stage 3 (cas-hci=1): the controller stays on for Apple's bluetoothd, H4 through UART.SK ------------------
// QbtTransport.c (QcaBluetooth's transport, APSL-2.0) is the kernel pipe bluetoothd opens; this thread owns the UART: bytes
// from the RX FIFO go up as they come, what the transport queued goes out. Both directions pass an H4 framer, which only
// marks packet boundaries: between packets the controller sends in-band sleep bytes (Qualcomm IBS: 0xfe sleep, 0xfd wake,
// 0xfc wake acknowledged), which are not H4 and stay here. A wake is acknowledged at once; the host never sends a sleep
// indication, so the controller's receiver stays awake and the host need not wake it. The engine's RFR follows the RX FIFO
// (watermark 30 words): while bluetoothd lags, the controller is held off instead of data being lost. Polled: 1 ms, 5 ms after
// a second idle. The first commands and events are logged (bt3: lines, ">" host, "<" controller).
struct bt_h4 {uint8_t type, header[4], payload[64]; bool body; unsigned have, need; uint32_t left, packets;};
static uint32_t bt_ibs[3], bt_unknown, bt_traced;
static char bt_trace[112];
static unsigned bt_trace_at;
static void bt_trace_flush(void) {
	if (!bt_trace_at) return;
	cas_wifi_logf(6, "bt3:%s", bt_trace);   // the message buffer only: the persistent slots are for cas-adsp now
	bt_trace_at = 0;
}
static void bt_trace_add(const char *entry) {
	if (bt_traced >= 600) return;
	++bt_traced;
	const unsigned n = (unsigned)strlen(entry);
	if (bt_trace_at + n + 2 > sizeof bt_trace) bt_trace_flush();
	bt_trace_at += (unsigned)snprintf(bt_trace + bt_trace_at, sizeof bt_trace - bt_trace_at, " %s", entry);
}
// What discovery sees (bt4: lines): each command's parameters when they differ from the last ones for that opcode, every
// inquiry result, and each LE advertiser once (event type, address type, address, RSSI, the advertising data). The
// addresses are the neighbours': the log stays private.
static uint32_t bt_detailed, bt_adv_reports, bt_adv_unique, bt_inquiry_results;
static void bt_hex(char *out, unsigned size, const uint8_t *bytes, unsigned n) {
	unsigned at = 0;
	out[0] = 0;
	for (unsigned i = 0; i < n && at + 3 < size; ++i) at += (unsigned)snprintf(out + at, size - at, "%02x", bytes[i]);
}
static void bt_detail(const struct bt_h4 *p, bool host) {
	const unsigned n = p->have < sizeof p->payload ? p->have : sizeof p->payload;
	const uint8_t *b = p->payload;
	char hex[2 * 64 + 1];
	if (host && p->type == 1) {
		static struct {uint16_t opcode; uint8_t n, bytes[24];} last[24];
		const uint16_t opcode = (uint16_t)(p->header[0] | p->header[1] << 8);
		unsigned slot = 0;
		while (slot < 24 && last[slot].opcode && last[slot].opcode != opcode) ++slot;
		const unsigned kept = n < 24 ? n : 24;
		if (slot < 24 && last[slot].opcode == opcode && last[slot].n == kept && !memcmp(last[slot].bytes, b, kept)) return;
		if (slot < 24) {last[slot].opcode = opcode; last[slot].n = (uint8_t)kept; memcpy(last[slot].bytes, b, kept);}
		if (bt_detailed >= 500) return;
		++bt_detailed;
		bt_hex(hex, sizeof hex, b, n);
		cas_wifi_logf(6, "bt4: >%04x %u %s", opcode, p->have, hex);
		return;
	}
	if (host || p->type != 4) return;
	const unsigned code = p->header[0];
	if (code == 0x02 || code == 0x22 || code == 0x2f) {
		++bt_inquiry_results;
		if (bt_detailed >= 500) return;
		++bt_detailed;
		bt_hex(hex, sizeof hex, b, n);
		cas_wifi_logf(6, "bt4: <e%02x %u %s", code, p->have, hex);
		return;
	}
	if (code != 0x3e || n < 2 || b[0] != 0x02) return;
	// LE Advertising Report: subevent, count, then event type, address type, address (6, lowest byte first), data length,
	// data, RSSI. The first report only (QCA6390 sends one at a time).
	++bt_adv_reports;
	if (n < 11) return;
	static uint8_t seen[48][7];
	for (unsigned i = 0; i < bt_adv_unique && i < 48; ++i) if (!memcmp(seen[i], b + 3, 7)) return;
	if (bt_adv_unique < 48) memcpy(seen[bt_adv_unique], b + 3, 7);
	++bt_adv_unique;
	if (bt_detailed >= 500) return;
	++bt_detailed;
	const unsigned length = b[10], data = 11 + length <= n ? length : n - 11;
	const int rssi = 11 + length < n ? (int8_t)b[11 + length] : 0;
	bt_hex(hex, sizeof hex, b + 11, data);
	cas_wifi_logf(6, "bt4: adv t%u a%u %02x:%02x:%02x:%02x:%02x:%02x r%d %u %s", b[2], b[3], b[9], b[8], b[7], b[6], b[5],
	    b[4], rssi, length, hex);
}
static void bt_packet(const struct bt_h4 *p, bool host) {
	char e[24];
	const unsigned h0 = p->header[0], h1 = p->header[1];
	if (p->type == 1) snprintf(e, sizeof e, ">%04x", h0 | h1 << 8);
	else if (p->type == 4 && h0 == 0x0e) snprintf(e, sizeof e, "<%04x:%02x", p->payload[1] | p->payload[2] << 8, p->payload[3]);
	else if (p->type == 4 && h0 == 0x0f) snprintf(e, sizeof e, "<s%04x:%02x", p->payload[2] | p->payload[3] << 8, p->payload[0]);
	else if (p->type == 4) snprintf(e, sizeof e, "<e%02x.%02x", h0, p->payload[0]);
	else if (p->packets < 4) snprintf(e, sizeof e, "%c%c%u", host ? '>' : '<', p->type == 2 ? 'a' : p->type == 3 ? 's' : 'i',
	    p->have + 0);
	else return;
	bt_trace_add(e);
	bt_detail(p, host);
}
// The first bytes of each direction as they are (bt3r: controller, bt3t: host): what the framer and the trace
// make of them can be checked against the wire. 24 a line: the log's lines hold 128 bytes.
static void bt_raw(const uint8_t *bytes, unsigned n, bool host) {
	static uint8_t line[2][24];
	static unsigned at[2], total[2];
	const unsigned d = host, budget = host ? 256 : 512;
	for (unsigned i = 0; i < n && total[d] < budget; ++i) {
		line[d][at[d]++] = bytes[i];
		++total[d];
		if (at[d] == 24 || total[d] == budget) {
			char hex[3 * 24 + 1];
			for (unsigned k = 0; k < at[d]; ++k) snprintf(hex + 3 * k, 4, " %02x", line[d][k]);
			cas_wifi_logf(6, "bt3%c %u:%s", host ? 't' : 'r', total[d] - at[d], hex);
			at[d] = 0;
		}
	}
}
// One byte through the framer: true if it belongs to an H4 packet (or to nothing the framer knows), false for an IBS byte.
static bool bt_frame(struct bt_h4 *p, uint8_t b, bool host) {
	if (!p->type) {
		if (!host && b >= 0xfc && b <= 0xfe) {++bt_ibs[b - 0xfc]; return false;}
		static const uint8_t headers[6] = {0, 3, 4, 3, 2, 4};
		if (b < 1 || b > 5) {++bt_unknown; return true;}
		p->type = b; p->body = false; p->have = 0; p->need = headers[b]; p->left = 0;
		return true;
	}
	if (!p->body) {
		p->header[p->have++] = b;
		if (p->have < p->need) return true;
		const uint8_t *h = p->header;
		p->left = p->type == 1 || p->type == 3 ? h[2] : p->type == 4 ? h[1] : p->type == 2 ? (uint32_t)(h[2] | h[3] << 8)
		    : (uint32_t)(h[2] | (h[3] & 0x3f) << 8);
		memset(p->payload, 0, sizeof p->payload);
		p->have = 0; p->body = true;
	} else {
		if (p->have < sizeof p->payload) p->payload[p->have] = b;
		++p->have; --p->left;
	}
	if (!p->left) {
		if (p->type == 1 || p->type == 4) bt_packet(p, host);
		++p->packets; p->type = 0;
	}
	return true;
}
// What the RX FIFO holds now (at most its 32 words), without waiting.
static unsigned bt_read_once(uint8_t buffer[128]) {
	const uint32_t status = rd(bt_se, kGeniRxFifoStatus), words = status & 0x1ffffff, last = status >> 28 & 7;
	unsigned n = 0;
	for (uint32_t w = 0; w < words && w < 32; ++w) {
		const uint32_t word = rd(bt_se, kGeniRxFifo);
		const unsigned bytes = w + 1 == words && status >> 31 && last ? last : 4;
		for (unsigned b = 0; b < bytes; ++b) buffer[n++] = (uint8_t)(word >> 8 * b);
	}
	if (words) wr(bt_se, kGeniSClear, rd(bt_se, kGeniSIrq) & (3u << 26));
	return n;
}
// A transfer that did not finish (CTS held off): the primary sequencer is cancelled, aborted if that does not take.
static void bt_tx_cancel(void) {
	wr(bt_se, kGeniMCtrl, 1u << 2);
	IOSleep(2);
	if (rd(bt_se, kGeniStatus) & 1) {wr(bt_se, kGeniMCtrl, 1u << 1); IOSleep(2);}
	cas_wifi_logf(8, "bt3: tx cancelled: m_irq %x status %x", rd(bt_se, kGeniMIrq), rd(bt_se, kGeniStatus));
	wr(bt_se, kGeniMClear, ~0u);
}
static volatile uint32_t bt_power_asked;
static void bt_sk_wake(void *context) {(void)context;}
static int bt_sk_power(void *context, bool on) {
	(void)context;
	if (on) __atomic_store_n(&bt_power_asked, 1, __ATOMIC_RELEASE);
	return 0;
}
extern uint64_t bt_sk_kicks_tx, bt_sk_kicks_rx;
extern uint64_t mach_absolute_time(void);
static void bt_stage3(void) {
	static const struct qbt_transport_ops ops = {.context = 0, .wake = bt_sk_wake, .power = bt_sk_power};
	const int init = qbt_transport_init(&ops);
	qbt_transport_boot_result(0, "htbtfw20.tlv", 3200000);
	cas_wifi_logf(8, "bt3: the controller is up for bluetoothd (transport init %d, activity %u/%u/%u/%u)", init,
	    qbt_transport_activity[0], qbt_transport_activity[1], qbt_transport_activity[2], qbt_transport_activity[3]);
	static struct bt_h4 rx, tx;
	static uint8_t up[512], down[1024];
	unsigned up_at = 0, up_n = 0, idle = 0;
	uint32_t rx_bytes = 0, tx_bytes = 0, refused = 0, unsent = 0, last_report = 0, seconds = 0, acked = 0;
	uint64_t next = mach_absolute_time();
	for (;;) {
		bool busy = false;
		if (__atomic_exchange_n(&bt_power_asked, 0, __ATOMIC_ACQ_REL)) qbt_transport_power_result(true, 0, "htbtfw20.tlv", 3200000);
		if (up_at == up_n) {
			uint8_t raw[128];
			const unsigned n = bt_read_once(raw);
			up_at = up_n = 0;
			bool wake = false;
			for (unsigned i = 0; i < n; ++i) {
				if (bt_frame(&rx, raw[i], false)) up[up_n++] = raw[i];
				else if (raw[i] == 0xfd) wake = true;
			}
			rx_bytes += n;
			bt_raw(raw, n, false);
			if (wake) {static const uint8_t ack = 0xfc; if (bt_write(&ack, 1)) ++acked;}
			busy = n != 0;
		}
		if (up_at < up_n) {
			const uint32_t taken = qbt_transport_receive(up + up_at, up_n - up_at);
			up_at += taken;
			if (up_at < up_n) ++refused;
			busy = busy || taken;
		}
		if (qbt_transport_tx_pending()) {
			const uint32_t n = qbt_transport_tx_take(down, sizeof down);
			for (uint32_t i = 0; i < n; ++i) bt_frame(&tx, down[i], true);
			bt_raw(down, n, true);
			if (n && !bt_write(down, n)) {++unsent; bt_tx_cancel();}
			tx_bytes += n;
			busy = busy || n;
		}
		idle = busy ? 0 : idle + 1;
		if (!busy) IOSleep(idle > 1000 ? 5 : 1);
		// Once a second: the trace line out if quiet; every 30 s a status line while anything changed.
		const uint64_t now = mach_absolute_time();
		if (now - next < (1ull << 63)) {
			next = now + 19200000;   // the 19.2 MHz system counter
			if (idle) bt_trace_flush();
			const uint32_t sum = rx_bytes + tx_bytes + bt_ibs[0] + bt_ibs[1] + bt_ibs[2] + qbt_transport_activity[2] +
			    qbt_transport_activity[3];
			if (++seconds % 30 == 0 && sum != last_report) {
				last_report = sum;
				cas_wifi_logf(6, "bt3: %us rx %u tx %u pk %u/%u ibs %u/%u/%u ack %u unk %u ref %u uns %u act %u/%u/%u/%u k %u/%u",
				    seconds, rx_bytes, tx_bytes, rx.packets, tx.packets, bt_ibs[2], bt_ibs[1], bt_ibs[0], acked, bt_unknown,
				    refused, unsent, qbt_transport_activity[0], qbt_transport_activity[1], qbt_transport_activity[2],
				    qbt_transport_activity[3], (uint32_t)bt_sk_kicks_tx, (uint32_t)bt_sk_kicks_rx);
				cas_wifi_logf(6, "bt4: %us adv %u from %u, inquiry results %u, detail lines %u", seconds, bt_adv_reports,
				    bt_adv_unique, bt_inquiry_results, bt_detailed);
			}
		}
	}
}
static void bt_stage1(void *argument, int wait) {
	(void)argument; (void)wait;
	const vm_offset_t wrapper = ml_io_map(0x009c0000, 0x1000);
	const uint32_t qup = wrapper ? rd(wrapper, 4) : 0, sample = bt_sample = qup >= 0x20050000 ? 16 : 32,
	    div = 7372800 / (115200 * sample);
	const unsigned updated = bt_rcg(384, 15625);
	cas_wifi_logf(8, "bt1: qup %x sample %u div %u rcg cmd %x cfg %x after %u us", qup, sample, div, rd(bt_g17, 0x730),
	    rd(bt_g17, 0x734), updated);
	if (rd(bt_g17, 0x730) & 1) goto done;
	// geni_se_init / FIFO mode for an 8-bit UART: four bytes a FIFO word, lowest first (geni_se_config_packing gives
	// 0x4380e/0xc3e0e), 1 stop bit, no parity, CTS honoured, stale timeout 16 characters.
	wr(bt_se, kSeIrqEn, 0); wr(bt_se, kSeGsiEvent, 0);
	wr(bt_se, kGeniMIrqEn, 0); wr(bt_se, kGeniSIrqEn, 0);
	wr(bt_se, kGeniMClear, ~0u); wr(bt_se, kGeniSClear, ~0u);
	wr(bt_se, kGeniCgc, rd(bt_se, kGeniCgc) | 0x7f); wr(bt_se, kSeDmaGeneral, rd(bt_se, kSeDmaGeneral) | 0xf);
	wr(bt_se, kGeniOutput, 0x7f); wr(bt_se, kGeniForceDefault, 1);
	wr(bt_se, kGeniDmaMode, rd(bt_se, kGeniDmaMode) & ~1u);
	wr(bt_se, kUartTxPack0, 0x4380e); wr(bt_se, kUartTxPack1, 0xc3e0e);
	wr(bt_se, kUartRxPack0, 0x4380e); wr(bt_se, kUartRxPack1, 0xc3e0e); wr(bt_se, kGeniByteGran, 0);
	wr(bt_se, kUartTxWord, 8); wr(bt_se, kUartRxWord, 8); wr(bt_se, kUartTxStop, 0);
	wr(bt_se, kUartTxParity, 0); wr(bt_se, kUartRxParity, 0); wr(bt_se, kUartTxCfg, 0); wr(bt_se, kUartRxCfg, 0);
	wr(bt_se, kGeniLoopback, 0); wr(bt_se, kUartRxStale, 160); wr(bt_se, kGeniRxWm, 1); wr(bt_se, kGeniRxRfrWm, 30);
	wr(bt_se, kUartManualRfr, kRfrNotReady);
	// M: command done and the common errors (bits 1-6); S: RX FIFO watermark and last, and the common errors.
	wr(bt_se, kGeniMIrqEn, 0x7f); wr(bt_se, kGeniSIrqEn, 3u << 26 | 0x3e | 0x3e00);
	wr(bt_se, kGeniMClk, div << 4 | 1); wr(bt_se, kGeniSClk, div << 4 | 1); wr(bt_se, kGeniClkSel, 0);
	// TLMM CFG: pull 1:0, function 5:2, drive 8:6, output enable 9. Pins 16-19: function 1 (qup6), RX (19) pulled up.
	for (unsigned i = 0; i < 4; ++i) {
		const uint32_t cfg = (rd(bt_tlmm[i], 0) & ~0x23cu) | 1u << 2;
		wr(bt_tlmm[i], 0, i == 3 ? (cfg & ~3u) | 3 : cfg);
	}
	// BT_EN: output high (IO bit 1), then function 0 with the output enabled and no pull.
	wr(bt_tlmm[4], 4, 2);
	wr(bt_tlmm[4], 0, (rd(bt_tlmm[4], 0) & ~0x23fu) | 1u << 9);
	IOSleep(100);
	wr(bt_se, kGeniSCmd, 1u << 27 | 1u << 7);   // UART_START_READ, UART_PARAM_RFR_OPEN
	wr(bt_se, kUartManualRfr, 0);
	uint8_t early[64];
	const unsigned got = bt_read(early, sizeof early, 50);
	cas_wifi_logf(8, "bt1: bt_en %x sw_ctrl %x status %x s_irq %x pins %x %x %x %x", rd(bt_tlmm[4], 4), rd(bt_tlmm[5], 4),
	    rd(bt_se, kGeniStatus), rd(bt_se, kGeniSIrq), rd(bt_tlmm[0], 0), rd(bt_tlmm[1], 0), rd(bt_tlmm[2], 0), rd(bt_tlmm[3], 0));
	bt_dump("early", early, got);
	static const uint8_t reset[] = {0x01, 0x03, 0x0c, 0x00}, version[] = {0x01, 0x00, 0xfc, 0x01, 0x19};
	if (!bt_write(reset, sizeof reset)) {
		// No CTS from the chip: once more without flow control (UART_CTS_MASK), to tell a silent chip from a stuck line.
		wr(bt_se, kGeniMCtrl, 1u << 2);   // M_GENI_CMD_CANCEL; M_GENI_CMD_ABORT if that does not finish it
		IOSleep(10);
		if (!(rd(bt_se, kGeniMIrq) & 1u << 4)) {wr(bt_se, kGeniMCtrl, 1u << 1); IOSleep(10);}
		cas_wifi_logf(8, "bt1: tx cancelled: m_irq %x status %x", rd(bt_se, kGeniMIrq), rd(bt_se, kGeniStatus));
		wr(bt_se, kGeniMClear, ~0u);
		wr(bt_se, kUartTxCfg, 2);
	}
	{
		uint8_t answer[64];
		bt_dump("reset", answer, bt_read(answer, sizeof answer, 300));
	}
	if (rd(bt_se, kUartTxCfg) & 2) bt_exchange("reset (no cts)", reset, sizeof reset, 300);
	bt_exchange("version", version, sizeof version, 300);
	if (!(rd(bt_se, kUartTxCfg) & 2) && bt_stage2() && bt_hci) bt_stage3();   // stage 3 does not return
	cas_wifi_logf(8, "bt1: end status %x m_irq %x s_irq %x rx fifo %x", rd(bt_se, kGeniStatus), rd(bt_se, kGeniMIrq),
	    rd(bt_se, kGeniSIrq), rd(bt_se, kGeniRxFifoStatus));
	wr(bt_se, kUartManualRfr, kRfrNotReady);
	wr(bt_tlmm[4], 4, 0);
done:
	cas_wifi_logf(8, "bt1: done, bt_en low");
}

void cas_bt_snapshot(void);
void cas_bt_snapshot(void) {
	if (!&cas_wifi_logf) return;
	unsigned hci = 0;
	bt_hci = PE_parse_boot_argn("cas-hci", &hci, sizeof hci) && hci == 1;
	enum {kSe = 0x00998000};
	const vm_offset_t g17 = ml_io_map(kGcc + 0x17000, 0x1000), g23 = ml_io_map(kGcc + 0x23000, 0x1000),
	    g52 = ml_io_map(kGcc + 0x52000, 0x1000);
	if (!g17 || !g23 || !g52) {cas_wifi_logf(6, "bt0: gcc map failed"); return;}
	uint32_t cbcr[5], off = bt_clocks_off(g17, g23, g52);
	for (unsigned i = 0; i < 5; ++i) cbcr[i] = rd(bt_halts[i] < 0x23000 ? g17 : g23, bt_halts[i] & 0xfff);
	cas_wifi_logf(6, "bt0: votes %x cbcr se6 %x mahb %x sahb %x core %x core2x %x off %x", rd(g52, 0x008),
	    cbcr[0], cbcr[1], cbcr[2], cbcr[3], cbcr[4], off);
	uint32_t v[12];
	for (unsigned i = 0; i < 6; ++i) {
		const vm_offset_t pad = ml_io_map(kTlmmNorth + kBtPins[i] * 0x1000u, 0x1000);
		v[2 * i] = pad ? rd(pad, 0) & 0x7ff : 0xdead; v[2 * i + 1] = pad ? rd(pad, 4) & 3 : 0xdead;
	}
	cas_wifi_logf(6, "bt0: cfg/io 16 %x/%x 17 %x/%x 18 %x/%x 19 %x/%x 21 %x/%x 124 %x/%x",
	    v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11]);
	cas_wifi_logf(6, "bt0: se6 rcg cmd %x cfg %x m %x n %x d %x", rd(g17, 0x730), rd(g17, 0x734), rd(g17, 0x738),
	    rd(g17, 0x73c), rd(g17, 0x740));
	// Stage 1a: the boot loader leaves SE6 and the wrapper's slave AHB off (bt-000). Vote what is off, read the engine once the
	// five branches report on, and take back only the votes added here, so the clocks end as they were found.
	uint32_t added = 0, waited = 0;
	for (unsigned i = 0; i < 5; ++i) if (off & (1u << i)) added |= bt_votes[i];
	if (added) {
		wr(g52, 0x008, rd(g52, 0x008) | added);
		for (; waited < 1000 && (off = bt_clocks_off(g17, g23, g52)); ++waited) IODelay(1);
		cas_wifi_logf(6, "bt0: voted %x, off %x after %u us", added, off, waited);
	}
	const vm_offset_t se = off ? 0 : ml_io_map(kSe, 0x4000);
	if (!se) {
		cas_wifi_logf(6, off ? "bt0: serial engine not read (clocks off %x)" : "bt0: se map failed", off);
		if (added) wr(g52, 0x008, rd(g52, 0x008) & ~added);
		return;
	}
	// GENI: FW_REVISION 0x68 (protocol in bits 15:8, 2 = UART), STATUS 0x40, M/S clock 0x48/0x4c, clock select 0x7c,
	// HW_PARAM_0/1 0xe24/0xe28 (FIFO depth in bits 23:16 of HW_PARAM_1), DMA mode 0x258.
	cas_wifi_logf(6, "bt0: se fw %x status %x mclk %x sclk %x sel %x hw %x/%x dma %x", rd(se, 0x68), rd(se, 0x40),
	    rd(se, 0x48), rd(se, 0x4c), rd(se, 0x7c), rd(se, 0xe24), rd(se, 0xe28), rd(se, 0x258));
	// Stage 1 runs on its own thread (it sleeps) with the clocks kept on; any other state leaves them as found.
	bool pins = true;
	for (unsigned i = 0; i < 6; ++i) pins = pins && (bt_tlmm[i] = ml_io_map(kTlmmNorth + kBtPins[i] * 0x1000u, 0x1000));
	void *thread = 0;
	if ((rd(se, 0x68) >> 8 & 0xff) == 2 && !(rd(se, 0x40) & (1u | 1u << 12)) && pins) {
		bt_se = se; bt_g17 = g17;
		if (kernel_thread_start(bt_stage1, 0, &thread) == 0) {thread_deallocate(thread); return;}
	}
	cas_wifi_logf(6, "bt0: stage 1 not started");
	if (added) wr(g52, 0x008, rd(g52, 0x008) & ~added);
}
