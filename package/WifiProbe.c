// SPDX-License-Identifier: MIT
// cas-wifi=1: stage 1 of the QCA6390 Wi-Fi path, reads only. What the boot loader left of the Wi-Fi's PCIe0 controller, its
// pads and the application SMMU, so the later stages start from measured state instead of assumed state.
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
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// Built with BootProgressMin.c's osfmk flags, where the BSD headers clash; declared as BootProgressMin.c does.
typedef uintptr_t vm_offset_t;
typedef uintptr_t vm_size_t;
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int PE_parse_boot_argn(const char *name, void *value, int size);
extern int snprintf(char *buffer, unsigned long size, const char *format, ...);
extern int printf(const char *format, ...);

char cas_wifi_short[3][48];
volatile uint32_t cas_wifi_state[32];

enum {
	kGcc = 0x00100000, kTlmmNorth = 0x0f900000, kSmmu = 0x15000000,
	kGdscr = 0x6b004, kMisc = 0x52008, kCoreBcr = 0x6b000, kPhyBcr = 0x6c01c, kClkref = 0x8c004,
	kStreamWlan0 = 0x1c00, kStreamWlan1 = 0x1c01,
};
static const uint32_t branches[9] = {0x6b010, 0x6b014, 0x6b01c, 0x6b024, 0x6b028, 0x6b02c, 0x6f004, 0x6f02c, 0x9000c};
static const unsigned pads[5] = {20, 21, 79, 80, 81};

static uint32_t rd(vm_offset_t base, uint32_t offset) {return *(volatile uint32_t *)(base + offset);}

void cas_wifi_probe(void) {
	unsigned mode = 0;
	if (!PE_parse_boot_argn("cas-wifi", &mode, sizeof(mode)) || mode != 1) return;

	const vm_offset_t gcc = ml_io_map(kGcc, 0x100000);
	const vm_offset_t tlmm = ml_io_map(kTlmmNorth, 0x80000);
	const vm_offset_t smmu = ml_io_map(kSmmu, 0x1000);
	if (!gcc || !tlmm || !smmu) {snprintf(cas_wifi_short[0], 48, "WGC map failed %d%d%d", !gcc, !tlmm, !smmu); return;}

	uint32_t off = 0;
	for (unsigned i = 0; i < 9; ++i) {
		const uint32_t v = rd(gcc, branches[i]);
		cas_wifi_state[8 + i] = v;
		if (v & 0x80000000u) off |= 1u << i;           // CBCR CLK_OFF
	}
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
