// SPDX-License-Identifier: MIT
// cas-wifi=7: after WifiProbe.c's stages 2-4 and stage 5's stream (step 17) and its stage 7 (DMA window, page tables, bus
// mastering), the Wi-Fi module (UniXNU's Ath12kWifi built from its ath11k manifest, scripts/build-ath11k-wifi.py) drives the
// QCA6390 as Linux's ath11k_pci does: its own SoC reset, MSI, MHI boot (amss.bin over BHI and BHIe), QRTR, QMI (host memory,
// m3.bin, the board file) and WMI, under the original mac80211/cfg80211. This file is the board under it.
//  - DMA memory is the window at 0xc0000000 that WifiProbe.c maps (normal non-cacheable for the CPU, and for the endpoint
//    through the bank's own tables, so nothing needs cache maintenance). Its last page is the MSI sink, the rest is handed out
//    from the window's start as sheng's WifiProbe.cpp does: buffers of 4 KiB and more at physical addresses aligned to their
//    size rounded up to a power of two (the boot loader refuses an image address that is only page aligned; wifi-007..007d
//    had the sink first, every buffer 4 KiB off its alignment, and the firmware died ~90 ms after taking its host memory).
//  - MSI: every vector writes data 0x100 + vector into the sink page. No interrupt controller is behind it, so the module
//    polls (its default: every handler each millisecond); a nonzero word there is only counted and cleared.
//  - Firmware: amss.bin, m3.bin and board.bin (this phone's bd_j1s.elf, an ELF board file: no caldata, no regdb on QCA6390),
//    linked in from build/ by scripts/build-boot-progress.py. Any other name is missing, which ath11k accepts for the
//    optional files it asks for first (board-2.bin, firmware-2.bin).
//  - Log: each line goes to the kernel log and to cas_wifi_lines, which CasLog.c writes beside the message buffer: the first
//    64 lines stay, the other 192 slots rotate, "<sequence> <ms> <level> <text>". A line equal to one of the last 16 is only
//    counted (word 129).
//  - Control: cfg80211 here (nl80211_init) binds the module's control endpoint, which needs a transport first, so this file
//    installs one before nw_wifi_start. Its sessions are what wpa_supplicant would hold; this file holds one to scan and join.
//  - Crash: MHI programs the RDDM vector table (BHIe RXVEC) at power-up, so when the firmware crashes it writes its dump into
//    the window by itself. Once the BHI EXECENV reads RDDM and RXVECSTATUS completes, the BHI error registers, the vector
//    table and the dump's strings that read like a crash report (no '%': formats are not reports) go to the log, once.
// cas-wifi-dma-max=<KiB>: once the module has started, refuse DMA buffers larger than this, as a laptop's allocator refuses
// QCA6390's ~4 MiB contiguous request: ath11k then answers the firmware's memory request empty and the firmware asks again in
// small chunks. 0 (the default) refuses nothing. Either way the module logs QMI and boot (debug mask 0x60) after the start,
// and every DMA buffer of 256 KiB or more is logged.
// cas-wifi-mac=0x<12 hex digits>: the station address (default 02:ca:5a:00:00:01, locally administered); see the board setup.
// cas-wifi-scan=1: once the module has registered the radio (its stage 4), the radio is switched on (the interface opened)
// and, 3 s later, one passive scan of every channel asked for through a control session (no SSID: ath11k sets
// scan_f_passive, so no probe request is sent); the networks found go to the log. Without it nothing is asked of the radio.
// After the scan this file serves the module's join, scan and leave requests on its session (see s7_join_request): it is the
// supplicant, WPA2-Personal only (2.4 GHz, CCMP, PSK; WifiWpa.c does the handshake). cas-wifi-only=1 (the default): while a
// local.toml network is built in, a join of any other SSID is refused.
// cas-wifi-join=1 (implies cas-wifi-scan=1): after the scan, ask the module to join the network built in from local.toml
// [cas] wifi_join (at most 3 times, 20 s apart, until the wireless daemon asks for something itself). The passphrase is not in
// the build, only its PMK, and no key or passphrase is logged. Without cas-wifi-net, frames received once joined are counted
// (the status line's second frame count) and the first 8 logged by type and destination.
// cas-wifi-net=1 (implies cas-wifi-scan=1): once the radio is registered, WifiNet.cpp attaches en0 for the system (configd's
// DHCP, the wireless daemon's ioctls) and its frames; see there for cas-wifi-net-filter and cas-wifi-ping.
// Words (cas_wifi_s2, stage 6's range): 112 the module's stage, 113 its last error, 114 scans, 115 networks seen, 116 frames,
// 117 DMA KiB in use, 118 the most in use, 119 failed DMA allocations, 120 MSI words taken, 121 the bank's FSR, 122 FAR,
// 123 CBFRSYNRA, 124 the module's stack peak (bytes), 125 its dispatcher depth peak, 126/127 what its dispatcher runs (kind,
// the ms it started), 128 lines logged, 129 lines repeated, 130 firmware files served | asked << 16, 131 MHISTATUS, 132 BHI
// EXECENV, 133 the MSI vectors seen (bit n: data 0x100 + n), 134 the PCIe capability | MSI capability << 16.
//   W7 s<step> n<module stage> e<error> b<networks> f<frames>
//   DMA u<KiB> p<peak KiB> x<fails> m<MSI words> v<vectors>
//   MMU f<FSR> a<FAR> k<stack> x<EE> s<MHISTATUS>
// Steps: 30 the board is up, 31 the module started (ath11k probed, MHI powered up), 32 the radio is registered (module stage
// 4), 33 a scan finished, 34 associated, 35 the keys are in and the port open, 36 a data frame arrived. -30 this build has
// no module, -31 the module did not start (word 113), -32 the module stopped itself (its BUG path), -33 the scan was refused
// (the control status is logged), -34 no access point to join or authentication/association failed, -35 the handshake
// failed or the link went down; 37 to 40 and -37/-39 are WifiNet.cpp's (en0 attached, an IPv4 address, the router answered,
// a public host answered TCP).
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdarg.h>

typedef uintptr_t vm_offset_t;
extern int PE_parse_boot_argn(const char *name, void *value, int size);
extern int snprintf(char *buffer, unsigned long size, const char *format, ...);
extern int vsnprintf(char *buffer, unsigned long size, const char *format, va_list ap);
extern int printf(const char *format, ...);
extern void IOSleep(unsigned milliseconds);
extern void IODelay(unsigned microseconds);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
extern void *IOMallocData(size_t size);
extern void IOFreeData(void *address, size_t size);
extern void bzero(void *, size_t);
extern void *memmove(void *, const void *, size_t);
extern void *memcpy(void *, const void *, size_t);
extern int memcmp(const void *, const void *, size_t);

extern char cas_wifi_short[3][48];
extern volatile int32_t cas_wifi_step;
extern volatile uint32_t cas_wifi_s2[176];

// The first 64 lines stay; lines logged at level 8 (Safari's paths and exits, cas-necp-log=2) take the next 96 while they
// last, so a long run does not rotate them out; the rest rotate through the last 96.
enum {kLines = 256, kLineBytes = 128, kLinesKept = 64, kLinesSticky = 96};
char cas_wifi_lines[kLines][kLineBytes];
volatile uint32_t cas_wifi_line_seq;

void cas_wifi_ath11k(vm_offset_t bar, vm_offset_t conf, vm_offset_t dma, uint64_t dma_pa, uint32_t dma_bytes, vm_offset_t cb,
    vm_offset_t frsyn);

#ifdef CAS_NO_ATH11K
void cas_wifi_ath11k(vm_offset_t bar, vm_offset_t conf, vm_offset_t dma, uint64_t dma_pa, uint32_t dma_bytes, vm_offset_t cb,
    vm_offset_t frsyn) {
	(void)bar; (void)conf; (void)dma; (void)dma_pa; (void)dma_bytes; (void)cb; (void)frsyn;
	cas_wifi_step = -30;
	snprintf(cas_wifi_short[0], 48, "W7 s-30 no Wi-Fi module in this build");
	cas_wifi_short[1][0] = 0; cas_wifi_short[2][0] = 0;
	printf("cas-wifi: step -30: this kernel was built without the Wi-Fi module\n");
}
#else
#include "nw_abi.h"
#include "nw_control_endpoint.h"
#include "WifiWpa.h"

// The module's own counters, under the names scripts/build-ath11k-wifi.py gives them.
extern unsigned long cas_nw_stack_peak __asm__("_nwk_lx_stack_peak");
extern unsigned long cas_nw_depth_peak __asm__("_nwk_lx_depth_peak");
extern unsigned int cas_ath11k_debug_mask __asm__("_nwk_ath11k_debug_mask");
extern int cas_nw_control_begin(struct nw_control_builder *builder, void *buffer, size_t capacity, unsigned kind,
    unsigned operation, uint32_t sequence, uint64_t session, uint64_t generation, int status) __asm__("_nwk_nw_control_begin");
extern int cas_nw_control_decode(const void *bytes, size_t length, struct nw_control_view *view)
    __asm__("_nwk_nw_control_decode");
extern int cas_nw_control_put(struct nw_control_builder *builder, unsigned attribute, const void *bytes, size_t length)
    __asm__("_nwk_nw_control_put");
extern int cas_nw_control_put_u32(struct nw_control_builder *builder, unsigned attribute, uint32_t value)
    __asm__("_nwk_nw_control_put_u32");
extern const void *cas_nw_control_get(const struct nw_control_view *view, unsigned attribute, size_t *length)
    __asm__("_nwk_nw_control_get");
extern int cas_nw_control_get_u32(const struct nw_control_view *view, unsigned attribute, uint32_t *value)
    __asm__("_nwk_nw_control_get_u32");
extern void read_random(void *buffer, unsigned int bytes);
// scripts/build-boot-progress.py from local.toml [cas] wifi_join (a wpa_passphrase file): the network and its PMK; ssid_len
// 0 without one.
extern const uint8_t cas_wifi_join_ssid[32], cas_wifi_join_pmk[32];
extern const uint32_t cas_wifi_join_ssid_len;
extern const uint32_t cas_qca6390_fw_size, cas_qca6390_m3_size, cas_qca6390_bdf_size;
extern const uint8_t cas_qca6390_fw[], cas_qca6390_m3[], cas_qca6390_bdf[];

static uint32_t rd(vm_offset_t base, uint32_t offset) {return *(volatile uint32_t *)(base + offset);}
static void wr(vm_offset_t base, uint32_t offset, uint32_t value) {
	*(volatile uint32_t *)(base + offset) = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

static vm_offset_t s7_bar, s7_conf, s7_cb, s7_frsyn;
static uint32_t s7_pcie_cap, s7_msi_cap, s7_bhi;
static uint64_t s7_start_ms;

static uint64_t s7_now_ns(void) {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns;}
static uint64_t s7_now_ms(void) {return s7_now_ns() / 1000000;}
static void s7_sleep(unsigned ms) {IOSleep(ms);}
static void s7_delay(unsigned us) {IODelay(us);}

static void s7_log(int level, const char *line) {
	static uint32_t recent[16], recent_at;
	uint32_t h = 2166136261u;
	for (const char *c = line; *c; ++c) h = (h ^ (uint8_t)*c) * 16777619u;
	h ^= (uint32_t)level;
	for (unsigned i = 0; i < 16; ++i) if (recent[i] == h) {++cas_wifi_s2[129]; return;}
	recent[recent_at++ & 15] = h;
	// WifiNet.cpp's threads log too: each line takes its own slot.
	const uint32_t seq = __atomic_fetch_add(&cas_wifi_line_seq, 1, __ATOMIC_RELAXED);
	static uint32_t sticky;
	uint32_t slot = seq < kLinesKept ? seq : kLinesKept + kLinesSticky + (seq - kLinesKept) % (kLines - kLinesKept - kLinesSticky);
	if (seq >= kLinesKept && level == 8) {
		const uint32_t at = __atomic_fetch_add(&sticky, 1, __ATOMIC_RELAXED);
		if (at < kLinesSticky) slot = kLinesKept + at;
	}
	snprintf(cas_wifi_lines[slot], kLineBytes, "%u %u %d %s", seq, (uint32_t)(s7_now_ms() - s7_start_ms), level, line);
	cas_wifi_s2[128] = seq + 1;
	printf("cas-wifi7: %s\n", line);
}

static void s7_logf(int level, const char *format, ...) {
	char line[160];
	va_list ap;
	va_start(ap, format);
	vsnprintf(line, sizeof line, format, ap);
	va_end(ap);
	s7_log(level, line);
}

static void s7_rows(void) {
	const int step = cas_wifi_step;
	snprintf(cas_wifi_short[0], 48, "W7 s%s%d n%u e%d b%u f%u", step >= 100 ? ">" : "", step >= 100 ? step - 100 : step,
	    cas_wifi_s2[112], (int)cas_wifi_s2[113], cas_wifi_s2[115], cas_wifi_s2[116]);
	snprintf(cas_wifi_short[1], 48, "DMA u%u p%u x%u m%u v%x", cas_wifi_s2[117], cas_wifi_s2[118], cas_wifi_s2[119],
	    cas_wifi_s2[120], cas_wifi_s2[133]);
	snprintf(cas_wifi_short[2], 48, "MMU f%x a%x k%u x%x s%x", cas_wifi_s2[121], cas_wifi_s2[122], cas_wifi_s2[124],
	    cas_wifi_s2[132], cas_wifi_s2[131]);
}

static void s7_step(int step) {
	cas_wifi_step = step;
	s7_rows();
	s7_logf(6, "step %d: %s | %s | %s", step, cas_wifi_short[0], cas_wifi_short[1], cas_wifi_short[2]);
}

// ---- DMA memory: sheng's arena over the window --------------------------------------------------------------------------
enum {kSinkBytes = 4096, kMsiData = 0x100, kMaxBlocks = 16384};
struct s7_block {uint32_t off, size, used;};
static struct {
	uint8_t *va; uint64_t pa; uint32_t bytes, in_use, peak, fails, count, cap, refused;
	bool started;
	struct s7_block b[kMaxBlocks];
} arena;

static void *s7_dma_alloc(size_t n, uint64_t *bus) {
	if (n == 0 || n > arena.bytes) {++arena.fails; return NULL;}
	if (arena.started && arena.cap && n > arena.cap) {
		if (arena.refused++ < 16) s7_logf(5, "dma %u KiB refused (cas-wifi-dma-max %u KiB)", (uint32_t)(n >> 10), arena.cap >> 10);
		return NULL;
	}
	n = (n + 63) & ~(size_t)63;
	if (n >= 4096) n = (n + 4095) & ~(size_t)4095;
	uint32_t align = 64;
	if (n >= 4096) {align = 4096; while (align < n) align <<= 1;}
	for (unsigned i = 0; i < arena.count; ++i) {
		struct s7_block *b = &arena.b[i];
		if (b->used) continue;
		const uint32_t start = (b->off + align - 1) & ~(align - 1), pad = start - b->off;
		if (b->size < pad + n) continue;
		const bool tail = b->size > pad + n;
		const unsigned extra = (pad ? 1u : 0u) + (tail ? 1u : 0u);
		if (arena.count + extra > kMaxBlocks) continue;
		const struct s7_block whole = *b;
		memmove(&arena.b[i + extra], &arena.b[i], (arena.count - i) * sizeof(struct s7_block));
		arena.count += extra;
		unsigned at = i;
		if (pad) {arena.b[at] = (struct s7_block){whole.off, pad, 0}; ++at;}
		arena.b[at] = (struct s7_block){start, (uint32_t)n, 1};
		if (tail) arena.b[at + 1] = (struct s7_block){start + (uint32_t)n, whole.size - pad - (uint32_t)n, 0};
		uint8_t *p = arena.va + start;
		bzero(p, n);
		if (bus) *bus = arena.pa + start;
		if (arena.started && n >= 256u << 10) s7_logf(6, "dma %u KiB at %llx", (uint32_t)(n >> 10), (unsigned long long)(arena.pa + start));
		arena.in_use += (uint32_t)n;
		if (arena.in_use > arena.peak) arena.peak = arena.in_use;
		return p;
	}
	uint32_t free_total = 0, largest = 0;
	for (unsigned i = 0; i < arena.count; ++i) {
		if (arena.b[i].used) continue;
		free_total += arena.b[i].size;
		if (arena.b[i].size > largest) largest = arena.b[i].size;
	}
	if (arena.fails++ < 8) s7_logf(3, "dma window full: want %u free %u largest %u blocks %u", (uint32_t)n, free_total, largest, arena.count);
	return NULL;
}

static void s7_dma_free(size_t n, void *p, uint64_t bus) {
	(void)n; (void)bus;
	if (!p || (uint8_t *)p < arena.va || (uint8_t *)p >= arena.va + arena.bytes) return;
	const uint32_t off = (uint32_t)((uint8_t *)p - arena.va);
	for (unsigned i = 0; i < arena.count; ++i) {
		if (arena.b[i].off != off || !arena.b[i].used) continue;
		arena.b[i].used = 0;
		arena.in_use -= arena.b[i].size;
		if (i + 1 < arena.count && !arena.b[i + 1].used) {
			arena.b[i].size += arena.b[i + 1].size;
			memmove(&arena.b[i + 1], &arena.b[i + 2], (arena.count - i - 2) * sizeof(struct s7_block));
			--arena.count;
		}
		if (i > 0 && !arena.b[i - 1].used) {
			arena.b[i - 1].size += arena.b[i].size;
			memmove(&arena.b[i], &arena.b[i + 1], (arena.count - i - 1) * sizeof(struct s7_block));
			--arena.count;
		}
		return;
	}
}

static uint64_t s7_dma_map(void *p, size_t n, int dir) {
	(void)dir;
	if ((uint8_t *)p < arena.va || (uint8_t *)p + n > arena.va + arena.bytes) return 0;
	return arena.pa + (uint64_t)((uint8_t *)p - arena.va);
}

static void s7_dma_sync(uint64_t bus, size_t n, int dir) {(void)bus; (void)n; (void)dir;}

// ---- heap, firmware, configuration space ----------------------------------------------------------------------------------
static void *s7_alloc(size_t n) {
	uint8_t *p = IOMallocData(n + 16);
	if (!p) return NULL;
	*(size_t *)p = n + 16;
	return p + 16;
}

static void s7_free(void *q) {
	if (!q) return;
	uint8_t *p = (uint8_t *)q - 16;
	IOFreeData(p, *(size_t *)p);
}

static bool same(const char *a, const char *b) {
	while (*a && *a == *b) {++a; ++b;}
	return *a == *b;
}

static int s7_fw_get(const char *path, const uint8_t **data, size_t *size) {
	const char *base = path;
	for (const char *c = path; *c; ++c) if (*c == '/') base = c + 1;
	const uint8_t *d = NULL;
	uint32_t n = 0;
	if (same(base, "amss.bin")) {d = cas_qca6390_fw; n = cas_qca6390_fw_size;}
	else if (same(base, "m3.bin")) {d = cas_qca6390_m3; n = cas_qca6390_m3_size;}
	else if (same(base, "board.bin")) {d = cas_qca6390_bdf; n = cas_qca6390_bdf_size;}
	cas_wifi_s2[130] += 1u << 16;
	s7_logf(6, "firmware %s: %s (%u bytes)", path, n ? "served" : "missing", n);
	if (!n) return -1;
	++cas_wifi_s2[130];
	*data = d; *size = n;
	return 0;
}

// Configuration space of the endpoint through WifiProbe.c's iATU window (4 KiB); offsets with bit 31 set are relative to the
// PCI Express capability. Narrow writes merge into the dword.
static int s7_cfg_read(int off, int size, uint32_t *v) {
	uint32_t o = (uint32_t)off;
	if (o & 0x80000000u) o = s7_pcie_cap + (o & 0x7fffffffu);
	if (o + (uint32_t)size > 0x1000) return -1;
	const uint32_t w = rd(s7_conf, o & ~3u);
	*v = size == 4 ? w : size == 2 ? (w >> ((o & 2) * 8)) & 0xffff : (w >> ((o & 3) * 8)) & 0xff;
	return 0;
}

static int s7_cfg_write(int off, int size, uint32_t v) {
	uint32_t o = (uint32_t)off;
	if (o & 0x80000000u) o = s7_pcie_cap + (o & 0x7fffffffu);
	if (o + (uint32_t)size > 0x1000) return -1;
	if (size == 4) {wr(s7_conf, o, v); return 0;}
	const unsigned shift = (size == 2 ? (o & 2) : (o & 3)) * 8;
	const uint32_t mask = (size == 2 ? 0xffffu : 0xffu) << shift;
	wr(s7_conf, o & ~3u, (rd(s7_conf, o & ~3u) & ~mask) | ((v << shift) & mask));
	return 0;
}

static int s7_msi_target(uint32_t *lo, uint32_t *hi, uint32_t *data) {
	const uint64_t sink = arena.pa + arena.bytes;
	*lo = (uint32_t)sink; *hi = (uint32_t)(sink >> 32); *data = kMsiData;
	return 0;
}

static void *s7_map_phys(uint64_t pa, size_t n) {
	s7_logf(3, "map_phys %llx +%x refused", (unsigned long long)pa, (uint32_t)n);
	return NULL;
}

static void s7_halt(void) {
	s7_step(-32);
	for (;;) IOSleep(1000);
}

static bool find_caps(void) {
	uint32_t at = rd(s7_conf, 0x34) & 0xfcu;
	for (unsigned hops = 0; at >= 0x40 && hops < 48; ++hops) {
		const uint32_t w = rd(s7_conf, at);
		if ((w & 0xffu) == 0x10) s7_pcie_cap = at;
		if ((w & 0xffu) == 0x05) s7_msi_cap = at;
		at = (w >> 8) & 0xfcu;
	}
	cas_wifi_s2[134] = s7_pcie_cap | s7_msi_cap << 16;
	return s7_pcie_cap && s7_msi_cap;
}

// ---- status -------------------------------------------------------------------------------------------------------------
static void s7_sink(void) {
	volatile uint32_t *sink = (volatile uint32_t *)(arena.va + arena.bytes);
	const uint32_t v = *sink;
	if (!v) return;
	*sink = 0;
	++cas_wifi_s2[120];
	if (v >= kMsiData && v < kMsiData + 32) cas_wifi_s2[133] |= 1u << (v - kMsiData);
}

static void s7_words(void) {
	cas_wifi_s2[112] = nw_wifi_stats.stage; cas_wifi_s2[113] = (uint32_t)nw_wifi_stats.last_err;
	cas_wifi_s2[114] = nw_wifi_stats.scans; cas_wifi_s2[115] = nw_wifi_stats.bss_seen; cas_wifi_s2[116] = nw_wifi_stats.frames;
	cas_wifi_s2[117] = arena.in_use / 1024; cas_wifi_s2[118] = arena.peak / 1024; cas_wifi_s2[119] = arena.fails;
	cas_wifi_s2[121] = rd(s7_cb, 0x58); cas_wifi_s2[122] = rd(s7_cb, 0x60); cas_wifi_s2[123] = rd(s7_frsyn, 0);
	cas_wifi_s2[124] = (uint32_t)cas_nw_stack_peak; cas_wifi_s2[125] = (uint32_t)cas_nw_depth_peak;
	cas_wifi_s2[126] = (uint32_t)nw_wifi_where[0]; cas_wifi_s2[127] = (uint32_t)nw_wifi_where[3];
	cas_wifi_s2[131] = rd(s7_bar, 0x48);
	cas_wifi_s2[132] = s7_bhi ? rd(s7_bar, s7_bhi + 0x28) : 0xeeee;
	s7_rows();
}

// The module's poll hook, also called from its nested waits: the MSI sink every time, the words once a second, and a first
// SMMU fault once into the log.
static void s7_poll(void) {
	static uint64_t next;
	static bool fault_logged;
	s7_sink();
	const uint64_t now = s7_now_ms();
	if (now < next) return;
	next = now + 1000;
	s7_words();
	if (!fault_logged && cas_wifi_s2[121]) {
		fault_logged = true;
		s7_logf(3, "smmu fault: FSR %x FAR %x FSYNR0 %x CBFRSYNRA %x", cas_wifi_s2[121], cas_wifi_s2[122], rd(s7_cb, 0x68),
		    cas_wifi_s2[123]);
	}
}

// ---- control session: the transport the module's endpoint sends to, and requests into it -----------------------------------
static struct {uint64_t session, generation; uint32_t sequence, replied; int status;} ctl;
// Events wait here for the main loop (s7_send runs inside nw_wifi_step, where no request may be made); a full queue drops.
enum {kEvents = 8, kEventBytes = 2048};
static struct {uint32_t length; uint8_t bytes[kEventBytes];} events[kEvents];
static uint32_t events_head, events_tail, events_dropped;

// Called on the module's worker with each reply and event for the session; it only records.
static int s7_send(void *context, uint64_t session, const void *bytes, size_t length) {
	(void)context;
	struct nw_control_view view;
	if (session != ctl.session || cas_nw_control_decode(bytes, length, &view)) return NW_CONTROL_SEND_OK;
	ctl.generation = view.header.generation;
	if (view.header.kind == NW_CONTROL_REPLY) {ctl.status = view.header.status; ctl.replied = view.header.sequence; return NW_CONTROL_SEND_OK;}
	if (view.header.operation != NW_CONTROL_RX_EAPOL && view.header.operation != NW_CONTROL_EAPOL_STATUS)
		s7_logf(6, "control event %x status %d", view.header.operation, view.header.status);
	if (length > kEventBytes || events_head - events_tail == kEvents) {++events_dropped; return NW_CONTROL_SEND_OK;}
	events[events_head % kEvents].length = (uint32_t)length;
	memmove(events[events_head % kEvents].bytes, bytes, length);
	++events_head;
	return NW_CONTROL_SEND_OK;
}

static void s7_wake(void *context) {(void)context;}

static int s7_reader(void *context, void *to, size_t n) {memmove(to, context, n); return 0;}

static uint8_t request_bytes[1024];
static int s7_begin(struct nw_control_builder *b, unsigned operation) {
	return cas_nw_control_begin(b, request_bytes, sizeof request_bytes, NW_CONTROL_REQUEST, operation, ++ctl.sequence, ctl.session,
	    ctl.generation, 0);
}

static int s7_submit(const struct nw_control_builder *b) {
	return nw_wifi_control_receive(ctl.session, b->length, s7_reader, request_bytes);
}

static int s7_request(unsigned operation) {
	struct nw_control_builder b;
	if (s7_begin(&b, operation)) return NW_CONTROL_INVALID;
	return s7_submit(&b);
}

// Submits and runs the module until the reply (at most 3 s); events meanwhile are queued. The reply's status, or -1.
static int s7_call(const struct nw_control_builder *b) {
	const uint32_t sequence = ctl.sequence;
	const int rc = s7_submit(b);
	if (rc) return rc;
	for (const uint64_t end = s7_now_ms() + 3000; ctl.replied != sequence;) {
		if (s7_now_ms() > end) return -1;
		if (!nw_wifi_step()) IOSleep(1);
		s7_poll();
	}
	return ctl.status;
}

// ---- joins: WPA2-Personal, by this file over the session --------------------------------------------------------------
// The module's station interface (nw_wifi_connect / nw_wifi_scan / nw_wifi_disconnect: Settings through WifiNet.cpp, or
// cas-wifi-join below) turns into JOIN_REQUEST / SCAN_REQUEST / DISCONNECT_REQUEST events on the session, which this file
// serves as wpa_supplicant would. A join: a passive scan of the channel (cfg80211 forgets networks after 30 s), the
// strongest 2.4 GHz access point with the SSID (and BSSID, if given) whose RSN element offers CCMP and PSK (WifiWpa.c),
// AUTHENTICATE, ASSOCIATE, the 4-way handshake over RX_EAPOL / TX_EAPOL, SET_KEY (pairwise, group), SET_PORT and
// SET_OPERSTATE; the PMK is the request's password through PBKDF2, or its 64 hex digits as they are. A failure
// deauthenticates once and is reported (REPORT_RESULT), which ends the module's join; no retry here. While a local.toml
// network is built in and cas-wifi-only is 1 (the default), a join of any other SSID is refused. Scans are always passive.
// Steps: 34 associated, 35 keys in and the port open, 36 a data frame arrived since; -34 no access point to use or
// authentication/association failed, -35 the handshake failed or the link went down.
volatile uint32_t cas_wifi_user_requests;   // WifiNet.cpp: the wireless daemon joined, left or switched the radio
extern void nw_pbkdf2_sha1(const char *pass, size_t plen, const uint8_t *salt, size_t slen, unsigned iterations, uint8_t *out,
    size_t olen);
static struct cas_wpa wpa;
static uint8_t join_bssid[6], join_ssid[32];
static uint32_t join_freq, join_ssid_len, join_frames, join_base, join_logged, join_only = 1;
static bool joined, join_bad_key;
// A request of the station interface that came while this file waited for something else: the latest one, served from the
// main loop.
static uint8_t ui_bytes[kEventBytes], ui_work[kEventBytes];
static uint32_t ui_length;

static void s7_join_rx(const uint8_t *eth, size_t length) {
	++join_frames;
	if (join_logged < 8 && length >= 14) {
		++join_logged;
		s7_logf(6, "rx frame %u: %zu bytes type %02x%02x to %02x:%02x:%02x:%02x:%02x:%02x", join_frames, length, eth[12], eth[13],
		    eth[0], eth[1], eth[2], eth[3], eth[4], eth[5]);
	}
}
static void s7_join_done(int result) {s7_logf(6, "module: join result %d", result);}
static void s7_link_lost(int reason) {s7_logf(4, "module: link lost, reason %d", reason);}

static bool s7_pick(const uint8_t *want) {
	const int count = nw_wifi_bss_count();
	int best = -1, best_signal = -128;
	static struct nw_bss_info info;
	for (int i = 0; i < count; ++i) {
		if (nw_wifi_bss_get(i, &info) || info.ssid_len != join_ssid_len || memcmp(info.ssid, join_ssid, info.ssid_len)) continue;
		if (want && memcmp(info.bssid, want, 6)) continue;
		if (info.freq_mhz < 2400 || info.freq_mhz > 2500) continue;   // 2.4 GHz only for now
		if (info.signal_dbm > best_signal) {best = i; best_signal = info.signal_dbm;}
	}
	if (best < 0 || nw_wifi_bss_get(best, &info)) {s7_logf(3, "join: no 2.4 GHz access point with this SSID"); return false;}
	const uint8_t *rsn = 0;
	for (unsigned i = 0; i + 2 <= info.ie_len && i + 2u + info.ie[i + 1] <= info.ie_len; i += 2u + info.ie[i + 1])
		if (info.ie[i] == 48) {rsn = info.ie + i; break;}
	memcpy(join_bssid, info.bssid, 6);
	join_freq = info.freq_mhz;
	s7_logf(6, "join: %02x:%02x:%02x:%02x:%02x:%02x %u MHz %d dBm, rsn %u bytes", info.bssid[0], info.bssid[1], info.bssid[2],
	    info.bssid[3], info.bssid[4], info.bssid[5], info.freq_mhz, info.signal_dbm, rsn ? 2u + rsn[1] : 0u);
	if (!rsn || !cas_wpa_select(&wpa, rsn, 2u + rsn[1])) {s7_logf(3, "join: the access point offers no CCMP/PSK this file handles"); return false;}
	return true;
}

static bool s7_ui_operation(unsigned op) {
	return op == NW_CONTROL_JOIN_REQUEST || op == NW_CONTROL_DISCONNECT_REQUEST || op == NW_CONTROL_SCAN_REQUEST;
}

// The next queued event of the given operation within ms, or one that ends what is waited for (the link went down, a
// timeout, a new join or leave); others are dropped (s7_send logged them). Station interface requests are kept for the main
// loop (ui_bytes). Its view, or false.
static uint8_t event_copy[kEventBytes];
static bool s7_event(unsigned operation, unsigned ms, struct nw_control_view *view) {
	for (const uint64_t end = s7_now_ms() + ms; s7_now_ms() <= end;) {
		while (events_tail != events_head) {
			const uint32_t length = events[events_tail % kEvents].length;
			memmove(event_copy, events[events_tail % kEvents].bytes, length);
			++events_tail;
			if (cas_nw_control_decode(event_copy, length, view)) continue;
			const unsigned op = view->header.operation;
			if (s7_ui_operation(op)) {
				memmove(ui_bytes, event_copy, length);
				ui_length = length;
				if (op == NW_CONTROL_SCAN_REQUEST) continue;
				return true;
			}
			if (op == operation || op == NW_CONTROL_DISCONNECTED || op == NW_CONTROL_AUTH_TIMEOUT || op == NW_CONTROL_ASSOC_TIMEOUT)
				return true;
		}
		if (!ms) break;
		if (!nw_wifi_step()) IOSleep(1);
		s7_poll();
	}
	return false;
}

static void s7_deauth(void) {
	struct nw_control_builder b;
	if (s7_begin(&b, NW_CONTROL_DEAUTHENTICATE) || cas_nw_control_put(&b, NW_CONTROL_ATTR_BSSID, join_bssid, 6) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_REASON, 3)) return;
	s7_logf(6, "join: deauthenticate: %d", s7_call(&b));
}

// Ends the module's join or scan that this file could not do: status (NW_CONTROL_*) for the request of that operation.
static void s7_report(unsigned operation, int status) {
	struct nw_control_builder b;
	if (s7_begin(&b, NW_CONTROL_REPORT_RESULT) || cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_STATUS_CODE, (uint32_t)status) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_REASON, operation)) return;
	s7_logf(6, "report %x status %d: %d", operation, status, s7_call(&b));
}

static int s7_set_key(bool pairwise, uint32_t index, const uint8_t *key, const uint8_t *sequence) {
	struct nw_control_builder b;
	if (s7_begin(&b, NW_CONTROL_SET_KEY) || cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_CIPHER, kWpaCipherCcmp) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_KEY_FLAGS, pairwise ? NW_CONTROL_KEY_PAIRWISE : NW_CONTROL_KEY_DEFAULT_TX) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_KEY_INDEX, index) ||
	    (pairwise && cas_nw_control_put(&b, NW_CONTROL_ATTR_BSSID, join_bssid, 6)) ||
	    (sequence && cas_nw_control_put(&b, NW_CONTROL_ATTR_KEY_SEQUENCE, sequence, 6)) ||
	    cas_nw_control_put(&b, NW_CONTROL_ATTR_KEY, key, 16)) return NW_CONTROL_INVALID;
	return s7_call(&b);
}

static int s7_eapol(const uint8_t *frame, size_t length, bool encrypt) {
	struct nw_control_builder b;
	if (s7_begin(&b, NW_CONTROL_TX_EAPOL) || cas_nw_control_put(&b, NW_CONTROL_ATTR_BSSID, join_bssid, 6) ||
	    cas_nw_control_put(&b, NW_CONTROL_ATTR_EAPOL, frame, length) || cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_ETHERTYPE, 0x888e) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_NO_ENCRYPT, !encrypt)) return NW_CONTROL_INVALID;
	return s7_call(&b);
}

static int s7_port(unsigned operation, unsigned attribute) {
	struct nw_control_builder b;
	if (s7_begin(&b, operation) || cas_nw_control_put_u32(&b, attribute, 1)) return NW_CONTROL_INVALID;
	return s7_call(&b);
}

// One received EAPOL frame through WifiWpa.c, its answer sent and its keys installed. 1 when the keys went in, 0 to go on,
// -1 on failure.
static int s7_key_frame(const struct nw_control_view *view) {
	size_t length = 0, from_length = 0;
	const uint8_t *frame = cas_nw_control_get(view, NW_CONTROL_ATTR_EAPOL, &length);
	const uint8_t *from = cas_nw_control_get(view, NW_CONTROL_ATTR_BSSID, &from_length);
	if (!frame || from_length != 6 || memcmp(from, join_bssid, 6)) return 0;
	static uint8_t out[1024];
	uint8_t snonce[32];
	read_random(snonce, sizeof snonce);
	size_t out_length = 0;
	const enum cas_wpa_result r = cas_wpa_rx(&wpa, frame, length, snonce, out, sizeof out, &out_length);
	bzero(snonce, sizeof snonce);
	switch (r) {
	case CAS_WPA_IGNORED: return 0;
	case CAS_WPA_BAD_MIC:
		s7_logf(3, "join: key frame MIC wrong (wrong passphrase?)");
		if (wpa.ptk_ready && !wpa.installed) {join_bad_key = true; return -1;}
		return 0;
	case CAS_WPA_BAD_FRAME: s7_logf(3, "join: key frame refused (RSN element, nonce or GTK)"); return wpa.installed ? 0 : -1;
	case CAS_WPA_MSG2: s7_logf(6, "join: message 1 -> message 2: %d", s7_eapol(out, out_length, false)); return 0;
	case CAS_WPA_MSG4_AGAIN: s7_logf(6, "join: message 3 again -> message 4: %d", s7_eapol(out, out_length, false)); return 0;
	case CAS_WPA_GROUP_AGAIN: s7_logf(6, "join: group key again: %d", s7_eapol(out, out_length, true)); return 0;
	case CAS_WPA_GROUP: {
		const int sent = s7_eapol(out, out_length, true), key = s7_set_key(false, wpa.gtk_idx, wpa.gtk, wpa.gtk_rsc);
		s7_logf(6, "join: group rekey %u: sent %d key %d", wpa.gtk_idx, sent, key);
		return 0;
	}
	case CAS_WPA_MSG4: break;
	}
	const int sent = s7_eapol(out, out_length, false);
	// The keys go in once message 4 is out (its transmit status, at the latest after 300 ms), so it leaves unencrypted.
	struct nw_control_view status;
	const bool acked = sent == 0 && s7_event(NW_CONTROL_EAPOL_STATUS, 300, &status) && status.header.operation == NW_CONTROL_EAPOL_STATUS;
	const int ptk = s7_set_key(true, 0, wpa.ptk + 32, 0), gtk = s7_set_key(false, wpa.gtk_idx, wpa.gtk, wpa.gtk_rsc);
	wpa.installed = true;
	const int port = s7_port(NW_CONTROL_SET_PORT, NW_CONTROL_ATTR_AUTHORIZED);
	const int oper = s7_port(NW_CONTROL_SET_OPERSTATE, NW_CONTROL_ATTR_OPERSTATE);
	s7_logf(6, "join: message 3 -> message 4: %d (status %d), pairwise key %d, group key %u: %d, port %d, operstate %d", sent,
	    acked, ptk, wpa.gtk_idx, gtk, port, oper);
	return ptk || gtk || port ? -1 : 1;
}

// A passive scan (the given channels; none: every one), waited for at most ms. Its reply status, or -1.
static int s7_scan(const uint8_t *frequencies, size_t length, unsigned ms) {
	struct nw_control_builder b;
	if (s7_begin(&b, NW_CONTROL_SCAN) || (length && cas_nw_control_put(&b, NW_CONTROL_ATTR_SCAN_FREQUENCIES, frequencies, length)))
		return NW_CONTROL_INVALID;
	const int rc = s7_call(&b);
	struct nw_control_view view;
	if (!rc && ms && !(s7_event(NW_CONTROL_SCAN_DONE, ms, &view) && view.header.operation == NW_CONTROL_SCAN_DONE)) return -1;
	return rc;
}

// One join of join_ssid with wpa.pmk set: the NW_CONTROL status to report (0 once the port is open).
static int s7_join(const uint8_t *want, uint32_t frequency) {
	struct nw_wifi_status st;
	nw_wifi_status_get(&st);
	memcpy(wpa.own, st.mac, 6);
	joined = join_bad_key = false;
	uint8_t channel[4] = {(uint8_t)frequency, (uint8_t)(frequency >> 8), (uint8_t)(frequency >> 16), (uint8_t)(frequency >> 24)};
	const int scanned = s7_scan(channel, frequency ? 4 : 0, 8000);
	s7_logf(6, "join: scan of %u MHz: %d, %d networks", frequency, scanned, nw_wifi_bss_count());
	if (!s7_pick(want)) {s7_step(-34); return NW_CONTROL_NOT_FOUND;}
	memcpy(wpa.ap, join_bssid, 6);
	cas_wpa_reset(&wpa);
	struct nw_control_builder b;
	struct nw_control_view view;
	uint32_t code = 1;
	if (s7_begin(&b, NW_CONTROL_AUTHENTICATE) || cas_nw_control_put(&b, NW_CONTROL_ATTR_BSSID, join_bssid, 6) ||
	    cas_nw_control_put(&b, NW_CONTROL_ATTR_SSID, join_ssid, join_ssid_len) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_FREQUENCY, join_freq) || cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_AUTH_TYPE, 0) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_LOCAL_ONLY, 0)) {s7_step(-34); return NW_CONTROL_INVALID;}
	int rc = s7_call(&b);
	s7_logf(6, "join: authenticate: %d", rc);
	if (rc) {s7_step(-34); return rc < 0 ? NW_CONTROL_TIMED_OUT : rc;}
	size_t length = 0;
	const uint8_t *frame;
	if (!s7_event(NW_CONTROL_AUTH_FRAME, 5000, &view) || view.header.operation != NW_CONTROL_AUTH_FRAME ||
	    !(frame = cas_nw_control_get(&view, NW_CONTROL_ATTR_FRAME, &length)) || length < 30 || (code = frame[28] | frame[29] << 8)) {
		s7_logf(3, "join: authentication failed (event %x, status %u)", view.header.operation, code);
		s7_step(-34);
		return NW_CONTROL_TIMED_OUT;
	}
	if (s7_begin(&b, NW_CONTROL_ASSOCIATE) || cas_nw_control_put(&b, NW_CONTROL_ATTR_BSSID, join_bssid, 6) ||
	    cas_nw_control_put(&b, NW_CONTROL_ATTR_SSID, join_ssid, join_ssid_len) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_FREQUENCY, join_freq) ||
	    cas_nw_control_put(&b, NW_CONTROL_ATTR_IE, wpa.ie, wpa.ie_len) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_PAIRWISE_CIPHER, kWpaCipherCcmp) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_GROUP_CIPHER, kWpaCipherCcmp) ||
	    cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_AKM, kWpaAkmPsk) || cas_nw_control_put_u32(&b, NW_CONTROL_ATTR_MFP, 0)) {
		s7_deauth(); s7_step(-34); return NW_CONTROL_INVALID;
	}
	rc = s7_call(&b);
	s7_logf(6, "join: associate: %d", rc);
	code = 1;
	if (rc || !s7_event(NW_CONTROL_ASSOC_RESULT, 5000, &view) || view.header.operation != NW_CONTROL_ASSOC_RESULT ||
	    cas_nw_control_get_u32(&view, NW_CONTROL_ATTR_STATUS_CODE, &code) || code) {
		s7_logf(3, "join: association failed (event %x, status %u)", view.header.operation, code);
		s7_deauth(); s7_step(-34); return NW_CONTROL_TIMED_OUT;
	}
	s7_step(34);
	for (const uint64_t end = s7_now_ms() + 10000; s7_now_ms() <= end;) {
		if (!s7_event(NW_CONTROL_RX_EAPOL, (unsigned)(end - s7_now_ms()), &view)) break;
		if (view.header.operation != NW_CONTROL_RX_EAPOL) {s7_logf(3, "join: event %x during the handshake", view.header.operation); break;}
		const int r = s7_key_frame(&view);
		if (r > 0) {joined = true; s7_step(35); return NW_CONTROL_OK;}
		if (r < 0) break;
	}
	s7_logf(3, "join: handshake did not complete");
	s7_deauth(); s7_step(-35);
	return join_bad_key ? NW_CONTROL_AUTH_FAILED : NW_CONTROL_TIMED_OUT;
}

static int hex_digit(uint8_t c) {return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;}

// JOIN_REQUEST: SSID, PASSWORD (8..63 characters, or the PMK as 64 hex digits), optional FREQUENCY and BSSID.
static void s7_join_request(const struct nw_control_view *view) {
	size_t ssid_length = 0, password_length = 0, bssid_length = 0;
	const uint8_t *ssid = cas_nw_control_get(view, NW_CONTROL_ATTR_SSID, &ssid_length);
	const uint8_t *password = cas_nw_control_get(view, NW_CONTROL_ATTR_PASSWORD, &password_length);
	const uint8_t *bssid = cas_nw_control_get(view, NW_CONTROL_ATTR_BSSID, &bssid_length);
	uint32_t frequency = 0;
	cas_nw_control_get_u32(view, NW_CONTROL_ATTR_FREQUENCY, &frequency);
	s7_logf(6, "join request: ssid %zu bytes, key %zu bytes, %u MHz, bssid %s", ssid_length, password_length, frequency,
	    bssid_length == 6 ? "given" : "none");
	if (!ssid || !ssid_length || ssid_length > 32) {s7_report(NW_CONTROL_JOIN_REQUEST, NW_CONTROL_INVALID); return;}
	if (join_only && cas_wifi_join_ssid_len &&
	    (ssid_length != cas_wifi_join_ssid_len || memcmp(ssid, cas_wifi_join_ssid, ssid_length))) {
		s7_logf(4, "join request refused: not the network this build may join (cas-wifi-only)");
		s7_report(NW_CONTROL_JOIN_REQUEST, NW_CONTROL_UNSUPPORTED);
		return;
	}
	if (!password || password_length < 8 || password_length > 64) {
		s7_logf(4, "join request refused: only WPA2-Personal is handled");
		s7_report(NW_CONTROL_JOIN_REQUEST, NW_CONTROL_UNSUPPORTED);
		return;
	}
	memcpy(join_ssid, ssid, ssid_length);
	join_ssid_len = (uint32_t)ssid_length;
	bool raw = password_length == 64;
	for (unsigned i = 0; raw && i < 64; ++i) raw = hex_digit(password[i]) >= 0;
	if (raw) {
		for (unsigned i = 0; i < 32; ++i) wpa.pmk[i] = (uint8_t)(hex_digit(password[2 * i]) << 4 | hex_digit(password[2 * i + 1]));
	} else {
		char pass[64];
		memcpy(pass, password, password_length);
		nw_pbkdf2_sha1(pass, password_length, join_ssid, join_ssid_len, 4096, wpa.pmk, 32);
		bzero(pass, sizeof pass);
	}
	bzero((void *)password, password_length);   // ui_work
	uint8_t want[6];
	if (bssid_length == 6) memcpy(want, bssid, 6);
	const int status = s7_join(bssid_length == 6 ? want : 0, frequency);
	if (status) s7_report(NW_CONTROL_JOIN_REQUEST, status);
	else join_base = nw_wifi_stats.frames;
}

// The station interface's request kept in ui_bytes, if any.
static void s7_serve_ui(void) {
	if (!ui_length) return;
	const uint32_t length = ui_length;
	memmove(ui_work, ui_bytes, length);
	ui_length = 0;
	struct nw_control_view view;
	if (cas_nw_control_decode(ui_work, length, &view)) return;
	switch (view.header.operation) {
	case NW_CONTROL_JOIN_REQUEST: s7_join_request(&view); break;
	case NW_CONTROL_DISCONNECT_REQUEST:
		// The module closed and reopened the interface for it (the link is gone with that): nothing to send.
		s7_logf(6, "leave request (joined %d)", joined);
		if (joined) s7_step(-35);
		joined = false;
		break;
	case NW_CONTROL_SCAN_REQUEST: {
		size_t n = 0;
		const uint8_t *frequencies = cas_nw_control_get(&view, NW_CONTROL_ATTR_SCAN_FREQUENCIES, &n);
		uint8_t copy[128];
		if (n > sizeof copy) n = 0;
		if (n) memcpy(copy, frequencies, n);
		const int rc = s7_scan(copy, n, 0);   // passive, whatever SSID it named; SCAN_DONE goes to the module by itself
		static unsigned said;
		if (said++ < 16) s7_logf(6, "scan request (%zu channels): %d", n / 4, rc);
		if (rc) s7_report(NW_CONTROL_SCAN_REQUEST, rc < 0 ? NW_CONTROL_TIMED_OUT : rc);
		break;
	}
	}
	bzero(ui_work, length);
}

// From the main loop: the station interface's requests, and once joined, group rekeys and the link going down.
static void s7_serve(void) {
	struct nw_control_view view;
	for (;;) {
		const bool got = s7_event(NW_CONTROL_RX_EAPOL, 0, &view);
		if (ui_length) {s7_serve_ui(); continue;}
		if (!got) return;
		if (view.header.operation == NW_CONTROL_RX_EAPOL) {if (joined) s7_key_frame(&view); continue;}
		if (!joined) continue;
		uint32_t reason = 0;
		cas_nw_control_get_u32(&view, NW_CONTROL_ATTR_REASON, &reason);
		s7_logf(4, "join: link down (event %x reason %u)", view.header.operation, reason);
		joined = false;
		s7_step(-35);
	}
}

void cas_bt_snapshot(void);   // WifiProbe.c

// For WifiNet.cpp.
void cas_wifi_logf(int level, const char *format, ...) {
	char line[160];
	va_list ap;
	va_start(ap, format);
	vsnprintf(line, sizeof line, format, ap);
	va_end(ap);
	s7_log(level, line);
}
void cas_wifi_report_step(int step) {s7_step(step);}
extern void cas_wifi_net_start(const uint8_t mac[6]) __attribute__((weak_import));
extern void cas_wifi_net_join_keyed(void) __attribute__((weak_import));

// ---- the firmware's crash dump --------------------------------------------------------------------------------------------
static bool s7_in_window(uint64_t pa, uint64_t n) {return pa >= arena.pa && n <= arena.bytes && pa - arena.pa <= arena.bytes - n;}

static bool s7_has(const uint8_t *p, unsigned n, const char *word) {
	for (unsigned i = 0; i < n; ++i) {
		unsigned k = 0;
		while (word[k] && i + k < n && p[i + k] == (uint8_t)word[k]) ++k;
		if (!word[k]) return true;
	}
	return false;
}

static bool s7_report_like(const uint8_t *p, unsigned n) {
	static const char *const words[] = {"ssert", "rror", "RROR", "xcept", "XCEPT", "atal", "ATAL", "rash", "ault", "bort",
	    "anic", "ERR", "PC=", "pc=", "LR=", ".c:", ".cpp"};
	if (s7_has(p, n, "%")) return false;
	for (unsigned i = 0; i < sizeof words / sizeof *words; ++i) if (s7_has(p, n, words[i])) return true;
	return false;
}

static void s7_rddm(void) {
	const uint32_t bhie = rd(s7_bar, 0x2c);
	if (!s7_bhi || bhie < 0x40 || bhie > 0x3000 || (bhie & 3)) {s7_logf(3, "rddm: bhie offset %x", bhie); return;}
	uint32_t status = 0;
	for (unsigned i = 0; i < 100; ++i) {
		status = rd(s7_bar, bhie + 0x78);
		if ((status >> 30) >= 2) break;
		IOSleep(50);
	}
	const uint64_t table = (uint64_t)rd(s7_bar, bhie + 0x64) << 32 | rd(s7_bar, bhie + 0x60);
	const uint32_t size = rd(s7_bar, bhie + 0x68);
	s7_logf(3, "rddm: rxvec status %x table %llx +%x, bhi errcode %x errdbg %x %x %x", status, (unsigned long long)table,
	    size, rd(s7_bar, s7_bhi + 0x30), rd(s7_bar, s7_bhi + 0x34), rd(s7_bar, s7_bhi + 0x38), rd(s7_bar, s7_bhi + 0x3c));
	if (!size || size % 16 || size > 4096 || !s7_in_window(table, size)) return;
	const volatile uint64_t *vec = (const volatile uint64_t *)(arena.va + (table - arena.pa));
	unsigned logged = 0, first = 0;
	uint32_t strings = 0;
	for (unsigned e = 0; e < size / 16; ++e) {
		const uint64_t pa = vec[2 * e], n = vec[2 * e + 1];
		if (e < 16) s7_logf(6, "rddm seg %u: %llx +%llx", e, (unsigned long long)pa, (unsigned long long)n);
		if (pa == table || !s7_in_window(pa, n)) continue;
		const uint8_t *p = arena.va + (pa - arena.pa);
		if (e == 0) s7_logf(6, "rddm seg 0: %08x %08x %08x %08x %08x %08x %08x %08x", ((const uint32_t *)p)[0],
		    ((const uint32_t *)p)[1], ((const uint32_t *)p)[2], ((const uint32_t *)p)[3], ((const uint32_t *)p)[4],
		    ((const uint32_t *)p)[5], ((const uint32_t *)p)[6], ((const uint32_t *)p)[7]);
		uint32_t run = 0;
		for (uint64_t k = 0; k <= n; ++k) {
			const uint8_t c = k < n ? p[k] : 0;
			if (c >= 0x20 && c < 0x7f) {++run; continue;}
			if (run >= 8) {
				++strings;
				const uint8_t *at = p + k - run;
				const bool show = (e == 0 && first < 8) || (logged < 90 && s7_report_like(at, run));
				if (show) {
					char text[100];
					const unsigned m = run < sizeof text - 1 ? run : sizeof text - 1;
					for (unsigned i = 0; i < m; ++i) text[i] = (char)at[i];
					text[m] = 0;
					s7_logf(3, "rddm %u+%llx: %s", e, (unsigned long long)(k - run), text);
					if (e == 0 && first < 8) ++first; else ++logged;
				}
			}
			run = 0;
		}
	}
	s7_logf(6, "rddm: %u strings, %u shown", strings, logged + first);
}

static void s7_list_networks(void) {
	const int count = nw_wifi_bss_count();
	s7_logf(6, "scan: %d networks", count);
	for (int i = 0; i < count && i < 40; ++i) {
		struct nw_bss_info info;
		if (nw_wifi_bss_get(i, &info)) continue;
		char ssid[33];
		unsigned n = info.ssid_len < 32 ? info.ssid_len : 32;
		for (unsigned k = 0; k < n; ++k) ssid[k] = info.ssid[k] >= 0x20 && info.ssid[k] < 0x7f ? (char)info.ssid[k] : '?';
		ssid[n] = 0;
		s7_logf(6, "bss %02x:%02x:%02x:%02x:%02x:%02x %u MHz %d dBm '%s'", info.bssid[0], info.bssid[1], info.bssid[2],
		    info.bssid[3], info.bssid[4], info.bssid[5], info.freq_mhz, info.signal_dbm, ssid);
	}
}

void cas_wifi_ath11k(vm_offset_t bar, vm_offset_t conf, vm_offset_t dma, uint64_t dma_pa, uint32_t dma_bytes, vm_offset_t cb,
    vm_offset_t frsyn) {
	static const struct lx_platform plat = {
		.now_ms = s7_now_ms, .sleep_ms = s7_sleep, .poll = s7_poll, .log = s7_log, .halt = s7_halt, .alloc = s7_alloc,
		.free = s7_free, .dma_alloc = s7_dma_alloc, .dma_free = s7_dma_free, .dma_map = s7_dma_map, .dma_sync = s7_dma_sync,
		.fw_get = s7_fw_get, .now_ns = s7_now_ns, .busy_delay_us = s7_delay,
	};
	static struct nw_board board;
	s7_start_ms = s7_now_ms();
	s7_bar = bar; s7_conf = conf; s7_cb = cb; s7_frsyn = frsyn;
	s7_bhi = rd(bar, 0x28);
	if (s7_bhi < 0x40 || s7_bhi > 0x3000 || (s7_bhi & 3)) s7_bhi = 0;
	// The arena starts at the window's (2 MiB aligned) start, so offsets aligned in it are aligned physically; the sink is the
	// window's last page. The window is zeroed here, once.
	bzero((void *)dma, dma_bytes);
	arena.va = (uint8_t *)dma; arena.pa = dma_pa; arena.bytes = dma_bytes - kSinkBytes;
	arena.b[0] = (struct s7_block){0, arena.bytes, 0}; arena.count = 1;
	if (!find_caps()) {s7_logf(3, "no PCIe or MSI capability: %x", cas_wifi_s2[134]); s7_step(-31); return;}
	board.bar = (void *)bar; board.bar_len = 0x100000; board.device_id = (uint16_t)(rd(conf, 0) >> 16);
	board.msi_cap = (uint16_t)s7_msi_cap; board.irq_base = 1000;
	board.cfg_read = s7_cfg_read; board.cfg_write = s7_cfg_write; board.msi_target = s7_msi_target;
	board.map_phys = s7_map_phys;
	// The station address: this phone keeps its own in NV storage (the cnss node's use-nv-mac), not in the chip's OTP, so the
	// firmware reports zero and ath11k would register 00:00:00:00:00:00, which the interface refuses (-EADDRNOTAVAIL).
	// cas-wifi-mac=0x<12 hex digits> sets one; the default is a fixed locally administered address. The multicast bit is cleared.
	uint64_t mac = 0x02ca5a000001ull;
	PE_parse_boot_argn("cas-wifi-mac", &mac, sizeof(mac));
	if (!(mac & 0xffffffffffffull)) mac = 0x02ca5a000001ull;
	for (int i = 0; i < 6; i++) board.mac[i] = (uint8_t)(mac >> (40 - 8 * i));
	board.mac[0] &= 0xfe;
	s7_logf(6, "board: endpoint %x, pcie cap %x, msi cap %x, bhi %x, window %llx +%u MiB, firmware %u/%u/%u bytes",
	    rd(conf, 0), s7_pcie_cap, s7_msi_cap, s7_bhi, (unsigned long long)dma_pa, dma_bytes >> 20, cas_qca6390_fw_size,
	    cas_qca6390_m3_size, cas_qca6390_bdf_size);
	s7_words();
	s7_step(30);

	static const struct nw_control_transport transport = {.send = s7_send, .wake = s7_wake};
	const int t = nw_wifi_control_transport_set(&transport);
	if (t) {s7_logf(3, "control transport: %d", t); s7_step(-31); return;}

	cas_wifi_step = 131;
	s7_rows();
	const int r = nw_wifi_start(&plat, &board);
	s7_words();
	if (r) {s7_logf(3, "nw_wifi_start: %d", r); s7_step(-31); for (;;) {IOSleep(1000); s7_poll();}}
	cas_ath11k_debug_mask = 0x60;                                              // ATH11K_DBG_BOOT | ATH11K_DBG_QMI
	arena.started = true;
	s7_step(31);

	unsigned scan = 0, dma_max = 0, join = 0, net = 0;
	PE_parse_boot_argn("cas-wifi-scan", &scan, sizeof(scan));
	PE_parse_boot_argn("cas-wifi-join", &join, sizeof(join));
	PE_parse_boot_argn("cas-wifi-net", &net, sizeof(net));
	PE_parse_boot_argn("cas-wifi-only", &join_only, sizeof(join_only));
	if (join && !cas_wifi_join_ssid_len) {s7_logf(4, "cas-wifi-join: this build has no network (local.toml [cas] wifi_join)"); join = 0;}
	if (net && !cas_wifi_net_start) {s7_logf(4, "cas-wifi-net: this kernel has no WifiNet.cpp"); net = 0;}
	if (join || net) scan = 1;
	static const struct nw_wifi_events wifi_events = {.connect_done = s7_join_done, .link_lost = s7_link_lost, .rx = s7_join_rx};
	nw_wifi_set_events(&wifi_events);   // WifiNet.cpp puts its own in
	if (PE_parse_boot_argn("cas-wifi-dma-max", &dma_max, sizeof(dma_max)) && dma_max && dma_max < (1u << 20))
		arena.cap = dma_max << 10;
	bool dumped = false;
	// The scan: attach, INFO (which activates the session and returns its generation), then SCAN with that generation. A
	// stale reply is retried with the generation it carries, at most 3 times.
	enum {kIdle, kInfo, kScan, kWaiting, kFailed} phase = kIdle;
	uint64_t registered = 0, powered = 0, next_report = 0;
	uint32_t scans_before = 0, waiting_for = 0;
	unsigned retries = 0, join_attempts = 0;
	uint64_t next_join = 0;
	bool listed = false, first_frame = false;
	for (;;) {
		const int busy = nw_wifi_step();
		s7_poll();
		const uint64_t now = s7_now_ms();
		if (!dumped && s7_bhi && rd(s7_bar, s7_bhi + 0x28) == 3) {dumped = true; s7_logf(3, "firmware in RDDM"); s7_rddm();}
		if (!registered && nw_wifi_stats.stage >= 4) {
			registered = now;
			struct nw_wifi_status st;
			nw_wifi_status_get(&st);
			s7_logf(6, "radio registered: mac %02x:%02x:%02x:%02x:%02x:%02x channels %u", st.mac[0], st.mac[1], st.mac[2],
			    st.mac[3], st.mac[4], st.mac[5], st.channels);
			s7_words();
			s7_step(32);
			if (net) cas_wifi_net_start(st.mac);   // en0; its steps are 37 to 40
		}
		if (scan == 1 && registered && !powered && now >= registered + 2000) {
			powered = now;
			nw_wifi_power(1);
			s7_logf(6, "radio on asked");
		}
		if (powered && phase == kIdle && now >= powered + 3000) {
			scans_before = nw_wifi_stats.scans;
			int rc = nw_wifi_control_attach(&ctl.session);
			if (!rc) {rc = s7_request(NW_CONTROL_INFO); waiting_for = ctl.sequence;}
			s7_logf(6, "control session %llx: %d", (unsigned long long)ctl.session, rc);
			phase = rc ? kFailed : kInfo;
			if (rc) s7_step(-33);
		}
		if ((phase == kInfo || phase == kScan) && ctl.replied == waiting_for) {
			const bool stale = ctl.status == NW_CONTROL_STALE && retries < 3;
			if (phase == kScan && !stale) {
				s7_logf(6, "scan reply: %d", ctl.status);
				phase = ctl.status ? kFailed : kWaiting;
				if (ctl.status) s7_step(-33);
			} else {
				if (phase == kScan) ++retries;
				else s7_logf(6, "info reply: %d generation %llu", ctl.status, (unsigned long long)ctl.generation);
				const int rc = s7_request(NW_CONTROL_SCAN);
				waiting_for = ctl.sequence;
				phase = rc ? kFailed : kScan;
				if (rc) {s7_logf(3, "scan request: %d", rc); s7_step(-33);}
			}
		}
		if (phase == kWaiting && !listed && nw_wifi_stats.scans != scans_before) {
			listed = true;
			s7_words();
			s7_list_networks();
			s7_step(33);
			if (join) next_join = now;
		}
		if (phase == kWaiting) s7_serve();
		// cas-wifi-join: the built-in network through the module's join, as Settings would ask for it; at most 3 tries, 20 s
		// apart, and none once the wireless daemon asked for anything itself.
		if (next_join && now >= next_join && !joined && join_attempts < 3 && !cas_wifi_user_requests) {
			struct nw_wifi_status st;
			nw_wifi_status_get(&st);
			if (st.state < NW_STA_AUTH) {
				char pmk[65];
				static const char digits[] = "0123456789abcdef";
				for (unsigned i = 0; i < 32; ++i) {pmk[2 * i] = digits[cas_wifi_join_pmk[i] >> 4]; pmk[2 * i + 1] = digits[cas_wifi_join_pmk[i] & 15];}
				pmk[64] = 0;
				if (cas_wifi_net_join_keyed) cas_wifi_net_join_keyed();   // what the wireless daemon reads as the auth type
				const int rc = nw_wifi_connect(cas_wifi_join_ssid, cas_wifi_join_ssid_len, 0, pmk, 64);
				bzero(pmk, sizeof pmk);
				s7_logf(6, "cas-wifi-join: attempt %u: %d", ++join_attempts, rc);
			}
			next_join = now + 20000;
		}
		if (joined && !first_frame && nw_wifi_stats.frames != join_base) {first_frame = true; s7_step(36);}
		// WifiProbe.c: the Bluetooth side's clocks, pins and UART, read once at the first frame, while the log's first 64 lines
		// (kept, never overwritten) still have room: a line at the first status report is long gone by the time the log is read.
		static bool bt0;
		if (first_frame && !bt0) {bt0 = true; cas_bt_snapshot();}
		if (now >= next_report) {
			next_report = now + 30000;
			s7_logf(6, "status: stage %u err %d frames %u/%u dma %u/%u KiB fails %u msi %u/%x fsr %x stack %u depth %u",
			    nw_wifi_stats.stage, nw_wifi_stats.last_err, nw_wifi_stats.frames, join_frames, arena.in_use / 1024, arena.peak / 1024,
			    arena.fails, cas_wifi_s2[120], cas_wifi_s2[133], cas_wifi_s2[121], (uint32_t)cas_nw_stack_peak,
			    (uint32_t)cas_nw_depth_peak);
		}
		if (!busy) IOSleep(1);
	}
}
#endif
