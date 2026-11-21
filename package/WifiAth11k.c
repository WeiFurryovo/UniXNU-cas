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
//    installs one before nw_wifi_start. Its sessions are what wpa_supplicant would hold; this file holds one only to scan.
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
// Words (cas_wifi_s2, stage 6's range): 112 the module's stage, 113 its last error, 114 scans, 115 networks seen, 116 frames,
// 117 DMA KiB in use, 118 the most in use, 119 failed DMA allocations, 120 MSI words taken, 121 the bank's FSR, 122 FAR,
// 123 CBFRSYNRA, 124 the module's stack peak (bytes), 125 its dispatcher depth peak, 126/127 what its dispatcher runs (kind,
// the ms it started), 128 lines logged, 129 lines repeated, 130 firmware files served | asked << 16, 131 MHISTATUS, 132 BHI
// EXECENV, 133 the MSI vectors seen (bit n: data 0x100 + n), 134 the PCIe capability | MSI capability << 16.
//   W7 s<step> n<module stage> e<error> b<networks> f<frames>
//   DMA u<KiB> p<peak KiB> x<fails> m<MSI words> v<vectors>
//   MMU f<FSR> a<FAR> k<stack> x<EE> s<MHISTATUS>
// Steps: 30 the board is up, 31 the module started (ath11k probed, MHI powered up), 32 the radio is registered (module stage
// 4), 33 a scan finished. -30 this build has no module, -31 the module did not start (word 113), -32 the module stopped
// itself (its BUG path), -33 the scan was refused (the control status is logged).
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

extern char cas_wifi_short[3][48];
extern volatile int32_t cas_wifi_step;
extern volatile uint32_t cas_wifi_s2[176];

enum {kLines = 256, kLineBytes = 128, kLinesKept = 64};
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

// The module's own counters, under the names scripts/build-ath11k-wifi.py gives them.
extern unsigned long cas_nw_stack_peak __asm__("_nwk_lx_stack_peak");
extern unsigned long cas_nw_depth_peak __asm__("_nwk_lx_depth_peak");
extern unsigned int cas_ath11k_debug_mask __asm__("_nwk_ath11k_debug_mask");
extern int cas_nw_control_begin(struct nw_control_builder *builder, void *buffer, size_t capacity, unsigned kind,
    unsigned operation, uint32_t sequence, uint64_t session, uint64_t generation, int status) __asm__("_nwk_nw_control_begin");
extern int cas_nw_control_decode(const void *bytes, size_t length, struct nw_control_view *view)
    __asm__("_nwk_nw_control_decode");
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
	const uint32_t seq = cas_wifi_line_seq, slot = seq < kLinesKept ? seq : kLinesKept + (seq - kLinesKept) % (kLines - kLinesKept);
	snprintf(cas_wifi_lines[slot], kLineBytes, "%u %u %d %s", seq, (uint32_t)(s7_now_ms() - s7_start_ms), level, line);
	cas_wifi_line_seq = seq + 1;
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

// Called on the module's worker with each reply and event for the session; it only records.
static int s7_send(void *context, uint64_t session, const void *bytes, size_t length) {
	(void)context;
	struct nw_control_view view;
	if (session != ctl.session || cas_nw_control_decode(bytes, length, &view)) return NW_CONTROL_SEND_OK;
	ctl.generation = view.header.generation;
	if (view.header.kind == NW_CONTROL_REPLY) {ctl.status = view.header.status; ctl.replied = view.header.sequence;}
	else s7_logf(6, "control event %x status %d", view.header.operation, view.header.status);
	return NW_CONTROL_SEND_OK;
}

static void s7_wake(void *context) {(void)context;}

static int s7_reader(void *context, void *to, size_t n) {memmove(to, context, n); return 0;}

static int s7_request(unsigned operation) {
	uint8_t bytes[64];
	struct nw_control_builder b;
	if (cas_nw_control_begin(&b, bytes, sizeof bytes, NW_CONTROL_REQUEST, operation, ++ctl.sequence, ctl.session,
	    ctl.generation, 0)) return NW_CONTROL_INVALID;
	return nw_wifi_control_receive(ctl.session, b.length, s7_reader, bytes);
}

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

	unsigned scan = 0, dma_max = 0;
	PE_parse_boot_argn("cas-wifi-scan", &scan, sizeof(scan));
	if (PE_parse_boot_argn("cas-wifi-dma-max", &dma_max, sizeof(dma_max)) && dma_max && dma_max < (1u << 20))
		arena.cap = dma_max << 10;
	bool dumped = false;
	// The scan: attach, INFO (which activates the session and returns its generation), then SCAN with that generation. A
	// stale reply is retried with the generation it carries, at most 3 times.
	enum {kIdle, kInfo, kScan, kWaiting, kFailed} phase = kIdle;
	uint64_t registered = 0, powered = 0, next_report = 0;
	uint32_t scans_before = 0, waiting_for = 0;
	unsigned retries = 0;
	bool listed = false;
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
		}
		if (now >= next_report) {
			next_report = now + 30000;
			s7_logf(6, "status: stage %u err %d frames %u dma %u/%u KiB fails %u msi %u/%x fsr %x stack %u depth %u",
			    nw_wifi_stats.stage, nw_wifi_stats.last_err, nw_wifi_stats.frames, arena.in_use / 1024, arena.peak / 1024,
			    arena.fails, cas_wifi_s2[120], cas_wifi_s2[133], cas_wifi_s2[121], (uint32_t)cas_nw_stack_peak,
			    (uint32_t)cas_nw_depth_peak);
		}
		if (!busy) IOSleep(1);
	}
}
#endif
