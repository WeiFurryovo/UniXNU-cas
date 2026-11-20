// SPDX-License-Identifier: MIT
// Diagnostic log on UFS (boot argument sheng-log=1), so a run can be read back instead of photographed: every 2 s the banner's
// rows, the Wi-Fi probe's state and the tail of the kernel message buffer go to the last 32 MiB of userdata through NativeUfs's
// log window (native_ufs_log_*, absolute LBA 0x3b497fb..0x3b4b7fa on this 8 GB/256 GB board, clear of the Data store window
// that ends at 0x3b0b7fa). Only that window is written; NativeUfs also admits the 256 MiB export region below it, which this
// writer never touches. scripts/read-cas-log.py reads it back through TWRP.
//
// Window layout (4096-byte blocks; header version 7: 176 Wi-Fi words and the Wi-Fi line count, 6 the words alone, 5 had 144,
// 4 112, 3 80, 2 64): 0 the header and the rows, 1..32 the newest 128 KiB of the message buffer, NULs dropped, 33..40
// WifiAth11k.c's lines (cas-wifi=7; 256 slots of 128 bytes, each "<sequence> <ms> <level> <text>").
// The message blocks are written first and the header last, then a cache flush, so a header always describes blocks that
// are on the medium. Each boot starts over at sequence 1.
#include <stdint.h>
#include <stddef.h>

extern int PE_parse_boot_argn(const char *name, void *value, int size);
extern int kernel_thread_start(void (*entry)(void *, int), void *argument, void **thread);
extern void thread_deallocate(void *thread);
extern void IOSleep(unsigned milliseconds);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
extern void *memset(void *, int, size_t);
extern void *memcpy(void *, const void *, size_t);
extern int strcmp(const char *, const char *);
extern int native_ufs_log_open(uint64_t *, uint64_t *, const char **) __attribute__((weak_import));
extern int native_ufs_log_write(uint64_t, uint32_t, const void *) __attribute__((weak_import));
extern int native_ufs_log_sync(void) __attribute__((weak_import));

extern char boot_progress_ext[11][48];
extern char cas_wifi_short[3][48];
extern volatile int32_t cas_wifi_step;
extern volatile uint32_t cas_wifi_state[32];
extern volatile uint32_t cas_wifi_s2[176];
extern char cas_wifi_lines[256][128];
extern volatile uint32_t cas_wifi_line_seq;

// The kernel message buffer (bsd/sys/msgbuf.h); only these leading fields are read.
struct cas_log_msgbuf {int msg_magic, msg_size, msg_bufx, msg_bufr; char *msg_bufc;};
extern struct cas_log_msgbuf *msgbufp;

enum {kBlock = 4096, kMsgFirst = 1, kMsgBlocks = 32, kLineFirst = 33, kLineBlocks = 8};

struct cas_log_header {
	char magic[8];                  // "CASLOG01"
	uint32_t version, sequence;     // 1; rounds written this boot
	uint64_t uptime_ns, first_lba;  // at this round; the window's absolute LBA
	uint32_t msg_bytes, wifi_step;
	uint32_t wifi_state[32], wifi_s2[176];
	char rows[11][48], wifi_rows[3][48];
	uint32_t wifi_lines;            // lines WifiAth11k.c has logged (version 7)
};
_Static_assert(sizeof(struct cas_log_header) <= kBlock, "header block");
_Static_assert(__builtin_offsetof(struct cas_log_header, rows) == 872, "scripts/read-cas-log.py's HEADER");
_Static_assert(__builtin_offsetof(struct cas_log_header, wifi_lines) == 1544, "scripts/read-cas-log.py's line count");
_Static_assert(sizeof(cas_wifi_lines) == kLineBlocks * kBlock, "the line blocks");

// The banner's state for read-back: 1 waiting for the root layout, 2 writing, 3 the window was refused, 4 a write failed.
volatile uint32_t cas_log_state;
static uint8_t cas_log_buffer[(kLineFirst + kLineBlocks) * kBlock] __attribute__((aligned(kBlock)));

// The newest bytes of the ring, not the oldest: the buffer is larger than the 128 KiB kept, and a hang's last seconds are
// what this log is for.
static uint32_t
copy_msgbuf(uint8_t *out)
{
	const uint32_t cap = kMsgBlocks * kBlock;
	struct cas_log_msgbuf *m = msgbufp;
	uint32_t n = 0;

	memset(out, 0, cap);
	if (!m || !m->msg_bufc || m->msg_size <= 0) {
		return 0;
	}
	const uint32_t size = (uint32_t)m->msg_size, keep = size < cap ? size : cap;
	uint32_t x = (uint32_t)m->msg_bufx;
	if (x >= size) {
		x = 0;
	}
	const uint32_t start = (x + size - keep) % size;
	for (uint32_t i = 0; i < keep; i++) {
		char c = m->msg_bufc[(start + i) % size];
		if (c) {
			out[n++] = (uint8_t)c;
		}
	}
	return n;
}

static void
cas_log_writer(void *argument, int result)
{
	uint64_t first = 0, blocks = 0, now;
	const char *why = "";
	uint32_t sequence = 0;

	(void)argument; (void)result;
	cas_log_state = 1;
	// The window exists once NativeUfs has read the root layout; until then the open is refused with "no root layout".
	while (!native_ufs_log_open(&first, &blocks, &why)) {
		if (strcmp(why, "no root layout")) {
			cas_log_state = 3;
			return;
		}
		IOSleep(1000);
	}
	if (blocks < kLineFirst + kLineBlocks) {
		cas_log_state = 3;
		return;
	}
	cas_log_state = 2;
	for (;;) {
		struct cas_log_header *h = (struct cas_log_header *)cas_log_buffer;
		uint32_t msg = copy_msgbuf(cas_log_buffer + kMsgFirst * kBlock);

		memset(h, 0, kBlock);
		memcpy(h->magic, "CASLOG01", 8);
		h->version = 7;
		h->sequence = ++sequence;
		absolutetime_to_nanoseconds(mach_absolute_time(), &now);
		h->uptime_ns = now;
		h->first_lba = first;
		h->msg_bytes = msg;
		h->wifi_step = (uint32_t)cas_wifi_step;
		for (unsigned i = 0; i < 32; i++) {
			h->wifi_state[i] = cas_wifi_state[i];
		}
		for (unsigned i = 0; i < 176; i++) {
			h->wifi_s2[i] = cas_wifi_s2[i];
		}
		memcpy(h->rows, boot_progress_ext, sizeof(h->rows));
		memcpy(h->wifi_rows, cas_wifi_short, sizeof(h->wifi_rows));
		h->wifi_lines = cas_wifi_line_seq;
		memcpy(cas_log_buffer + kLineFirst * kBlock, cas_wifi_lines, sizeof(cas_wifi_lines));
		if (!native_ufs_log_write(kMsgFirst, kMsgBlocks + kLineBlocks, cas_log_buffer + kMsgFirst * kBlock) ||
		    !native_ufs_log_write(0, 1, cas_log_buffer) || !native_ufs_log_sync()) {
			cas_log_state = 4;
			return;
		}
		IOSleep(2000);
	}
}

void
cas_log_start(void)
{
	static int started;
	uint32_t mode = 0;
	void *thread = NULL;

	if (started || !PE_parse_boot_argn("sheng-log", &mode, sizeof(mode)) || mode != 1 || !&native_ufs_log_open ||
	    !&native_ufs_log_write || !&native_ufs_log_sync) {
		return;
	}
	started = 1;
	if (kernel_thread_start(cas_log_writer, NULL, &thread) == 0) {
		thread_deallocate(thread);
	}
}
