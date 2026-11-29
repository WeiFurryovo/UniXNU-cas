// SPDX-License-Identifier: MIT
// From peter8889/UniXNU-ishtar@65592496e814ede46cc89721ee792b31912d38bd package/BootProgressMin.c, plus the
// scan-out hand-over GopFramebuffer's board probe calls (boot_progress_prepare_scanout and its companions, at the end).
/*
 * Minimal boot progress observer for the ishtar bring-up.
 *
 * kits/sheng/BootProgress.c is a full monitor: it reads the counters of the UFS, Virtio block,
 * ADSP, touch, GPU and cpufreq components directly, and only three of those reads are weak.
 * Linking it therefore needs every one of those components built; on a reduced config the link
 * stops on 118 undefined symbols, which is why CONFIG_XNU_BOOT_PROGRESS has always been off.
 *
 * This file implements the same thirteen entry points that zzz-boot-progress.patch calls, with
 * no dependency outside the kernel image. It draws into the frame buffer video_console already
 * mapped and keeps the history in static storage, so it links into any config.
 *
 * Design rules, in order of importance:
 *   1. Never fault. Every pointer that comes from the kernel is probe-translated with AT S1E1R
 *      before it is read, and every frame buffer store is bounded by the geometry the console
 *      reported. A diagnostic that faults turns a hang into a hang with no output.
 *   2. Never write more pixels than needed. One completed log line repaints one row band; the
 *      panel repaints only when its text or colour actually changes.
 *   3. Never swallow the console unless there is a screen to put it on: boot_progress_active()
 *      stays false until a frame buffer has been validated, so a machine where the bind fails
 *      boots exactly as it does today.
 */
#include <stdint.h>
#include <stddef.h>

#include "Font.h"                       /* GLYPH_FONT: 96 glyphs, 5x12, packed in a uint64_t */

/* Text buffer width. The visible column count comes from the panel geometry and is clamped to
 * this; 60 columns is what a 1440x3200 panel gives at scale 4. */
#define BP_MAX_COLS     79
#define BP_MAX_ROWS     64
/* Twenty rows were not enough: a burst of console output evicted the pre-bind stages, which are
 * the ones that cannot be recovered any other way. Forty rows cost nothing extra per line - a
 * completed line still repaints one row band - and they fit a 1440x3200 panel at scale 4 (49 of
 * the 57 available rows). */
#define BP_LOG_LINES    40
#define BP_PANEL_LINES   6

/* Colours, 0x00RRGGBB. */
#define BP_BLACK   0x00000000u
#define BP_WHITE   0x00FFFFFFu
#define BP_GREY    0x00C8C8C8u
#define BP_AMBER   0x00FFC000u
#define BP_GREEN   0x0040FF80u
#define BP_RED     0x00FF5050u
#define BP_BLUE    0x0060B0FFu
#define BP_INK     0x00101010u

/* AT S1E1R with PAR_EL1.F clear means the current translation regime maps the address. It is a
 * hardware query only: no table edit, no mapping, no exception. Used here for the same reason
 * the panic screen uses it - the frame buffer's physical address is a kernel virtual address
 * only while the bootstrap identity map sits in TTBR0, and heap strings are not always mapped. */
static int
bp_translated(uintptr_t address)
{
#if defined(__aarch64__)
	uint64_t par;

	__asm__ volatile ("at s1e1r, %1; isb; mrs %0, par_el1" : "=r" (par) : "r" (address) : "memory");
	return (par & 1u) == 0;
#else
	(void) address;
	return 1;
#endif
}

/* Kernel virtual addresses only, and only when the page is actually present. */
static int
bp_readable(const void *pointer)
{
	uintptr_t address = (uintptr_t) pointer;

	if (address < 0xffff000000000000ull) {
		return 0;
	}
	return bp_translated(address);
}

/* arm_vm_init() installs the physical aperture; until then the variable is zero. Reading it is
 * always safe - it lives in the kernel image - so this needs no probe. */
extern const uint64_t physmap_base;

static const uint64_t bp_font[] = GLYPH_FONT;

static struct {
	volatile uint32_t *fb;
	unsigned width;                 /* pixels */
	unsigned height;                /* pixels */
	unsigned stride;                /* bytes per scan line */
	unsigned scale;
	unsigned cols;
	unsigned rows;
	unsigned bound;                 /* frame buffer validated, rendering allowed */
	unsigned painted;               /* at least one full flush has happened */
	unsigned handed_over;           /* the display owns the scan-out buffer: never draw again */
	char     model[BP_MAX_ROWS][BP_MAX_COLS + 1];
	uint32_t model_fg[BP_MAX_ROWS];
	uint32_t model_bg[BP_MAX_ROWS];
	char     shown[BP_MAX_ROWS][BP_MAX_COLS + 1];
	uint32_t shown_fg[BP_MAX_ROWS];
	uint32_t shown_bg[BP_MAX_ROWS];
} g_screen;

static struct {
	unsigned initialized;
	unsigned start_seen;
	unsigned stages;
	unsigned long long irqs;
	unsigned long long faults;
	unsigned long long breakpoints;
	char     log[BP_LOG_LINES][BP_MAX_COLS + 1];
	unsigned log_number[BP_LOG_LINES];
	unsigned log_row;               /* slot the next character goes into */
	unsigned log_count;             /* lines completed, also the number of the current line */
	unsigned line_dirty;            /* the current slot holds at least one character */
	char     last[BP_MAX_COLS + 1];
	char     process[BP_MAX_COLS + 1];
	char     brk[BP_MAX_COLS + 1];
	char     abort_line[BP_MAX_COLS + 1];
	char     exit_line[BP_MAX_COLS + 1];
	char     critical[BP_MAX_COLS + 1];
} g_state;

/* ---------------------------------------------------------------- bounded string and number I/O */

static void
bp_copy(char *destination, const char *source)
{
	unsigned index = 0;

	if (source != NULL) {
		while (index < BP_MAX_COLS && source[index] != 0) {
			destination[index] = source[index];
			index++;
		}
	}
	while (index <= BP_MAX_COLS) {
		destination[index++] = 0;
	}
}

/* Copy at most limit bytes of a string the kernel handed us, after proving the first page is
 * mapped. Process names live in the proc structure, not in the linked image. */
static void
bp_copy_probed(char *destination, const char *source, unsigned limit)
{
	unsigned index = 0;

	if (limit > BP_MAX_COLS) {
		limit = BP_MAX_COLS;
	}
	if (source == NULL || !bp_readable(source)) {
		while (index <= BP_MAX_COLS) {
			destination[index++] = 0;
		}
		return;
	}
	while (index < limit && source[index] != 0) {
		destination[index] = source[index];
		index++;
	}
	while (index <= BP_MAX_COLS) {
		destination[index++] = 0;
	}
}

struct bp_out {
	char *text;
	unsigned used;
};

static void
bp_out_puts(struct bp_out *out, const char *text)
{
	while (text != NULL && *text != 0 && out->used < BP_MAX_COLS) {
		out->text[out->used++] = *text++;
	}
	out->text[out->used] = 0;
}

static void
bp_out_dec(struct bp_out *out, uint64_t value)
{
	char digits[24];
	unsigned count = 0;

	do {
		digits[count++] = (char) ('0' + (value % 10u));
		value /= 10u;
	} while (value != 0 && count < sizeof(digits));
	while (count != 0) {
		if (out->used < BP_MAX_COLS) {
			out->text[out->used++] = digits[--count];
		} else {
			count--;
		}
	}
	out->text[out->used] = 0;
}

static void
bp_out_hex(struct bp_out *out, uint64_t value, unsigned digits)
{
	static const char hex[] = "0123456789abcdef";
	unsigned index;

	for (index = 0; index < digits; index++) {
		if (out->used < BP_MAX_COLS) {
			out->text[out->used++] = hex[(value >> ((digits - 1u - index) * 4u)) & 0xfu];
		}
	}
	out->text[out->used] = 0;
}

static void
bp_out_begin(struct bp_out *out, char *buffer)
{
	out->text = buffer;
	out->used = 0;
	buffer[0] = 0;
}

/* ---------------------------------------------------------------------------- frame buffer paint */

static void
bp_pixel(unsigned x, unsigned y, uint32_t colour)
{
	g_screen.fb[(y * (g_screen.stride >> 2)) + x] = colour;
}

/* One character cell. The font packs twelve scan lines into a uint64_t: rows 0..5 in the high
 * word, rows 6..11 in the low word, five bits each, most significant bit leftmost. The cell is
 * 6x14 cells-of-8 so there is a blank column and two blank scan lines of letter spacing. */
static void
bp_cell(unsigned row, unsigned column, char character, uint32_t fg, uint32_t bg)
{
	const unsigned scale = g_screen.scale;
	unsigned x0 = column * 6u * scale;
	unsigned y0 = row * 14u * scale;
	uint64_t glyph;
	unsigned y, dx, sy, sx;

	if (x0 + 6u * scale > g_screen.width || y0 + 14u * scale > g_screen.height) {
		return;
	}
	if (character < 32 || character > 126) {
		character = '?';
	}
	glyph = bp_font[(unsigned) character - 32u];
	for (y = 0; y < 14; y++) {
		unsigned bits = 0;

		if (y < 6) {
			bits = (unsigned) ((glyph >> (32u + y * 5u)) & 0x1fu);
		} else if (y < 12) {
			bits = (unsigned) ((glyph >> ((y - 6u) * 5u)) & 0x1fu);
		}
		for (dx = 0; dx < 6; dx++) {
			uint32_t colour = (dx < 5 && ((bits >> dx) & 1u) != 0) ? fg : bg;

			for (sy = 0; sy < scale; sy++) {
				for (sx = 0; sx < scale; sx++) {
					bp_pixel(x0 + dx * scale + sx, y0 + y * scale + sy, colour);
				}
			}
		}
	}
}

static void
bp_model_row(unsigned row, const char *text, uint32_t fg, uint32_t bg)
{
	if (row >= g_screen.rows || row >= BP_MAX_ROWS) {
		return;
	}
	bp_copy(g_screen.model[row], text);
	g_screen.model_fg[row] = fg;
	g_screen.model_bg[row] = bg;
}

/* Push the model to the panel, touching only the cells whose character or colour changed. */
static void
bp_flush(void)
{
	unsigned row, column;

	if (!g_screen.bound) {
		return;
	}
	for (row = 0; row < g_screen.rows && row < BP_MAX_ROWS; row++) {
		char *shown = g_screen.shown[row];
		const char *wanted = g_screen.model[row];
		int recolour = !g_screen.painted ||
		    g_screen.shown_fg[row] != g_screen.model_fg[row] ||
		    g_screen.shown_bg[row] != g_screen.model_bg[row];

		for (column = 0; column < g_screen.cols; column++) {
			char want = wanted[column];

			if (!recolour && shown[column] == want) {
				continue;
			}
			bp_cell(row, column, want != 0 ? want : ' ',
			    g_screen.model_fg[row], g_screen.model_bg[row]);
			shown[column] = want;
		}
		shown[g_screen.cols] = 0;
		g_screen.shown_fg[row] = g_screen.model_fg[row];
		g_screen.shown_bg[row] = g_screen.model_bg[row];
	}
	g_screen.painted = 1;
}

/* Compose every row from the current state and push it. Called on each event, so the row text
 * has to be rebuilt cheaply: no allocation, fixed buffers, no formatting library. */
static void
bp_build(void)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;
	unsigned index, panel;

	bp_model_row(0, " XNU BOOT PROGRESS  min-1 ", BP_INK, BP_WHITE);

	bp_out_begin(&out, line);
	bp_out_puts(&out, "STG=");
	bp_out_dec(&out, g_state.stages);
	bp_out_puts(&out, " IRQ=");
	bp_out_dec(&out, g_state.irqs);
	bp_out_puts(&out, " FAULT=");
	bp_out_dec(&out, g_state.faults);
	bp_out_puts(&out, " BRK=");
	bp_out_dec(&out, g_state.breakpoints);
	bp_out_puts(&out, g_state.start_seen ? " STARTED" : " EARLY");
	bp_model_row(1, line, BP_AMBER, BP_BLACK);

	/* Before the ring wraps, the used slots sit at the bottom of the index space, so the display
	 * starts at slot zero and leaves the unused slots blank at the end. Once it wraps, the oldest
	 * surviving line is the one the write cursor is about to overwrite. */
	{
		unsigned count = g_state.log_count + 1u;
		unsigned visible = count < BP_LOG_LINES ? count : BP_LOG_LINES;
		unsigned first = count < BP_LOG_LINES ? 0u : count % BP_LOG_LINES;

		for (index = 0; index < BP_LOG_LINES; index++) {
			unsigned slot = (first + index) % BP_LOG_LINES;

			bp_out_begin(&out, line);
			if (index < visible && g_state.log[slot][0] != 0) {
				/* The open line has a number but no text yet; printing the number alone
				 * would look like a line whose contents were lost. */
				bp_out_dec(&out, g_state.log_number[slot]);
				bp_out_puts(&out, " ");
				bp_out_puts(&out, g_state.log[slot]);
			}
			bp_model_row(2u + index, line,
			    slot == g_state.log_row ? BP_WHITE : BP_GREY, BP_BLACK);
		}
	}

	panel = 2u + BP_LOG_LINES + 1u;
	bp_model_row(panel + 0, g_state.last, BP_GREEN, BP_BLACK);
	bp_model_row(panel + 1, g_state.process, BP_BLUE, BP_BLACK);
	bp_model_row(panel + 2, g_state.brk, BP_RED, BP_BLACK);
	bp_model_row(panel + 3, g_state.abort_line, BP_RED, BP_BLACK);
	bp_model_row(panel + 4, g_state.exit_line, BP_BLUE, BP_BLACK);
	bp_model_row(panel + 5, g_state.critical, BP_RED, BP_BLACK);
}

static void
bp_refresh(void)
{
	if (!g_screen.bound || g_screen.handed_over) {
		return;
	}
	bp_build();
	bp_flush();
}

/* ------------------------------------------------------------------------------- log line model */

static void
bp_newline(void)
{
	/* Closing an empty line would only burn a slot and leave a gap in the log, so a caller that
	 * ends a message and a console writer that follows it can both ask for a new line without
	 * the two requests stacking up. */
	if (!g_state.line_dirty) {
		return;
	}
	g_state.log_count++;
	g_state.log_row = g_state.log_count % BP_LOG_LINES;
	g_state.log_number[g_state.log_row] = g_state.log_count;
	g_state.log[g_state.log_row][0] = 0;
	g_state.line_dirty = 0;
}

static void
bp_character(char character)
{
	char *slot = g_state.log[g_state.log_row];
	unsigned length = 0;

	while (length < BP_MAX_COLS && slot[length] != 0) {
		length++;
	}
	if (length >= BP_MAX_COLS) {
		bp_newline();
		slot = g_state.log[g_state.log_row];
		length = 0;
	}
	slot[length] = character;
	slot[length + 1u] = 0;
	g_state.line_dirty = 1;
}

/* ------------------------------------------------------------------------------- event handlers */

int
boot_progress_active(void)
{
	/* Only claim the console once there is a validated screen to redirect it to. Before the
	 * bind the console keeps working exactly as it does in a build without this file. */
	return g_state.initialized && g_screen.bound;
}

void
boot_progress_init(void)
{
	unsigned index;

	if (g_state.initialized) {
		return;
	}
	g_state.initialized = 1;
	g_state.log_row = 0;
	g_state.log_count = 0;
	for (index = 0; index < BP_LOG_LINES; index++) {
		g_state.log[index][0] = 0;
		g_state.log_number[index] = 0;
	}
	g_state.last[0] = 0;
	g_state.process[0] = 0;
	g_state.brk[0] = 0;
	g_state.abort_line[0] = 0;
	g_state.exit_line[0] = 0;
	g_state.critical[0] = 0;
	g_state.line_dirty = 0;
}

void
boot_progress_bind(uintptr_t base, unsigned width, unsigned height, unsigned rowbytes, unsigned depth)
{
	uintptr_t framebuffer = base;
	unsigned scale;

	/* The geometry comes from vinfo, which the console filled from boot_args. Reject anything
	 * that cannot be a 32bpp scan-out buffer before the first store, so a board that reports
	 * nonsense leaves the screen alone instead of faulting on it. */
	if (depth != 32 || base == 0 || (base & 3u) != 0) {
		return;
	}
	if (width < 320 || width > 8192 || height < 240 || height > 8192) {
		return;
	}
	if (rowbytes < width * 4u || rowbytes > width * 4u + 16384u) {
		return;
	}
	if (!bp_translated(framebuffer)) {
		/* arm_vm_init() replaced the identity map, so the physical address is reachable only
		 * through the aperture. Zero until the aperture is installed. */
		uintptr_t aperture = (uintptr_t) physmap_base;

		if (aperture == 0 || !bp_translated(aperture + framebuffer)) {
			return;
		}
		framebuffer = aperture + framebuffer;
	}
	/* Pick the largest legible cell that still leaves room for the whole layout: title, counter
	 * row, the log and the panel. A panel too short for that gets no observer at all rather than
	 * a truncated one, and the console keeps working because the bind simply does not happen. */
	for (scale = 8; scale > 0; scale--) {
		if (width / (6u * scale) >= 56 &&
		    height / (14u * scale) >= 3u + BP_LOG_LINES + BP_PANEL_LINES) {
			break;
		}
	}
	if (scale == 0) {
		return;
	}
	g_screen.fb = (volatile uint32_t *) framebuffer;
	g_screen.width = width;
	g_screen.height = height;
	g_screen.stride = rowbytes;
	g_screen.scale = scale;
	g_screen.cols = width / (6u * scale);
	g_screen.rows = height / (14u * scale);
	if (g_screen.cols > BP_MAX_COLS) {
		g_screen.cols = BP_MAX_COLS;
	}
	if (g_screen.rows > BP_MAX_ROWS) {
		g_screen.rows = BP_MAX_ROWS;
	}
	if (g_screen.rows < 3u + BP_LOG_LINES + BP_PANEL_LINES) {
		return;
	}
	g_screen.painted = 0;
	g_screen.bound = 1;
	bp_refresh();
}

void
boot_progress_start(void)
{
	g_state.start_seen = 1;
	bp_copy(g_state.last, "LAST: clock service created; scheduler running");
	bp_refresh();
}

void
boot_progress_stage(const char *text)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;

	g_state.stages++;
	if (text == NULL) {
		return;
	}
	/* Every stage lands in the panel and in the log, so the screen shows the last milestone
	 * reached even when the log has wrapped past it. */
	bp_out_begin(&out, line);
	bp_out_puts(&out, "LAST: ");
	bp_out_puts(&out, text);
	bp_copy(g_state.last, line);

	bp_out_begin(&out, line);
	bp_out_puts(&out, text);
	{
		unsigned length = out.used;

		/* Close whatever console text was still open, write the milestone on a line of its
		 * own, then close that too: the console output that follows must not run into it. */
		bp_newline();
		for (unsigned index = 0; index < length && index < BP_MAX_COLS; index++) {
			bp_character(line[index]);
		}
		bp_newline();
	}
	bp_refresh();
}

void
boot_progress_putc(char character)
{
	if (!g_state.initialized) {
		return;
	}
	if (character == '\r') {
		return;
	}
	if (character == '\n') {
		bp_newline();
		bp_refresh();
		return;
	}
	if (character == '\t') {
		character = ' ';
	}
	if (character < 32 || character > 126) {
		return;
	}
	bp_character(character);
	bp_refresh();
}

void
boot_progress_irq(uint64_t pc, uint64_t cpsr, uint64_t sp)
{
	(void) pc;
	(void) cpsr;
	(void) sp;
	g_state.irqs++;
	/* A heartbeat must not cost a repaint per interrupt: refresh on every 4096th only, which is
	 * still fine-grained enough to show the machine was alive up to the last stage. */
	if ((g_state.irqs & 0xfffu) == 0) {
		bp_refresh();
	}
}

void
boot_progress_poll(void)
{
	bp_refresh();
}

/* Read the user pc out of the exception frame. The frame is arm_saved_state_t: an eight byte
 * {flavor, count} header followed by arm_saved_state64_t, whose pc sits after x[29], fp, lr and
 * sp. Both header fields are checked, so a frame of another flavour is reported as unknown
 * instead of being misread. */
static uint64_t
bp_frame_pc(void *state)
{
	const volatile uint32_t *header;
	unsigned count;

	if (state == NULL || !bp_readable(state)) {
		return 0;
	}
	header = (const volatile uint32_t *) state;
	if (header[0] != 6u) {                                  /* ARM_THREAD_STATE64 */
		return 0;
	}
	count = header[1];
	if (count != 72u && count != 74u) {                      /* with and without the PAC hash */
		return 0;
	}
	return *(const volatile uint64_t *) ((const volatile char *) state + 8u + 256u);
}

void
boot_progress_user_breakpoint(void *state, unsigned esr)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;
	uint64_t pc = bp_frame_pc(state);

	g_state.breakpoints++;
	bp_out_begin(&out, line);
	bp_out_puts(&out, "BRK : n=");
	bp_out_dec(&out, g_state.breakpoints);
	bp_out_puts(&out, " pc=");
	bp_out_hex(&out, pc, 16);
	bp_out_puts(&out, " esr=");
	bp_out_hex(&out, esr, 8);
	bp_copy(g_state.brk, line);
	bp_refresh();
}

void
boot_progress_user_abort(void *state, unsigned esr, uint64_t fault_addr)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;

	g_state.faults++;
	bp_out_begin(&out, line);
	bp_out_puts(&out, "ABRT: pc=");
	bp_out_hex(&out, bp_frame_pc(state), 16);
	bp_out_puts(&out, " far=");
	bp_out_hex(&out, fault_addr, 10);
	bp_out_puts(&out, " esr=");
	bp_out_hex(&out, esr, 8);
	bp_copy(g_state.abort_line, line);
	bp_refresh();
}

void
boot_progress_process_stage(int pid, const char *name, const char *stage)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;

	bp_out_begin(&out, line);
	bp_out_puts(&out, "PROC: ");
	bp_out_dec(&out, (uint64_t) (unsigned) pid);
	bp_out_puts(&out, " ");
	bp_copy_probed(g_state.process, name, 20);
	bp_out_puts(&out, g_state.process);
	bp_out_puts(&out, " ");
	if (stage != NULL && bp_readable(stage)) {
		bp_out_puts(&out, stage);
	}
	bp_copy(g_state.process, line);
	bp_refresh();
}

void
boot_progress_critical_exit(int pid, char *prefix, unsigned long length)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;
	unsigned limit = (unsigned) length;
	unsigned index;

	if (limit > BP_MAX_COLS) {
		limit = BP_MAX_COLS;
	}
	bp_out_begin(&out, line);
	bp_out_puts(&out, "CRIT: ");
	bp_out_dec(&out, (uint64_t) (unsigned) pid);
	bp_out_puts(&out, " ");
	if (prefix != NULL && bp_readable(prefix)) {
		for (index = 0; index < limit && prefix[index] != 0; index++) {
			char character = prefix[index];

			if (character < 32 || character > 126) {
				continue;
			}
			if (out.used < BP_MAX_COLS) {
				out.text[out.used++] = character;
				out.text[out.used] = 0;
			}
		}
	}
	bp_copy(g_state.critical, line);
	bp_refresh();
}

/* cas-exits=1: every process that exits is counted by name (first 48 names), so the banner can show what keeps dying after
 * the console is gone: exits, abnormal exits (a signal in the wait status or an exit reason), and the last wait status, exit
 * reason namespace and code. Slots are claimed atomically and published by their ready flag; two racing first exits of
 * one name can take two slots, which only splits that name's counts. */
#define BP_EXIT_NAMES 48
static struct {
	char name[16];
	volatile uint32_t ready, exits, abnormal, status, namespace_id;
	volatile uint64_t code;
} bp_exits[BP_EXIT_NAMES];
static volatile uint32_t bp_exit_used, bp_exit_dropped;
static void bp_xpc_exit(int pid, const char *name, int rv);
extern int PE_parse_boot_argn(const char *name, void *value, int size);

static int
bp_exit_same(const char *a, const char *b)
{
	unsigned i;

	for (i = 0; i < 16; i++) {
		if (a[i] != b[i]) {
			return 0;
		}
		if (a[i] == 0) {
			return 1;
		}
	}
	return 1;
}

static void
bp_exit_record(const char *name, int rv, unsigned namespace_id, uint64_t code)
{
	char key[BP_MAX_COLS + 1];
	unsigned used, i, slot = BP_EXIT_NAMES;

	bp_copy_probed(key, name, 15);
	used = __atomic_load_n(&bp_exit_used, __ATOMIC_ACQUIRE);
	if (used > BP_EXIT_NAMES) {
		used = BP_EXIT_NAMES;
	}
	for (i = 0; i < used; i++) {
		if (__atomic_load_n(&bp_exits[i].ready, __ATOMIC_ACQUIRE) && bp_exit_same(bp_exits[i].name, key)) {
			slot = i;
			break;
		}
	}
	if (slot == BP_EXIT_NAMES) {
		slot = __atomic_fetch_add(&bp_exit_used, 1, __ATOMIC_ACQ_REL);
		if (slot >= BP_EXIT_NAMES) {
			__atomic_fetch_add(&bp_exit_dropped, 1, __ATOMIC_RELAXED);
			return;
		}
		for (i = 0; i < 16; i++) {
			bp_exits[slot].name[i] = key[i];
		}
		bp_exits[slot].name[15] = 0;
		__atomic_store_n(&bp_exits[slot].ready, 1, __ATOMIC_RELEASE);
	}
	__atomic_fetch_add(&bp_exits[slot].exits, 1, __ATOMIC_RELAXED);
	if ((rv & 0x7f) != 0 || namespace_id != 0) {
		__atomic_fetch_add(&bp_exits[slot].abnormal, 1, __ATOMIC_RELAXED);
	}
	bp_exits[slot].status = (uint32_t) rv;
	bp_exits[slot].namespace_id = namespace_id;
	bp_exits[slot].code = code;
}

/* cas-necp-log=2 (cas-necp-log.patch) also writes how Safari's, WebKit's, locationd's and lskdd's processes exit to the Wi-Fi log
 * (WifiAth11k.c): the wait status (a signal in its low 7 bits) and the exit reason namespace and code, which tell a
 * crash from a kill. The first 64 only. */
extern void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));

static int
bp_has(const char *text, const char *part)
{
	unsigned i, j;

	for (i = 0; text[i] != 0; i++) {
		for (j = 0; part[j] != 0 && text[i + j] == part[j]; j++) {
		}
		if (part[j] == 0) {
			return 1;
		}
	}
	return 0;
}

static void
bp_browser_exit(int pid, const char *name, int rv, unsigned namespace_id, uint64_t code)
{
	static volatile int mode = -1;
	static volatile uint32_t written;
	char key[BP_MAX_COLS + 1];
	unsigned value = 0;

	if (mode < 0) {
		/* cas-necp-log=2, or cas-gpu-clients=2 (GpuProbe.cpp: the browser's GPU clients go to the same log) */
		mode = PE_parse_boot_argn("cas-necp-log", &value, sizeof(value)) ? (int) value : 0;
		value = 0;
		if (PE_parse_boot_argn("cas-gpu-clients", &value, sizeof(value)) && value == 2) {
			mode = 2;
		}
		/* cas-hci=1 (the Bluetooth stack's bring-up) too, without the GPU clients' lines in the log's sticky part */
		value = 0;
		if (PE_parse_boot_argn("cas-hci", &value, sizeof(value)) && value == 1) {
			mode = 2;
		}
	}
	if (mode != 2 || !&cas_wifi_logf) {
		return;
	}
	bp_copy_probed(key, name, 32);
	if (!bp_has(key, "WebKit") && !bp_has(key, "Safari") && !bp_has(key, "locationd") && !bp_has(key, "lskdd") &&
	    !bp_has(key, "bluetoothd") && !bp_has(key, "BlueTool")) {
		return;
	}
	if (__atomic_fetch_add(&written, 1, __ATOMIC_RELAXED) >= 64) {
		return;
	}
	cas_wifi_logf(8, "exit %s[%d] status %x signal %d ns %u code %llx", key, pid, (unsigned) rv, rv & 0x7f, namespace_id,
	    (unsigned long long) code);
}

void
boot_progress_exit(int pid, const char *name, int rv, unsigned namespace_id, uint64_t code)
{
	char line[BP_MAX_COLS + 1];
	struct bp_out out;

	bp_exit_record(name, rv, namespace_id, code);
	bp_xpc_exit(pid, name, rv);
	bp_browser_exit(pid, name, rv, namespace_id, code);

	bp_out_begin(&out, line);
	bp_out_puts(&out, "EXIT: ");
	bp_out_dec(&out, (uint64_t) (unsigned) pid);
	bp_out_puts(&out, " ");
	bp_copy_probed(g_state.exit_line, name, 20);
	bp_out_puts(&out, g_state.exit_line);
	bp_out_puts(&out, " rv=");
	bp_out_dec(&out, (uint64_t) (unsigned) rv);
	bp_out_puts(&out, " ns=");
	bp_out_dec(&out, namespace_id);
	bp_out_puts(&out, " code=");
	bp_out_dec(&out, code);
	bp_copy(g_state.exit_line, line);
	bp_refresh();
}

/* cas-exits=2: what launchd's xpcproxy was asked to start whenever it exits instead of becoming that service, and every exec
 * that failed. cas-exec-trace.patch calls cas_exec_trace() as exec_activate_image() returns, with the path, argv when the image's
 * strings were extracted (only once a Mach-O is being loaded) and the error. An xpcproxy image's argv[1] is the job's label,
 * kept by pid until that pid execs again (xpcproxy handing over to the service) or exits under the xpcproxy name. Labels keep
 * their head (without "com.apple.", shown as "~"), paths their tail; first 40 of each, the rest only counted. */
#define BP_TRACE_NAMES 40
#define BP_TRACE_KEY   35
#define BP_TRACE_PIDS  64
struct bp_named {
	char name[BP_TRACE_KEY + 1];
	volatile uint32_t ready, count, last;
};
static struct bp_named bp_xpc_exits[BP_TRACE_NAMES], bp_exec_fails[BP_TRACE_NAMES], bp_appex_runs[BP_TRACE_NAMES];
static volatile uint32_t bp_xpc_used, bp_fail_used, bp_appex_used, bp_trace_dropped;
static volatile uint32_t bp_xpc_started, bp_xpc_handed, bp_xpc_exited, bp_xpc_unknown;
static struct {
	volatile int pid;
	char label[BP_TRACE_KEY + 1];
} bp_xpc_pids[BP_TRACE_PIDS];
static volatile uint32_t bp_xpc_next;

static unsigned
bp_exits_mode(void)
{
	static volatile int mode = -1;
	unsigned value = 0;

	if (mode < 0) {
		mode = PE_parse_boot_argn("cas-exits", &value, sizeof(value)) ? (int) value : 0;
	}
	return (unsigned) mode;
}

static void
bp_named_record(struct bp_named *table, volatile uint32_t *usedp, const char *key, uint32_t last)
{
	unsigned used, i, slot = BP_TRACE_NAMES;

	used = __atomic_load_n(usedp, __ATOMIC_ACQUIRE);
	if (used > BP_TRACE_NAMES) {
		used = BP_TRACE_NAMES;
	}
	for (i = 0; i < used; i++) {
		if (__atomic_load_n(&table[i].ready, __ATOMIC_ACQUIRE) && bp_exit_same(table[i].name, key)) {
			slot = i;
			break;
		}
	}
	if (slot == BP_TRACE_NAMES) {
		slot = __atomic_fetch_add(usedp, 1, __ATOMIC_ACQ_REL);
		if (slot >= BP_TRACE_NAMES) {
			__atomic_fetch_add(&bp_trace_dropped, 1, __ATOMIC_RELAXED);
			return;
		}
		for (i = 0; i <= BP_TRACE_KEY; i++) {
			table[slot].name[i] = key[i];
		}
		__atomic_store_n(&table[slot].ready, 1, __ATOMIC_RELEASE);
	}
	__atomic_fetch_add(&table[slot].count, 1, __ATOMIC_RELAXED);
	table[slot].last = last;
}

/* Copies at most BP_TRACE_KEY printable bytes of [text, end) into key: the head, or with tail set the last ones. */
static void
bp_trace_key(char *key, const char *text, const char *end, int tail)
{
	const char *start = text;
	unsigned i = 0;

	if (end - text > BP_TRACE_KEY && tail) {
		start = end - BP_TRACE_KEY;
	}
	if (!tail && end - text > 10 && !__builtin_memcmp(text, "com.apple.", 10)) {
		key[i++] = '~';
		start = text + 10;
	}
	for (; start < end && i < BP_TRACE_KEY; start++) {
		key[i++] = *start >= 32 && *start <= 126 ? *start : '?';
	}
	while (i <= BP_TRACE_KEY) {
		key[i++] = 0;
	}
}

static int
bp_trace_has(const char *text, const char *end, const char *needle)
{
	unsigned length = 0;

	while (needle[length]) {
		length++;
	}
	for (; end - text >= (long) length; text++) {
		if (!__builtin_memcmp(text, needle, length)) {
			return 1;
		}
	}
	return 0;
}

static int
bp_xpc_take(int pid, char *label)
{
	unsigned i;

	for (i = 0; i < BP_TRACE_PIDS; i++) {
		int expected = pid;

		if (__atomic_load_n(&bp_xpc_pids[i].pid, __ATOMIC_ACQUIRE) == pid) {
			if (label != NULL) {
				__builtin_memcpy(label, bp_xpc_pids[i].label, BP_TRACE_KEY + 1);
			}
			if (__atomic_compare_exchange_n(&bp_xpc_pids[i].pid, &expected, 0, 0, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
				return 1;
			}
		}
	}
	return 0;
}

void cas_exec_trace(int pid, const char *path, const char *argv, const char *argv_end, int error);

void
cas_exec_trace(int pid, const char *path, const char *argv, const char *argv_end, int error)
{
	char key[BP_TRACE_KEY + 1];
	const char *end, *base;

	if (path == NULL || pid <= 0) {
		return;
	}
	for (end = path; end - path < 1024 && *end; end++) {
	}
	for (base = end; base > path && base[-1] != '/'; base--) {
	}
	/* With cas-gpu-clients=2 or cas-hci=1 (as bp_browser_exit), each start of locationd goes to the Wi-Fi log: whether the location
	 * services run; bluetoothd's and BlueTool's too (whether the Bluetooth stack runs). */
	if ((end - base == 9 && !__builtin_memcmp(base, "locationd", 9)) || (end - base == 10 && !__builtin_memcmp(base, "bluetoothd", 10)) ||
	    (end - base == 8 && !__builtin_memcmp(base, "BlueTool", 8))) {
		static volatile uint32_t told;
		unsigned value = 0;

		if (&cas_wifi_logf && ((PE_parse_boot_argn("cas-gpu-clients", &value, sizeof(value)) && value == 2) ||
		    (PE_parse_boot_argn("cas-hci", &value, sizeof(value)) && value == 1)) &&
		    __atomic_fetch_add(&told, 1, __ATOMIC_RELAXED) < 16) {
			cas_wifi_logf(8, "exec %.10s[%d] -> %d", base, pid, error);
		}
	}
	if (bp_exits_mode() != 2) {
		return;
	}
	/* Extensions (widgets among them) and chronod, which asks the widget extensions for their timelines: every successful exec,
	 * by path tail, so a blank widget tells apart an extension that never started from one that did. */
	if (!error && (bp_trace_has(path, end, ".appex/") || (end - base == 7 && !__builtin_memcmp(base, "chronod", 7)))) {
		bp_trace_key(key, path, end, 1);
		bp_named_record(bp_appex_runs, &bp_appex_used, key, (uint32_t) pid);
	}
	/* A pid that was xpcproxy and execs successfully has handed over to its service. A failed exec leaves the label for the
	 * exit that usually follows. */
	if (!error && bp_xpc_take(pid, NULL)) {
		__atomic_fetch_add(&bp_xpc_handed, 1, __ATOMIC_RELAXED);
		return;
	}
	if (error) {
		bp_trace_key(key, path, end, 1);
		bp_named_record(bp_exec_fails, &bp_fail_used, key, (uint32_t) error);
		return;
	}
	if (end - base != 8 || __builtin_memcmp(base, "xpcproxy", 8)) {
		return;
	}
	__atomic_fetch_add(&bp_xpc_started, 1, __ATOMIC_RELAXED);
	/* argv[1]: the string after argv[0], when it lies before the end of argv. */
	key[0] = '?';
	key[1] = 0;
	if (argv != NULL && argv_end != NULL && argv < argv_end && argv_end - argv < 65536) {
		const char *label = argv;

		while (label < argv_end && *label) {
			label++;
		}
		if (++label < argv_end) {
			for (end = label; end < argv_end && *end; end++) {
			}
			bp_trace_key(key, label, end, 0);
		}
	}
	{
		unsigned slot = __atomic_fetch_add(&bp_xpc_next, 1, __ATOMIC_RELAXED) % BP_TRACE_PIDS;

		__atomic_store_n(&bp_xpc_pids[slot].pid, 0, __ATOMIC_RELEASE);
		__builtin_memcpy(bp_xpc_pids[slot].label, key, BP_TRACE_KEY + 1);
		__atomic_store_n(&bp_xpc_pids[slot].pid, pid, __ATOMIC_RELEASE);
	}
}

static void
bp_xpc_exit(int pid, const char *name, int rv)
{
	char key[BP_TRACE_KEY + 1];

	if (bp_exits_mode() != 2 || !bp_readable(name) || !bp_exit_same(name, "xpcproxy")) {
		return;
	}
	__atomic_fetch_add(&bp_xpc_exited, 1, __ATOMIC_RELAXED);
	if (!bp_xpc_take(pid, key)) {
		__atomic_fetch_add(&bp_xpc_unknown, 1, __ATOMIC_RELAXED);
		return;
	}
	bp_named_record(bp_xpc_exits, &bp_xpc_used, key, (uint32_t) rv);
}

/* ------------------------------------------------------------------------- scan-out hand-over */

/* GopFramebuffer copies the compositor's frames into the same buffer this panel draws in, so the board probe
 * (LegacyDisplayProbe.cpp, native_legacy_prepare_scanout) asks for it before the first copy. From then on the panel
 * draws nothing, while boot_progress_active() stays true so the console does not take the screen back either. With
 * one CPU no refresh can be in flight on another core, and the probe calls this from thread context, so a refresh
 * on this CPU has finished before the call; returning 1 at once is the whole hand-over. It is never undone: the
 * frame the display copies next must not be overwritten. */
static void bp_banner_start(void);

int
boot_progress_prepare_scanout(void)
{
	g_screen.handed_over = 1;
	__asm__ volatile ("dmb ish" ::: "memory");
	bp_banner_start();
	return 1;
}

/* Called only after prepare failed, which it does not here. */
void
boot_progress_cancel_scanout(void)
{
}

/* sheng keeps a heartbeat pulse in the display's mapping; this observer has none. 0 declines the mapping. */
int
boot_progress_pulse_anchor(uintptr_t base, uint64_t bytes, unsigned width, unsigned height, unsigned rowbytes)
{
	(void) base;
	(void) bytes;
	(void) width;
	(void) height;
	(void) rowbytes;
	return 0;
}

/* Extra panel rows: 0-1 the key store (KeyStoreProbe.cpp), 2-7 the touch driver (touch/UmiFtsTouch.cpp), 2-3 replaced by
 * the SMP rows under sheng-smp. Drawn only by the banner below. */
char boot_progress_ext[11][48];

/* cas-banner=1: once the display owns the scan-out buffer the panel above is gone, so a thread repaints the non-empty
 * extension rows over the bottom of the frame every 500 ms. The next copied frame overwrites them; this is a bring-up
 * view for a photograph, not a UI. The rows are written straight to the scan-out buffer and cleaned to memory, which
 * the command-mode panel's autorefresh reads. */
extern int PE_parse_boot_argn(const char *name, void *value, int size);
extern int kernel_thread_start(void (*entry)(void *, int), void *argument, void **thread);
extern void thread_deallocate(void *thread);
extern void IOSleep(unsigned milliseconds);
extern void umi_touch_snapshot(uint64_t values[32]) __attribute__((weak_import));
extern int snprintf(char *buffer, unsigned long size, const char *format, ...);
/* CpuFreqProbe.cpp (sheng-cpufreq): polled here, every 500 ms; its short row replaces the touch EDGE row 7. */
extern void sheng_cpufreq_poll(void) __attribute__((weak_import));
extern char native_cpufreq_short[48] __attribute__((weak_import));
/* ArmCpu's secondary bring-up evidence (sheng-smp=1); weak, so the banner still draws without the component. */
extern volatile uint32_t armcpu_smp_requested __attribute__((weak_import)), armcpu_smp_running __attribute__((weak_import));
extern volatile uint32_t armcpu_smp_step[8] __attribute__((weak_import)), armcpu_smp_fail[8] __attribute__((weak_import));
extern volatile int32_t armcpu_smp_psci_rc[8] __attribute__((weak_import));
extern volatile uint32_t armcpu_core_timer[8] __attribute__((weak_import)), armcpu_core_sgi[8] __attribute__((weak_import));
extern volatile uint64_t armcpu_ipi_sent __attribute__((weak_import)), armcpu_ipi_interrupts __attribute__((weak_import));

/* Rows 2-3 (the touch firmware and identity, recorded once on m6-001) become the SMP rows while sheng-smp is set: the
 * step of each core (7 = running), the first failing core's PSCI result and failure code, and the least timer and IPI
 * interrupt counts taken by any secondary core, which stay 0 if one never ticks. */
static void
bp_banner_smp(void)
{
	unsigned core, timer = ~0u, sgi = ~0u, failed = 0;
	int rc = 0;

	if (!&armcpu_smp_step || !&armcpu_smp_requested || !armcpu_smp_requested) {
		return;
	}
	for (core = 1; core < 8; core++) {
		if (armcpu_core_timer[core] < timer) {
			timer = armcpu_core_timer[core];
		}
		if (armcpu_core_sgi[core] < sgi) {
			sgi = armcpu_core_sgi[core];
		}
		if (!failed && (armcpu_smp_psci_rc[core] != 0 || armcpu_smp_fail[core] != 0)) {
			failed = core;
			rc = armcpu_smp_psci_rc[core];
		}
	}
	snprintf(boot_progress_ext[2], 48, "SMP req=%u run=%u st=%u%u%u%u%u%u%u%u bad=%u/%d/%u",
	    armcpu_smp_requested, armcpu_smp_running, armcpu_smp_step[0], armcpu_smp_step[1], armcpu_smp_step[2],
	    armcpu_smp_step[3], armcpu_smp_step[4], armcpu_smp_step[5], armcpu_smp_step[6], armcpu_smp_step[7],
	    failed, rc, failed ? armcpu_smp_fail[failed] : 0);
	snprintf(boot_progress_ext[3], 48, "IPI tx=%u rx=%u min tmr=%u sgi=%u",
	    (unsigned) armcpu_ipi_sent, (unsigned) armcpu_ipi_interrupts, timer, sgi);
}

/* The persistent Data store (sheng-data-persist, NativeRamBlock over the UFS window) takes row 3 once it has a state:
 * s = native_data_persist_state (1 blank window left alone, 2 resumed, 3 fresh, 4 refused/failed, 6 read-only resume),
 * h = the overlay header check (0 valid), g = GPT check before and after (00 unchanged), the errors, the pages present
 * in the window and the pages written since boot (the window's LBA, 0x3a4b7e2, was checked on m3a-001). */
extern volatile uint32_t native_data_persist_state __attribute__((weak_import));
extern volatile uint32_t native_data_persist_header __attribute__((weak_import));
extern volatile uint32_t native_data_persist_gpt __attribute__((weak_import));
extern volatile uint32_t native_data_persist_gpt_after __attribute__((weak_import));
extern volatile uint64_t native_data_persist_first_lba __attribute__((weak_import));
extern volatile uint64_t native_data_persist_present __attribute__((weak_import));
extern volatile uint64_t native_data_persist_writes __attribute__((weak_import));
extern volatile uint64_t native_data_persist_errors __attribute__((weak_import));

/* The physical keys' row (ButtonProbe.cpp): st 2 = polling, the PON and GPIO 6 APIDs, the pressed mask, reports sent. */
extern char native_buttons_short[48] __attribute__((weak_import));
/* The Adreno 650 probe's rows (GpuProbe.cpp, cas-gpu=1..12; formats in its header). */
extern char native_gpu_short[6][48] __attribute__((weak_import));

static void
bp_banner_data(void)
{
	if (!&native_data_persist_state || !native_data_persist_state) {
		return;
	}
	snprintf(boot_progress_ext[3], 48, "DATA s%u h%u g%x%x e=%u p=%u w=%u",
	    native_data_persist_state, native_data_persist_header, native_data_persist_gpt, native_data_persist_gpt_after,
	    (unsigned) native_data_persist_errors, (unsigned) native_data_persist_present,
	    (unsigned) native_data_persist_writes);
}

/* cas-fb-8bit (CaPrefs.c) takes row 8, which is free unless sheng-fb-wc=2 or the b3a8 statistics are on: the mode, the result
 * for backboardd's file and for .GlobalPreferences (codes in CaPrefs.c), then the 8-bit BGRA frames out of all copied frames
 * (LegacyDisplayProbe.cpp). 0 of n means backboardd still presents 10-bit b3a8. */
extern volatile uint32_t cas_ca_prefs_mode;
extern volatile uint32_t cas_ca_prefs_status[2];
extern volatile uint64_t native_legacy_bgra_frames __attribute__((weak_import));
extern volatile uint64_t native_legacy_copy_n __attribute__((weak_import));

static void
bp_banner_fb8(void)
{
	if (!cas_ca_prefs_mode) {
		return;
	}
	snprintf(boot_progress_ext[8], 48, "FB8 m%u c%x%x bgra %llu/%llu", cas_ca_prefs_mode, cas_ca_prefs_status[0],
	    cas_ca_prefs_status[1], &native_legacy_bgra_frames ? (unsigned long long) native_legacy_bgra_frames : 0ull,
	    &native_legacy_copy_n ? (unsigned long long) native_legacy_copy_n : 0ull);
}

/* cas-rtc=1 (CasRtc.c) takes row 9 unless the cas-exits or client pages are on: status (codes in CasRtc.c), the PM8150 RTC
 * count, the offset to real time, the arbiter APID it reads through, and stores of the offset / the last store's error. */
extern volatile int cas_rtc_status, cas_rtc_apid, cas_rtc_saves, cas_rtc_save_error;
extern volatile uint32_t cas_rtc_raw;
extern volatile int64_t cas_rtc_offset;

static void
bp_banner_rtc(void)
{
	if (!cas_rtc_status) {
		return;
	}
	snprintf(boot_progress_ext[9], 48, "RTC s%d r%u o%lld a%d w%d/%d", cas_rtc_status, cas_rtc_raw,
	    (long long) cas_rtc_offset, cas_rtc_apid, cas_rtc_saves, cas_rtc_save_error);
}

/* cas-wifi=1 (WifiProbe.c) reads the Wi-Fi's PCIe0 controller, pads and SMMU once and takes rows 8-10 (over FB8 and RTC). */
extern char cas_wifi_short[3][48];
extern void cas_wifi_probe(void);

static void
bp_banner_wifi(void)
{
	static int probed;
	unsigned r, slot;

	if (!probed) {
		probed = 1;
		cas_wifi_probe();
	}
	for (r = 0; r < 3; r++) {
		if (!cas_wifi_short[r][0]) {
			continue;
		}
		for (slot = 0; slot < 48; slot++) {
			boot_progress_ext[8 + r][slot] = cas_wifi_short[r][slot];
		}
	}
}

/* sheng-staged-apps=1 copies the OS volume's deletable system apps into Data before launchd (zzy-staged-system-apps.patch):
 * stage (1 copying, 2 copied, 3 copied on an earlier boot, -1 no source, -2 no memory), files, MiB, failures, last error. */
extern volatile int native_staged_apps_stage __attribute__((weak_import));
extern volatile int native_staged_apps_files __attribute__((weak_import));
extern volatile int native_staged_apps_mib __attribute__((weak_import));
extern volatile int native_staged_apps_failed __attribute__((weak_import));
extern volatile int native_staged_apps_error __attribute__((weak_import));
extern volatile int cas_migrate_status __attribute__((weak_import));   /* BootWatchdogPolicy.c, cas-migrate */

/* cas-exits=2 takes rows 8-10 the same way. First "XPC s<xpcproxy started> h<handed over to its service> x<exited as
 * xpcproxy> ?<exits of a pid not traced> +<names past the tables>" (with sheng-staged-apps, "x ? +" give way to "SA<stage>
 * f<files> <MiB>M x<failures> e<last error> M<cas-migrate status>"), then A<rank> n<execs> p<last pid> and the path tail of each
 * extension or chronod that started, then X<rank> n<exits> w<last wait status> and the label of each job whose xpcproxy exited,
 * then E<rank> n<failures> e<last errno> and the tail of each path an exec failed for. */
static void
bp_banner_xpc(void)
{
	static const struct {
		struct bp_named *table;
		volatile uint32_t *used;
		const char *format;
	} lists[3] = {
		{bp_appex_runs, &bp_appex_used, "A%u n%u p%u %s"},
		{bp_xpc_exits, &bp_xpc_used, "X%u n%u w%x %s"},
		{bp_exec_fails, &bp_fail_used, "E%u n%u e%u %s"},
	};
	static unsigned tick;
	unsigned sizes[3], count = 1, pages, page, row, l;

	for (l = 0; l < 3; l++) {
		sizes[l] = __atomic_load_n(lists[l].used, __ATOMIC_ACQUIRE);
		sizes[l] = sizes[l] > BP_TRACE_NAMES ? BP_TRACE_NAMES : sizes[l];
		count += sizes[l];
	}
	pages = (count + 2) / 3;
	page = tick++ / 4 % pages;
	for (row = 0; row < 3; row++) {
		unsigned item = page * 3 + row;
		char *text = boot_progress_ext[8 + row];

		text[0] = 0;
		if (item == 0) {
			int stage = &native_staged_apps_stage ? native_staged_apps_stage : 0;

			if (stage) {
				snprintf(text, 48, "XPC s%u h%u SA%d f%d %dM x%d e%d M%d", bp_xpc_started, bp_xpc_handed, stage,
				    native_staged_apps_files, native_staged_apps_mib, native_staged_apps_failed, native_staged_apps_error,
				    &cas_migrate_status ? cas_migrate_status : 0);
			} else {
				snprintf(text, 48, "XPC s%u h%u x%u ?%u +%u", bp_xpc_started, bp_xpc_handed, bp_xpc_exited, bp_xpc_unknown,
				    bp_trace_dropped);
			}
			continue;
		}
		for (item--, l = 0; l < 3 && item >= sizes[l]; l++) {
			item -= sizes[l];
		}
		if (l < 3 && __atomic_load_n(&lists[l].table[item].ready, __ATOMIC_ACQUIRE)) {
			const struct bp_named *entry = &lists[l].table[item];

			snprintf(text, 48, lists[l].format, item, entry->count, entry->last, entry->name);
		}
	}
}

/* cas-exits=1 takes rows 8-10: three names a page, a new page every 2 s, names with abnormal exits first. A row is the name's
 * rank, the name, n<exits> a<abnormal>, w<last wait status> and <namespace>/<code> of the last exit reason (hex). */
static void
bp_banner_exits(void)
{
	static unsigned tick;
	unsigned order[BP_EXIT_NAMES], count = 0, used, pass, i, row, pages, page;

	if (bp_exits_mode() == 2) {
		bp_banner_xpc();
		return;
	}
	if (bp_exits_mode() != 1) {
		return;
	}
	used = __atomic_load_n(&bp_exit_used, __ATOMIC_ACQUIRE);
	if (used > BP_EXIT_NAMES) {
		used = BP_EXIT_NAMES;
	}
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < used; i++) {
			if (__atomic_load_n(&bp_exits[i].ready, __ATOMIC_ACQUIRE) && (bp_exits[i].abnormal != 0) == (pass == 0)) {
				order[count++] = i;
			}
		}
	}
	if (!count) {
		return;
	}
	pages = (count + 2) / 3;
	page = tick++ / 4 % pages;
	for (row = 0; row < 3; row++) {
		unsigned rank = page * 3 + row;

		if (rank >= count) {
			boot_progress_ext[8 + row][0] = 0;
			continue;
		}
		i = order[rank];
		snprintf(boot_progress_ext[8 + row], 48, "%2u %.15s n%u a%u w%x %x/%llx", rank, bp_exits[i].name,
		    bp_exits[i].exits, bp_exits[i].abnormal, bp_exits[i].status, bp_exits[i].namespace_id,
		    (unsigned long long) bp_exits[i].code);
	}
	if (bp_exit_dropped && page == pages - 1) {
		snprintf(boot_progress_ext[10], 48, "+%u exits of names past %u", bp_exit_dropped, BP_EXIT_NAMES);
	}
}

static void
bp_banner_clean(unsigned row)
{
	uintptr_t start = (uintptr_t) g_screen.fb + (uintptr_t) row * 14u * g_screen.scale * g_screen.stride;
	uintptr_t end = start + (uintptr_t) 14u * g_screen.scale * g_screen.stride;

	for (start &= ~(uintptr_t) 63; start < end; start += 64) {
		__asm__ volatile ("dc cvac, %0" :: "r" (start) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
bp_banner_thread(void *argument, int result)
{
	unsigned draw = argument != NULL;

	(void) result;
	for (;;) {
		unsigned slot, column, row = g_screen.rows - 12u;

		if (!draw) {
			/* No banner: the thread polls the CPU frequency vote, which nothing else drives, and starts the Wi-Fi probe
			 * (cas-wifi), which the banner's tick otherwise starts: without cas-banner=1 there was no Wi-Fi at all. */
			if (&sheng_cpufreq_poll) {
				sheng_cpufreq_poll();
			}
			bp_banner_wifi();
			IOSleep(500);
			continue;
		}

		if (&umi_touch_snapshot) {
			uint64_t values[32];

			umi_touch_snapshot(values);     /* refreshes rows 2-7 */
		}
		bp_banner_smp();
		bp_banner_data();
		bp_banner_fb8();
		bp_banner_rtc();
		bp_banner_wifi();
		bp_banner_exits();
		if (&native_gpu_short && native_gpu_short[0][0]) {
			static const unsigned gpu_rows[6] = {0, 1, 2, 4, 5, 6};   /* all but the DATA and FREQ rows */
			unsigned g;

			/* Every tick, whole rows: a row the probe rewrites (cas-gpu=11's LIVE row every 2 s, its ST progress) is
			 * re-copied each time, and a row read while the probe copies it is torn for one tick at most. */
			for (g = 0; g < 6; g++) {
				if (!native_gpu_short[g][0]) {
					continue;
				}
				for (slot = 0; slot < 48; slot++) {
					boot_progress_ext[gpu_rows[g]][slot] = native_gpu_short[g][slot];
				}
			}
		}
		/* Banner row 4 carries GPU row 3 (gpu_rows above), so the keys take it only while that row is empty. */
		if (&native_buttons_short && native_buttons_short[0] && !(&native_gpu_short && native_gpu_short[3][0])) {
			for (slot = 0; slot < 48; slot++) {
				boot_progress_ext[4][slot] = native_buttons_short[slot];   /* over the FTS row */
			}
		}
		if (&sheng_cpufreq_poll && &native_cpufreq_short) {
			sheng_cpufreq_poll();
			for (slot = 0; native_cpufreq_short[0] && slot < 48; slot++) {
				boot_progress_ext[7][slot] = native_cpufreq_short[slot];
			}
		}
		for (slot = 0; slot < 11; slot++, row++) {
			const char *text = boot_progress_ext[slot];
			unsigned ended = 0;

			if (text[0] == 0) {
				continue;
			}
			/* All 47 columns: past the row's end, blanks, so a row that got shorter leaves no characters of its
			 * longer predecessor behind (on a static screen no new frame covers them). */
			for (column = 0; column < g_screen.cols && column < 47; column++) {
				char character = ended ? 0 : text[column];

				if (character == 0) {
					ended = 1;
				}
				bp_cell(row, column, character >= 32 ? character : ' ', BP_WHITE, BP_INK);
			}
			bp_banner_clean(row);
		}
		IOSleep(500);
	}
}

/* sheng-log=1 (CasLog.c): the banner's rows and the message buffer written to the end of userdata every 2 s. */
extern void cas_log_start(void);
/* cas-audio=1 (CasAudio.c): the speaker amplifiers' I2C ids, read once 40 s after start. */
extern void cas_audio_start(void);

static void
bp_banner_start(void)
{
	static unsigned started;
	unsigned banner = 0, cpufreq = 0, enabled;
	void *thread = NULL;

	if (started) {
		return;
	}
	cas_log_start();
	cas_audio_start();
	/* Eleven extension rows are painted from rows - 12, so the banner needs that many rows plus the title and log above. */
	enabled = PE_parse_boot_argn("cas-banner", &banner, sizeof(banner)) && banner == 1 && g_screen.bound &&
	    g_screen.rows >= 13;
	if (!enabled && !(PE_parse_boot_argn("sheng-cpufreq", &cpufreq, sizeof(cpufreq)) && cpufreq != 0)) {
		return;
	}
	started = 1;
	/* The argument only says whether to draw. */
	if (kernel_thread_start(bp_banner_thread, enabled ? (void *) 1 : NULL, &thread) == 0) {
		thread_deallocate(thread);
	}
}
