// SPDX-License-Identifier: MIT
// cas-audio=1: stage 0 of the speaker path, reads only. The two Cirrus CS35L41 amplifiers sit on QUP SE3's I2C pins (GPIO119
// and GPIO120, TLMM north tile), at 0x40 (the right channel) and 0x42 (the earpiece, "RCV"), with one shared reset (GPIO114,
// low holds both in reset). 40 s after start (the home screen is up), this thread takes both I2C pins as plain GPIOs, lets the
// amplifiers out of reset if they were held, reads each one's device and revision id and a few state registers over a slow
// bit-banged bus (open drain: a pin is either released or driven low), then puts every pin back as it found it, reset
// included. Nothing is written to the amplifiers: GLOBAL_EN stays 0, so they stay silent. Results go to the message buffer
// ("cas-audio:" lines, read back with sheng-log=1).
//
// The tile of each pin is the stock kernel's pin table (ctl_reg = tile + 0x1000 * pin): 112-120 north; the vendor device tree
// names GPIO119/120 qup3 (SDA first is the usual order; the other order is tried when nobody answers).
// CS35L41 I2C: a 32-bit register address, then 32-bit data, both most significant byte first.
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef uintptr_t vm_offset_t;
typedef uintptr_t vm_size_t;
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int PE_parse_boot_argn(const char *name, void *value, int size);
extern int kernel_thread_start(void (*entry)(void *, int), void *argument, void **thread);
extern void thread_deallocate(void *thread);
extern void IOSleep(unsigned milliseconds);
extern void IODelay(unsigned microseconds);
extern int printf(const char *format, ...);

enum {
	kTlmmNorth = 0x0f900000, kPinReset = 114, kPinA = 119, kPinB = 120,
	kFuncMask = 0x3c, kPullMask = 0x3, kPullUp = 0x3, kDriveMask = 0x1c0, kOe = 1u << 9, kOut = 1u << 1, kIn = 1u << 0,
	kHalfUs = 10,   // about 50 kHz
};

static volatile uint32_t *audio_ctl[3], *audio_io[3];
static uint32_t audio_saved_ctl[3], audio_saved_out[3];
static unsigned audio_sda, audio_scl;   // indices into the pin arrays: 1 and 2 (GPIO119, GPIO120) or swapped

static void pin_release(unsigned i) {*audio_ctl[i] &= ~kOe; __asm__ volatile("dsb sy" ::: "memory");}
static void pin_low(unsigned i) {*audio_ctl[i] |= kOe; __asm__ volatile("dsb sy" ::: "memory");}
static bool pin_read(unsigned i) {return *audio_io[i] & kIn;}

// SCL released, waiting for a clock-stretching slave for up to 1 ms.
static bool scl_high(void) {
	pin_release(audio_scl);
	for (unsigned i = 0; i < 100; ++i) {
		if (pin_read(audio_scl)) return true;
		IODelay(10);
	}
	return false;
}
static void i2c_start(void) {
	pin_release(audio_sda); scl_high(); IODelay(kHalfUs);
	pin_low(audio_sda); IODelay(kHalfUs);
	pin_low(audio_scl); IODelay(kHalfUs);
}
static void i2c_stop(void) {
	pin_low(audio_sda); IODelay(kHalfUs);
	scl_high(); IODelay(kHalfUs);
	pin_release(audio_sda); IODelay(kHalfUs);
}
// True when the slave acknowledged.
static bool i2c_write_byte(uint8_t b) {
	for (int bit = 7; bit >= 0; --bit) {
		if (b >> bit & 1) pin_release(audio_sda); else pin_low(audio_sda);
		IODelay(kHalfUs);
		scl_high(); IODelay(kHalfUs);
		pin_low(audio_scl);
	}
	pin_release(audio_sda); IODelay(kHalfUs);
	scl_high(); IODelay(kHalfUs / 2);
	const bool ack = !pin_read(audio_sda);
	IODelay(kHalfUs / 2);
	pin_low(audio_scl); IODelay(kHalfUs);
	return ack;
}
static uint8_t i2c_read_byte(bool last) {
	uint8_t b = 0;
	pin_release(audio_sda);
	for (int bit = 7; bit >= 0; --bit) {
		IODelay(kHalfUs);
		scl_high(); IODelay(kHalfUs / 2);
		b = (uint8_t)(b << 1 | pin_read(audio_sda));
		IODelay(kHalfUs / 2);
		pin_low(audio_scl);
	}
	if (!last) pin_low(audio_sda);
	IODelay(kHalfUs);
	scl_high(); IODelay(kHalfUs);
	pin_low(audio_scl); pin_release(audio_sda); IODelay(kHalfUs);
	return b;
}
// One 32-bit register: 0 on success, else the step that went unacknowledged (1 address, 2-5 register bytes, 6 read address).
static int amp_read(uint8_t address, uint32_t reg, uint32_t *value) {
	int failed = 0;
	i2c_start();
	if (!i2c_write_byte((uint8_t)(address << 1))) failed = 1;
	for (int i = 0; !failed && i < 4; ++i) if (!i2c_write_byte((uint8_t)(reg >> (24 - 8 * i)))) failed = 2 + i;
	if (!failed) {
		i2c_start();   // repeated start
		if (!i2c_write_byte((uint8_t)(address << 1 | 1))) failed = 6;
	}
	if (!failed) {
		uint32_t v = 0;
		for (int i = 0; i < 4; ++i) v = v << 8 | i2c_read_byte(i == 3);
		*value = v;
	}
	i2c_stop();
	return failed;
}

// Registers read (CS35L41 datasheet names): device id (0x35a40 expected), revision id, OTP id, the power control with
// GLOBAL_EN, and the first interrupt status.
static const struct {uint32_t reg; const char *name;} audio_regs[] = {
	{0x00000000, "devid"}, {0x00000004, "revid"}, {0x00000010, "otpid"}, {0x00002014, "pwr1"}, {0x00010010, "irq1"},
};

static int amp_probe(uint8_t address) {
	uint32_t value = 0;
	const int first = amp_read(address, 0, &value);
	if (first) {printf("cas-audio: 0x%02x: no answer (step %d)\n", address, first); return first;}
	for (unsigned r = 0; r < sizeof audio_regs / sizeof *audio_regs; ++r) {
		value = 0;
		const int failed = amp_read(address, audio_regs[r].reg, &value);
		if (failed) printf("cas-audio: 0x%02x %s (%05x): failed at step %d\n", address, audio_regs[r].name, audio_regs[r].reg, failed);
		else printf("cas-audio: 0x%02x %s (%05x) = %08x\n", address, audio_regs[r].name, audio_regs[r].reg, value);
	}
	return 0;
}

static void cas_audio_thread(void *argument, int wait) {
	(void)argument; (void)wait;
	IOSleep(40000);
	static const unsigned pins[3] = {kPinReset, kPinA, kPinB};
	for (unsigned i = 0; i < 3; ++i) {
		const vm_offset_t page = ml_io_map(kTlmmNorth + pins[i] * 0x1000u, 0x1000);
		if (!page) {printf("cas-audio: GPIO%u not mapped\n", pins[i]); return;}
		audio_ctl[i] = (volatile uint32_t *)page;
		audio_io[i] = (volatile uint32_t *)(page + 4);
		audio_saved_ctl[i] = *audio_ctl[i];
		audio_saved_out[i] = *audio_io[i] & kOut;
	}
	printf("cas-audio: before: reset ctl %x io %x, gpio119 ctl %x io %x, gpio120 ctl %x io %x\n", audio_saved_ctl[0],
	    *audio_io[0], audio_saved_ctl[1], *audio_io[1], audio_saved_ctl[2], *audio_io[2]);

	// The I2C pins as plain GPIO inputs (released), output latch 0 so that enabling the driver pulls low.
	for (unsigned i = 1; i < 3; ++i) {
		*audio_io[i] &= ~kOut;
		*audio_ctl[i] = audio_saved_ctl[i] & ~(kFuncMask | kOe | kPullMask | kDriveMask);
	}
	IODelay(100);
	bool idle = pin_read(1) && pin_read(2);
	printf("cas-audio: lines released: gpio119 %u gpio120 %u\n", pin_read(1), pin_read(2));
	if (!idle) {
		for (unsigned i = 1; i < 3; ++i) *audio_ctl[i] |= kPullUp;
		IODelay(100);
		idle = pin_read(1) && pin_read(2);
		printf("cas-audio: with the pads' pull-ups: gpio119 %u gpio120 %u\n", pin_read(1), pin_read(2));
	}

	// Out of reset if held: GPIO output high (the amplifiers need about 1 ms before their first I2C access).
	const bool held = !(audio_saved_ctl[0] & kOe) ? !(*audio_io[0] & kIn) : !audio_saved_out[0];
	if (held) {
		*audio_io[0] |= kOut;
		*audio_ctl[0] = (audio_saved_ctl[0] & ~(kFuncMask | kPullMask)) | kOe;
		IOSleep(5);
	}
	printf("cas-audio: reset was %s, now ctl %x io %x\n", held ? "held" : "released", *audio_ctl[0], *audio_io[0]);

	if (idle) {
		audio_sda = 1; audio_scl = 2;
		int a = amp_probe(0x40), b = amp_probe(0x42);
		if (a == 1 && b == 1) {
			printf("cas-audio: nobody answered with SDA on gpio119: trying gpio120\n");
			i2c_stop();
			audio_sda = 2; audio_scl = 1;
			a = amp_probe(0x40); b = amp_probe(0x42);
		}
		printf("cas-audio: done: 0x40 %s, 0x42 %s (SDA gpio%u)\n", a ? "silent" : "answered", b ? "silent" : "answered",
		    audio_sda == 1 ? kPinA : kPinB);
	} else {
		printf("cas-audio: the bus is held low: not probing\n");
	}

	// Everything back as it was: the I2C pins first, then the reset.
	for (unsigned i = 1; i < 3; ++i) {
		*audio_ctl[i] = audio_saved_ctl[i] & ~kOe;
		*audio_io[i] = (*audio_io[i] & ~kOut) | audio_saved_out[i];
		*audio_ctl[i] = audio_saved_ctl[i];
	}
	if (held) {
		*audio_io[0] = (*audio_io[0] & ~kOut) | audio_saved_out[0];
		*audio_ctl[0] = audio_saved_ctl[0];
	}
	printf("cas-audio: restored: reset ctl %x io %x, gpio119 ctl %x, gpio120 ctl %x\n", *audio_ctl[0], *audio_io[0],
	    *audio_ctl[1], *audio_ctl[2]);
}

void cas_audio_start(void) {
	static int started;
	uint32_t mode = 0;
	void *thread = NULL;
	if (started || !PE_parse_boot_argn("cas-audio", &mode, sizeof(mode)) || mode != 1) return;
	started = 1;
	if (kernel_thread_start(cas_audio_thread, NULL, &thread) == 0) thread_deallocate(thread);
}
