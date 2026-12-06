// SPDX-License-Identifier: BSD-2-Clause-Patent
// Stage 1b speaker bring-up for Xiaomi 10 Ultra (cas, SM8250):
//   1  opens GLINK channel "apr_audio_svc" on the ADSP (needs cas-adsp=2)
//   2  verifies ADSP readiness (AVCS_CMD_ADSP_EVENT_GET_STATE) and service versions (AVCS_GET_VERSIONS)
//   3  maps a 64 KiB write-combined low-DRAM DMA buffer (0xd0000000) and installs an apps_smmu bypass mapping for stream 0x1801
//   4  configures TERT_MI2S pins (TLMM west GPIO 133/134/135/137), releases amp reset (TLMM north GPIO 114), and initializes both
//      Cirrus CS35L41 revB2 amplifiers (0x40 right/slot 1, 0x42 earpiece/slot 0) in direct ASP->DAC bypass over QUP SE3 bit-banged I2C
//   5  starts Q6AFE TERT_MI2S_RX (port 0x1004, clk 0x104 at 1.536 MHz, 48 kHz 16-bit stereo I2S), opens Q6ADM + Q6ASM playback
//   6  plays a quiet, soft-ramped 1 kHz test tone (default 1.0 s, -30 dB, low amp gain), polling amp fault status and powering down
//      both amps immediately on any error or at completion.
//
// Boot arguments:
//   cas-audio=2              run Stage 1b boot tone (cas-audio=1 remains CasAudio.c's read-only I2C ID probe)
//   cas-audio-tone-ms=<ms>   tone duration in ms (default 1000, clamped to 100..1500)
//   cas-audio-atten=<dB>     digital attenuation in dB (default 20, clamped to 18..48)
//   cas-audio-gain=<step>    CS35L41 analog gain step (default 4 = 12 dB, clamped to 0..12)
//   cas-audio-freq=<hz>      tone frequency in Hz (default 1000, clamped to 400..4000)
//   cas-audio-no-amp=1       run ADSP/SMMU/MI2S path without powering up the amplifiers
//   cas-audio-openloop=0|1   CS35L41 PLL_CLK_CTRL bit 16 (default 1 = stock audio_cs35l41.ko behavior)
//   cas-audio-dtmf=<ms>      also play a quiet 660 Hz Q6AFE DTMF chirp after the ASM tone (0 = off, clamped to 100..600)
//   cas-audio-diag=1         print the amps' interrupt status, the programmed registers and the MI2S pin mux each step
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <string.h>
extern "C" {
#include "adsp/ShengAdsp.h"
#include "adsp/CasApr.h"
#include "adsp/CasCs35l41.h"
}

extern "C" void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));
extern "C" ShengAdspChannel *sheng_adsp_channel(const char *, uint32_t, uint32_t, int, const ShengAdspClient *, void *)
    __attribute__((weak_import));
extern "C" int sheng_adsp_send(ShengAdspChannel *, const void *, uint32_t) __attribute__((weak_import));

namespace {

constexpr uint64_t kSmmuBase = 0x15000000ULL;
constexpr uint64_t kTlmmWest = 0x0f100000ULL;
constexpr uint64_t kTlmmNorth = 0x0f900000ULL;
constexpr uint64_t kDmaBufPa = 0xd0000000ULL;
constexpr uint32_t kDmaBufBytes = 64u * 1024u;
constexpr uint16_t kAudioStreamId = 0x1801u;
/* ADSP SMMU encoding (verified against stock msm_audio_ion_dma_map and UniXNU-sheng):
 * the DSP packs the audio SMMU context index (stream_id & 0xf = 1) into the upper 32 bits of shared-memory addresses. */
constexpr uint32_t kDmaBufMsw = kAudioStreamId & 0xfu;

constexpr unsigned kPinSck = 133, kPinSd0 = 134, kPinWs = 135, kPinSd1 = 137; // TLMM west (0x0f100000)
constexpr unsigned kPinReset = 114, kPinSda = 119, kPinScl = 120;             // TLMM north (0x0f900000)
constexpr uint32_t kFuncMask = 0x3cu, kPullMask = 0x3u, kDriveMask = 0x1c0u, kOe = 1u << 9, kOut = 1u << 1, kIn = 1u << 0;
constexpr unsigned kI2cHalfUs = 10;

constexpr uint32_t kSampleRate = 48000u;
constexpr uint16_t kChannels = 2u;
constexpr uint16_t kBitWidth = 16u;
constexpr uint32_t kPeriodFrames = 480u;                                      // 10 ms at 48 kHz
constexpr uint32_t kPeriodBytes = kPeriodFrames * kChannels * 2u;             // 1920 B
constexpr uint32_t kSlotStride = 4096u;                                       // 4 KiB-aligned period slots
constexpr uint32_t kSlots = 4u;
constexpr uint8_t kAsmSession = 1u, kAsmStream = 1u;

constexpr uint32_t kAprIntentSize = 512u, kAprIntentCount = 16u;
constexpr uint32_t kRxRing = 16u, kRxMaxBytes = 512u;

// 64-entry sine table (Q15: -32767..32767)
const int16_t kSine64[64] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
    0, -3212, -6393, -9512, -12539, -15446, -18204, -20787, -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329, -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212,
};

// 10^(-atten/20) * 65536 for atten = 18..48 dB (quiet speaker safety range)
const uint16_t kAttenScale[31] = {
    8250, 7353, 6554, 5841, 5206, 4640, 4135, 3685, 3285, 2927, 2609, 2325, 2072,
    1847, 1646, 1467, 1308, 1165, 1039, 926, 825, 735, 655, 584, 521, 464, 414, 369, 328, 293, 261,
};

struct Window {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

bool mapWin(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | cache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmapWin(Window &w) {if (w.map) w.map->release(); w = {};}
uint32_t rd32(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
void wr32(const Window &w, uint64_t at, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(w.va + at) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
void cacheClean(const volatile void *va, uint32_t bytes) {
    const uintptr_t start = reinterpret_cast<uintptr_t>(va) & ~63ULL;
    const uintptr_t end = reinterpret_cast<uintptr_t>(va) + bytes;
    for (uintptr_t p = start; p < end; p += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

__attribute__((format(printf, 1, 2))) void say(const char *fmt, ...) {
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    IOLog("cas-audio: %s\n", line);
    if (cas_wifi_logf) cas_wifi_logf(8, "audio: %s", line);
}

// ---- APR transport over GLINK "apr_audio_svc" ----
struct RxSlot {
    uint32_t length;
    uint8_t data[kRxMaxBytes];
};

IOLock *gLock;
ShengAdspChannel *gAprCh;
volatile int gAprUp;
volatile uint32_t gEventSeq;
RxSlot gRx[kRxRing];
uint32_t gRxHead, gRxCount;
uint32_t gRxDropped;
uint32_t gWriteDoneCount;
uint32_t gWriteDoneErr;
bool gWriteDoneLogged;
bool gDiag; // cas-audio-diag=1
uint32_t gToken = 1;

void wakeAudio() {
    __atomic_fetch_add(&gEventSeq, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gEventSeq);
}

void aprStateCb(void *, int up) {
    __atomic_store_n(&gAprUp, up ? 1 : 0, __ATOMIC_RELEASE);
    wakeAudio();
}

void aprReceiveCb(void *, const uint8_t *data, uint32_t length) {
    if (!gLock || !data || !length || length > kRxMaxBytes) return;
    IOLockLock(gLock);
    if (gRxCount < kRxRing) {
        RxSlot &s = gRx[(gRxHead + gRxCount) % kRxRing];
        memcpy(s.data, data, length);
        s.length = length;
        gRxCount++;
    } else {
        gRxDropped++;
    }
    IOLockUnlock(gLock);
    wakeAudio();
}

bool popRx(RxSlot &out) {
    IOLockLock(gLock);
    const bool have = gRxCount != 0;
    if (have) {
        out = gRx[gRxHead];
        gRxHead = (gRxHead + 1) % kRxRing;
        gRxCount--;
    }
    IOLockUnlock(gLock);
    return have;
}

void waitEventMs(uint32_t ms) {
    const uint32_t seen = __atomic_load_n(&gEventSeq, __ATOMIC_ACQUIRE);
    assert_wait_timeout((event_t)&gEventSeq, THREAD_UNINT, ms, kMillisecondScale);
    if (__atomic_load_n(&gEventSeq, __ATOMIC_ACQUIRE) != seen) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
}

bool sendApr(const uint8_t *pkt, uint32_t len) {
    if (!gAprCh || !sheng_adsp_send || !len) return false;
    for (unsigned tries = 0; tries < 50; ++tries) {
        const int rc = sheng_adsp_send(gAprCh, pkt, len);
        if (rc == 0) return true;
        if (rc != -1) return false;
        IOSleep(10);
    }
    return false;
}

// Waits up to timeoutMs for a specific APR response (or APRV2_IBASIC_RSP_RESULT for cmdOpcode).
// Also counts any ASM_DATA_EVENT_WRITE_DONE_V2 events received along the way.
bool waitAprRsp(uint32_t wantOpcode, uint32_t cmdOpcode, uint32_t timeoutMs, RxSlot &outSlot, CasAprPacket &outPkt, uint32_t *basicStatus) {
    uint64_t deadline;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    for (;;) {
        while (popRx(outSlot)) {
            if (cas_apr_parse(outSlot.data, outSlot.length, &outPkt) != 0) continue;
            if (outPkt.opcode == CAS_ASM_DATA_EVENT_WRITE_DONE_V2) {
                gWriteDoneCount++;
                /* asm_data_event_write_done_v2 payload: lsw(+0), msw(+4), mem_map_handle(+8), status(+12). */
                if (outPkt.payload_size >= 16u) {
                    const uint32_t st = cas_apr_le32(outPkt.payload + 12);
                    if (st) gWriteDoneErr = st;
                    if (gDiag && !gWriteDoneLogged) {
                        gWriteDoneLogged = true;
                        say("write_done[0]: lsw=%x msw=%x hdl=%x st=%x (len=%u)",
                            cas_apr_le32(outPkt.payload + 0), cas_apr_le32(outPkt.payload + 4),
                            cas_apr_le32(outPkt.payload + 8), st, outPkt.payload_size);
                    }
                }
                if (wantOpcode == CAS_ASM_DATA_EVENT_WRITE_DONE_V2) return true;
                continue;
            }
            if (outPkt.opcode == wantOpcode) {
                if (wantOpcode == CAS_APRV2_IBASIC_RSP_RESULT) {
                    if (outPkt.payload_size < 8u) continue;
                    const uint32_t rspCmd = cas_apr_le32(outPkt.payload + 0);
                    const uint32_t st = cas_apr_le32(outPkt.payload + 4);
                    if (cmdOpcode && rspCmd != cmdOpcode) continue;
                    if (basicStatus) *basicStatus = st;
                }
                return true;
            }
            // If expecting a custom response (e.g. ADM_CMDRSP_OPEN or ASM_CMDRSP_MAP), also catch basic error result for that cmd.
            if (outPkt.opcode == CAS_APRV2_IBASIC_RSP_RESULT && cmdOpcode && outPkt.payload_size >= 8u &&
                cas_apr_le32(outPkt.payload + 0) == cmdOpcode) {
                if (basicStatus) *basicStatus = cas_apr_le32(outPkt.payload + 4);
                return false;
            }
        }
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return false;
        uint64_t leftNs = 0;
        absolutetime_to_nanoseconds(deadline - now, &leftNs);
        uint32_t ms = (uint32_t)(leftNs / 1000000ULL) + 1u;
        if (ms > 100u) ms = 100u;
        waitEventMs(ms);
    }
}

bool sendBasicCmd(const char *tag, const uint8_t *pkt, uint32_t len, uint32_t cmdOpcode, uint32_t timeoutMs = 2000u) {
    if (!sendApr(pkt, len)) {say("%s: send failed", tag); return false;}
    RxSlot slot;
    CasAprPacket rsp;
    uint32_t st = 0xffffffffu;
    if (!waitAprRsp(CAS_APRV2_IBASIC_RSP_RESULT, cmdOpcode, timeoutMs, slot, rsp, &st)) {
        say("%s: timeout (op %x)", tag, cmdOpcode);
        return false;
    }
    if (st != 0) {
        say("%s: dsp err %u (op %x)", tag, st, cmdOpcode);
        return false;
    }
    return true;
}

// ---- Bit-banged I2C for CS35L41 on QUP SE3 pins (TLMM north GPIO119 SDA, GPIO120 SCL, GPIO114 reset) ----
struct AmpBus {
    Window resetW, sdaW, sclW;
    volatile uint32_t *ctl[3];
    volatile uint32_t *io[3];
    uint32_t savedCtl[3], savedOut[3];
    bool mapped;
} gBus;

void pinRel(unsigned i) {*gBus.ctl[i] &= ~kOe; __asm__ volatile("dsb sy" ::: "memory");}
void pinLow(unsigned i) {*gBus.ctl[i] |= kOe; __asm__ volatile("dsb sy" ::: "memory");}
bool pinIn(unsigned i) {return (*gBus.io[i] & kIn) != 0;}

bool sclHigh() {
    pinRel(2);
    for (unsigned i = 0; i < 100; ++i) {
        if (pinIn(2)) return true;
        IODelay(10);
    }
    return false;
}
void i2cStart() {
    pinRel(1); sclHigh(); IODelay(kI2cHalfUs);
    pinLow(1); IODelay(kI2cHalfUs);
    pinLow(2); IODelay(kI2cHalfUs);
}
void i2cStop() {
    pinLow(1); IODelay(kI2cHalfUs);
    sclHigh(); IODelay(kI2cHalfUs);
    pinRel(1); IODelay(kI2cHalfUs);
}
bool i2cWrByte(uint8_t b) {
    for (int bit = 7; bit >= 0; --bit) {
        if ((b >> bit) & 1) pinRel(1); else pinLow(1);
        IODelay(kI2cHalfUs);
        sclHigh(); IODelay(kI2cHalfUs);
        pinLow(2);
    }
    pinRel(1); IODelay(kI2cHalfUs);
    sclHigh(); IODelay(kI2cHalfUs / 2);
    const bool ack = !pinIn(1);
    IODelay(kI2cHalfUs / 2);
    pinLow(2); IODelay(kI2cHalfUs);
    return ack;
}
uint8_t i2cRdByte(bool last) {
    uint8_t b = 0;
    pinRel(1);
    for (int bit = 7; bit >= 0; --bit) {
        IODelay(kI2cHalfUs);
        sclHigh(); IODelay(kI2cHalfUs / 2);
        b = (uint8_t)((b << 1) | (pinIn(1) ? 1u : 0u));
        IODelay(kI2cHalfUs / 2);
        pinLow(2);
    }
    if (!last) pinLow(1);
    IODelay(kI2cHalfUs);
    sclHigh(); IODelay(kI2cHalfUs);
    pinLow(2); pinRel(1); IODelay(kI2cHalfUs);
    return b;
}

bool ampRead(uint8_t addr, uint32_t reg, uint32_t &val) {
    bool ok = true;
    i2cStart();
    if (!i2cWrByte((uint8_t)(addr << 1))) ok = false;
    for (int i = 0; ok && i < 4; ++i)
        if (!i2cWrByte((uint8_t)(reg >> (24 - 8 * i)))) ok = false;
    if (ok) {
        i2cStart();
        if (!i2cWrByte((uint8_t)((addr << 1) | 1u))) ok = false;
    }
    if (ok) {
        uint32_t v = 0;
        for (int i = 0; i < 4; ++i) v = (v << 8) | i2cRdByte(i == 3);
        val = v;
    }
    i2cStop();
    return ok;
}

bool ampWrite(uint8_t addr, uint32_t reg, uint32_t val) {
    bool ok = true;
    i2cStart();
    if (!i2cWrByte((uint8_t)(addr << 1))) ok = false;
    for (int i = 0; ok && i < 4; ++i)
        if (!i2cWrByte((uint8_t)(reg >> (24 - 8 * i)))) ok = false;
    for (int i = 0; ok && i < 4; ++i)
        if (!i2cWrByte((uint8_t)(val >> (24 - 8 * i)))) ok = false;
    i2cStop();
    return ok;
}

bool ampRunSteps(uint8_t addr, const CasCs35Step *steps, unsigned count) {
    for (unsigned i = 0; i < count; ++i) {
        const CasCs35Step &s = steps[i];
        if (s.op == Cs35l41DelayMs) {
            IOSleep(s.value);
        } else if (s.op == Cs35l41Write) {
            if (!ampWrite(addr, s.reg, s.value)) {say("amp 0x%02x wr %x fail", addr, s.reg); return false;}
        } else if (s.op == Cs35l41Update) {
            uint32_t cur = 0;
            if (!ampRead(addr, s.reg, cur)) {say("amp 0x%02x rd %x fail", addr, s.reg); return false;}
            const uint32_t next = (cur & ~s.mask) | (s.value & s.mask);
            if (next != cur && !ampWrite(addr, s.reg, next)) {say("amp 0x%02x up %x fail", addr, s.reg); return false;}
        }
    }
    return true;
}

bool ampWaitOtpDone(uint8_t addr) {
    uint32_t s4 = 0;
    bool done = false;
    for (unsigned i = 0; i < 50u; ++i) {
        if (!ampRead(addr, CS35L41_IRQ1_STATUS4, s4)) {say("amp 0x%02x rd st4 fail", addr); return false;}
        if (s4 & CS35L41_IRQ4_OTP_BOOT_DONE) {done = true; break;}
        IOSleep(1);
    }
    uint32_t s3 = 0;
    ampRead(addr, CS35L41_IRQ1_STATUS3, s3);
    if (!done || (s3 & CS35L41_IRQ3_OTP_BOOT_ERR)) {
        say("amp 0x%02x otp boot warn done=%u st3=%x st4=%x", addr, done, s3, s4);
    }
    return true;
}

bool ampUnpackOtp(uint8_t addr) {
    uint32_t otpid = 0;
    if (!ampRead(addr, CS35L41_OTPID, otpid)) {say("amp 0x%02x rd otpid fail", addr); return false;}
    uint32_t words[CS35L41_OTP_SIZE_WORDS] = {};
    for (unsigned i = 0; i < CS35L41_OTP_SIZE_WORDS; ++i) {
        if (!ampRead(addr, CS35L41_OTP_MEM0 + 4u * i, words[i])) {
            say("amp 0x%02x rd otp[%u] fail", addr, i);
            return false;
        }
    }
    CasCs35OtpUpdate updates[CAS_CS35_MAX_OTP_REGS];
    const int n = cas_cs35l41_otp_unpack(otpid, words, updates, CAS_CS35_MAX_OTP_REGS);
    if (n < 0) {
        say("amp 0x%02x otp unsupported otpid=%x w0=%x w2=%x", addr, otpid, words[0], words[2]);
        return true;
    }
    if (!ampWrite(addr, CS35L41_TEST_KEY_CTRL, 0x55u) || !ampWrite(addr, CS35L41_TEST_KEY_CTRL, 0xaau)) {
        say("amp 0x%02x otp unlock fail", addr);
        return false;
    }
    bool ok = true;
    unsigned written = 0;
    for (int i = 0; i < n; ++i) {
        uint32_t cur = 0;
        if (!ampRead(addr, updates[i].reg, cur)) {
            say("amp 0x%02x otp rd %x fail", addr, updates[i].reg);
            ok = false;
            break;
        }
        const uint32_t next = (cur & ~updates[i].mask) | (updates[i].value & updates[i].mask);
        if (next != cur) {
            if (!ampWrite(addr, updates[i].reg, next)) {
                say("amp 0x%02x otp wr %x fail", addr, updates[i].reg);
                ok = false;
                break;
            }
            written++;
        }
    }
    const bool locked = ampWrite(addr, CS35L41_TEST_KEY_CTRL, 0xccu) && ampWrite(addr, CS35L41_TEST_KEY_CTRL, 0x33u);
    if (!locked) say("amp 0x%02x otp lock fail", addr);
    if (ok && locked) say("amp 0x%02x otp id=%u applied %u/%d regs", addr, otpid, written, n);
    return ok && locked;
}

bool ampBusInit() {
    if (!mapWin(gBus.resetW, kTlmmNorth + kPinReset * 0x1000ULL, 0x1000) ||
        !mapWin(gBus.sdaW, kTlmmNorth + kPinSda * 0x1000ULL, 0x1000) ||
        !mapWin(gBus.sclW, kTlmmNorth + kPinScl * 0x1000ULL, 0x1000)) {
        say("amp gpio map fail");
        return false;
    }
    Window *ws[3] = {&gBus.resetW, &gBus.sdaW, &gBus.sclW};
    for (unsigned i = 0; i < 3; ++i) {
        gBus.ctl[i] = reinterpret_cast<volatile uint32_t *>(ws[i]->va);
        gBus.io[i] = reinterpret_cast<volatile uint32_t *>(ws[i]->va + 4);
        gBus.savedCtl[i] = *gBus.ctl[i];
        gBus.savedOut[i] = *gBus.io[i] & kOut;
    }
    gBus.mapped = true;
    // Open-drain I2C pins: output latch 0, GPIO input (released)
    for (unsigned i = 1; i < 3; ++i) {
        *gBus.io[i] &= ~kOut;
        *gBus.ctl[i] = gBus.savedCtl[i] & ~(kFuncMask | kOe | kPullMask | kDriveMask);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    IODelay(100);
    if (!pinIn(1) || !pinIn(2)) {
        say("i2c bus stuck low (%u %u)", pinIn(1), pinIn(2));
        return false;
    }
    // Clean reset pulse on shared GPIO114: low 2 ms, then high 5 ms
    *gBus.io[0] &= ~kOut;
    *gBus.ctl[0] = (gBus.savedCtl[0] & ~(kFuncMask | kPullMask)) | kOe;
    __asm__ volatile("dsb sy" ::: "memory");
    IOSleep(2);
    *gBus.io[0] |= kOut;
    __asm__ volatile("dsb sy" ::: "memory");
    IOSleep(5);
    return true;
}

void ampBusShutdown() {
    if (!gBus.mapped) return;
    // Hold amps in reset (low) and restore I2C pins as found
    *gBus.io[0] &= ~kOut;
    *gBus.ctl[0] = (gBus.savedCtl[0] & ~(kFuncMask | kPullMask)) | kOe;
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned i = 1; i < 3; ++i) {
        *gBus.ctl[i] = gBus.savedCtl[i] & ~kOe;
        *gBus.io[i] = (*gBus.io[i] & ~kOut) | gBus.savedOut[i];
        *gBus.ctl[i] = gBus.savedCtl[i];
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

// ---- TERT_MI2S pins (TLMM west 0x0f100000) ----
Window gMi2sPins[4];
bool setupMi2sPins() {
    // Verified from stock Kona kernel pinctrl table:
    // GPIO133 func 1 = mi2s2_sck, GPIO134 func 1 = mi2s2_data0, GPIO135 func 1 = mi2s2_ws, GPIO137 func 3 = mi2s2_data1.
    // 8 mA drive = (8/2 - 1) << 6 = 3 << 6 = 0xc0, bias-disable (pull=0).
    static const struct {unsigned pin; uint32_t func;} cfg[4] = {
        {kPinSck, 1u}, {kPinSd0, 1u}, {kPinWs, 1u}, {kPinSd1, 3u},
    };
    for (unsigned i = 0; i < 4; ++i) {
        if (!mapWin(gMi2sPins[i], kTlmmWest + cfg[i].pin * 0x1000ULL, 0x1000)) {
            say("mi2s pin %u map fail", cfg[i].pin);
            return false;
        }
        wr32(gMi2sPins[i], 0, (cfg[i].func << 2) | (3u << 6));
    }
    return true;
}

// ---- apps_smmu (0x15000000) pass-through bank for ADSP audio stream 0x1801 ----
// Follows WifiProbe.c's proven cas rules: never touch any bank referenced by a valid SMR or with SCTLR.M=1,
// pick a free non-TRANSLATE SMR slot, configure CBA2R=VA64, CBAR=S1_TRANS_S2_BYPASS, SCTLR=0, S2CR before SMR.
Window gSmmuW;
uint64_t gSmmuCbOff;
bool setupAudioSmmu() {
    Window hdr = {};
    if (!mapWin(hdr, kSmmuBase, 0x1000)) {say("smmu hdr map fail"); return false;}
    const uint32_t scr0 = rd32(hdr, 0), id0 = rd32(hdr, 0x20), id1 = rd32(hdr, 0x24);
    unmapWin(hdr);
    unsigned count = id0 & 0xffu;
    const unsigned banks = id1 & 0xffu;
    const unsigned pages = 1u << (((id1 >> 28) & 7u) + 1u);
    if ((scr0 & (1u << 3)) || !count || count > 128u || (id1 >> 31) || banks < 9u || banks > 128u ||
        pages > 128u || (pages + banks) * 4096u > 0xd0000u) {
        say("smmu bad geom scr0=%x id0=%x id1=%x", scr0, id0, id1);
        return false;
    }
    if (!mapWin(gSmmuW, kSmmuBase, (uint64_t)(pages + banks) * 4096ULL)) {say("smmu full map fail"); return false;}
    uint32_t used[4] = {};
    unsigned slot = 0xffu;
    bool already = false;
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t smr = rd32(gSmmuW, 0x800u + 4u * i);
        const uint32_t s2cr = rd32(gSmmuW, 0xc00u + 4u * i);
        if (smr & 0x80000000u) {
            const uint32_t mask = (smr >> 16) & 0x7fffu;
            if (((smr ^ kAudioStreamId) & 0x7fffu & ~mask) == 0) {
                say("smmu 0x%x already in slot %u (smr=%x s2cr=%x)", kAudioStreamId, i, smr, s2cr);
                if (!mask && ((s2cr >> 16) & 3u) == 0) {
                    const unsigned b = s2cr & 0xffu;
                    if (b < banks && !(rd32(gSmmuW, (uint64_t)(pages + b) * 4096u) & 1u)) {
                        already = true;
                        slot = i;
                        gSmmuCbOff = (uint64_t)(pages + b) * 4096ULL;
                    }
                }
                if (!already) return false;
            }
            if (((s2cr >> 16) & 3u) == 0) used[(s2cr & 0x7fu) >> 5] |= 1u << (s2cr & 31u);
            continue;
        }
        if (((s2cr >> 16) & 3u) == 0) continue; // skip firmware-reserved TRANSLATE slots
        if (slot == 0xffu) slot = i;
    }
    if (already) return true;
    if (slot == 0xffu) {say("smmu no free slot"); return false;}
    unsigned bank = 0xffu;
    for (unsigned b = banks - 1; b >= 1; --b) {
        if (!(used[b >> 5] & (1u << (b & 31u))) && !(rd32(gSmmuW, (uint64_t)(pages + b) * 4096u) & 1u)) {
            bank = b;
            break;
        }
    }
    if (bank == 0xffu) {say("smmu no free bank"); return false;}
    const uint64_t cb = (uint64_t)(pages + bank) * 4096ULL;
    const uint64_t cbar = 0x1000ULL + 4ULL * bank;
    const uint64_t cba2r = 0x1800ULL + 4ULL * bank;
    wr32(gSmmuW, cb, 0);
    if (rd32(gSmmuW, cba2r) != 1u) wr32(gSmmuW, cba2r, 1u);
    if (rd32(gSmmuW, cba2r) == 1u) wr32(gSmmuW, cbar, 0x10000u); // S1_TRANS_S2_BYPASS
    if (rd32(gSmmuW, cb) != 0 || rd32(gSmmuW, cba2r) != 1u || ((rd32(gSmmuW, cbar) >> 16) & 3u) != 1u) {
        say("smmu bank %u readback fail (sctlr=%x cba2r=%x cbar=%x)", bank, rd32(gSmmuW, cb), rd32(gSmmuW, cba2r), rd32(gSmmuW, cbar));
        return false;
    }
    wr32(gSmmuW, 0xc00u + 4u * slot, bank);
    if (rd32(gSmmuW, 0xc00u + 4u * slot) != bank) {say("smmu s2cr readback fail"); return false;}
    const uint32_t wantSmr = 0x80000000u | kAudioStreamId;
    wr32(gSmmuW, 0x800u + 4u * slot, wantSmr);
    if (rd32(gSmmuW, 0x800u + 4u * slot) != wantSmr) {say("smmu smr readback fail"); return false;}
    gSmmuCbOff = cb;
    say("smmu 0x%x -> slot %u bank %u (gfsr %x)", kAudioStreamId, slot, bank, rd32(gSmmuW, 0x48));
    return true;
}

// ---- Tone generator (fixed-point phase accumulator with 20 ms linear fade-in/fade-out) ----
void fillTonePeriod(int16_t *dst, uint32_t periodIndex, uint32_t totalPeriods, uint32_t freqHz, uint32_t attenDb, uint32_t &phaseAcc) {
    const uint32_t scale = kAttenScale[attenDb - 18u]; // 0..65536
    const uint32_t phaseStep = (uint32_t)(((uint64_t)freqHz << 32) / kSampleRate);
    const uint32_t fadeFrames = 2u * kPeriodFrames; // 20 ms fade-in and fade-out
    const uint32_t totalFrames = totalPeriods * kPeriodFrames;
    const uint32_t baseFrame = periodIndex * kPeriodFrames;
    for (uint32_t i = 0; i < kPeriodFrames; ++i) {
        const uint32_t f = baseFrame + i;
        uint32_t env = 256u;
        if (f < fadeFrames) env = (f * 256u) / fadeFrames;
        else if (f + fadeFrames > totalFrames) env = ((totalFrames - f) * 256u) / fadeFrames;
        const int32_t raw = kSine64[phaseAcc >> 26];
        phaseAcc += phaseStep;
        const int32_t sample = (int32_t)(((int64_t)raw * (int64_t)scale * (int64_t)env) >> 24);
        dst[2 * i] = (int16_t)sample;
        dst[2 * i + 1] = (int16_t)sample;
    }
    cacheClean(dst, kPeriodBytes);
}

void dumpAmpState(const char *when, bool full = true);

bool checkAmpsClean(const char *when, uint32_t outIrq[2][2], bool fullDiag = true) {
    const uint8_t addrs[2] = {0x40, 0x42};
    if (gDiag) dumpAmpState(when, fullDiag);
    bool ok = true;
    for (unsigned a = 0; a < 2; ++a) {
        uint32_t s1 = 0, s2 = 0;
        if (!ampRead(addrs[a], CS35L41_IRQ1_STATUS1, s1) || !ampRead(addrs[a], CS35L41_IRQ1_STATUS2, s2)) {
            say("%s: amp 0x%02x status rd fail", when, addrs[a]);
            ok = false;
            continue;
        }
        outIrq[a][0] = s1;
        outIrq[a][1] = s2;
        if ((s1 & CS35L41_IRQ1_ERRORS) || (s2 & CS35L41_IRQ2_DC_ERR)) {
            say("%s: amp 0x%02x FAULT irq1=%x irq2=%x", when, addrs[a], s1, s2);
            ok = false;
        }
    }
    return ok;
}

// cas-audio-diag=1: what the amps report and what the probe actually programmed, at each step of the tone.
// PLL_LOCK (STATUS3 bit 1) staying 0 while the stream runs means no BCLK/FSYNC reached the amp, whatever the DSP says.
void dumpAmpState(const char *when, bool full) {
    static const struct {uint32_t reg; const char *name;} regs[] = {
        {CS35L41_PLL_CLK_CTRL, "pll"}, {CS35L41_GLOBAL_CLK_CTRL, "gclk"}, {CS35L41_FS_MON_0, "fsmon"},
        {CS35L41_SP_ENABLES, "spen"}, {CS35L41_SP_FORMAT, "fmt"}, {CS35L41_SP_FRAME_RX_SLOT, "slot"},
        {CS35L41_SP_RX_WL, "wl"}, {CS35L41_DAC_PCM1_SRC, "src"}, {CS35L41_AMP_DIG_VOL_CTRL, "vol"},
        {CS35L41_AMP_GAIN_CTRL, "gain"}, {CS35L41_PWR_CTRL1, "pw1"}, {CS35L41_PWR_CTRL2, "pw2"},
    };
    static const struct {uint32_t reg; const char *name;} xregs[] = {
        {CS35L41_OTPID, "otpid"}, {CS35L41_PWR_CTRL3, "pw3"}, {CS35L41_CTRL_OVRRIDE, "ovr"},
        {CS35L41_AMP_OUT_MUTE, "mute"}, {CS35L41_BSTCVRT_VCTRL1, "v1"}, {CS35L41_BSTCVRT_VCTRL2, "v2"},
        {CS35L41_VPBR_CFG, "vpbr"}, {CS35L41_VPBR_STATUS, "vpst"}, {CS35L41_NG_CFG, "ng"},
        {CS35L41_DAC_MSM_CFG, "dacm"},
    };
    const uint8_t addrs[2] = {0x40, 0x42};
    for (unsigned a = 0; a < 2; ++a) {
        uint32_t s[4] = {};
        for (unsigned i = 0; i < 4; ++i) ampRead(addrs[a], CS35L41_IRQ1_STATUS1 + 4u * i, s[i]);
        say("%s: amp %02x st %x %x %x %x pll %u otp %u ramp %u", when, addrs[a], s[0], s[1], s[2], s[3],
            !!(s[2] & CS35L41_IRQ3_PLL_LOCK), !!(s[3] & CS35L41_IRQ4_OTP_BOOT_DONE), !!(s[1] & 1u));
        if (!full) continue;
        uint32_t v[12] = {};
        for (unsigned i = 0; i < 12; ++i) ampRead(addrs[a], regs[i].reg, v[i]);
        say("%s: amp %02x %s %x %s %x %s %x %s %x %s %x %s %x", when, addrs[a],
            regs[0].name, v[0], regs[1].name, v[1], regs[2].name, v[2], regs[3].name, v[3], regs[4].name, v[4], regs[5].name, v[5]);
        say("%s: amp %02x %s %x %s %x %s %x %s %x %s %x %s %x", when, addrs[a],
            regs[6].name, v[6], regs[7].name, v[7], regs[8].name, v[8], regs[9].name, v[9], regs[10].name, v[10], regs[11].name, v[11]);
        uint32_t xv[10] = {};
        for (unsigned i = 0; i < 10; ++i) ampRead(addrs[a], xregs[i].reg, xv[i]);
        say("%s: amp %02x %s %x %s %x %s %x %s %x %s %x", when, addrs[a],
            xregs[0].name, xv[0], xregs[1].name, xv[1], xregs[2].name, xv[2], xregs[3].name, xv[3], xregs[4].name, xv[4]);
        say("%s: amp %02x %s %x %s %x %s %x %s %x %s %x", when, addrs[a],
            xregs[5].name, xv[5], xregs[6].name, xv[6], xregs[7].name, xv[7], xregs[8].name, xv[8], xregs[9].name, xv[9]);
    }
    if (full) {
        say("%s: pins %x %x %x %x", when, rd32(gMi2sPins[0], 0), rd32(gMi2sPins[1], 0), rd32(gMi2sPins[2], 0),
            rd32(gMi2sPins[3], 0));
    }
}

void powerDownBothAmps() {
    CasCs35Step steps[CAS_CS35_MAX_STEPS];
    const unsigned n = cas_cs35l41_power_down_steps(steps);
    ampRunSteps(0x40, steps, n);
    ampRunSteps(0x42, steps, n);
}

void audioThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "cas-audio-tone");

    uint32_t toneMs = 1000u, attenDb = 20u, gainStep = 4u, freqHz = 1000u, noAmp = 0u, openloop = 1u, dtmfMs = 0u;
    PE_parse_boot_argn("cas-audio-tone-ms", &toneMs, sizeof toneMs);
    PE_parse_boot_argn("cas-audio-atten", &attenDb, sizeof attenDb);
    PE_parse_boot_argn("cas-audio-gain", &gainStep, sizeof gainStep);
    PE_parse_boot_argn("cas-audio-freq", &freqHz, sizeof freqHz);
    PE_parse_boot_argn("cas-audio-no-amp", &noAmp, sizeof noAmp);
    PE_parse_boot_argn("cas-audio-openloop", &openloop, sizeof openloop);
    PE_parse_boot_argn("cas-audio-dtmf", &dtmfMs, sizeof dtmfMs);
    uint32_t diag = 0;
    PE_parse_boot_argn("cas-audio-diag", &diag, sizeof diag);
    gDiag = diag != 0;
    // Playback line: the machine driver's qcom,msm-mi2s-tx-lines is 2, i.e. AFE_PORT_I2S_SD1 (TLMM GPIO137).
    uint32_t sdLine = 2u;
    PE_parse_boot_argn("cas-audio-sd", &sdLine, sizeof sdLine);
    const uint16_t i2sLine = sdLine == 1u ? CAS_AFE_I2S_SD0 : CAS_AFE_I2S_SD1;
    if (toneMs < 100u) toneMs = 100u;
    if (toneMs > 1500u) toneMs = 1500u;
    if (attenDb < 18u) attenDb = 18u;
    if (attenDb > 48u) attenDb = 48u;
    if (gainStep > 12u) gainStep = 12u;
    if (freqHz < 400u) freqHz = 400u;
    if (freqHz > 4000u) freqHz = 4000u;
    if (dtmfMs != 0u) {
        if (dtmfMs < 100u) dtmfMs = 100u;
        if (dtmfMs > 600u) dtmfMs = 600u;
    }

    // 1. Wait for GLINK "apr_audio_svc" to come up (ADSP boots ~45-95 s after kernel start)
    uint64_t deadline;
    clock_interval_to_deadline(150000u, kMillisecondScale, &deadline);
    while (!__atomic_load_n(&gAprUp, __ATOMIC_ACQUIRE)) {
        if (mach_absolute_time() >= deadline) {
            say("timeout waiting for apr_audio_svc");
            return;
        }
        waitEventMs(250u);
    }
    say("apr_audio_svc up (tone %u ms, %u Hz, -%u dB, gain %u, ol %u, dtmf %u, noamp %u)",
        toneMs, freqHz, attenDb, gainStep, openloop, dtmfMs, noAmp);
    IOSleep(200);

    // 2. Q6Core readiness + service versions
    uint8_t pkt[256];
    RxSlot slot;
    CasAprPacket rsp;
    bool q6Ready = false;
    for (unsigned tries = 0; tries < 10 && !q6Ready; ++tries) {
        const uint32_t len = cas_apr_core_get_state(pkt, sizeof pkt, gToken++);
        uint32_t st = 0;
        if (sendApr(pkt, len) && waitAprRsp(CAS_AVCS_CMDRSP_ADSP_EVENT_STATE, CAS_AVCS_CMD_ADSP_EVENT_GET_STATE, 1000u, slot, rsp, &st)) {
            const uint32_t state = rsp.payload_size >= 4u ? cas_apr_le32(rsp.payload) : 0u;
            say("q6core state=%u (try %u)", state, tries);
            if (state == 1u) q6Ready = true;
        }
        if (!q6Ready) IOSleep(300);
    }
    if (!q6Ready) {say("q6core not ready"); return;}

    int afeVer = -1, asmVer = -1, admVer = -1;
    {
        const uint32_t len = cas_apr_core_get_versions(pkt, sizeof pkt, gToken++);
        uint32_t st = 0;
        if (sendApr(pkt, len) && waitAprRsp(CAS_AVCS_GET_VERSIONS_RSP, CAS_AVCS_GET_VERSIONS, 1500u, slot, rsp, &st)) {
            afeVer = cas_apr_core_find_version(rsp.payload, rsp.payload_size, CAS_APR_SVC_AFE);
            asmVer = cas_apr_core_find_version(rsp.payload, rsp.payload_size, CAS_APR_SVC_ASM);
            admVer = cas_apr_core_find_version(rsp.payload, rsp.payload_size, CAS_APR_SVC_ADM);
            say("avcs vers: afe=%d asm=%d adm=%d", afeVer, asmVer, admVer);
        } else {
            say("avcs versions query failed (st=%u)", st);
        }
    }

    // 3. Low-DRAM DMA buffer + apps_smmu bypass for stream 0x1801
    Window dmaW = {};
    if (!mapWin(dmaW, kDmaBufPa, kDmaBufBytes, kIOMapWriteCombineCache)) {
        say("dma buffer map fail at %llx", (unsigned long long)kDmaBufPa);
        return;
    }
    memset(const_cast<uint8_t *>(dmaW.va), 0, kDmaBufBytes);
    cacheClean(dmaW.va, kDmaBufBytes);

    if (!setupAudioSmmu()) {
        unmapWin(dmaW);
        return;
    }

    // 4. TERT_MI2S pins + CS35L41 I2C init (still muted & powered down)
    if (!setupMi2sPins()) {
        unmapWin(dmaW);
        return;
    }

    bool ampsReady = false;
    if (!noAmp) {
        if (!ampBusInit()) {
            unmapWin(dmaW);
            return;
        }
        const uint8_t addrs[2] = {0x40, 0x42};
        const unsigned slots[2] = {1u, 0u}; // 0x40 = right/main (slot 1), 0x42 = earpiece/RCV (slot 0)
        bool bothOk = true;
        for (unsigned a = 0; a < 2; ++a) {
            if (!ampWaitOtpDone(addrs[a])) {
                bothOk = false;
                break;
            }
            uint32_t devid = 0, revid = 0, pwr2 = 0;
            if (!ampRead(addrs[a], CS35L41_DEVID, devid) || !ampRead(addrs[a], CS35L41_REVID, revid) ||
                !ampRead(addrs[a], CS35L41_PWR_CTRL2, pwr2)) {
                say("amp 0x%02x id rd fail", addrs[a]);
                bothOk = false;
                break;
            }
            say("amp 0x%02x id=%x rev=%x pwr2=%x", addrs[a], devid, revid, pwr2);
            if (devid != CS35L41_DEVID_EXPECTED || revid != CS35L41_REVID_B2) {
                say("amp 0x%02x unexpected id/rev", addrs[a]);
                bothOk = false;
                break;
            }
            CasCs35Step steps[CAS_CS35_MAX_STEPS];
            const unsigned en = cas_cs35l41_errata_steps(steps);
            if (!ampRunSteps(addrs[a], steps, en) || !ampUnpackOtp(addrs[a])) {
                bothOk = false;
                break;
            }
            const unsigned n = cas_cs35l41_init_steps(steps, slots[a], gainStep, openloop);
            if (!ampRunSteps(addrs[a], steps, n)) {
                bothOk = false;
                break;
            }
        }
        if (!bothOk) {
            ampBusShutdown();
            unmapWin(dmaW);
            return;
        }
        ampsReady = true;
        say("amps initialized (0x40 slot 1, 0x42 slot 0, gain %u)", gainStep);
        if (gDiag) dumpAmpState("init");
    }

    // 5. Q6AFE: enable TERT_MI2S_IBIT (1.536 MHz), configure I2S on port 0x1004, start port
    bool clkOn = false, afeStarted = false, admOpened = false, asmOpened = false, asmMapped = false;
    uint16_t coppId = 0xffffu;
    uint32_t memHandle = 0;

    do {
        uint32_t len = cas_apr_afe_set_clock(pkt, sizeof pkt, gToken++, CAS_AFE_CLK_ID_TER_MI2S_IBIT, 1536000u, 1u);
        if (!sendBasicCmd("afe-clk-on", pkt, len, CAS_AFE_SVC_CMD_SET_PARAM)) break;
        clkOn = true;

        len = cas_apr_afe_set_i2s(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX, kSampleRate, kBitWidth,
                                  i2sLine, CAS_AFE_I2S_STEREO, CAS_AFE_I2S_WS_INTERNAL);
        if (!sendBasicCmd("afe-i2s-cfg", pkt, len, CAS_AFE_PORT_CMD_SET_PARAM_V2)) break;

        len = cas_apr_afe_port_cmd(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_CMD_DEVICE_START, CAS_AFE_PORT_TERTIARY_MI2S_RX);
        if (!sendBasicCmd("afe-start", pkt, len, CAS_AFE_PORT_CMD_DEVICE_START)) break;
        afeStarted = true;
        say("afe TERT_MI2S_RX started (1.536 MHz, line sd%u)", i2sLine == CAS_AFE_I2S_SD0 ? 0u : 1u);

        // 6. Q6ADM: open device (V8 when admVer >= 3, else V5; fallback to V5 if V8 fails)
        bool useV8 = admVer >= 3;
        for (int attempt = 0; attempt < 2 && !admOpened; ++attempt) {
            const uint32_t cmdOp = useV8 ? CAS_ADM_CMD_DEVICE_OPEN_V8 : CAS_ADM_CMD_DEVICE_OPEN_V5;
            const uint32_t rspOp = useV8 ? CAS_ADM_CMDRSP_DEVICE_OPEN_V8 : CAS_ADM_CMDRSP_DEVICE_OPEN_V5;
            len = useV8
                ? cas_apr_adm_open_v8(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX, kSampleRate, kChannels, kBitWidth, CAS_ADM_TOPOLOGY_DEFAULT)
                : cas_apr_adm_open_v5(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX, kSampleRate, kChannels, kBitWidth, CAS_ADM_TOPOLOGY_DEFAULT);
            uint32_t errSt = 0xffffffffu;
            if (sendApr(pkt, len) && waitAprRsp(rspOp, cmdOp, 2000u, slot, rsp, &errSt)) {
                const uint32_t st = rsp.payload_size >= 4u ? cas_apr_le32(rsp.payload) : 0xffffffffu;
                const uint16_t cid = rsp.payload_size >= 6u ? cas_apr_le16(rsp.payload + 4) : 0xffffu;
                say("adm open v%d: st=%u copp=%u", useV8 ? 8 : 5, st, cid);
                if (st == 0 && cid != 0xffffu) {
                    coppId = cid;
                    admOpened = true;
                    break;
                }
            } else {
                say("adm open v%d fail (st=%u)", useV8 ? 8 : 5, errSt);
            }
            useV8 = !useV8;
        }
        if (!admOpened) break;

        len = cas_apr_adm_set_volume(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX, coppId, CAS_VOL_UNITY_GAIN);
        if (sendBasicCmd("adm-vol", pkt, len, CAS_ADM_CMD_SET_PP_PARAMS_V5)) say("adm unity gain set");

        // 7. Q6ASM: open write stream, set unity gain, map 64 KiB DMA buffer, set PCM media format, map ADM matrix, run stream
        len = cas_apr_asm_open_write(pkt, sizeof pkt, gToken++, kAsmSession, kAsmStream, kBitWidth);
        if (!sendBasicCmd("asm-open", pkt, len, CAS_ASM_STREAM_CMD_OPEN_WRITE_V3)) break;
        asmOpened = true;

        len = cas_apr_asm_set_volume(pkt, sizeof pkt, gToken++, kAsmSession, kAsmStream, CAS_VOL_UNITY_GAIN);
        if (sendBasicCmd("asm-vol", pkt, len, CAS_ASM_STREAM_CMD_SET_PP_PARAMS_V2)) say("asm unity gain set");

        len = cas_apr_asm_mem_map(pkt, sizeof pkt, kAsmSession, (uint32_t)kDmaBufPa, kDmaBufMsw, kDmaBufBytes);
        {
            uint32_t errSt = 0xffffffffu;
            if (!sendApr(pkt, len) || !waitAprRsp(CAS_ASM_CMDRSP_SHARED_MEM_MAP, CAS_ASM_CMD_SHARED_MEM_MAP_REGIONS, 2000u, slot, rsp, &errSt) ||
                rsp.payload_size < 4u) {
                say("asm-map fail (st=%u)", errSt);
                break;
            }
            memHandle = cas_apr_le32(rsp.payload);
            asmMapped = true;
            say("asm mapped handle=%x", memHandle);
        }

        len = cas_apr_asm_media_fmt_pcm(pkt, sizeof pkt, gToken++, kAsmSession, kAsmStream, kSampleRate, kChannels, kBitWidth);
        if (!sendBasicCmd("asm-fmt", pkt, len, CAS_ASM_DATA_CMD_MEDIA_FMT_V2)) break;

        len = cas_apr_adm_matrix_map(pkt, sizeof pkt, gToken++, kAsmSession, coppId);
        if (!sendBasicCmd("adm-map", pkt, len, CAS_ADM_CMD_MATRIX_MAP_ROUTINGS_V5)) break;

        len = cas_apr_asm_run(pkt, sizeof pkt, gToken++, kAsmSession, kAsmStream);
        if (!sendBasicCmd("asm-run", pkt, len, CAS_ASM_SESSION_CMD_RUN_V2)) break;
        say("dsp path running; priming 4 silent periods");

        // 8. Prime 4 silent periods so I2S clocks & framing settle before amps power up
        gWriteDoneCount = 0;
        gWriteDoneErr = 0;
        gWriteDoneLogged = false;
        uint32_t sent = 0;
        for (uint32_t s = 0; s < kSlots; ++s) {
            const uint32_t off = s * kSlotStride;
            memset(const_cast<uint8_t *>(dmaW.va + off), 0, kPeriodBytes);
            cacheClean(dmaW.va + off, kPeriodBytes);
            len = cas_apr_asm_write(pkt, sizeof pkt, (s << 16) | 0x02000000u, kAsmSession, kAsmStream,
                                    (uint32_t)(kDmaBufPa + off), kDmaBufMsw, memHandle, kPeriodBytes, sent);
            if (!sendApr(pkt, len)) {say("prime write %u fail", s); break;}
            sent++;
        }
        IOSleep(20);

        // Power up both amps and check status / PLL lock / faults
        uint32_t irqPre[2][2] = {}, irqMid[2][2] = {}, irqPost[2][2] = {};
        bool ampsUp = false;
        if (ampsReady) {
            CasCs35Step pup[CAS_CS35_MAX_STEPS];
            const unsigned pn = cas_cs35l41_power_up_steps(pup);
            if (!ampRunSteps(0x40, pup, pn) || !ampRunSteps(0x42, pup, pn)) {
                powerDownBothAmps();
                break;
            }
            ampsUp = true;
            IOSleep(10);
            if (!checkAmpsClean("pup", irqPre)) {
                powerDownBothAmps();
                ampsUp = false;
                break;
            }
            say("amps up: 0x40 irq %x/%x, 0x42 irq %x/%x", irqPre[0][0], irqPre[0][1], irqPre[1][0], irqPre[1][1]);
        }

        // Stream tone periods + 2 silent tail periods
        const uint32_t tonePeriods = toneMs / 10u;
        const uint32_t totalPeriods = tonePeriods + 2u;
        uint32_t phaseAcc = 0;
        uint32_t nextTone = 0;
        bool aborted = false;
        while (nextTone < totalPeriods && !aborted) {
            // Wait until fewer than kSlots periods are in flight
            if (sent - gWriteDoneCount >= kSlots) {
                if (!waitAprRsp(CAS_ASM_DATA_EVENT_WRITE_DONE_V2, 0, 500u, slot, rsp, nullptr)) {
                    say("write_done timeout at sent=%u done=%u gfsr=%x", sent, gWriteDoneCount, rd32(gSmmuW, 0x48));
                    aborted = true;
                    break;
                }
            }
            const uint32_t s = sent % kSlots;
            const uint32_t off = s * kSlotStride;
            int16_t *dst = reinterpret_cast<int16_t *>(const_cast<uint8_t *>(dmaW.va + off));
            if (nextTone < tonePeriods) {
                fillTonePeriod(dst, nextTone, tonePeriods, freqHz, attenDb, phaseAcc);
            } else {
                memset(dst, 0, kPeriodBytes);
                cacheClean(dst, kPeriodBytes);
            }
            len = cas_apr_asm_write(pkt, sizeof pkt, (s << 16) | 0x02000000u, kAsmSession, kAsmStream,
                                    (uint32_t)(kDmaBufPa + off), kDmaBufMsw, memHandle, kPeriodBytes, sent);
            if (!sendApr(pkt, len)) {say("tone write %u fail", sent); aborted = true; break;}
            sent++;
            nextTone++;

            if (ampsUp && nextTone == 20u) {
                if (!checkAmpsClean("mid", irqMid, false)) {
                    powerDownBothAmps();
                    ampsUp = false;
                    aborted = true;
                    break;
                }
            }
        }

        // Wait for remaining queued periods to finish
        uint64_t drainEnd;
        clock_interval_to_deadline(500u, kMillisecondScale, &drainEnd);
        while (gWriteDoneCount < sent && mach_absolute_time() < drainEnd) {
            if (!waitAprRsp(CAS_ASM_DATA_EVENT_WRITE_DONE_V2, 0, 100u, slot, rsp, nullptr)) break;
        }

        if (ampsUp) checkAmpsClean("end", irqPost);

        // Optional AFE-internal DTMF bisection chirp (bypasses ASM/ADM/SMMU/DRAM; pure 660 Hz at ~-20.5 dB Q13)
        if (!aborted && dtmfMs != 0u && (ampsUp || noAmp)) {
            IOSleep(200);
            len = cas_apr_afe_dtmf_ctl(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX,
                                       (int64_t)dtmfMs, 660u, 660u, 0x0300u);
            if (sendBasicCmd("afe-dtmf-on", pkt, len, CAS_AFE_PORTS_CMD_DTMF_CTL)) {
                say("afe dtmf 660 Hz %u ms (-20 dB) started", dtmfMs);
                IOSleep(dtmfMs + 100u);
                len = cas_apr_afe_dtmf_ctl(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX,
                                           0, 660u, 660u, 0u);
                sendBasicCmd("afe-dtmf-off", pkt, len, CAS_AFE_PORTS_CMD_DTMF_CTL, 1000u);
                if (ampsUp) {
                    uint32_t irqDtmf[2][2] = {};
                    checkAmpsClean("dtmf", irqDtmf, false);
                }
            }
        }

        if (ampsUp) {
            powerDownBothAmps();
            ampsUp = false;
        }
        const uint32_t cbFsr = gSmmuCbOff ? rd32(gSmmuW, gSmmuCbOff + 0x58u) : 0u;
        const uint32_t cbFar = gSmmuCbOff ? rd32(gSmmuW, gSmmuCbOff + 0x60u) : 0u;
        say("tone done: sent %u done %u err %u drop %u gfsr %x cb %x/%x, mid %x/%x %x/%x, end %x/%x %x/%x",
            sent, gWriteDoneCount, gWriteDoneErr, gRxDropped, rd32(gSmmuW, 0x48), cbFsr, cbFar,
            irqMid[0][0], irqMid[0][1], irqMid[1][0], irqMid[1][1],
            irqPost[0][0], irqPost[0][1], irqPost[1][0], irqPost[1][1]);
    } while (false);

    // 9. Clean teardown (amps already powered down; now hold reset low and close DSP path)
    if (ampsReady) ampBusShutdown();
    if (asmOpened) {
        const uint32_t len = cas_apr_asm_close(pkt, sizeof pkt, gToken++, kAsmSession, kAsmStream);
        sendBasicCmd("asm-close", pkt, len, CAS_ASM_STREAM_CMD_CLOSE, 1000u);
    }
    if (asmMapped) {
        const uint32_t len = cas_apr_asm_mem_unmap(pkt, sizeof pkt, kAsmSession, memHandle);
        sendBasicCmd("asm-unmap", pkt, len, CAS_ASM_CMD_SHARED_MEM_UNMAP, 1000u);
    }
    if (admOpened) {
        const uint32_t len = cas_apr_adm_close(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_TERTIARY_MI2S_RX, coppId);
        sendBasicCmd("adm-close", pkt, len, CAS_ADM_CMD_DEVICE_CLOSE_V5, 1000u);
    }
    if (afeStarted) {
        const uint32_t len = cas_apr_afe_port_cmd(pkt, sizeof pkt, gToken++, CAS_AFE_PORT_CMD_DEVICE_STOP, CAS_AFE_PORT_TERTIARY_MI2S_RX);
        sendBasicCmd("afe-stop", pkt, len, CAS_AFE_PORT_CMD_DEVICE_STOP, 1000u);
    }
    if (clkOn) {
        const uint32_t len = cas_apr_afe_set_clock(pkt, sizeof pkt, gToken++, CAS_AFE_CLK_ID_TER_MI2S_IBIT, 0u, 0u);
        sendBasicCmd("afe-clk-off", pkt, len, CAS_AFE_SVC_CMD_SET_PARAM, 1000u);
    }
    unmapWin(dmaW);
    say("teardown complete");
}

} // namespace

// Called right after cas_adsp_probe() in LegacyDisplayProbe.cpp so "apr_audio_svc" is registered before the DSP opens it.
extern "C" void cas_audio_probe(void) {
    static bool started;
    uint32_t mode = 0;
    if (started || !PE_parse_boot_argn("cas-audio", &mode, sizeof mode) || mode < 2u) return;
    if (!sheng_adsp_channel || !sheng_adsp_send) {say("adsp channel API missing"); return;}
    gLock = IOLockAlloc();
    if (!gLock) return;
    const ShengAdspClient client = {aprStateCb, aprReceiveCb};
    gAprCh = sheng_adsp_channel("apr_audio_svc", kAprIntentSize, kAprIntentCount, 0, &client, nullptr);
    if (!gAprCh) {say("apr_audio_svc register fail"); return;}
    started = true;
    thread_t thread = nullptr;
    if (kernel_thread_start(audioThread, nullptr, &thread) != KERN_SUCCESS) {say("audio thread start fail"); return;}
    thread_deallocate(thread);
}
