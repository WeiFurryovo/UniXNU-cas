// SPDX-License-Identifier: BSD-2-Clause-Patent
// OLED panel brightness control for Xiaomi 10 Ultra (cas, SM8250) over DSI0 TPG command FIFO.
//
// Active panel (live-fdt.dts chosen bootargs: qcom,mdss_dsi_j1s_42_02_0a_mp_dsc_cmd):
//   - Controller: mdss_dsi0 at 0x0ae94000 (0x400 B), qcom,dsi-ctrl-hw-v2.4, dsi_cmd_mode
//   - Backlight:  bl_ctrl_dcs, mi,mdss-dsi-bl-dcs-big-endian-type, bl-min-level 1,
//                 normal SDR max 0x7ff (HBM max 0xfff), init level 0x133 (307)
//   - DCS 0x51 long write: 2-byte big-endian DBV (0xC0390003, 0x51 | hi<<8 | lo<<16 | 0xff<<24)
//   - DCS 0x52 read-back:  MIPI 2-byte short read response 0x22_HI_LO_ECC (verified on bl-001:
//                          cnt=4 raw=0x22013337 -> 0x0133 = 307)
//
// Boot arguments:
//   cas-bl=1         read-only DSI0 register snapshot + DCS 0x52 read-back (writes no brightness)
//   cas-bl=2         snapshot + DCS 0x52 read-back + publish CasBacklight (impersonating AppleARMBacklight
//                    with NativeSandboxGrantProcess="backboardd" and async non-blocking DSI state machine)
//   cas-bl-min=<n>   optional minimum visible DBV floor for non-zero requests (default 24, clamped 1..256)
//   cas-bl-max=<n>   optional max level override (default 0x7ff, clamped 0x100..0xfff)
//   cas-bl-lp=1      send DCS packets in LP mode instead of HS mode (default 0 = HS)
//
// Critical hardware invariants (bl-001 failure analysis + UniXNU-houji/alioth/sheng lessons):
//   1. Never abort/reset TPG FIFO (kTpgCtrl=0 / kTpgFifoReset=1) while a command DMA is in flight:
//      MDP auto-refresh holds the DSI lanes for ~6-12 ms per 60 Hz frame, so the command arbiter
//      may defer DMA completion by several milliseconds. Resetting the TPG FIFO before CMD_MODE_DMA_DONE
//      (DSI_INT_CTRL bit 0) sets deadlocks the DSI0 command arbiter and freezes display scanout (bl-001).
//      Always poll asynchronously on a 1 ms timer with a 50 ms deadline, and NEVER spin-wait.
//   2. Save and restore kDmaCtrl (0x03c), kDmaLength (0x04c), kTrigCtrl (0x084), and kTpgCtrl (0x15c)
//      around every completed command so UEFI/MDP state is preserved untouched.
//   3. Mask out all other W1C status bits (0x55115501) AND keep bit 1 (DMA_DONE IRQ unmask) strictly 0
//      when acknowledging CMD_MODE_DMA_DONE in DSI_INT_CTRL (0x110).
//   4. Fail closed: if any DSI transaction times out (50 ms) or raises ERROR (bit 24), log all registers
//      and halt further DSI writes permanently so a bad transfer never wedges scanout.
//   5. Never call loop->runAction() from setProperties(): atomically publish goal+fade (latest wins)
//      and wake the work-loop timer. Only set backlight-control=true after AppleARMBacklight impersonation.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <string.h>

extern "C" void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));

namespace {

constexpr uint64_t kDsi0Pa = 0x0ae94000ULL;
constexpr uint64_t kDsi0Bytes = 0x400ULL;

constexpr uint32_t kHwVersion    = 0x000u;
constexpr uint32_t kCtrl         = 0x004u;
constexpr uint32_t kStatus       = 0x008u;
constexpr uint32_t kDmaCtrl      = 0x03cu;
constexpr uint32_t kDmaLength    = 0x04cu;
constexpr uint32_t kAckErr       = 0x068u;
constexpr uint32_t kRdbkData0    = 0x06cu;
constexpr uint32_t kTrigCtrl     = 0x084u;
constexpr uint32_t kSwTrigger    = 0x090u;
constexpr uint32_t kDmaSched     = 0x100u; // DSI v2.2/2.4 DMA schedule ctrl (read-only diag)
constexpr uint32_t kIntCtrl      = 0x110u;
constexpr uint32_t kTpgCtrl      = 0x15cu;
constexpr uint32_t kTpgInit      = 0x17cu;
constexpr uint32_t kRdbkDataCtrl = 0x1d4u;
constexpr uint32_t kTpgFifoReset = 0x1ecu;

constexpr uint32_t kStatusDmaBusy = 1u << 1;
constexpr uint32_t kStatusMdpBusy = 1u << 2;

// DSI_INT_CTRL interleaves W1C status bits with IRQ enable bits. Clear only bit 0 (CMD_MODE_DMA_DONE)
// while zeroing all other W1C bits (0x55115501) and keeping bit 1 (CMD_MODE_DMA_DONE_MASK) strictly 0.
constexpr uint32_t kDsiStatusBits  = 0x55115501u;
constexpr uint32_t kIntDmaDone     = 1u << 0;
constexpr uint32_t kIntDmaDoneMask = 1u << 1;
constexpr uint32_t kIntError       = 1u << 24;

constexpr uint32_t kFlagBta     = 1u << 29;
constexpr uint32_t kFlagPayload = 1u << 30;
constexpr uint32_t kFlagLast    = 1u << 31;

constexpr uint8_t kDcsBrightnessSet = 0x51u;
constexpr uint8_t kDcsBrightnessGet = 0x52u;

constexpr uint32_t kParamScale    = 65536u; // Q16 IODisplayParameters range (matches AppleARMBacklight)
constexpr uint32_t kMinLevel      = 1u;
constexpr uint32_t kDefaultMinVis = 24u;    // 0x18 in cas j1s LUT: dim OLED floor, never pitch black on slider min
constexpr uint32_t kDefaultMax    = 0x7ffu; // normal SDR ceiling from cas j1s LUT/hbm-off
constexpr uint32_t kDefaultLevel  = 0x133u; // cas j1s init level (307)
constexpr uint32_t kStepMs        = 16u;
constexpr uint64_t kCmdTimeoutUs  = 50000ULL;
constexpr uint64_t kRdbkTimeoutUs = 50000ULL;

uint32_t gMode;
uint32_t gMinVisible = kDefaultMinVis;
uint32_t gMaxLevel = kDefaultMax;
bool gUseLp;

uint32_t mapToHwLevel(uint32_t raw) {
    if (raw == 0u) return 0u;
    if (raw >= kParamScale) return gMaxLevel;
    return gMinVisible + (uint32_t)(((uint64_t)(raw - 1u) * (gMaxLevel - gMinVisible)) / (kParamScale - 1u));
}

uint32_t mapFromHwLevel(uint32_t hw) {
    if (hw == 0u) return 0u;
    if (hw <= gMinVisible) return 1u;
    if (hw >= gMaxLevel) return kParamScale;
    return 1u + (uint32_t)(((uint64_t)(hw - gMinVisible) * (kParamScale - 1u)) / (gMaxLevel - gMinVisible));
}

IOMemoryMap *gMap;
volatile uint32_t *gDsi;

__attribute__((format(printf, 1, 2))) void say(const char *fmt, ...) {
    char line[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    IOLog("cas-bl: %s\n", line);
    if (cas_wifi_logf) cas_wifi_logf(8, "bl: %s", line);
}

inline uint64_t nowUs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ULL;
}

inline uint32_t rd(uint32_t reg) {
    uint32_t v = gDsi[reg / 4u];
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

inline void wr(uint32_t reg, uint32_t v) {
    __asm__ volatile("dmb oshst" ::: "memory");
    gDsi[reg / 4u] = v;
    __asm__ volatile("dsb osh" ::: "memory");
}

inline uint32_t pktLongHeader(uint32_t payloadBytes) {
    return kFlagPayload | kFlagLast | (0x39u << 16) | (payloadBytes + 1u);
}
inline uint32_t pktMaxReturn(uint32_t size) {
    return (0x37u << 16) | (size & 0xffu) | (((size >> 8) & 0xffu) << 8);
}
inline uint32_t pktDcsRead(uint8_t cmd) {
    return kFlagBta | kFlagLast | (0x06u << 16) | (uint32_t)cmd;
}
inline uint32_t pktBrightnessWord(uint32_t level) {
    return (uint32_t)kDcsBrightnessSet | (((level >> 8) & 0xffu) << 8) | ((level & 0xffu) << 16) | (0xffu << 24);
}

bool decodeReadback(uint32_t rdbkCtrl, uint32_t raw, uint32_t &outLevel) {
    const uint32_t bytes = rdbkCtrl >> 16;
    // MIPI 2-byte DCS short read response: [31:24]=0x22, [23:16]=DBV_HI, [15:8]=DBV_LO, [7:0]=ECC
    if ((bytes != 4u && bytes != 8u) || (raw >> 24) != 0x22u) return false;
    const uint32_t val = (raw >> 8) & 0xffffu;
    if (val > 0xfffu) return false;
    outLevel = val;
    return true;
}

struct AsyncDsiCmd {
    bool pending = false;
    uint64_t startUs = 0;
    uint64_t deadlineUs = 0;
    uint32_t savedDma = 0;
    uint32_t savedLen = 0;
    uint32_t savedTrig = 0;
    uint32_t savedTpg = 0;
    uint32_t lastElapsedUs = 0;
    uint32_t sent = 0;
    uint32_t done = 0;
    uint32_t deferBusy = 0;

    // Returns: 1 = launched, 0 = controller busy (retry later), -1 = fatal/error state.
    int begin(const uint32_t *words, unsigned count, uint64_t tUs, bool receive = false) {
        if (pending || !gDsi || !words || !count || count > 2u) return -1;
        const uint32_t ctrl = rd(kCtrl);
        const uint32_t st = rd(kStatus);
        const uint32_t intc = rd(kIntCtrl);
        const uint32_t tpg = rd(kTpgCtrl);
        if ((ctrl & 5u) != 5u || (intc & kIntError)) return -1;
        if ((st & (kStatusDmaBusy | kStatusMdpBusy)) || tpg != 0u) {
            deferBusy++;
            return 0;
        }

        savedDma = rd(kDmaCtrl);
        savedLen = rd(kDmaLength);
        savedTrig = rd(kTrigCtrl);
        savedTpg = tpg;

        // Clear only stale CMD_MODE_DMA_DONE (bit 0); preserve other status bits and keep bit 1 masked.
        wr(kIntCtrl, (intc & ~(kDsiStatusBits | kIntDmaDoneMask)) | kIntDmaDone);
        if (receive) {
            wr(kRdbkDataCtrl, 1u);
            wr(kRdbkDataCtrl, 0u);
        }

        wr(kTpgCtrl, (1u << 1) | (1u << 2) | (3u << 16)); // TPG enable, FIFO mode, custom pattern
        for (unsigned i = 0; i < count; ++i) wr(kTpgInit, words[i]);
        if (count & 1u) wr(kTpgInit, 0u); // hardware consumes DWORD pairs

        uint32_t dma = savedDma & ~((1u << 31) | (1u << 30));
        dma = gUseLp ? (dma | (1u << 26)) : (dma & ~(1u << 26));
        wr(kDmaCtrl, dma | (1u << 28)); // embedded mode
        wr(kDmaLength, count * 4u);
        if ((savedTrig & 0xfu) != 0x4u || (savedTrig & (1u << 16))) {
            wr(kTrigCtrl, (savedTrig & ~((1u << 16) | 0xfu)) | 0x4u);
        }

        startUs = tUs;
        deadlineUs = tUs + kCmdTimeoutUs;
        pending = true;
        sent++;
        wr(kSwTrigger, 1u);
        return 1;
    }

    // Returns: 0 = still in flight, 1 = completed & restored, -1 = error/timeout (fail closed, no reset).
    int poll(uint64_t tUs) {
        if (!pending) return 1;
        const uint32_t intc = rd(kIntCtrl);
        if (intc & kIntError) {
            pending = false;
            lastElapsedUs = (uint32_t)(tUs - startUs);
            return -1;
        }
        if (!(intc & kIntDmaDone)) {
            if (tUs >= deadlineUs) {
                pending = false;
                lastElapsedUs = (uint32_t)(tUs - startUs);
                return -1;
            }
            return 0;
        }

        // Completed cleanly: acknowledge bit 0 only, reset TPG FIFO, and restore saved registers.
        wr(kIntCtrl, (intc & ~(kDsiStatusBits | kIntDmaDoneMask)) | kIntDmaDone);
        wr(kTpgCtrl, 0u);
        wr(kTpgFifoReset, 1u);
        IODelay(1);
        wr(kTpgFifoReset, 0u);
        wr(kDmaCtrl, savedDma);
        wr(kDmaLength, savedLen);
        wr(kTrigCtrl, savedTrig);
        wr(kTpgCtrl, savedTpg);
        pending = false;
        done++;
        lastElapsedUs = (uint32_t)(tUs - startUs);
        return 1;
    }
};

} // namespace

class CasBacklight : public IOService {
    OSDeclareDefaultStructors(CasBacklight)

    enum Stage : uint8_t {
        StageBootMaxRet = 0, // sending 0x37 max return size (2)
        StageBootRead52 = 1, // sending 0x52 DCS read
        StageBootWaitRb = 2, // waiting for RDBK_DATA_CTRL count >= 4
        StageRunning    = 3, // normal brightness updates
        StageVerifyDelay = 4, // wait 2 frames for VSYNC DBV latch before readback
        StageVerifyMaxR = 5, // one-shot post-first-write 0x37
        StageVerifyRd52 = 6, // one-shot post-first-write 0x52
        StageVerifyWait = 7, // one-shot post-first-write readback wait
    };

    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *timer = nullptr;
    AsyncDsiCmd cmd = {};
    volatile uint64_t request = 0; // bit 63 pending | goal[31:16] | fadeMs[15:0]
    volatile bool failed = false;
    Stage stage = StageBootMaxRet;

    uint32_t level = kDefaultLevel;
    uint32_t from = kDefaultLevel;
    uint32_t to = kDefaultLevel;
    uint32_t written = ~0u;
    uint32_t sending = 0;
    uint64_t fadeStartUs = 0;
    uint64_t fadeDurationUs = 0;
    uint64_t nextFadeStepUs = 0;
    uint64_t waitDeadlineUs = 0;
    uint32_t busyRetries = 0;
    uint32_t reqCount = 0;
    uint32_t loggedSets = 0;
    uint32_t loggedLow = 0;
    bool verifiedWrite = false;

    void dumpState(const char *tag) {
        say("%s ver=%x ctrl=%x st=%x int=%x ack=%x dma=%x len=%x tpg=%x trig=%x sched=%x",
            tag, rd(kHwVersion), rd(kCtrl), rd(kStatus), rd(kIntCtrl), rd(kAckErr),
            rd(kDmaCtrl), rd(kDmaLength), rd(kTpgCtrl), rd(kTrigCtrl), rd(kDmaSched));
    }

    void failClosed(const char *why) {
        __atomic_store_n(&failed, true, __ATOMIC_RELEASE);
        say("FAIL(%s) stage=%u sent=%u done=%u defer=%u us=%u; writes halted",
            why, (unsigned)stage, cmd.sent, cmd.done, cmd.deferBusy, cmd.lastElapsedUs);
        dumpState("fail-regs");
    }

    void publishParams(uint32_t paramValue) {
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *parameters = OSDictionary::withCapacity(1);
        OSNumber *minN = OSNumber::withNumber(0ULL, 32);
        OSNumber *maxN = OSNumber::withNumber((unsigned long long)kParamScale, 32);
        OSNumber *curN = OSNumber::withNumber((unsigned long long)paramValue, 32);
        if (brightness && parameters && minN && maxN && curN) {
            brightness->setObject("min", minN);
            brightness->setObject("max", maxN);
            brightness->setObject("value", curN);
            parameters->setObject("brightness", brightness);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(minN);
        OSSafeReleaseNULL(maxN);
        OSSafeReleaseNULL(curN);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(parameters);
    }

    // Present as AppleARMBacklight so CoreBrightness recognizes this service as the built-in display
    // backlight and starts com.apple.libEDR.Notification cleanly.
    // Note: after impersonate(), OSDynamicCast(CasBacklight, ...) returns nullptr; use static_cast.
    static inline const OSMetaClass *gAppleClass = nullptr;
    static const OSMetaClass *appleMetaClass(const OSMetaClassBase *) { return gAppleClass; }
    bool impersonate() {
        enum {kSlots = 320, kGetMetaClass = 7};
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        uintptr_t *copy = static_cast<uintptr_t *>(IOMalloc(kSlots * sizeof(uintptr_t)));
        if (!copy) return false;
        memcpy(copy, *reinterpret_cast<uintptr_t **>(this), kSlots * sizeof(uintptr_t));
        copy[kGetMetaClass] = reinterpret_cast<uintptr_t>(&appleMetaClass);
        __asm__ volatile("dmb ish" ::: "memory");
        *reinterpret_cast<uintptr_t **>(this) = copy;
        return true;
    }

    void finishBootPublish(uint32_t initLevel, bool measured) {
        if (gMode < 2u) {
            say("mode 1 read-only done (init=%u measured=%u)", initLevel, (unsigned)measured);
            __atomic_store_n(&failed, true, __ATOMIC_RELEASE);
            return;
        }
        level = from = to = (initLevel >= kMinLevel && initLevel <= gMaxLevel) ? initLevel : kDefaultLevel;
        written = level;
        if (!impersonate()) {
            say("AppleARMBacklight metaclass not found; refusing backlight-control");
            __atomic_store_n(&failed, true, __ATOMIC_RELEASE);
            return;
        }
        setProperty("NativeSandboxGrantProcess", "backboardd");
        setProperty("backlight-control", true);
        publishParams(mapFromHwLevel(level));
        registerService();
        stage = StageRunning;
        say("published AppleARMBacklight (init=%u measured=%u minVis=%u max=%u lp=%u)",
            level, (unsigned)measured, gMinVisible, gMaxLevel, (unsigned)gUseLp);
    }

    int submitCmd(const uint32_t *words, unsigned count, uint64_t tUs, bool receive = false) {
        const int rc = cmd.begin(words, count, tUs, receive);
        if (rc == 0) {
            busyRetries++;
            if (busyRetries > 50u) {
                failClosed("dma-busy-timeout");
                return -1;
            }
            timer->setTimeoutMS(1);
            return 0;
        }
        busyRetries = 0;
        if (rc < 0) {
            failClosed("begin-reject");
            return -1;
        }
        timer->setTimeoutMS(1);
        return 1;
    }

    void tickWork() {
        if (__atomic_load_n(&failed, __ATOMIC_ACQUIRE)) return;
        const uint64_t tUs = nowUs();

        // 1. Poll any in-flight DSI command to completion before touching FIFO or starting next command.
        if (cmd.pending) {
            const int rc = cmd.poll(tUs);
            if (rc == 0) {
                timer->setTimeoutMS(1);
                return;
            }
            if (rc < 0) {
                failClosed("cmd-timeout-or-err");
                return;
            }

            // Command completed cleanly! Advance state machine.
            if (stage == StageBootMaxRet) {
                stage = StageBootRead52;
                const uint32_t w = pktDcsRead(kDcsBrightnessGet);
                submitCmd(&w, 1u, tUs, true);
                return;
            }
            if (stage == StageBootRead52) {
                stage = StageBootWaitRb;
                waitDeadlineUs = tUs + kRdbkTimeoutUs;
                timer->setTimeoutMS(1);
                return;
            }
            if (stage == StageVerifyMaxR) {
                stage = StageVerifyRd52;
                const uint32_t w = pktDcsRead(kDcsBrightnessGet);
                submitCmd(&w, 1u, tUs, true);
                return;
            }
            if (stage == StageVerifyRd52) {
                stage = StageVerifyWait;
                waitDeadlineUs = tUs + kRdbkTimeoutUs;
                timer->setTimeoutMS(1);
                return;
            }
            if (stage == StageRunning) {
                written = sending;
                level = sending;
                if (loggedSets < 20u || (loggedSets % 32u) == 0u) {
                    say("done #%u lvl=%u sent=%u done=%u defer=%u us=%u st=%x int=%x ack=%x",
                        reqCount, written, cmd.sent, cmd.done, cmd.deferBusy, cmd.lastElapsedUs,
                        rd(kStatus), rd(kIntCtrl), rd(kAckErr));
                }
                loggedSets++;
                if (!verifiedWrite) {
                    verifiedWrite = true;
                    stage = StageVerifyDelay;
                    waitDeadlineUs = tUs + 35000ULL; // wait ~2 frames for VSYNC DBV latch
                    timer->setTimeoutMS(35);
                    return;
                }
            }
        }

        // 2. Poll BTA read-back count for boot or post-first-write verification.
        if (stage == StageBootWaitRb || stage == StageVerifyWait) {
            const uint32_t rdbkCtrl = rd(kRdbkDataCtrl);
            const uint32_t bytes = rdbkCtrl >> 16;
            const uint32_t intc = rd(kIntCtrl);
            if ((intc & kIntError) || (bytes < 4u && tUs >= waitDeadlineUs)) {
                if (stage == StageBootWaitRb) {
                    say("dcs52 boot read timeout/err cnt=%u raw=%x int=%x ack=%x; fallback init=%u",
                        bytes, rd(kRdbkData0), intc, rd(kAckErr), kDefaultLevel);
                    finishBootPublish(kDefaultLevel, false);
                } else {
                    say("verify52 timeout/err cnt=%u raw=%x int=%x ack=%x",
                        bytes, rd(kRdbkData0), intc, rd(kAckErr));
                    stage = StageRunning;
                }
                return;
            }
            if (bytes < 4u) {
                timer->setTimeoutMS(1);
                return;
            }
            const uint32_t raw = rd(kRdbkData0);
            uint32_t val = 0;
            const bool ok = decodeReadback(rdbkCtrl, raw, val);
            if (stage == StageBootWaitRb) {
                say("dcs52 boot ok=%u val=%u cnt=%u raw=%x (sent=%u done=%u us=%u)",
                    (unsigned)ok, val, bytes, raw, cmd.sent, cmd.done, cmd.lastElapsedUs);
                finishBootPublish(ok ? val : kDefaultLevel, ok);
            } else {
                say("verify52 ok=%u val=%u expect=%u cnt=%u raw=%x (sent=%u done=%u us=%u)",
                    (unsigned)ok, val, written, bytes, raw, cmd.sent, cmd.done, cmd.lastElapsedUs);
                stage = StageRunning;
            }
            // Fall through if StageRunning has a pending request!
            if (stage != StageRunning) return;
        }

        // 3. Retry any deferred boot/verify command submission.
        if (stage == StageVerifyDelay) {
            if (tUs < waitDeadlineUs) {
                const uint64_t remMs = (waitDeadlineUs - tUs + 999ULL) / 1000ULL;
                timer->setTimeoutMS((uint32_t)(remMs ? remMs : 1ULL));
                return;
            }
            stage = StageVerifyMaxR;
        }
        if (stage == StageBootMaxRet || stage == StageVerifyMaxR) {
            const uint32_t w = pktMaxReturn(2u);
            submitCmd(&w, 1u, tUs, false);
            return;
        }
        if (stage == StageBootRead52 || stage == StageVerifyRd52) {
            const uint32_t w = pktDcsRead(kDcsBrightnessGet);
            submitCmd(&w, 1u, tUs, true);
            return;
        }
        if (stage != StageRunning) return;

        // 4. Consume newest brightness request (latest wins) and step fade asynchronously.
        const uint64_t r = __atomic_exchange_n(&request, 0ULL, __ATOMIC_ACQ_REL);
        bool freshReq = false;
        if (r >> 63) {
            freshReq = true;
            from = level;
            to = (uint32_t)((r >> 16) & 0xffffu);
            fadeStartUs = tUs;
            fadeDurationUs = (uint64_t)(r & 0xffffu) * 1000ULL;
            nextFadeStepUs = tUs;
        }

        if (!freshReq && fadeDurationUs && tUs < nextFadeStepUs) {
            const uint64_t remMs = (nextFadeStepUs - tUs + 999ULL) / 1000ULL;
            timer->setTimeoutMS((uint32_t)(remMs ? remMs : 1ULL));
            return;
        }

        uint32_t next = to;
        if (fadeDurationUs && tUs > fadeStartUs && (tUs - fadeStartUs) < fadeDurationUs) {
            const uint64_t elapsed = tUs - fadeStartUs;
            next = (uint32_t)((int64_t)from +
                ((int64_t)to - (int64_t)from) * (int64_t)elapsed / (int64_t)fadeDurationUs);
        } else if (fadeDurationUs && tUs <= fadeStartUs) {
            next = from;
        }
        if (next > gMaxLevel) next = gMaxLevel;

        if (next != written) {
            sending = next;
            const uint32_t words[2] = {pktLongHeader(2u), pktBrightnessWord(next)};
            if (submitCmd(words, 2u, tUs, false) > 0) {
                nextFadeStepUs = tUs + (uint64_t)kStepMs * 1000ULL;
            }
            return;
        }

        if (level != to || __atomic_load_n(&request, __ATOMIC_ACQUIRE)) {
            nextFadeStepUs = tUs + (uint64_t)kStepMs * 1000ULL;
            timer->setTimeoutMS(kStepMs);
        }
    }

    static void tickFired(OSObject *owner, IOTimerEventSource *) {
        CasBacklight *self = static_cast<CasBacklight *>(owner);
        if (self) self->tickWork();
    }

    static IOReturn beginAction(OSObject *owner, void *, void *, void *, void *) {
        CasBacklight *self = static_cast<CasBacklight *>(owner);
        if (!self) return kIOReturnBadArgument;
        self->dumpState("snap");
        if ((rd(kCtrl) & 5u) != 5u) {
            say("dsi0 not in cmd mode (ctrl=%x); not publishing backlight", rd(kCtrl));
            __atomic_store_n(&self->failed, true, __ATOMIC_RELEASE);
            return kIOReturnSuccess;
        }
        self->stage = StageBootMaxRet;
        const uint32_t w = pktMaxReturn(2u);
        self->submitCmd(&w, 1u, nowUs(), false);
        return kIOReturnSuccess;
    }

public:
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        timer = IOTimerEventSource::timerEventSource(this, &CasBacklight::tickFired);
        if (!loop || !timer || loop->addEventSource(timer) != kIOReturnSuccess) {
            say("workloop/timer setup fail");
            return false;
        }
        loop->runAction(&CasBacklight::beginAction, this);
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;
        OSNumber *brightness = OSDynamicCast(OSNumber, dict->getObject("brightness"));
        if (!brightness) return kIOReturnSuccess;
        if (__atomic_load_n(&failed, __ATOMIC_ACQUIRE)) return kIOReturnNotReady;
        OSNumber *fadePeriodObj = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"));
        const int32_t requested = (int32_t)brightness->unsigned32BitValue();
        const uint32_t raw = requested <= 0 ? 0u : (uint32_t)requested > kParamScale ? kParamScale : (uint32_t)requested;
        uint64_t ms = fadePeriodObj ? ((uint64_t)fadePeriodObj->unsigned32BitValue() * 1000ULL) >> 16 : 0ULL;
        if (ms > 5000ULL) ms = 5000ULL;
        // Interactive slider drag uses fade=0ms: clamp even raw=0 to gMinVisible so dragging the
        // slider to the bottom stays dim-but-readable. Lock/display-off uses fade>0ms (e.g. 184ms):
        // allow raw=0 to fade all the way to DBV 0 (true OLED black).
        const uint32_t goal = (raw == 0u && ms == 0ULL) ? gMinVisible : mapToHwLevel(raw);
        const uint32_t n = __atomic_add_fetch(&reqCount, 1u, __ATOMIC_RELAXED);
        if ((raw <= 2048u || ms > 0ULL) && loggedLow < 32u) {
            loggedLow++;
            say("req #%u raw=%u fade=%ums -> hw=%u", n, raw, (unsigned)ms, goal);
        }
        __atomic_store_n(&request, (1ULL << 63) | ((uint64_t)goal << 16) | ms, __ATOMIC_RELEASE);
        publishParams(raw);
        timer->setTimeoutUS(1);
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(CasBacklight, IOService)

extern "C" void cas_backlight_start_service(uint32_t mode) {
    gMode = mode;
    uint32_t minVis = kDefaultMinVis, maxLv = kDefaultMax, lp = 0;
    PE_parse_boot_argn("cas-bl-min", &minVis, sizeof minVis);
    PE_parse_boot_argn("cas-bl-max", &maxLv, sizeof maxLv);
    PE_parse_boot_argn("cas-bl-lp", &lp, sizeof lp);
    if (minVis < 1u) minVis = 1u;
    if (minVis > 256u) minVis = 256u;
    if (maxLv < 0x100u) maxLv = 0x100u;
    if (maxLv > 0xfffu) maxLv = 0xfffu;
    gMinVisible = minVis;
    gMaxLevel = maxLv;
    gUseLp = lp != 0u;

    IODeviceMemory *mem = IODeviceMemory::withRange(kDsi0Pa, kDsi0Bytes);
    gMap = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    gDsi = gMap ? reinterpret_cast<volatile uint32_t *>(gMap->getVirtualAddress()) : nullptr;
    if (!gDsi) {
        say("dsi0 map fail");
        return;
    }

    CasBacklight *bl = OSTypeAlloc(CasBacklight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform())) {
        if (bl) bl->release();
        say("alloc/attach fail");
        return;
    }
    if (!bl->startBacklight()) {
        bl->detach(IOService::getPlatform());
        bl->release();
        return;
    }
    bl->release();
}
