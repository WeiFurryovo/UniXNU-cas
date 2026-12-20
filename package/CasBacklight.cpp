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
//   cas-hz=<n>       0 = leave panel timing alone, 1 = probe, 120 = switch (only with cas-bl=2).
//                    Defaults to 120 for sheng-vsync=120, otherwise 0.
//   cas-hz-lp=<0|1>  use LP mode for 120 Hz timing-switch burst (default 1 = LP, matching stock DT)
//   cas-hz-mdp=<mhz> 460 (tested), 345 (experimental); other values skip the hardware switch
//   cas-hz-diag=1    also sample GPIO66 TE and MDP_BUSY for 100 ms (read-only)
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
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <string.h>
extern "C" {
#include "adsp/QcomRpmh.h"
}

extern "C" void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));

namespace {

constexpr uint64_t kDsi0Pa = 0x0ae94000ULL;
constexpr uint64_t kDsi0Bytes = 0x400ULL;
// SM8250 DPU 6.0 INTF_1 (DSI0 CMD mode, live-fdt.dts mdss_mdp@ae00000 + sde-intf-off[1] 0x6b800).
constexpr uint64_t kIntf1Pa = 0x0ae6b800ULL;
constexpr uint64_t kIntf1Bytes = 0x400ULL;
// SM8250 display clock controller (live-fdt.dts qcom,dispcc@af00000) & TLMM_NORTH TE pin GPIO66 (0x42).
constexpr uint64_t kDispCcPa = 0x0af00000ULL;
constexpr uint64_t kDispCcBytes = 0x4000ULL;
constexpr uint64_t kTeGpioPa = 0x0f900000ULL + 66ULL * 0x1000ULL;
constexpr uint64_t kTeGpioBytes = 0x1000ULL;
constexpr uint64_t kCmdDbPa = 0x80860000ULL;
constexpr uint64_t kCmdDbBytes = 0x20000ULL;
constexpr uint64_t kRscDrvPa = 0x18220000ULL;
constexpr uint64_t kRscDrvBytes = 0x10000ULL;
constexpr uint32_t kRscTcsOff = 0xd00u;

constexpr uint32_t kIntfFrameLineEn   = 0x0a8u;
constexpr uint32_t kIntfFrameCount    = 0x0acu;
constexpr uint32_t kIntfStatus        = 0x26cu;
constexpr uint32_t kIntfTeVsyncSel    = 0x280u;
constexpr uint32_t kIntfTeCheckEn     = 0x284u;
constexpr uint32_t kIntfTeSyncVsync   = 0x288u;
constexpr uint32_t kIntfTeSyncHeight  = 0x28cu;
constexpr uint32_t kIntfTeSyncWrcount = 0x290u;
constexpr uint32_t kIntfTeVsyncInit   = 0x294u;
constexpr uint32_t kIntfTeIntCount    = 0x298u;
constexpr uint32_t kIntfTeSyncThresh  = 0x29cu;
constexpr uint32_t kIntfTeStartPos    = 0x2a0u;
constexpr uint32_t kIntfTeLineCount   = 0x2b0u;
constexpr uint32_t kIntfTeAutoRefresh = 0x2b4u;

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
uint32_t gHzMode;
uint32_t gHzMdpMhz;
bool gHzUseLp = true;
bool gHzDiag;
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
IOMemoryMap *gIntfMap;
volatile uint32_t *gIntf;
IOMemoryMap *gDispCcMap;
volatile uint32_t *gDispCc;
IOMemoryMap *gTeGpioMap;
volatile uint32_t *gTeGpio;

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

inline uint32_t rdIntf(uint32_t reg) {
    uint32_t v = gIntf[reg / 4u];
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

inline void wrIntf(uint32_t reg, uint32_t v) {
    __asm__ volatile("dmb oshst" ::: "memory");
    gIntf[reg / 4u] = v;
    __asm__ volatile("dsb osh" ::: "memory");
}

inline uint32_t rdDispCc(uint32_t reg) {
    uint32_t v = gDispCc[reg / 4u];
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

inline void wrDispCc(uint32_t reg, uint32_t v) {
    __asm__ volatile("dmb oshst" ::: "memory");
    gDispCc[reg / 4u] = v;
    __asm__ volatile("dsb osh" ::: "memory");
}

// Apps RSC DRV2 is shared with touch, GPU and ADSP. Request the display corner synchronously
// before the touch probe starts, while the GPU and ADSP workers are still asleep.
bool voteDisplayCorner(uint32_t reqLevel) {
    uint8_t *dbBuf = static_cast<uint8_t *>(IOMallocData(kCmdDbBytes));
    if (!dbBuf) { say("hz: cmd-db alloc fail"); return false; }
    IODeviceMemory *dbMem = IODeviceMemory::withRange(kCmdDbPa, kCmdDbBytes);
    IOMemoryMap *dbMap = dbMem ? dbMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (dbMem) dbMem->release();
    if (!dbMap) { IOFreeData(dbBuf, kCmdDbBytes); say("hz: cmd-db map fail"); return false; }
    const volatile uint32_t *dbSrc = reinterpret_cast<const volatile uint32_t *>(dbMap->getVirtualAddress());
    for (uint32_t i = 0; i < kCmdDbBytes / 4u; ++i) {
        const uint32_t w = dbSrc[i];
        memcpy(dbBuf + 4u * i, &w, 4u);
    }
    dbMap->release();

    QcomRpmhResource mmcx = {};
    const int fRc = qcom_cmd_db_find(dbBuf, kCmdDbBytes, "mmcx.lvl", &mmcx);
    IOFreeData(dbBuf, kCmdDbBytes);
    // qcom_rpmh_level_index clamps an unsupported level down to the last entry.
    uint32_t mmcxIdx = 0;
    if (fRc != QcomRpmhOk || qcom_rpmh_level_index(&mmcx, reqLevel, &mmcxIdx) != QcomRpmhOk ||
        mmcxIdx >= mmcx.level_count || mmcx.levels[mmcxIdx] < reqLevel || mmcx.levels[mmcxIdx] > 256u) {
        say("hz: mmcx.lvl lookup fail rc=%d cnt=%u need=%u", fRc, mmcx.level_count, reqLevel);
        return false;
    }

    IODeviceMemory *rscMem = IODeviceMemory::withRange(kRscDrvPa, kRscDrvBytes);
    IOMemoryMap *rscMap = rscMem ? rscMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (rscMem) rscMem->release();
    if (!rscMap) { say("hz: rsc map fail"); return false; }
    volatile uint32_t *rsc = reinterpret_cast<volatile uint32_t *>(rscMap->getVirtualAddress());
    auto rRsc = [&](uint32_t off) { uint32_t v = rsc[off / 4u]; __asm__ volatile("dmb oshld" ::: "memory"); return v; };
    auto wRsc = [&](uint32_t off, uint32_t v) { __asm__ volatile("dmb oshst" ::: "memory"); rsc[off / 4u] = v; __asm__ volatile("dsb osh" ::: "memory"); };

    const uint32_t drvId = rRsc(0u), config = rRsc(0x0cu);
    if (((drvId >> 16) & 0xffu) != 2u || ((config >> 12) & 0x3fu) != 8u || (config >> 27) != 16u) {
        say("hz: unexpected DRV2 id=%x cfg=%x", drvId, config);
        rscMap->release();
        return false;
    }
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    int tcs = -1;
    for (unsigned attempt = 0; attempt < 50u && tcs < 0; ++attempt) {
        const uint32_t pending = rRsc(kRscTcsOff + layout.irq_status);
        for (unsigned id = 0; id < 2u; ++id) {
            const uint32_t base = kRscTcsOff + layout.tcs_stride * id;
            if ((rRsc(base + layout.status) & 1u) && !rRsc(base + layout.cmd_enable) &&
                !rRsc(base + layout.wait_for_cmpl) && !(pending & (1u << id))) {
                tcs = (int)id;
                break;
            }
        }
        if (tcs < 0) IOSleep(1);
    }
    if (tcs < 0) {
        rscMap->release();
        say("hz: no idle active TCS for mmcx.lvl");
        return false;
    }
    const uint32_t tcsBit = 1u << (unsigned)tcs;
    const uint32_t base = kRscTcsOff + layout.tcs_stride * (unsigned)tcs;
    QcomRpmhWrite writes[16];
    const unsigned nw = qcom_rpmh_active_request(&layout, (unsigned)tcs, &mmcx.address, &mmcxIdx, 1u, writes, 16u);
    if (!nw) { rscMap->release(); say("hz: rpmh req build fail"); return false; }
    const uint32_t savedIrq = rRsc(kRscTcsOff);
    wRsc(kRscTcsOff, savedIrq | tcsBit);
    for (unsigned i = 0; i < nw; ++i) wRsc(kRscTcsOff + writes[i].offset, writes[i].value);
    const uint64_t deadline = nowUs() + 100000ULL;
    while (!(rRsc(kRscTcsOff + layout.irq_status) & tcsBit) || !(rRsc(base + layout.status) & 1u)) {
        if (nowUs() >= deadline) {
            // Do not clear or reprogram a slot that might still be in flight.
            say("hz: mmcx.lvl timeout tcs=%d", tcs);
            rscMap->release();
            return false;
        }
        IOSleep(1);
    }
    // DRV2 CMD0_STATUS: both ISSUED and COMPL must be set, as in UmiRpmh.inc.
    const uint32_t status = rRsc(base + 0x3cu);
    const bool voteDone = (status & 0x10100u) == 0x10100u;
    const unsigned nf = qcom_rpmh_finish(&layout, (unsigned)tcs, writes, 16u);
    for (unsigned i = 0; i < nf; ++i) wRsc(kRscTcsOff + writes[i].offset, writes[i].value);
    wRsc(base + layout.wait_for_cmpl, 0u);
    if (!(savedIrq & tcsBit)) wRsc(kRscTcsOff, rRsc(kRscTcsOff) & ~tcsBit);
    rscMap->release();
    say("hz: mmcx.lvl addr=%x lvl=%u->idx=%u tcs=%d done=%u status=%x",
        mmcx.address, mmcx.levels[mmcxIdx], mmcxIdx, tcs, (unsigned)voteDone, status);
    return voteDone;
}

// hz-004: 300 MHz took 8423 us per transfer, longer than the panel's 8355 us TE period.
// hz-005: PLL0 / 3 restored 119.8 hardware frames/s. Never switch the panel first.
bool boostMdpClock(uint32_t targetMhz) {
    if (!gDispCc || !gIntf || (targetMhz != 345u && targetMhz != 460u)) return false;
    if ((rd(kCtrl) & 5u) != 5u || (rd(kIntCtrl) & kIntError) || !(rdDispCc(0x3000u) & (1u << 31)) ||
        !(rdIntf(kIntfTeCheckEn) & 1u) || rdIntf(kIntfTeSyncVsync) != 0x180088u) return false;
    const uint32_t oldCfg = rdDispCc(0x20ccu);
    if (oldCfg != 0x100403u || (rdDispCc(0x20c8u) & 1u)) return false;

    // Don't reprogram a PLL that is already running or controlled by firmware votes.
    const uint32_t p0Mode0 = rdDispCc(0x0000u);
    const uint32_t p0Op0 = rdDispCc(0x0038u);
    if ((p0Mode0 & (1u << 20)) || (p0Op0 & 1u) || (p0Mode0 & 1u)) return false;
    if (!voteDisplayCorner(targetMhz == 460u ? 256u : 192u)) return false;

    // Configure disp_cc_pll0 (Lucid Alpha PLL, 1380 MHz).
    wrDispCc(0x0004u, 0x00000047u); // L_VAL
    wrDispCc(0x0008u, 0x00000044u); // CAL_L_VAL
    wrDispCc(0x0040u, 0x0000e000u); // ALPHA_VAL
    wrDispCc(0x0018u, 0x20485699u); // CONFIG_CTL
    wrDispCc(0x001cu, 0x00002261u); // CONFIG_CTL_U
    wrDispCc(0x0020u, 0x329a699cu); // CONFIG_CTL_U1
    wrDispCc(0x000cu, 0x00000000u); // USER_CTL
    wrDispCc(0x0010u, 0x00000805u); // USER_CTL_U
    wrDispCc(0x0014u, 0x00000000u); // USER_CTL_U1
    wrDispCc(0x0000u, (rdDispCc(0x0000u) | (1u << 23)) & ~1u); // UPDATE_BYPASS=1, OUTCTRL=0
    wrDispCc(0x0038u, 0u);                                     // OPMODE = STANDBY
    wrDispCc(0x0000u, rdDispCc(0x0000u) | (1u << 2));          // RESET_N = 1
    IODelay(5);
    wrDispCc(0x0038u, 1u);                                     // OPMODE = RUN
    unsigned lockUs = 0;
    for (; lockUs < 1000u; ++lockUs) {
        if (rdDispCc(0x0000u) & (1u << 31)) break;
        IODelay(1);
    }
    if (!(rdDispCc(0x0000u) & (1u << 31))) {
        say("hz: pll0 lock timeout mode=%x op=%x st=%x", rdDispCc(0x0000u), rdDispCc(0x0038u), rdDispCc(0x0030u));
        return false;
    }
    wrDispCc(0x000cu, rdDispCc(0x000cu) | 0x7u);               // PLL_OUT_MASK (main/even/odd)
    wrDispCc(0x0000u, rdDispCc(0x0000u) | 1u);                 // PLL_OUTCTRL = 1
    say("hz: pll0 locked in %uus mode=%x uctl=%x op=%x", lockUs, rdDispCc(0x0000u), rdDispCc(0x000cu), rdDispCc(0x0038u));

    // Keep HW_CLK_CTRL, select PLL0_OUT_MAIN and divide by 3 (460 MHz) or 4 (345 MHz).
    const uint32_t newCfg = (1u << 20) | (1u << 8) | (targetMhz == 460u ? 5u : 7u);
    const uint64_t deadline = nowUs() + 20000ULL;
    while (rd(kStatus) & (kStatusMdpBusy | kStatusDmaBusy)) {
        if (nowUs() >= deadline) { say("hz: no idle window for MDP clock"); return false; }
        IOSleep(1);
    }
    if ((rdDispCc(0x0000u) & 0x80000001u) != 0x80000001u || !(rdDispCc(0x000cu) & 1u) ||
        rdDispCc(0x0004u) != 0x47u || (rdDispCc(0x0040u) & 0xffffu) != 0xe000u) return false;
    wrDispCc(0x20ccu, newCfg);
    wrDispCc(0x20c8u, rdDispCc(0x20c8u) | 1u);                     // CMD_UPDATE
    unsigned updUs = 0;
    for (; updUs < 500u && (rdDispCc(0x20c8u) & 1u); ++updUs) IODelay(1);
    const uint32_t cmd = rdDispCc(0x20c8u), cfg = rdDispCc(0x20ccu);
    const bool updOk = !(cmd & 0x80000001u) && cfg == newCfg;
    say("hz: mdp_clk %uMHz cfg=%x->%x cmd=%x ok=%u (%uus)",
        targetMhz, oldCfg, cfg, cmd, (unsigned)updOk, updUs);
    return updOk;
}

inline uint32_t rdTeGpio(uint32_t reg) {
    uint32_t v = gTeGpio[reg / 4u];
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
inline uint32_t pktShortWrite1(uint8_t reg, uint8_t val, bool last = true) {
    return (last ? kFlagLast : 0u) | (0x15u << 16) | ((uint32_t)val << 8) | (uint32_t)reg;
}
inline unsigned packLongWrite(const uint8_t *bytes, unsigned len, uint32_t *outWords, bool last = true) {
    // Qualcomm embedded-mode DCS 0x39 long write: header word + payload padded to 4-byte boundary with 0xFF.
    outWords[0] = kFlagPayload | (last ? kFlagLast : 0u) | (0x39u << 16) | (len & 0xffffu);
    const unsigned payloadWords = (len + 3u) / 4u;
    for (unsigned w = 0; w < payloadWords; ++w) {
        uint32_t v = 0xffffffffu;
        for (unsigned b = 0; b < 4u; ++b) {
            const unsigned idx = w * 4u + b;
            if (idx < len) {
                v = (v & ~(0xffu << (b * 8u))) | ((uint32_t)bytes[idx] << (b * 8u));
            }
        }
        outWords[1u + w] = v;
    }
    return 1u + payloadWords;
}

void hzDiagSampleThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "cas-hz-diag");
    // Sample after the panel has settled, outside the backlight work loop.
    IOSleep(300);
    if (gDispCc) {
        say("hz: dispcc gdsc=%x mdp_cb=%x ahb_cb=%x mdp_rcg=%x/%x ahb_rcg=%x/%x",
            rdDispCc(0x3000u), rdDispCc(0x200cu), rdDispCc(0x2080u),
            rdDispCc(0x20c8u), rdDispCc(0x20ccu), rdDispCc(0x22bcu), rdDispCc(0x22c0u));
        say("hz: dispcc pll0=%x/%x/%x pll1=%x/%x/%x pclk0=%x/%x byte0=%x/%x/%x",
            rdDispCc(0x0000u), rdDispCc(0x0004u), rdDispCc(0x0030u),
            rdDispCc(0x1000u), rdDispCc(0x1004u), rdDispCc(0x1030u),
            rdDispCc(0x2098u), rdDispCc(0x209cu), rdDispCc(0x2110u), rdDispCc(0x2114u), rdDispCc(0x2128u));
    }
    if (gTeGpio) say("hz: te_gpio66 ctl=%x io=%x", rdTeGpio(0x00u), rdTeGpio(0x04u));
    // Sample GPIO66 TE pin and DSI_STATUS MDP_BUSY for 100 ms (read-only, 5 us step).
    const uint64_t tStart = nowUs();
    const uint64_t tEnd = tStart + 100000ULL;
    const uint32_t fcStart = gIntf ? rdIntf(kIntfFrameCount) : 0u;
    bool prevTe = gTeGpio ? ((rdTeGpio(0x04u) & 1u) != 0u) : false;
    bool prevMdp = (rd(kStatus) & kStatusMdpBusy) != 0u;
    uint32_t teRise = 0, teHiSamples = 0, mdpRise = 0, mdpFall = 0, mdpBusySamples = 0, samples = 0;
    uint64_t firstTeUs = 0, lastTeUs = 0, firstMdpUs = 0, lastMdpUs = 0, mdpRiseUs = 0, mdpSumUs = 0, mdpMaxUs = 0;
    while (true) {
        const uint64_t t = nowUs();
        if (t >= tEnd) break;
        samples++;
        if (gTeGpio) {
            const bool te = (rdTeGpio(0x04u) & 1u) != 0u;
            if (te) teHiSamples++;
            if (te && !prevTe) {
                if (!teRise) firstTeUs = t;
                lastTeUs = t;
                teRise++;
            }
            prevTe = te;
        }
        const bool mdp = (rd(kStatus) & kStatusMdpBusy) != 0u;
        if (mdp) mdpBusySamples++;
        if (mdp && !prevMdp) {
            if (!mdpRise) firstMdpUs = t;
            lastMdpUs = t;
            mdpRiseUs = t;
            mdpRise++;
        } else if (!mdp && prevMdp && mdpRiseUs) {
            const uint64_t dur = t - mdpRiseUs;
            mdpSumUs += dur;
            if (dur > mdpMaxUs) mdpMaxUs = dur;
            mdpFall++;
            mdpRiseUs = 0;
        }
        prevMdp = mdp;
        IODelay(5);
    }
    const uint32_t fcEnd = gIntf ? rdIntf(kIntfFrameCount) : 0u;
    const uint32_t tePerUs = teRise > 1u ? (uint32_t)((lastTeUs - firstTeUs) / (teRise - 1u)) : 0u;
    const uint32_t mdpPerUs = mdpRise > 1u ? (uint32_t)((lastMdpUs - firstMdpUs) / (mdpRise - 1u)) : 0u;
    const uint32_t mdpAvgUs = mdpFall ? (uint32_t)(mdpSumUs / mdpFall) : 0u;
    say("hz: sample n=%u dFc=%u teRise=%u(per=%uus hi=%u) mdpRise=%u(per=%uus avg=%uus max=%uus hi=%u)",
        samples, fcEnd - fcStart, teRise, tePerUs, teHiSamples,
        mdpRise, mdpPerUs, mdpAvgUs, (unsigned)mdpMaxUs, mdpBusySamples);
}

// Stock cas j1s_42_02_0a_mp_dsc_cmd timing@1 (120 Hz) qcom,mdss-dsi-timing-switch-command (live-fdt.dts:27090).
// Clockrate (0x41ec3880), PHY timings, and DSC are identical between 60 Hz and 120 Hz.
constexpr uint8_t kHz120Pkt0[6] = {0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00};
constexpr uint8_t kHz120Pkt1[30] = {
    0xb4, 0x98, 0x88, 0x88, 0x77, 0x66, 0x55, 0x44, 0x00, 0x00,
    0x00, 0x60, 0xb8, 0xb8, 0xb8, 0xb8, 0xb8, 0xc8, 0xc8, 0xd8,
    0xd8, 0xe8, 0xe8, 0xf8, 0xf8, 0x48, 0x48, 0x48, 0x48, 0x0a
};
constexpr uint8_t kHz120Pkt2[3] = {0xc1, 0x00, 0x4b};
// SM8250 INTF_TEAR_SYNC_CONFIG_VSYNC count for 120 Hz: 19,200,000 / (120 * 2356) = 68 = 0x44 (vs 0x88 at 60 Hz).
constexpr uint32_t kIntfTeVsyncCount120 = 0x44u;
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
    int begin(const uint32_t *words, unsigned count, uint64_t tUs, bool receive = false, bool forceLp = false) {
        if (pending || !gDsi || !words || !count || count > 16u) return -1;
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
        dma = (gUseLp || forceLp) ? (dma | (1u << 26)) : (dma & ~(1u << 26));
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
        StageHzRead2f    = 8,  // read-only cas-hz DCS 0x2f (refresh rate mode)
        StageHzWait2f    = 9,  // wait for DCS 0x2f readback
        StageHzRead26    = 10, // read-only cas-hz DCS 0x26 (gamma curve)
        StageHzWait26    = 11, // wait for DCS 0x26 readback
        StageHzSw0       = 12, // select panel command page (f0)
        StageHzSw1       = 13, // timing burst (b4, c1, 2f 04, 26 02)
        StageHzPostDelay = 17, // wait for panel VSYNC latch after 120 Hz switch
        StageHzPostRd2f  = 18, // post-switch DCS 0x2f verify readback
        StageHzPostWt2f  = 19, // post-switch DCS 0x2f wait
        StageHzPostRd26  = 20, // post-switch DCS 0x26 verify readback
        StageHzPostWt26  = 21, // post-switch DCS 0x26 wait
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
    uint32_t bootInitLevel = kDefaultLevel;
    bool bootMeasured = false;
    bool hzMeasPending = false;
    uint64_t hzT0Us = 0;
    uint32_t hzTe0 = 0;
    uint32_t hzFc0 = 0;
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
        // Start one full frame-count window after all timing changes, not across the transition.
        if (gHzMode && gIntf) {
            hzT0Us = nowUs();
            hzTe0 = rdIntf(kIntfTeIntCount) >> 16;
            hzFc0 = rdIntf(kIntfFrameCount);
            hzMeasPending = true;
            timer->setTimeoutMS(1000);
        }
        if (gHzMode && gHzDiag) {
            thread_t th = nullptr;
            if (kernel_thread_start(hzDiagSampleThread, nullptr, &th) == KERN_SUCCESS && th) thread_deallocate(th);
        }
    }

    void checkHzMeasurement(uint64_t tUs) {
        // The publishing tick can fall through here with a timestamp older than hzT0Us.
        if (!hzMeasPending || !gIntf || tUs < hzT0Us + 1000000ULL) return;
        const uint64_t dtUs = tUs - hzT0Us;
        hzMeasPending = false;
        const uint32_t intCnt = rdIntf(kIntfTeIntCount);
        const uint32_t te1 = intCnt >> 16;
        const uint32_t line1 = intCnt & 0xffffu;
        const uint32_t fc1 = rdIntf(kIntfFrameCount);
        const uint32_t dTe = (te1 - hzTe0) & 0xffffu;
        const uint32_t dFc = fc1 - hzFc0;
        const uint32_t teX10 = (uint32_t)((uint64_t)dTe * 10000000ULL / dtUs);
        const uint32_t fcX10 = (uint32_t)((uint64_t)dFc * 10000000ULL / dtUs);
        say("hz: meas dt=%ums rdPtr=%u(%u.%uHz) dFc=%u(%u.%uHz) line=%u wrLine=%u",
            (unsigned)(dtUs / 1000ULL), dTe, teX10 / 10u, teX10 % 10u,
            dFc, fcX10 / 10u, fcX10 % 10u, line1, rdIntf(kIntfTeLineCount) & 0xffffu);
    }

    int submitCmd(const uint32_t *words, unsigned count, uint64_t tUs, bool receive = false, bool forceLp = false) {
        const int rc = cmd.begin(words, count, tUs, receive, forceLp);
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

    int submitHzSwitchStep(Stage st, uint64_t tUs) {
        uint32_t words[16] = {};
        unsigned cnt = 0;
        if (st == StageHzSw0) {
            cnt = packLongWrite(kHz120Pkt0, sizeof kHz120Pkt0, words, true);
        } else if (st == StageHzSw1) {
            // One embedded-mode burst matching stock timing-switch-command last flags (0, 0, 0, 1):
            // 9 (b4) + 2 (c1) + 1 (2f 04) + 1 (26 02) = 13 words (52 B <= 64 B TPG FIFO limit).
            cnt += packLongWrite(kHz120Pkt1, sizeof kHz120Pkt1, words + cnt, false);
            cnt += packLongWrite(kHz120Pkt2, sizeof kHz120Pkt2, words + cnt, false);
            words[cnt++] = pktShortWrite1(0x2fu, 0x04u, false);
            words[cnt++] = pktShortWrite1(0x26u, 0x02u, true);
        } else {
            return -1;
        }
        return submitCmd(words, cnt, tUs, false, gHzUseLp);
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
            if (stage == StageHzRead2f) {
                stage = StageHzWait2f;
                waitDeadlineUs = tUs + kRdbkTimeoutUs;
                timer->setTimeoutMS(1);
                return;
            }
            if (stage == StageHzRead26) {
                stage = StageHzWait26;
                waitDeadlineUs = tUs + kRdbkTimeoutUs;
                timer->setTimeoutMS(1);
                return;
            }
            if (stage == StageHzSw0) {
                stage = StageHzSw1;
                submitHzSwitchStep(stage, tUs);
                return;
            }
            if (stage == StageHzSw1) {
                if (gIntf) {
                    const uint32_t oldSv = rdIntf(kIntfTeSyncVsync);
                    const uint32_t newSv = (oldSv & ~0x7ffffu) | kIntfTeVsyncCount120;
                    wrIntf(kIntfTeSyncVsync, newSv);
                    say("hz: sw120 done lp=%u sv=%x->%x ar=%x ack=%x", (unsigned)gHzUseLp, oldSv,
                        rdIntf(kIntfTeSyncVsync), rdIntf(kIntfTeAutoRefresh), rd(kAckErr));
                } else {
                    say("hz: sw120 dcs done lp=%u (no intf1 map) ack=%x", (unsigned)gHzUseLp, rd(kAckErr));
                }
                stage = StageHzPostDelay;
                waitDeadlineUs = tUs + 40000ULL; // wait ~4 frames at 120 Hz before readback
                timer->setTimeoutMS(40);
                return;
            }
            if (stage == StageHzPostRd2f) {
                stage = StageHzPostWt2f;
                waitDeadlineUs = tUs + kRdbkTimeoutUs;
                timer->setTimeoutMS(1);
                return;
            }
            if (stage == StageHzPostRd26) {
                stage = StageHzPostWt26;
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

        // 2. Poll BTA read-back count for boot, cas-hz probe, or post-first-write verification.
        if (stage == StageBootWaitRb || stage == StageVerifyWait || stage == StageHzWait2f || stage == StageHzWait26 ||
            stage == StageHzPostWt2f || stage == StageHzPostWt26) {
            const uint32_t rdbkCtrl = rd(kRdbkDataCtrl);
            const uint32_t bytes = rdbkCtrl >> 16;
            const uint32_t intc = rd(kIntCtrl);
            if ((intc & kIntError) || (bytes < 4u && tUs >= waitDeadlineUs)) {
                if (stage == StageBootWaitRb) {
                    say("dcs52 boot read timeout/err cnt=%u raw=%x int=%x ack=%x; fallback init=%u",
                        bytes, rd(kRdbkData0), intc, rd(kAckErr), kDefaultLevel);
                    bootInitLevel = kDefaultLevel;
                    bootMeasured = false;
                    if (gHzMode > 0u) {
                        stage = StageHzRead2f;
                    } else {
                        finishBootPublish(bootInitLevel, bootMeasured);
                        return;
                    }
                } else if (stage == StageHzWait2f) {
                    say("hz: dcs2f timeout/err cnt=%u raw=%08x int=%x ack=%x", bytes, rd(kRdbkData0), intc, rd(kAckErr));
                    finishBootPublish(bootInitLevel, bootMeasured);
                    return;
                } else if (stage == StageHzWait26) {
                    say("hz: dcs26 timeout/err cnt=%u raw=%08x int=%x ack=%x", bytes, rd(kRdbkData0), intc, rd(kAckErr));
                    finishBootPublish(bootInitLevel, bootMeasured);
                    return;
                } else if (stage == StageHzPostWt2f) {
                    say("hz: post2f timeout/err cnt=%u raw=%08x int=%x ack=%x", bytes, rd(kRdbkData0), intc, rd(kAckErr));
                    stage = StageHzPostRd26;
                } else if (stage == StageHzPostWt26) {
                    say("hz: post26 timeout/err cnt=%u raw=%08x int=%x ack=%x", bytes, rd(kRdbkData0), intc, rd(kAckErr));
                    finishBootPublish(bootInitLevel, bootMeasured);
                    return;
                } else {
                    say("verify52 timeout/err cnt=%u raw=%x int=%x ack=%x",
                        bytes, rd(kRdbkData0), intc, rd(kAckErr));
                    stage = StageRunning;
                    return;
                }
            } else if (bytes < 4u) {
                timer->setTimeoutMS(1);
                return;
            } else {
                const uint32_t raw = rd(kRdbkData0);
                if (stage == StageBootWaitRb) {
                    uint32_t val = 0;
                    const bool ok = decodeReadback(rdbkCtrl, raw, val);
                    say("dcs52 boot ok=%u val=%u cnt=%u raw=%x (sent=%u done=%u us=%u)",
                        (unsigned)ok, val, bytes, raw, cmd.sent, cmd.done, cmd.lastElapsedUs);
                    bootInitLevel = ok ? val : kDefaultLevel;
                    bootMeasured = ok;
                    if (gHzMode > 0u) {
                        stage = StageHzRead2f;
                    } else {
                        finishBootPublish(bootInitLevel, bootMeasured);
                    }
                } else if (stage == StageHzWait2f) {
                    say("hz: dcs2f cnt=%u raw=%08x (us=%u)", bytes, raw, cmd.lastElapsedUs);
                    // Switch only from the observed J1S 60 Hz state. Ignore the response ECC byte.
                    if (gHzMode == 120u && (bytes != 4u || (raw >> 16) != 0x2101u)) {
                        say("hz: unexpected panel mode; skipping switch");
                        finishBootPublish(bootInitLevel, bootMeasured);
                        return;
                    }
                    stage = StageHzRead26;
                } else if (stage == StageHzWait26) {
                    say("hz: dcs26 cnt=%u raw=%08x (us=%u)", bytes, raw, cmd.lastElapsedUs);
                    if (gHzMode == 120u && bootMeasured && bytes == 4u && (raw >> 8) == 0x220100u && !rd(kAckErr)) {
                        stage = StageHzSw0;
                    } else {
                        if (gHzMode == 120u) say("hz: panel preflight failed; skipping switch");
                        finishBootPublish(bootInitLevel, bootMeasured);
                    }
                } else if (stage == StageHzPostWt2f) {
                    say("hz: post2f cnt=%u raw=%08x (us=%u)", bytes, raw, cmd.lastElapsedUs);
                    stage = StageHzPostRd26;
                } else if (stage == StageHzPostWt26) {
                    say("hz: post26 cnt=%u raw=%08x (us=%u)", bytes, raw, cmd.lastElapsedUs);
                    finishBootPublish(bootInitLevel, bootMeasured);
                } else {
                    uint32_t val = 0;
                    const bool ok = decodeReadback(rdbkCtrl, raw, val);
                    say("verify52 ok=%u val=%u expect=%u cnt=%u raw=%x (sent=%u done=%u us=%u)",
                        (unsigned)ok, val, written, bytes, raw, cmd.sent, cmd.done, cmd.lastElapsedUs);
                    stage = StageRunning;
                }
            }
            if (stage == StageHzRead2f || stage == StageHzPostRd2f) {
                const uint32_t w = pktDcsRead(0x2fu);
                submitCmd(&w, 1u, tUs, true);
                return;
            }
            if (stage == StageHzRead26 || stage == StageHzPostRd26) {
                const uint32_t w = pktDcsRead(0x26u);
                submitCmd(&w, 1u, tUs, true);
                return;
            }
            if (stage == StageHzSw0) {
                submitHzSwitchStep(StageHzSw0, tUs);
                return;
            }
            // Fall through if StageRunning has a pending request!
            if (stage != StageRunning) return;
        }

        // 3. Retry any deferred boot/verify/hz command submission.
        if (stage == StageHzPostDelay) {
            if (tUs < waitDeadlineUs) {
                const uint64_t remMs = (waitDeadlineUs - tUs + 999ULL) / 1000ULL;
                timer->setTimeoutMS((uint32_t)(remMs ? remMs : 1ULL));
                return;
            }
            stage = StageHzPostRd2f;
        }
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
        if (stage == StageHzRead2f || stage == StageHzPostRd2f) {
            const uint32_t w = pktDcsRead(0x2fu);
            submitCmd(&w, 1u, tUs, true);
            return;
        }
        if (stage == StageHzRead26 || stage == StageHzPostRd26) {
            const uint32_t w = pktDcsRead(0x26u);
            submitCmd(&w, 1u, tUs, true);
            return;
        }
        if (stage == StageHzSw0 || stage == StageHzSw1) {
            submitHzSwitchStep(stage, tUs);
            return;
        }
        if (stage != StageRunning) return;

        checkHzMeasurement(tUs);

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
        } else if (hzMeasPending && gIntf) {
            const uint64_t targetUs = hzT0Us + 1000000ULL;
            const uint64_t remUs = (tUs < targetUs) ? (targetUs - tUs) : 1000ULL;
            const uint64_t remMs = (remUs + 999ULL) / 1000ULL;
            timer->setTimeoutMS((uint32_t)(remMs ? remMs : 1ULL));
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
        if (gHzMode > 0u && gIntf) {
            say("hz: intf1 st=%x fle=%x fc=%u vsel=%x teen=%x sv=%x sh=%x wrc=%x vi=%x th=%x sp=%x ar=%x",
                rdIntf(kIntfStatus), rdIntf(kIntfFrameLineEn), rdIntf(kIntfFrameCount),
                rdIntf(kIntfTeVsyncSel), rdIntf(kIntfTeCheckEn), rdIntf(kIntfTeSyncVsync),
                rdIntf(kIntfTeSyncHeight), rdIntf(kIntfTeSyncWrcount), rdIntf(kIntfTeVsyncInit),
                rdIntf(kIntfTeSyncThresh), rdIntf(kIntfTeStartPos), rdIntf(kIntfTeAutoRefresh));
        }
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
        // Keep the firmware's 60 Hz scanout on any failed prerequisite. The software tick
        // is independent (hz-003). No DSI timing packet has been queued at this point.
        if (gHzMode == 120u && !boostMdpClock(gHzMdpMhz)) {
            say("hz: MDP %uMHz not ready; keeping firmware panel timing", gHzMdpMhz);
            gHzMode = 1u;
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
    uint32_t vsyncHz = 0u;
    PE_parse_boot_argn("sheng-vsync", &vsyncHz, sizeof vsyncHz);
    gHzMode = (vsyncHz == 120u) ? 120u : 0u;
    uint32_t hzLp = 1u, hzDiag = 0u;
    PE_parse_boot_argn("cas-hz", &gHzMode, sizeof gHzMode);
    PE_parse_boot_argn("cas-hz-lp", &hzLp, sizeof hzLp);
    PE_parse_boot_argn("cas-hz-diag", &hzDiag, sizeof hzDiag);
    gHzUseLp = hzLp != 0u;
    if (gHzMode && (gMode != 2u || gHzMode != 120u)) gHzMode = 1u;
    gHzDiag = hzDiag != 0u;
    gHzMdpMhz = (gHzMode == 120u) ? 460u : 0u;
    PE_parse_boot_argn("cas-hz-mdp", &gHzMdpMhz, sizeof gHzMdpMhz);

    IODeviceMemory *mem = IODeviceMemory::withRange(kDsi0Pa, kDsi0Bytes);
    gMap = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    gDsi = gMap ? reinterpret_cast<volatile uint32_t *>(gMap->getVirtualAddress()) : nullptr;
    if (!gDsi) {
        say("dsi0 map fail");
        return;
    }
    if (gHzMode > 0u) {
        IODeviceMemory *imem = IODeviceMemory::withRange(kIntf1Pa, kIntf1Bytes);
        gIntfMap = imem ? imem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (imem) imem->release();
        gIntf = gIntfMap ? reinterpret_cast<volatile uint32_t *>(gIntfMap->getVirtualAddress()) : nullptr;
        if (!gIntf) say("hz: intf1 map fail");
    }
    if (gHzMode == 120u || (gHzMode && gHzDiag)) {
        IODeviceMemory *cmem = IODeviceMemory::withRange(kDispCcPa, kDispCcBytes);
        gDispCcMap = cmem ? cmem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (cmem) cmem->release();
        gDispCc = gDispCcMap ? reinterpret_cast<volatile uint32_t *>(gDispCcMap->getVirtualAddress()) : nullptr;
    }
    if (gHzMode && gHzDiag) {
        IODeviceMemory *tmem = IODeviceMemory::withRange(kTeGpioPa, kTeGpioBytes);
        gTeGpioMap = tmem ? tmem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (tmem) tmem->release();
        gTeGpio = gTeGpioMap ? reinterpret_cast<volatile uint32_t *>(gTeGpioMap->getVirtualAddress()) : nullptr;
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
