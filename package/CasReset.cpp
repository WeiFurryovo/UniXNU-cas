// SPDX-License-Identifier: MIT
// cas-reset=1/2: clean software shutdown and reboot on Xiaomi 10 Ultra (cas, SM8250 + PM8150).
//
// Hooks XNU's PE_halt_restart (IOPlatformExpert::haltRestart) so iPadOS "Shut Down" (kPEHaltCPU)
// and "Restart" (kPERestartCPU / kPEPanicRestartCPU) perform a real PM8150 PON + Qualcomm SCM
// PS_HOLD sequence instead of spinning in halt_all_cpus():
//   cas-reset=0:           disabled, zero hardware accesses.
//   cas-reset=1 (default): clean shutdown (PON_POWER_OFF_TYPE_SHUTDOWN = 4),
//                          clean reboot straight to fastboot (IMEM 0x77665500 + PON spare 2<<shift
//                          + PON_POWER_OFF_TYPE_HARD_RESET = 7).
//   cas-reset=2:           clean shutdown, normal reboot (IMEM 0x77665501 + PON spare 0x20<<shift
//                          + PON_POWER_OFF_TYPE_HARD_RESET = 7).
//
// Hardware addresses and sequence match stock cas live-fdt.dts and cas-q-oss msm-poweroff.c /
// qpnp-power-on.c (qcom,pm8150@0 -> qcom,power-on@800 has qcom,system-reset and
// qcom,store-hard-reset-reason; no secondary PMIC carries qcom,secondary-pon-reset):
//   IMEM restart_reason: 0x146bf000 + 0x65c = 0x146bf65c (live-fdt.dts:3518-3533)
//   PS_HOLD:             0x0c264000                      (live-fdt.dts:3566-3570)
//   SPMI arbiter v5:     BT_CORE/BT_CNFG/BT_OBSRVR/BT_CHNLS (ButtonsCore.h, live-fdt.dts:4143-4173)
//   PM8150 PON (PPID 0x008):
//     0x05 PON_SUBTYPE         (>= 0x04 GEN2 -> shift 1, else shift 2)
//     0x5a PON_PS_HOLD_RST_CTL (bits [3:0]: 1 warm reset, 4 shutdown, 7 hard reset)
//     0x5b PON_PS_HOLD_RST_CTL2 (bit 7: PON_PS_HOLD_ENABLE; clear -> 500 us -> write 0x5a -> set)
//     0x8f PON_SOFT_RB_SPARE   (bits [7:shift]: 0 unknown, 2 bootloader, 0x20 normal)
//   SCM atomic SMC64 calls:
//     SCM_SVC_BOOT (0x1) cmd 0x9 (SCM_WDOG_DEBUG_BOOT_PART), args(2) = {1, 0}  (disable SDI)
//     SCM_SVC_PWR  (0x9) cmd 0x1 (SCM_IO_DISABLE_PMIC_ARBITER), args(1) = {0}
//     SCM_SVC_PWR  (0x9) cmd 0x2 (SCM_IO_DEASSERT_PS_HOLD), args(1) = {0}
//
// All MMIO windows are pre-mapped at boot (cas_reset_probe) and PON state is sampled read-only
// before ButtonProbe starts polling the observer channel. Inside cas_halt_restart(), only
// pre-mapped MMIO, IODelay(), and atomic SMCs are used (no locks, no IOSleep, no allocations) so
// it works safely from both normal shutdown and panic/interrupt-disabled halt contexts.

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdint.h>
#include "ButtonsCore.h"

extern "C" void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));

namespace {

constexpr uint64_t kImemBase = 0x146bf000ULL;
constexpr uint64_t kImemSize = 0x1000ULL;
constexpr uint32_t kImemReasonOff = 0x65cu;

constexpr uint64_t kPsHoldBase = 0x0c264000ULL;
constexpr uint64_t kPsHoldSize = 0x1000ULL;

constexpr uint32_t kImemBootloader = 0x77665500u;
constexpr uint32_t kImemNormal     = 0x77665501u;

// PM8150 PON peripheral registers (PPID 0x008, SID 0 base 0x800).
constexpr uint8_t kPonSubtype     = 0x05u;
constexpr uint8_t kPonPsHoldCtl   = 0x5au;
constexpr uint8_t kPonPsHoldCtl2  = 0x5bu;
constexpr uint8_t kPonSoftRbSpare = 0x8fu;

constexpr uint8_t kPonGen2Subtype = 0x04u;
constexpr uint8_t kPonEnableBit   = 0x80u;
constexpr uint8_t kPonTypeMask    = 0x0fu;

constexpr uint8_t kPonTypeShutdown  = 0x04u;
constexpr uint8_t kPonTypeHardReset = 0x07u;

constexpr uint8_t kPonReasonUnknown    = 0x00u;
constexpr uint8_t kPonReasonBootloader = 0x02u;
constexpr uint8_t kPonReasonNormal     = 0x20u;

// SPMI channel register offsets.
constexpr uint32_t kSpmiCmd    = 0x00u;
constexpr uint32_t kSpmiStatus = 0x08u;
constexpr uint32_t kSpmiWdata0 = 0x10u;
constexpr uint32_t kSpmiRdata0 = 0x18u;
constexpr uint32_t kSpmiPollMax = 2000u; // 2000 * 10 us = 20 ms

// PSCI function IDs (SMC32).
constexpr uint64_t kPsciVersion     = 0x84000000ULL;
constexpr uint64_t kPsciFeatures    = 0x8400000aULL;
constexpr uint64_t kPsciSystemOff   = 0x84000008ULL;
constexpr uint64_t kPsciSystemReset = 0x84000009ULL;

// Qualcomm SCM SIP atomic SMC64 IDs (cas-q-oss include/soc/qcom/scm.h).
constexpr uint32_t kScmSvcBoot              = 0x01u;
constexpr uint32_t kScmWdogDebugBootPart    = 0x09u;
constexpr uint32_t kScmSvcPwr               = 0x09u;
constexpr uint32_t kScmIoDisablePmicArbiter = 0x01u;
constexpr uint32_t kScmIoDeassertPsHold     = 0x02u;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

Window gImem, gPsHold, gCore, gCnfg, gPonObsPage, gPonChnlPage;
volatile uint32_t *gPonObs;
volatile uint32_t *gPonChnl;

uint32_t gMode;
int gPonApid = -1;
bool gPonReady;
uint8_t gBootSubtype;
uint8_t gPonShift = 1u;
uint8_t gBootCtl;
uint8_t gBootCtl2;
uint8_t gBootSpare;
volatile int32_t gInFlight;

void logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void logf(const char *fmt, ...) {
    char line[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    IOLog("cas-rst: %s\n", line);
    if (cas_wifi_logf) cas_wifi_logf(8, "rst: %s", line);
}

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

inline uint32_t rd32(volatile uint32_t *base, uint32_t byteOff) {
    uint32_t v = base[byteOff / 4u];
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

inline void wr32(volatile uint32_t *base, uint32_t byteOff, uint32_t v) {
    base[byteOff / 4u] = v;
    __asm__ volatile("dsb osh" ::: "memory");
}

uint64_t psciCall(uint64_t fid, uint64_t a1) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory", "x4", "x5", "x6", "x7", "x8", "x9",
                       "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
    return x0;
}

uint64_t scmCallAtomic(uint32_t svc, uint32_t cmd, uint64_t arginfo, uint64_t a0, uint64_t a1) {
    const uint64_t fnid = 0x02000000ULL | ((uint64_t)(svc & 0xffu) << 8) | (uint64_t)(cmd & 0xffu);
    register uint64_t x0 __asm__("x0") = fnid | 0x80000000ULL | 0x40000000ULL;
    register uint64_t x1 __asm__("x1") = arginfo;
    register uint64_t x2 __asm__("x2") = a0;
    register uint64_t x3 __asm__("x3") = a1;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory", "x4", "x5", "x6", "x7", "x8", "x9",
                       "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
    return x0;
}

// Single-byte SPMI read through the observer channel (boot-time probe only).
bool ponObsRead(uint8_t reg, uint8_t *out) {
    if (!gPonObs || !out) return false;
    wr32(gPonObs, kSpmiCmd, bt_command(false, reg));
    for (uint32_t i = 0; i < kSpmiPollMax; ++i) {
        int res = bt_status_result(rd32(gPonObs, kSpmiStatus));
        if (res == BT_OK) {
            *out = static_cast<uint8_t>(rd32(gPonObs, kSpmiRdata0) & 0xffu);
            return true;
        }
        if (res == BT_FAILED) return false;
        IODelay(10);
    }
    return false;
}

// Single-byte SPMI write through the EE-0 owned RW channel (atomic-safe, polling only).
bool ponChnlWrite(uint8_t reg, uint8_t val) {
    if (!gPonChnl) return false;
    wr32(gPonChnl, kSpmiWdata0, val);
    wr32(gPonChnl, kSpmiCmd, bt_command(true, reg));
    for (uint32_t i = 0; i < kSpmiPollMax; ++i) {
        int res = bt_status_result(rd32(gPonChnl, kSpmiStatus));
        if (res == BT_OK) return true;
        if (res == BT_FAILED) return false;
        IODelay(10);
    }
    return false;
}

int casHaltRestart(unsigned int type) {
    bool isShutdown = false;
    switch (type) {
    case kPEHaltCPU:
        isShutdown = true;
        break;
    case kPERestartCPU:
    case kPEPanicRestartCPU:
    case kPEPanicRestartCPUNoCallouts:
        isShutdown = false;
        break;
    default:
        // Notification-only types (kPEPanicBegin, kPEPanicEnd, kPEPagingOff, etc.): no-op.
        return 0;
    }

    if (__sync_lock_test_and_set(&gInFlight, 1)) {
        return 0;
    }

    uint8_t ponType = kPonTypeHardReset;
    uint8_t ponReason = kPonReasonBootloader;
    uint32_t imemReason = kImemBootloader;
    if (isShutdown) {
        ponType = kPonTypeShutdown;
        ponReason = kPonReasonUnknown;
        imemReason = 0u;
    } else if (gMode == 2u) {
        ponType = kPonTypeHardReset;
        ponReason = kPonReasonNormal;
        imemReason = kImemNormal;
    }

    // 1. Configure PM8150 PON PS_HOLD action and soft-reboot spare reason.
    if (gPonReady) {
        // Exact qpnp_pon_reset_config() sequence: clear enable, wait 500 us (>10 sleep clock
        // cycles @ 32 kHz + 50% margin), update reset type, re-enable.
        (void)ponChnlWrite(kPonPsHoldCtl2, static_cast<uint8_t>(gBootCtl2 & ~kPonEnableBit));
        IODelay(500);
        const uint8_t nextCtl = static_cast<uint8_t>((gBootCtl & ~kPonTypeMask) | (ponType & kPonTypeMask));
        (void)ponChnlWrite(kPonPsHoldCtl, nextCtl);
        (void)ponChnlWrite(kPonPsHoldCtl2, static_cast<uint8_t>(gBootCtl2 | kPonEnableBit));
        IODelay(200);

        const uint8_t mask = static_cast<uint8_t>(0xffu << gPonShift);
        const uint8_t nextSpare = static_cast<uint8_t>((gBootSpare & ~mask) | ((ponReason << gPonShift) & mask));
        (void)ponChnlWrite(kPonSoftRbSpare, nextSpare);
        IODelay(100);
    }

    // 2. Write (or clear) IMEM restart_reason (0x146bf65c) and flush to memory.
    if (gImem.va) {
        gImem.va[kImemReasonOff / 4u] = imemReason;
        __asm__ volatile("dsb sy" ::: "memory");
        (void)gImem.va[kImemReasonOff / 4u];
    }

    // 3. Disable SDI (System Debug Image) so clean shutdown/reboot does not enter crashdump.
    (void)scmCallAtomic(kScmSvcBoot, kScmWdogDebugBootPart, 2ULL, 1ULL, 0ULL);

    // 4. Halt SPMI PMIC arbiter and deassert PS_HOLD through TZ SCM (msm-poweroff.c order).
    (void)scmCallAtomic(kScmSvcPwr, kScmIoDisablePmicArbiter, 1ULL, 0ULL, 0ULL);
    (void)scmCallAtomic(kScmSvcPwr, kScmIoDeassertPsHold, 1ULL, 0ULL, 0ULL);

    // 5. Fallbacks if TZ SCM returned instead of resetting/powering off.
    if (gPsHold.va) {
        gPsHold.va[0] = 0u;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    (void)psciCall(isShutdown ? kPsciSystemOff : kPsciSystemReset, 0ULL);

    IODelay(1000000);
    __sync_lock_release(&gInFlight);
    return -1;
}

} // namespace

extern "C" void cas_reset_probe(void) {
    static bool probed;
    if (probed) return;
    probed = true;

    uint32_t mode = 1u;
    PE_parse_boot_argn("cas-reset", &mode, sizeof mode);
    if (mode != 1u && mode != 2u) {
        return;
    }
    gMode = mode;

    const uint64_t psciVer = psciCall(kPsciVersion, 0ULL);
    const int64_t psciRst = static_cast<int64_t>(psciCall(kPsciFeatures, kPsciSystemReset));

    const bool imemOk = mapWindow(gImem, kImemBase, kImemSize);
    const bool psholdOk = mapWindow(gPsHold, kPsHoldBase, kPsHoldSize);
    const uint32_t imemCur = imemOk ? gImem.va[kImemReasonOff / 4u] : 0xffffffffu;

    uint32_t spmiVer = 0, apidCap = 0;
    int anyApid = -1;
    uint32_t anyOwner = 0xffu;

    if (mapWindow(gCore, BT_CORE, 0x2000ULL) && mapWindow(gCnfg, BT_CNFG, 0x2000ULL)) {
        spmiVer = rd32(gCore.va, 0u);
        struct bt_layout layout = bt_layout_for(spmiVer);
        apidCap = layout.apid_stride ? bt_map_capacity(&layout) : 0u;
        for (uint32_t i = 0; i < apidCap; ++i) {
            uint32_t entry = rd32(gCore.va, bt_map_offset(&layout, i));
            if (!entry || bt_entry_ppid(entry) != BT_PON_PPID) continue;
            uint32_t owner = bt_owner_ee(rd32(gCnfg.va, bt_ownership_offset(i)));
            if (anyApid < 0) {
                anyApid = static_cast<int>(i);
                anyOwner = owner;
            }
            if (owner == 0u) {
                gPonApid = static_cast<int>(i);
                anyOwner = 0u;
                break;
            }
        }

        if (gPonApid >= 0) {
            const uint64_t obsPhys = BT_OBSRVR + bt_observer_offset(&layout, static_cast<uint32_t>(gPonApid));
            const uint64_t chnlPhys = BT_CHNLS + bt_channel_offset(&layout, static_cast<uint32_t>(gPonApid));
            if (mapWindow(gPonObsPage, obsPhys & ~0xfffULL, 0x1000ULL) &&
                mapWindow(gPonChnlPage, chnlPhys, 0x1000ULL)) {
                gPonObs = reinterpret_cast<volatile uint32_t *>(
                    reinterpret_cast<uintptr_t>(gPonObsPage.va) + static_cast<uintptr_t>(obsPhys & 0xfffULL));
                gPonChnl = gPonChnlPage.va;

                bool r0 = ponObsRead(kPonSubtype, &gBootSubtype);
                bool r1 = ponObsRead(kPonPsHoldCtl, &gBootCtl);
                bool r2 = ponObsRead(kPonPsHoldCtl2, &gBootCtl2);
                bool r3 = ponObsRead(kPonSoftRbSpare, &gBootSpare);
                if (r0 && r1 && r2 && r3) {
                    gPonShift = (gBootSubtype >= kPonGen2Subtype) ? 1u : 2u;
                    gPonReady = true;
                }
            }
        }
    }

    int (*prevHook)(unsigned int) = PE_halt_restart;
    PE_halt_restart = casHaltRestart;

    logf("m=%u im=%d/%08x psh=%d spmi=%08x/%u pon=%d(o%u) st=%02x sh=%u ctl=%02x/%02x sp=%02x rdy=%d prev=%p",
         gMode, imemOk ? 1 : 0, imemCur, psholdOk ? 1 : 0,
         spmiVer, apidCap, gPonApid, anyOwner,
         gBootSubtype, gPonShift, gBootCtl, gBootCtl2, gBootSpare,
         gPonReady ? 1 : 0, reinterpret_cast<const void *>(prevHook));
    (void)psciVer;
    (void)psciRst;
    (void)anyApid;
}
