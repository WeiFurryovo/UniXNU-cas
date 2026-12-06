// SPDX-License-Identifier: BSD-2-Clause-Patent
// Default-off CPU frequency control for this board's EPSS frequency domains (kona).
// Copied from UniXNU-alioth@520581a package/CpuFreqProbe.cpp (same SoC, same EPSS windows); the cas change is the short
// banner row native_cpufreq_short, sheng_cpufreq_poll is called by the banner thread (BootProgressMin.c) every 500 ms, and a
// thermal step: nothing else here throttles (the stock kernel's LMh and thermal zones are not running), so the poll reads
// TSENS0 and steps the domains down one LUT level while the hottest CPU sensor is at or above cas-thermal-hot (deg C,
// default 90) and back up toward the vote while it is at or below cas-thermal-cool (default 80); cas-thermal=0 disables it.
// TSENS0 is the cas live FDT's tsens@c222000 (TM 0xc263000, "qcom,tsens24xx"); its sensors 1-4 are cpu-0-0..3, 5-6 cpuss
// and 7-14 cpu-1-0..7 (the live FDT's thermal zones). Register layout: Linux tsens-v2 (TM_Sn_STATUS 0xa0 + 4n, last
// temperature bits 11:0 in signed deci-degrees, valid bit 21).
// Adapted from the reference board's CpuFreqProbe (UniXNU-sheng, SM8550): the EPSS register
// layout is the same qcom-cpufreq-hw-epss interface, and the SM8250 addresses and domain CPU
// counts come from this board's own device tree (kona.dtsi:325-330) and the same SoC's pipa
// port, which votes the identical hardware. This board's device tree declares no EPSS L3, so
// the L3 window the SM8550 version maps is absent here. `sheng-cpufreq=<n>`:
//   1  read-only: report each domain's enable bit, current/requested level and its highest LUT entry
//   2  additionally request that highest non-turbo level in domain 0 (the boot CPU's cluster)
//   3  the same in every domain once it reads enabled, and the highest L3 level
//   4  dynamic per-domain CPU frequency governor every 16 ms (schedutil 1.25x margin + 90% hispeed jump +
//      touch boost on P domains + GPU frame floor on all domains + TSENS0 thermal cap), adapted from UniXNU-sheng
// Optional `sheng-cpufreq-cap=<MHz>`: cap highest non-turbo level (modes 3/4).
// Optional `sheng-cpufreq-min=<MHz>`: floor frequency for mode 4 (default 0).
// Optional `sheng-cpufreq-boost-ms=<ms>`: P-domain touch boost duration (default 1000, 0 = off).
// Optional `sheng-cpufreq-frame-ms=<ms>`, `sheng-cpufreq-frame-pct=<n>`: GPU frame floor (default 300 ms, 60%).
// Register layout is the qcom-cpufreq-hw "epss" data of the pinned mainline tree (reg_enable 0x0, reg_domain_state 0x20,
// reg_dcvs_ctrl 0xb0, reg_freq_lut 0x100 with 4-byte rows, reg_perf_state 0x320, per-core perf_state rows +4*i for the
// policy's other CPUs when dcvs_ctrl bit 0 is set); the three domain windows come from the cpufreq@17d91000 node of
// sm8550.dtsi, their CPU counts from the cpus' qcom,freq-domain (4, 3, 1 on SM8250). The L3 is osm-l3.c "qcom,epss-l3" (the sm8550
// node interconnect@17d90000): REG_ENABLE 0x0, LUT 0x100 with 4-byte rows, vote EPSS_REG_L3_VOTE 0x90; only those three
// offsets are touched there. LUT row: bits 31:30 source, 18:16 core count (1 = turbo), 7:0 L value; an L value is a
// multiple of the 19.2 MHz bi_tcxo_div2 clock, source 0 is GPLL0/2.
// A cluster whose cores are all off reads enable 0 and state 0 (int-143 read at 7 s, before the secondary cores ran), so the
// probe maps the windows once and sheng_cpufreq_poll(), called every log round, votes each domain the first time it reads
// enabled and refreshes the row. Nothing here is validated on the device until a boot has shown it.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" {
char native_cpufreq_row[120];
char native_cpufreq_short[48];  // "FREQ <current MHz per domain> T<hottest CPU sensor> L<level per domain> s<throttle steps>"
volatile int32_t native_cpu_temp_deci = -1000;
volatile uint32_t native_thermal_steps;
volatile uint32_t native_cpufreq_stage;
// Mode 4, per domain over the last 10 s: level changes, mean MHz, mean busy % of the busiest CPU
volatile uint32_t native_cpufreq_gov[9];
volatile uint32_t native_cpufreq_boosts;
volatile uint32_t native_cpufreq_frame[2];
volatile uint32_t native_cpufreq_throttle[9];
uint64_t sheng_cpu_idle_mach(int cpu) __attribute__((weak_import));
extern volatile uint32_t native_touch_hid_reports __attribute__((weak_import));
extern volatile uint32_t cas_gpu_activity __attribute__((weak_import));
void cas_wifi_logf(int level, const char *format, ...) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kDomainBase[3] = {0x18591000, 0x18592000, 0x18593000};
constexpr unsigned kDomainCpus[3] = {4, 3, 1};
constexpr uint64_t kWindowSize = 0x1000;
constexpr uint32_t kRegEnable = 0x0, kRegDomainState = 0x20, kRegDcvsCtrl = 0xb0, kRegFreqLut = 0x100, kRegPerfState = 0x320;
constexpr unsigned kLutEntries = 40;
constexpr uint32_t kXoKHz = 19200;        // bi_tcxo_div2
constexpr uint32_t kGpllHalfKHz = 300000; // GPLL0 600 MHz / CLK_HW_DIV 2

struct Window {
    IOMemoryMap *map;
    uintptr_t va;
    int voted;          // level written, -1 none
    uint32_t votedKHz;
    uint32_t preKHz;    // domain state the first time it read enabled, before the vote
    int level;          // level written now (the vote, or lower while hot)
};
Window gDomain[3];
unsigned gMode;
constexpr uint64_t kTsens0Tm = 0x0c263000;
constexpr uint32_t kTsensStatus = 0xa0;
IOMemoryMap *gTsensMap;
uintptr_t gTsens;
int32_t gHotDeci = 900, gCoolDeci = 800;
uint32_t gCapKHz, gFloorKHz;
unsigned gBoostMs = 1000, gFrameMs = 300, gFramePct = 60;
IOLock *gLock;

// Mode 4 governor state (SM8250 DTS order: cpu0-3 E domain 0, cpu4-6 P domain 1, cpu7 Prime domain 2)
constexpr int kCpuDomain[8] = {0, 0, 0, 0, 1, 1, 1, 2};
constexpr unsigned kCpus = sizeof(kCpuDomain) / sizeof(kCpuDomain[0]);
struct Levels {
    unsigned count;
    uint8_t index[kLutEntries]; // LUT rows in ascending frequency, non-turbo, within floor and cap
    uint32_t khz[kLutEntries];
};
Levels gLevels[3];
unsigned gThermalCap[3] = {kLutEntries, kLutEntries, kLutEntries};

uint32_t rd32(uintptr_t base, uint32_t reg) {return *reinterpret_cast<volatile uint32_t *>(base + reg);}
void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
uint32_t lutKHz(uint32_t row) {return (row >> 30) ? kXoKHz * (row & 0xff) : kGpllHalfKHz;}

// Highest non-turbo LUT level (at or below the cap when one is set); the table ends at two equal frequencies.
int pickLevel(uintptr_t va, bool turboMatters, uint32_t *khzOut, unsigned *rowsOut) {
    int best = -1; uint32_t bestKHz = 0, prev = 0; unsigned rows = 0;
    for (unsigned i = 0; i < kLutEntries; ++i) {
        uint32_t row = rd32(va, kRegFreqLut + i * 4);
        uint32_t khz = lutKHz(row);
        if (i > 0 && khz == prev) break;
        rows = i + 1;
        prev = khz;
        if (turboMatters && ((row >> 16) & 7) == 1) continue;
        if (gCapKHz && khz > gCapKHz) continue;
        if (khz >= bestKHz) {best = (int)i; bestKHz = khz;}
    }
    if (khzOut) *khzOut = bestKHz;
    if (rowsOut) *rowsOut = rows;
    return best;
}

void setLevel(unsigned d, int level) {
    Window &w = gDomain[d];
    wr32(w.va, kRegPerfState, (uint32_t)level);
    if (rd32(w.va, kRegDcvsCtrl) & 1)
        for (unsigned c = 1; c < kDomainCpus[d]; ++c) wr32(w.va, kRegPerfState + c * 4, (uint32_t)level);
    w.level = level;
}

bool mapWindow(Window &w, uint64_t base) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, kWindowSize);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    w.voted = -1;
    return w.va != 0;
}

void voteDomain(unsigned d) {
    Window &w = gDomain[d];
    uint32_t khz = 0;
    int level = pickLevel(w.va, true, &khz, nullptr);
    if (level < 0) return;
    w.preKHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz;
    w.voted = level;
    w.votedKHz = khz;
    setLevel(d, level);
}

// Hottest valid CPU sensor of TSENS0 (1-14), in deci-degrees; -1000 when none reads valid.
int32_t cpuTemperature() {
    int32_t hottest = -1000;
    for (unsigned i = 1; gTsens && i <= 14; ++i) {
        uint32_t v = rd32(gTsens, kTsensStatus + i * 4);
        if (!(v >> 21 & 1)) continue;
        int32_t t = (int32_t)(v << 20) >> 20;
        if (t > hottest) hottest = t;
    }
    return hottest;
}

// One thermal step per poll: down a level in every voted domain while hot, back up toward the vote once cool.
void thermalStep() {
    int32_t t = cpuTemperature();
    native_cpu_temp_deci = t;
    if (t == -1000) return;
    if (gMode >= 4) {
        for (unsigned d = 0; d < 3; ++d) {
            const unsigned cnt = gLevels[d].count;
            if (!cnt) continue;
            if (gThermalCap[d] >= cnt) gThermalCap[d] = cnt - 1;
            if (t >= gHotDeci && gThermalCap[d] > 0) {
                --gThermalCap[d];
                native_thermal_steps = native_thermal_steps + 1;
            } else if (t <= gCoolDeci && gThermalCap[d] + 1 < cnt) {
                ++gThermalCap[d];
            }
        }
        return;
    }
    for (unsigned d = 0; d < 3; ++d) {
        Window &w = gDomain[d];
        if (w.voted < 0) continue;
        if (t >= gHotDeci && w.level > 0) {setLevel(d, w.level - 1); native_thermal_steps = native_thermal_steps + 1;}
        else if (t <= gCoolDeci && w.level < w.voted) setLevel(d, w.level + 1);
    }
}

void buildLevels(unsigned d) {
    Levels &l = gLevels[d];
    l.count = 0;
    uint32_t prev = 0;
    for (unsigned i = 0; i < kLutEntries; ++i) {
        const uint32_t row = rd32(gDomain[d].va, kRegFreqLut + i * 4), khz = lutKHz(row);
        if (i > 0 && khz == prev) break;
        prev = khz;
        if (((row >> 16) & 7) == 1 || (gCapKHz && khz > gCapKHz)) continue;
        unsigned at = l.count;
        while (at > 0 && l.khz[at - 1] > khz) {l.khz[at] = l.khz[at - 1]; l.index[at] = l.index[at - 1]; --at;}
        l.khz[at] = khz; l.index[at] = (uint8_t)i; ++l.count;
    }
    unsigned first = 0;
    while (first + 1 < l.count && l.khz[first] < gFloorKHz) ++first;
    for (unsigned i = first; i < l.count; ++i) {l.khz[i - first] = l.khz[i]; l.index[i - first] = l.index[i];}
    l.count -= first;
    if (l.count) gThermalCap[d] = l.count - 1;
}

void setGovLevel(unsigned d, unsigned at) {
    Window &w = gDomain[d];
    const int lutIdx = (int)gLevels[d].index[at];
    setLevel(d, lutIdx);
    w.voted = lutIdx;
    w.votedKHz = gLevels[d].khz[at];
}

void governorThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "cas-cpugov");
    uint64_t lastIdle[kCpus] = {}, lastT = mach_absolute_time();
    if (&sheng_cpu_idle_mach) {
        for (unsigned c = 0; c < kCpus; ++c) lastIdle[c] = sheng_cpu_idle_mach((int)c);
    }
    unsigned cur[3] = {}, down[3] = {}, quiet[3] = {};
    bool ready[3] = {};
    uint64_t boostAbs = 0, boostEnd = 0;
    nanoseconds_to_absolutetime((uint64_t)gBoostMs * 1000000ull, &boostAbs);
    uint32_t touches = &native_touch_hid_reports ? native_touch_hid_reports : 0;
    uint64_t frameAbs = 0, frameEnd = 0;
    nanoseconds_to_absolutetime((uint64_t)gFrameMs * 1000000ull, &frameAbs);
    uint32_t gpuAct = &cas_gpu_activity ? cas_gpu_activity : 0, recent = 0;
    uint64_t winNs = 0, khzNs[3] = {}, busyNs[3] = {};
    uint32_t changes[3] = {}, logWins = 0;

    for (;;) {
        IOSleep(16);
        const uint64_t t = mach_absolute_time(), dt = t - lastT;
        lastT = t;
        if (!dt) continue;

        if (boostAbs && &native_touch_hid_reports) {
            const uint32_t nowTouch = native_touch_hid_reports;
            if (nowTouch != touches) {
                touches = nowTouch;
                if (t >= boostEnd) native_cpufreq_boosts = native_cpufreq_boosts + 1;
                boostEnd = t + boostAbs;
            }
        }
        if (frameAbs && &cas_gpu_activity) {
            const uint32_t nowGpu = cas_gpu_activity;
            recent = ((recent << 1) | (nowGpu != gpuAct ? 1u : 0u)) & 15u;
            gpuAct = nowGpu;
            if (__builtin_popcount(recent) >= 2) {
                if (t >= frameEnd) native_cpufreq_frame[0] = native_cpufreq_frame[0] + 1;
                frameEnd = t + frameAbs;
            }
        }
        const bool framing = t < frameEnd;
        if (framing) native_cpufreq_frame[1] = native_cpufreq_frame[1] + 1;
        const bool boost = t < boostEnd;

        uint64_t busy[3] = {}; // per mille of busiest CPU in each domain
        if (&sheng_cpu_idle_mach) {
            for (unsigned c = 0; c < kCpus; ++c) {
                const uint64_t idle = sheng_cpu_idle_mach((int)c), di = idle - lastIdle[c];
                lastIdle[c] = idle;
                const uint64_t b = di >= dt ? 0 : (dt - di) * 1000 / dt;
                const int d = kCpuDomain[c];
                if (b > busy[d]) busy[d] = b;
            }
        }
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(dt, &ns);
        winNs += ns;

        IOLockLock(gLock);
        for (unsigned d = 0; d < 3; ++d) {
            Window &w = gDomain[d];
            if (!w.va || !(rd32(w.va, kRegEnable) & 1)) continue;
            Levels &l = gLevels[d];
            if (!ready[d]) {
                buildLevels(d);
                if (!l.count) continue;
                w.preKHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz;
                cur[d] = l.count - 1;
                setGovLevel(d, cur[d]);
                ready[d] = true;
            }
            unsigned want = l.count - 1;
            if (busy[d] < 900) {
                const uint64_t need = (uint64_t)l.khz[cur[d]] * busy[d] * 125 / 100000;
                want = 0;
                while (want + 1 < l.count && l.khz[want] < need) ++want;
            }
            if (busy[d] >= 500 && cur[d] < l.count) {
                const uint32_t stateKHz = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz;
                volatile uint32_t *th = &native_cpufreq_throttle[d * 3];
                th[0] = th[0] + 1;
                if (stateKHz && stateKHz * 5 < l.khz[cur[d]] * 4) {
                    th[1] = th[1] + 1;
                    if (!th[2] || stateKHz / 1000 < th[2]) th[2] = stateKHz / 1000;
                }
            }
            if (framing) {
                while (want + 1 < l.count && (uint64_t)l.khz[want] * 100 < (uint64_t)l.khz[l.count - 1] * gFramePct) ++want;
            }
            if (d > 0) {
                quiet[d] = busy[d] < 100 ? quiet[d] + 1 : 0;
                if (boost) want = l.count - 1;
                else if (quiet[d] < 12) {
                    while (want + 1 < l.count && l.khz[want] * 2 < l.khz[l.count - 1]) ++want;
                }
            }
            const unsigned capIdx = gThermalCap[d] < l.count ? gThermalCap[d] : (l.count - 1);
            if (want > capIdx) want = capIdx;

            if (want > cur[d] || cur[d] > capIdx) {
                cur[d] = want; down[d] = 0; setGovLevel(d, want); ++changes[d];
            } else if (want < cur[d]) {
                if (++down[d] >= 4) {cur[d] = want; down[d] = 0; setGovLevel(d, want); ++changes[d];}
            } else {
                down[d] = 0;
            }
            khzNs[d] += (uint64_t)(l.khz[cur[d]] / 1000) * ns;
            busyNs[d] += busy[d] * ns / 10;
        }
        IOLockUnlock(gLock);

        if (winNs >= 10000000000ull) {
            for (unsigned d = 0; d < 3; ++d) {
                native_cpufreq_gov[d * 3] = changes[d];
                native_cpufreq_gov[d * 3 + 1] = (uint32_t)(khzNs[d] / winNs);
                native_cpufreq_gov[d * 3 + 2] = (uint32_t)(busyNs[d] / winNs);
                changes[d] = 0; khzNs[d] = busyNs[d] = 0;
            }
            winNs = 0;
            ++logWins;
            if (&cas_wifi_logf && (logWins == 1u || (logWins % 3u) == 0u)) {
                const int32_t tc = native_cpu_temp_deci;
                const int whole = (int)(tc / 10), tenth = (int)((tc < 0 ? -tc : tc) % 10);
                cas_wifi_logf(8, "cpugov: d0=%uM(%u%% c%u) d1=%uM(%u%% c%u) d2=%uM(%u%% c%u) T=%d.%dC b=%u f=%u th=%u",
                              native_cpufreq_gov[1], native_cpufreq_gov[2], native_cpufreq_gov[0],
                              native_cpufreq_gov[4], native_cpufreq_gov[5], native_cpufreq_gov[3],
                              native_cpufreq_gov[7], native_cpufreq_gov[8], native_cpufreq_gov[6],
                              whole, tenth, native_cpufreq_boosts, native_cpufreq_frame[0], native_thermal_steps);
            }
        }
    }
}

void refreshRow() {
    char *out = native_cpufreq_row;
    const size_t cap = sizeof(native_cpufreq_row);
    unsigned n = (unsigned)snprintf(out, cap, "CPUFREQ");
    for (unsigned d = 0; d < 3 && n < cap; ++d) {
        Window &w = gDomain[d];
        if (!w.va) {n += (unsigned)snprintf(out + n, cap - n, " d%u:nomap", d); continue;}
        uint32_t enable = rd32(w.va, kRegEnable) & 1, state = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz / 1000;
        if (w.voted >= 0)
            n += (unsigned)snprintf(out + n, cap - n, " d%u:e%u c%u v%d@%u pre%u", d, enable, state, w.voted, w.votedKHz / 1000,
                                    w.preKHz / 1000);
        else
            n += (unsigned)snprintf(out + n, cap - n, " d%u:e%u c%u p%u", d, enable, state, rd32(w.va, kRegPerfState));
    }

    uint32_t mhz[3] = {};
    int level[3] = {-1, -1, -1};
    for (unsigned d = 0; d < 3; ++d) {
        Window &w = gDomain[d];
        if (!w.va) continue;
        mhz[d] = (rd32(w.va, kRegDomainState) & 0xff) * kXoKHz / 1000;
        if (w.voted >= 0) level[d] = w.level;
    }
    int32_t t = native_cpu_temp_deci, whole = t / 10, tenth = (t < 0 ? -t : t) % 10;
    snprintf(native_cpufreq_short, sizeof(native_cpufreq_short), "FREQ %u %u %u T%d.%d L%d/%d/%d s%u", mhz[0], mhz[1],
             mhz[2], (int)whole, (int)tenth, level[0], level[1], level[2], native_thermal_steps);
}
}

extern "C" void sheng_cpufreq_poll(void) {
    if (!gMode || !gLock) return;
    IOLockLock(gLock);
    for (unsigned d = 0; d < 3; ++d) {
        Window &w = gDomain[d];
        bool wanted = gMode == 3 || (gMode == 2 && d == 0);
        if (w.va && wanted && w.voted < 0 && (rd32(w.va, kRegEnable) & 1)) voteDomain(d);
    }
    if (gTsens) thermalStep();
    refreshRow();
    native_cpufreq_stage = 2;
    IOLockUnlock(gLock);
}

extern "C" void sheng_cpufreq_probe(void) {
    unsigned mode = 0, capMHz = 0, minMHz = 0, boostMs = 1000, frameMs = 300, framePct = 60;
    PE_parse_boot_argn("sheng-cpufreq", &mode, sizeof(mode));
    PE_parse_boot_argn("sheng-cpufreq-cap", &capMHz, sizeof(capMHz));
    PE_parse_boot_argn("sheng-cpufreq-min", &minMHz, sizeof(minMHz));
    PE_parse_boot_argn("sheng-cpufreq-boost-ms", &boostMs, sizeof(boostMs));
    PE_parse_boot_argn("sheng-cpufreq-frame-ms", &frameMs, sizeof(frameMs));
    PE_parse_boot_argn("sheng-cpufreq-frame-pct", &framePct, sizeof(framePct));
    if (!mode || gLock) return;
    gLock = IOLockAlloc();
    if (!gLock) return;
    native_cpufreq_stage = 1;
    gCapKHz = capMHz * 1000;
    gFloorKHz = minMHz * 1000;
    gBoostMs = boostMs;
    gFrameMs = frameMs;
    gFramePct = framePct > 100 ? 100 : framePct;
    for (unsigned d = 0; d < 3; ++d) mapWindow(gDomain[d], kDomainBase[d]);
    unsigned thermal = 1, hot = 90, cool = 80;
    PE_parse_boot_argn("cas-thermal", &thermal, sizeof(thermal));
    PE_parse_boot_argn("cas-thermal-hot", &hot, sizeof(hot));
    PE_parse_boot_argn("cas-thermal-cool", &cool, sizeof(cool));
    if (cool >= hot) cool = hot - 5;
    gHotDeci = (int32_t)hot * 10;
    gCoolDeci = (int32_t)cool * 10;
    if (thermal) {
        IODeviceMemory *memory = IODeviceMemory::withRange(kTsens0Tm, kWindowSize);
        gTsensMap = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (memory) memory->release();
        gTsens = gTsensMap ? static_cast<uintptr_t>(gTsensMap->getVirtualAddress()) : 0;
    }
    gMode = mode;
    sheng_cpufreq_poll();
    if (mode >= 4 && &sheng_cpu_idle_mach) {
        thread_t thread = nullptr;
        if (kernel_thread_start(governorThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    }
}