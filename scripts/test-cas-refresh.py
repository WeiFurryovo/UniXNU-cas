#!/usr/bin/env python3
"""Exercise the cas refresh switch, clock guards and DSI retries with mock MMIO, without IOKit."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / 'package/CasBacklight.cpp').read_text()


def block(start, stop):
    i = source.index(start)
    return source[i:source.index(stop, i)]


program = r'''
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <string>
static std::string scenario;
static uint64_t us;
static uint64_t nowUs() { return us; }
static void IOSleep(unsigned ms) { us += 1000u * ms; }
static void IODelay(unsigned delay) { us += delay; }
static std::string measurement;
static void say(const char *fmt, ...) {
    if (!strstr(fmt, "hz: meas")) return;
    assert(measurement.empty());
    char line[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof line, fmt, args);
    va_end(args);
    measurement = line;
}
''' + block('constexpr uint64_t kDsi0Pa', 'IOMemoryMap *gMap') + r'''
static uint32_t dsi[256], intf[256], cc[4096];
static uint32_t *gDsi = dsi, *gIntf = intf, *gDispCc = cc;
static std::vector<uint32_t> fifo;
static unsigned bursts, votes;
static uint32_t rd(uint32_t r) { return dsi[r/4]; }
static uint32_t rdIntf(uint32_t r) { return intf[r/4]; }
static void wrIntf(uint32_t r, uint32_t v) { assert(r == kIntfTeSyncVsync && bursts == 2); intf[r/4] = v; }
static bool voteDisplayCorner(uint32_t level) {
    assert(level == 256 && !bursts);
    ++votes;
    return scenario != "no-vote";
}
static uint32_t rdDispCc(uint32_t r) { return cc[r/4]; }
static void wrDispCc(uint32_t r, uint32_t v) {
    assert(votes == 1 && scenario != "no-vote" && !bursts);
    if (r == 0x38 && v == 1 && scenario != "no-lock") cc[0] |= 1u << 31;
    if (r == 0x20cc && scenario == "bad-mux") return;
    if (r == 0x20c8 && scenario != "no-update") v &= ~1u;
    cc[r/4] = v;
}
''' + block('bool boostMdpClock(', 'inline uint32_t rdTeGpio(') + r'''
static void wr(uint32_t r, uint32_t v) {
    if (r == kIntCtrl) { dsi[r/4] &= ~kIntDmaDone; return; }
    dsi[r/4] = v;
    if (r == kTpgInit) fifo.push_back(v);
    if (r != kSwTrigger) return;
    assert(fifo.size() <= 16 && !(fifo.size() & 1));
    auto h = fifo.at(0);
    if (h & kFlagBta) {
        dsi[kRdbkDataCtrl/4] = 4u << 16;
        switch (h & 255) {
        case 0x52: dsi[kRdbkData0/4] = 0x22013337; break;
        case 0x2f: dsi[kRdbkData0/4] = bursts ? 0x21040031 : 0x21010008; break;
        case 0x26:
            dsi[kRdbkData0/4] = bursts ? 0x22020002 : 0x22010004;
            if (scenario == "bad-read") dsi[kRdbkData0/4] = 0;
            if (scenario == "no-read") dsi[kRdbkDataCtrl/4] = 0;
            break;
        default: assert(false);
        }
    } else if (h & kFlagPayload) {
        assert(rdDispCc(0x20cc) == 0x100105 && !(rdDispCc(0x20c8) & 1));
        assert(rd(kDmaCtrl) & (1u << 26));
        if (!bursts) {
            assert(h == 0xc0390006 && rd(kDmaLength) == 12);
        } else {
            assert(bursts == 1 && rd(kDmaLength) == 52 && fifo.size() == 14);
            assert(h == 0x4039001e && fifo[9] == 0x40390003 && fifo[10] == 0xff4b00c1);
            assert(fifo[11] == 0x0015042f && fifo[12] == 0x80150226 && fifo[13] == 0);
        }
        ++bursts;
    }
    dsi[kIntCtrl/4] |= kIntDmaDone;
    fifo.clear();
}
''' + block('inline uint32_t pktLongHeader(', 'void hzDiagSampleThread(') + block('constexpr uint8_t kHz120Pkt0', '} // namespace') + r'''
using OSObject = void;
using IOReturn = int;
enum { kIOReturnSuccess, kIOReturnBadArgument };
struct IOTimerEventSource { void setTimeoutMS(unsigned) {} };
struct CasBacklight {
''' + block('    enum Stage :', '    IOWorkLoop *loop') + block('    IOTimerEventSource *timer', '    void publishParams') + r'''
    void finishBootPublish(uint32_t initial, bool) {
        written = level = from = to = initial;
        stage = StageRunning;
        // Service publication can take time after tickWork captured its timestamp (hz-006).
        if (scenario == "publish-delay") IODelay(21);
''' + block('        if (gHzMode && gIntf) {', '        if (gHzMode && gHzDiag) {') + r'''
    }
''' + block('    void checkHzMeasurement', '    static void tickFired') + block('    static IOReturn beginAction', '\npublic:') + r'''
    void start() {
''' + block('        if (gHzMode == 120u && !boostMdpClock', '        loop->runAction') + r'''
        beginAction(this, nullptr, nullptr, nullptr, nullptr);
    }
};
static void PE_parse_boot_argn(const char *name, uint32_t *v, size_t) {
    if (!strcmp(name, "sheng-vsync")) *v = scenario == "60" ? 60 : 120;
    if (!strcmp(name, "cas-hz") && scenario == "off") *v = 0;
    if (!strcmp(name, "cas-hz") && scenario == "probe") *v = 1;
    if (!strcmp(name, "cas-hz-mdp") && scenario == "invalid") *v = 670;
}
int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    gMode = scenario == "readonly" ? 1 : 2;
''' + block('    uint32_t vsyncHz =', '    IODeviceMemory *mem = IODeviceMemory::withRange(kDsi0Pa') + r'''
    assert(!gHzDiag);
    dsi[kCtrl/4] = 0x1f5;
    intf[kIntfTeCheckEn/4] = 1;
    intf[kIntfTeSyncVsync/4] = 0x180088;
    cc[0x3000/4] = 0xf822f000;
    cc[0x20cc/4] = 0x100403;
    cc[0] = 0x09000004;
    if (scenario == "busy") dsi[kStatus/4] = kStatusMdpBusy;
    if (scenario == "no-intf") gIntf = nullptr;
    if (scenario == "no-cc") gDispCc = nullptr;
    if (scenario == "owned-pll") cc[0] |= 1;
    CasBacklight bl;
    IOTimerEventSource timer;
    bl.timer = &timer;
    if (scenario == "counter-wrap") intf[kIntfFrameCount/4] = 0xfffffff0u;
    bl.start();
    if (scenario == "busy") { assert(cc[0x20cc/4] == 0x100403); dsi[kStatus/4] = 0; }
    for (int i = 0; i < 150 && bl.stage != bl.StageRunning; ++i) {
        IOSleep(1);
        if (scenario == "retry" && bursts == 1) dsi[kStatus/4] = i < 20 ? kStatusMdpBusy : 0;
        bl.tickWork();
    }
    assert(!bl.failed && bl.stage == bl.StageRunning);
    bool switched = scenario == "default" || scenario == "retry" || scenario == "publish-delay" || scenario == "counter-wrap";
    if (scenario == "counter-wrap") {
        // Replay the hz-005 interval across the 32-bit frame counter rollover.
        intf[kIntfFrameCount/4] += 120;
        IOSleep(1001);
        bl.tickWork();
        assert(measurement.find("dFc=120(119.8Hz)") != std::string::npos);
    }
    if (scenario == "publish-delay") {
        assert(bl.hzMeasPending && measurement.empty());
        IODelay(999999);
        bl.tickWork();
        assert(bl.hzMeasPending && measurement.empty());
        intf[kIntfFrameCount/4] += 120;
        IODelay(1);
        bl.tickWork();
        assert(!bl.hzMeasPending && measurement.find("dt=1000ms") != std::string::npos);
        assert(measurement.find("dFc=120(120.0Hz)") != std::string::npos);
    }
    assert(bursts == (switched ? 2u : 0u));
    assert(rdIntf(kIntfTeSyncVsync) == (switched ? 0x180044u : 0x180088u));
    if (scenario == "60" || scenario == "off" || scenario == "probe" || scenario == "readonly" ||
        scenario == "invalid" || scenario == "no-intf" || scenario == "no-cc" || scenario == "owned-pll") assert(!votes);
}
'''

cases = ('default', '60', 'off', 'probe', 'readonly', 'invalid', 'no-intf', 'no-cc', 'owned-pll',
         'no-vote', 'no-lock', 'no-update', 'bad-mux', 'busy', 'bad-read', 'no-read', 'retry', 'publish-delay', 'counter-wrap')
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'test'
    subprocess.run([os.getenv('CXX', 'c++'), '-std=c++17', '-x', 'c++', '-', '-o', exe],
                   input=program, text=True, check=True)
    for case in cases:
        subprocess.run([exe, case], cwd=tmp, check=True)
print(f'cas refresh: {len(cases)} mock cases passed')
