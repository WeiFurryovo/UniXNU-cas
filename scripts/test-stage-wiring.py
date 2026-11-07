#!/usr/bin/env python3
"""Exercise the display's actual stage-selection block with mocked allocation."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "drivers/GopFramebuffer/NativeLegacyDisplay.cpp").read_text()
selection = source.split("        unsigned stageStatus=0;bool stageReady=false;", 1)[1].split(
    "        // Adjacent pairs cover both targets", 1)[0]
selection = "unsigned stageStatus=0;bool stageReady=false;" + selection
release = "void releaseStage() {" + source.split("    void releaseStage() {", 1)[1].split("    void observeStage(", 1)[0]
header = root / "drivers/GopFramebuffer/NativeLegacyRequest.h"
preamble = r'''
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <cstdio>
using vm_size_t=size_t;
static bool failAllocation;
static unsigned allocations,initializations,frees;
static void *IOMallocAligned(vm_size_t n,unsigned) {++allocations;return failAllocation?nullptr:std::malloc(n);}
static void IOFreeAligned(void *p,vm_size_t n) {assert(p && n);++frees;std::free(p);}
static void mockZero(void *p,size_t n) {++initializations;std::memset(p,0,n);}
#define bzero mockZero
struct Result {unsigned status;bool ready;};
struct Display {
    unsigned stageOn=1;uint64_t stageFrames=0,stageBytes=0;void *stageBuffer=nullptr;bool stageTried=false;
    RELEASE_STAGE
    ~Display(){releaseStage();}
    Result select(bool b3a8=true,int diffOff=1,uint32_t width=3,uint32_t height=2,uint64_t sourceStride=4) {
'''
tests = r'''
        return {stageStatus,stageReady};
    }
};
int main() {
    {
        Display d;
        for(unsigned frame=1;frame<=18;++frame) {
            d.stageFrames=frame;auto r=d.select();
            assert(r.status==0 && r.ready==(((frame-1)&7)<2));
        }
        assert(allocations==1 && initializations==1 && d.stageTried);
        d.stageFrames=25;auto r=d.select(true,1,3000,1000,3000);
        assert(r.status==3 && !r.ready && allocations==1);
        r=d.select(true,1,4000,1000,4000);assert(r.status==3 && !r.ready);
        d.releaseStage();d.releaseStage();assert(frees==1 && !d.stageBuffer && !d.stageBytes && !d.stageTried);
    }
    allocations=initializations=0;failAllocation=true;
    {
        Display d;
        for(unsigned frame: {1U,2U,9U,10U}) {
            d.stageFrames=frame;auto r=d.select();assert(r.status==2 && !r.ready);
        }
        assert(allocations==1 && initializations==0);
    }
    failAllocation=false;allocations=initializations=0;
    {
        Display d;d.stageFrames=1;
        auto r=d.select(false);assert(r.status==5 && !r.ready);
        r=d.select(true,0);assert(r.status==4 && !r.ready);
        r=d.select(true,1,0);assert(r.status==3 && !r.ready);
        r=d.select(true,1,1,1,UINT64_MAX);assert(r.status==3 && !r.ready);
        d.stageOn=0;r=d.select();assert(!r.status && !r.ready);
        assert(!allocations && !initializations && !d.stageTried);
    }
    puts("stage-wiring: sample cadence, capacity/diff/format/OOM fallback and no repeated allocation PASS");
}
'''
with tempfile.TemporaryDirectory(prefix="cas-stage-wiring-") as tmp:
    cpp = Path(tmp) / "test.cpp"
    exe = Path(tmp) / "test"
    cpp.write_text('#include "' + str(header) + '"\n#include <initializer_list>\n' + preamble.replace("RELEASE_STAGE", release) + selection + tests)
    subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
