#!/usr/bin/env python3
"""Host-test the board's actual stage observer; only boot args, CNTFRQ and AT/PAR are mocked."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "package/LegacyDisplayProbe.cpp").read_text()
enabled = "static bool copyStageEnabled(void) {" + source.split("static bool copyStageEnabled(void) {", 1)[1].split("// sheng-fb-mapattrs:", 1)[0]
observer = "enum {MapattrsMissing" + source.split("enum {MapattrsMissing", 1)[1].split("__attribute__((noinline)) void native_legacy_transfer_observed", 1)[0]
assert "__asm__" not in enabled + observer
preamble = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <assert.h>
#include <stdlib.h>
char boot_progress_ext[11][48];
static unsigned bootValue=1,stageParses,wcParses,queries,frequencyReads;
static uint64_t frequency=1000000;
static uintptr_t queryVA[256],faultVA,mixedVA;
static bool PE_parse_boot_argn(const char *name,void *value,unsigned size) {
    assert(size==sizeof(unsigned));
    if(!strcmp(name,"sheng-fb-stage")){++stageParses;*(unsigned *)value=bootValue;}
    else {assert(!strcmp(name,"sheng-fb-wc"));++wcParses;*(unsigned *)value=2;}
    return true;
}
static uint64_t copyCounterHz(void) {++frequencyReads;return frequency;}
static uint64_t copyMapattrsPar(uintptr_t va) {
    assert(queries<256);queryVA[queries++]=va;
    if(va==faultVA)return 0x0b;
    const unsigned attr=va==mixedVA?0:va<0x3000?255:va<0x4000?12:68;
    const uint64_t pa=va<0x2000?0x10000:va<0x3000?0x20000:0x30000;
    return (uint64_t(attr)<<56)|pa;
}
'''
tests = r'''
static void observe(uint64_t frame,unsigned target,unsigned status,uint64_t read=1000,uint64_t decode=2000,uint64_t total=4000) {
    native_legacy_stage_observed(frame,target,status,read,decode,total,0x1000,0x1000,0x2000,0x1000,
        target?0x4000:0x3000,0x1000);
}
static void checkRows(void) {
    for(unsigned row=8;row<11;++row)assert(memchr(boot_progress_ext[row],0,48));
}
static void oldHooks(void) {
    native_legacy_copy_mapping_observed(0,3000);native_legacy_copy_mapping_observed(1,5000);
    uint32_t words[20];for(unsigned i=0;i<20;++i)words[i]=i+1;
    native_legacy_b3a8_observed(words);
    native_legacy_copy_mapattrs_observed(1,0,0,0x1000,0x1000,0x3000,0x1000,0x4000,0x1000);
    native_legacy_copy_mapattrs_observed(1,1,0,0x1000,0x1000,0x3000,0x1000,0x4000,0x1000);
}
int main(int argc,char **argv) {
    assert(argc==2);bootValue=(unsigned)strtoul(argv[1],nullptr,10);
    auto &s=native_legacy_copy_stage_stats;auto &sample=native_legacy_copy_stage_sample;
    if(bootValue!=1) {
        observe(1,0,1);assert(s.stagedCount==0 && queries==0 && frequencyReads==0 && stageParses==1);
        bootValue=1;observe(2,1,1);assert(s.stagedCount==0 && stageParses==1);
        oldHooks();assert(!strncmp(boot_progress_ext[8],"b3a8 in",7));assert(!strncmp(boot_progress_ext[10],"MAPd",4));
        native_legacy_copy_mapping_observed(0,7000);
        assert(!strcmp(boot_progress_ext[8],"COPY dev n2 last7 mean5 max7 ms"));
        assert(stageParses==1 && wcParses==1 && native_legacy_b3a8_frame[19]==20);
        puts("copy-stage: disabled flag preserves old hooks; boot arg parsed once");return 0;
    }
    // Failure without a mapping, then a direct success: no fake timing sample or AT queries.
    native_legacy_stage_observed(0,0,6,0,0,0,0,0,0,0,0,0);
    assert(s.errors==1 && s.failure==6 && s.directCount==0 && s.stagedCount==0 && queries==0);
    assert(!strcmp(boot_progress_ext[8],"PHASE waiting"));
    assert(!strcmp(boot_progress_ext[9],"MEAN waiting n0 d0"));
    assert(!strcmp(boot_progress_ext[10],"POST none s6 !6 k0 b0 e1"));
    observe(3,0,0,999999,999999,10000);
    assert(s.directCount==1 && s.directSum==10000 && s.failure==6 && queries==0 && !sample.ready);
    assert(!strcmp(boot_progress_ext[9],"MEAN waiting n0 d1"));
    // First successful sample: all three maps are queried now, not later from stored addresses.
    observe(9,0,1);
    assert(s.stagedCount==1 && s.directCount==1 && s.last[0]==1000 && s.last[1]==2000 && s.last[2]==4000);
    assert(s.sum[0]==1000 && s.sum[1]==2000 && s.sum[2]==4000 && s.failure==6 && queries==9);
    for(unsigned map=0;map<3;++map) {
        assert(queryVA[map*3]==uintptr_t((map+1)*0x1000));
        assert(queryVA[map*3+1]==uintptr_t((map+1)*0x1000+0x800));
        assert(queryVA[map*3+2]==uintptr_t((map+2)*0x1000-1));
    }
    assert(sample.ready && sample.frame==9 && sample.target==0 && sample.base[2]==0x3000 && sample.length[2]==0x1000);
    assert(sample.points[0][1].pa==0x10800 && sample.points[1][1].pa==0x20800 && sample.points[2][1].pa==0x30800);
    assert(!strcmp(boot_progress_ext[8],"PHASE f9 dev R1 D2 ms"));
    assert(!strcmp(boot_progress_ext[9],"MEAN R1 D2 T4ms n1 d1"));
    assert(!strcmp(boot_progress_ext[10],"POST f9 Sff Bff T0c s1 !6 k0 b0 e1"));
    observe(10,1,1,3000,6000,10000);
    assert(s.stagedCount==2 && s.sum[0]==4000 && s.sum[1]==8000 && s.sum[2]==14000 && queries==18);
    assert(sample.frame==10 && sample.target==1 && sample.base[2]==0x4000 && sample.points[2][0].attr==68);
    assert(!strcmp(boot_progress_ext[9],"MEAN R2 D4 T7ms n2 d1"));
    char retained[48];memcpy(retained,boot_progress_ext[8],48);
    // All fallback/skip statuses are direct successes; their bogus R/D values must not affect stage means.
    for(unsigned status=2;status<=5;++status) {
        observe(10+status,0,status,999999,999999,status*10000);
        assert(s.status==status && s.failure==status && s.statusCount[status]==1);
        assert(queries==18 && !memcmp(retained,boot_progress_ext[8],48) && sample.frame==10);
        assert(strstr(boot_progress_ext[10],"POST f10 Sff Bff T44"));checkRows();
    }
    assert(s.directCount==5 && s.directSum==150000 && s.directLast==50000 && s.directMax==50000);
    assert(s.stagedCount==2 && s.sum[0]==4000 && s.sum[1]==8000 && s.sum[2]==14000 && s.maximum[2]==10000);
    assert(s.fallbacks==2 && s.skipped==2 && s.errors==1);
    native_legacy_stage_observed(15,0,6,99999,99999,99999,UINTPTR_MAX,2,UINTPTR_MAX,2,UINTPTR_MAX,2);
    assert(s.errors==2 && s.failure==6 && s.directCount==5 && s.stagedCount==2 && queries==18);
    // Old rows are suppressed in stage mode, but their original statistics remain live.
    char rows[3][48];memcpy(rows,&boot_progress_ext[8],sizeof rows);oldHooks();
    assert(!memcmp(rows,&boot_progress_ext[8],sizeof rows));
    assert(native_legacy_copy_by_mapping[0][0]==1 && native_legacy_copy_by_mapping[0][1]==3000);
    assert(native_legacy_copy_by_mapping[1][0]==1 && native_legacy_b3a8_frame[19]==20);
    assert(native_legacy_copy_mapattrs[0].ready==2 && wcParses==0);
    unsigned before=queries;bootValue=0; // Once enabled, the parsed flag stays enabled.
    observe(16,1,0,0,0,20000);
    assert(s.directCount==6 && s.directSum==170000 && s.failure==6 && stageParses==1 && queries==before);
    assert(s.stagedCount==2 && sample.frame==10 && !memcmp(retained,boot_progress_ext[8],48));
    // Missing/overflowing ranges never reach AT, even if a caller mistakenly reports a successful sample.
    native_legacy_stage_observed(17,0,1,1000,2000,4000,UINTPTR_MAX-1,3,0,0,0x3000,1);
    assert(queries==before+3 && sample.points[0][0].state==MapattrsOverflow && sample.points[1][0].state==MapattrsMissing);
    assert(strstr(boot_progress_ext[10],"POST f17 SOV B-- T0c"));
    before=queries;
    native_legacy_stage_observed(18,1,1,1000,2000,4000,0,5,0x2000,0,UINTPTR_MAX,2);
    assert(queries==before && strstr(boot_progress_ext[10],"POST f18 S-- B-- TOV"));
    // Query faults and mixed attributes are retained as diagnostics, never confused with successful translations.
    faultVA=0x1800;mixedVA=0x2800;observe(25,0,1);
    assert(strstr(boot_progress_ext[10],"POST f25 S!! BMX T0c"));
    assert(sample.points[0][1].par==0x0b && sample.points[0][1].pa==0);
    assert(sample.points[0][1].state==MapattrsFault && sample.points[1][1].attr==0);
    before=queries;observe(26,1,0);assert(queries==before && sample.frame==25);
    assert(strstr(boot_progress_ext[10],"POST f25 S!! BMX T0c s0 !6"));
    // Invalid enums are ignored, and status 0 never clears the last failure.
    const uint64_t direct=s.directCount,staged=s.stagedCount;
    observe(30,2,1);observe(31,0,7);
    assert(s.directCount==direct && s.stagedCount==staged && queries==before);
    // Counter, frame and timing overflows are explicit, not silently clipped by snprintf.
    faultVA=mixedVA=0;observe(UINT64_MAX,1,1,UINT64_MAX,UINT64_MAX,UINT64_MAX);
    s.directCount=UINT64_MAX;s.stagedCount=100000;s.skipped=1000;s.fallbacks=UINT64_MAX;s.errors=1000;
    for(unsigned i=0;i<3;++i)s.sum[i]=UINT64_MAX;
    copyStageRows();
    assert(!strcmp(boot_progress_ext[8],"PHASE f###### wc R#### D#### ms"));
    assert(!strcmp(boot_progress_ext[9],"MEAN R#### D#### T####ms n##### d#####"));
    assert(!strcmp(boot_progress_ext[10],"POST f###### Sff Bff T44 s1 !6 k### b### e###"));
    assert(s.directCount==UINT64_MAX && s.fallbacks==UINT64_MAX && sample.frame==UINT64_MAX);checkRows();
    // Exact unit conversion at non-kHz frequency and unknown-clock handling, both outside the copy timer.
    char ms[5];copyStageMs(32767,32768,ms);assert(!strcmp(ms,"999"));
    copyStageMs(32768,32768,ms);assert(!strcmp(ms,"1000"));
    copyStageMs(9999,1000,ms);assert(!strcmp(ms,"9999"));
    copyStageMs(10000,1000,ms);assert(!strcmp(ms,"####"));
    copyStageMs(UINT64_MAX,UINT32_MAX,ms);assert(!strcmp(ms,"####"));
    frequency=0;before=queries;copyStageRows();assert(queries==before);
    assert(strstr(boot_progress_ext[8],"R???? D????") && strstr(boot_progress_ext[9],"R???? D???? T????ms"));
    // The formatting guard also exposes future layout regressions instead of truncating a long line.
    copyStageRow(8,"%s","012345678901234567890123456789012345678901234567890123456789");
    assert(!strcmp(boot_progress_ext[8],"PHASE format overflow"));checkRows();
    assert(stageParses==1 && s.statusCount[0]>0 && s.statusCount[1]>0 && s.statusCount[6]==2);
    puts("copy-stage: observer, all statuses, separate counters, retained POST samples, row arbitration and bounded formatting passed (AT/PAR mocked; hardware untested)");
}
'''
with tempfile.TemporaryDirectory(prefix="cas-stage-test-") as tmp:
    cpp = Path(tmp) / "test.cpp"
    exe = Path(tmp) / "test"
    cpp.write_text(preamble + enabled + observer + tests)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", str(cpp), "-o", str(exe)], check=True)
    for value in ("0", "2", "1"):
        subprocess.run([str(exe), value], check=True)
