#!/usr/bin/env python3
"""Host-test the actual board map-attribute observer with AT/PAR replaced by a fake query."""
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "package/LegacyDisplayProbe.cpp").read_text()
observer = source.split("enum {MapattrsMissing", 1)[1].split("// The copy's time by destination mapping", 1)[0]
observer = "enum {MapattrsMissing" + observer
preamble = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <limits.h>
char boot_progress_ext[11][48];
static unsigned queries,sourceAttr=255,deviceAttr=12,wcAttr=68;
static bool failWc;
static bool copyStageEnabled(void) {return false;}
static uint64_t copyMapattrsPar(uintptr_t va) {
    ++queries;
    const unsigned map=va<0x2000?0:va<0x3000?1:2;
    if(map==2 && failWc)return 0x0b;
    return (uint64_t(map==0?sourceAttr:map==1?deviceAttr:wcAttr)<<56) | (map==0?0x5000:0x8000);
}
'''
tests = r'''
static void observe(uint64_t frame,unsigned phase,unsigned target) {
    native_legacy_copy_mapattrs_observed(frame,phase,target,0x1000,0x1000,0x2000,0x1000,0x3000,0x1000);
}
int main() {
    CopyMapattrsPoint p[3]={};char text[3];
    for(unsigned attr: {0U,12U,68U,255U}) {
        sourceAttr=attr;copyMapattrsSample(0x1011,17,p);
        char expected[3];snprintf(expected,sizeof(expected),"%02x",attr);
        copyMapattrsText(p,text);assert(!strcmp(text,expected));
        assert(p[0].va==0x1011 && p[1].va==0x1019 && p[2].va==0x1021);
        assert(p[0].pa==0x5011 && p[1].pa==0x5019 && p[2].pa==0x5021);
    }
    copyMapattrsSample(0x1000,1,p);assert(p[0].va==p[1].va && p[1].va==p[2].va);
    p[1].attr=0;copyMapattrsText(p,text);assert(!strcmp(text,"MX"));
    unsigned before=queries;
    copyMapattrsSample(0,42,p);copyMapattrsText(p,text);assert(!strcmp(text,"--"));
    copyMapattrsSample(0x1000,0,p);copyMapattrsText(p,text);assert(!strcmp(text,"--"));
    copyMapattrsSample(UINTPTR_MAX,2,p);copyMapattrsText(p,text);assert(!strcmp(text,"OV"));
    assert(queries==before);
    copyMapattrsSample(UINTPTR_MAX,1,p);assert(p[0].state==MapattrsValid);
    failWc=true;copyMapattrsSample(0x3000,0x1000,p);
    copyMapattrsText(p,text);assert(!strcmp(text,"!!") && p[0].state==MapattrsFault && p[0].pa==0 && p[0].par==0x0b);
    sourceAttr=255;
    observe(1,0,0);assert(native_legacy_copy_mapattrs[0].ready==1 && native_legacy_copy_mapattrs[2].ready==1);
    failWc=false;observe(1,1,0);
    assert(!strcmp(boot_progress_ext[10],"MAPd Sff>ff D0c>0c W!!>44 V! P???" ">==="));
    assert(native_legacy_copy_mapattrs[0].ready==2 && native_legacy_copy_mapattrs[2].ready==2);
    observe(2,0,1);observe(2,1,1);assert(native_legacy_copy_mapattrs[1].frame==2);
    observe(33,0,0);assert(native_legacy_copy_mapattrs[2].points[1][0][0].state==MapattrsMissing);
    observe(33,2,0);assert(native_legacy_copy_mapattrs[2].ready==3);
    assert(!strncmp(boot_progress_ext[10],"ABTd",4));
    assert(native_legacy_copy_mapattrs[0].frame==1 && native_legacy_copy_mapattrs[0].ready==2);
    assert(native_legacy_copy_mapattrs[1].frame==2 && native_legacy_copy_mapattrs[3].frame==2);
    before=queries;observe(34,1,1);assert(queries==before); // No paired PRE.
    observe(34,0,1);observe(34,1,1);assert(native_legacy_copy_mapattrs[3].frame==34);
    observe(UINT64_MAX,0,0);observe(UINT64_MAX,1,0);assert(strlen(boot_progress_ext[10])<48);
    char phys[4];CopyMapattrsRecord r={};
    r.frame=UINT64_MAX;r.target=1;r.ready=2;
    for(unsigned phase=0;phase<2;++phase)for(unsigned map=0;map<3;++map)for(unsigned i=0;i<3;++i) {
        auto &s=r.points[phase][map][i];s.state=MapattrsValid;s.attr=255;s.pa=0x1000+i;
    }
    copyMapattrsPaText(r,0,phys);assert(!strcmp(phys,"==="));
    ++r.points[0][2][1].pa;copyMapattrsPaText(r,0,phys);assert(!strcmp(phys,"=!="));
    r.points[0][1][1].state=MapattrsFault;r.points[0][2][1].state=MapattrsFault;
    copyMapattrsPaText(r,0,phys);assert(!strcmp(phys,"=?="));
    char line[48]={};copyMapattrsLine(r,line);assert(strlen(line)<48 && strstr(line,"V?"));
    for(unsigned state=MapattrsMissing;state<=MapattrsValid;++state) {
        for(unsigned phase=0;phase<2;++phase)for(unsigned map=0;map<3;++map)for(unsigned i=0;i<3;++i)
            r.points[phase][map][i].state=state;
        copyMapattrsLine(r,line);assert(strlen(line)<48);
    }
    unsigned wcFrames=0;uint64_t attrsFrames=0;unsigned samples=0;
    for(unsigned n=1;n<=66;++n) {
        const unsigned target=wcFrames++&1;
        const bool sample=(attrsFrames++&31)<2;
        const bool expected=n==1 || n==2 || n==33 || n==34 || n==65 || n==66;
        assert(sample==expected && attrsFrames==n && target==((n-1)&1));
        samples+=sample;
    }
    assert(samples==6);
    puts("copy-mapattrs: host checks passed (AT/PAR mocked; hardware untested)");
}
'''
# std::initializer_list is required by the range of synthetic attribute values.
with tempfile.TemporaryDirectory(prefix="cas-mapattrs-test-") as tmp:
    cpp = Path(tmp) / "test.cpp"
    exe = Path(tmp) / "test"
    cpp.write_text("#include <initializer_list>\n" + preamble + observer + tests)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
