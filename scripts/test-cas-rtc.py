#!/usr/bin/env python3
"""Host test for package/CasRtc.c (cas-rtc=1): builds the real file against stub kernel headers and checks the offset rules.

The stubs give it an arbiter whose map names the RTC's PPID at one APID, an observer page whose RDATA0 the test sets, an
in-memory /private/var/db/.cas-rtc and a recorded calendar. Checked: the observer address, the first boot seeding the offset
from cas-clock and storing it, a later boot reading it back, a time set on the device becoming the new stored offset, the
attach's own calendar set not counting as one, a disabled RTC or a missing reference leaving the calendar alone, and the early
read answering 0 without a transfer.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STUB = r'''
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
typedef uintptr_t vm_offset_t; typedef size_t vm_size_t; typedef unsigned long clock_sec_t; typedef unsigned clock_usec_t;
typedef struct vnode *vnode_t; typedef void *vfs_context_t; typedef void *kauth_cred_t; typedef void *proc_t; typedef char *caddr_t;
typedef long long off_t_; typedef void *thread_call_param_t; typedef struct tc *thread_call_t;
typedef void (*thread_call_func_t)(thread_call_param_t, thread_call_param_t);
enum uio_rw {UIO_READ, UIO_WRITE}; enum uio_seg {UIO_SYSSPACE};
#define NULLVP ((vnode_t)0)
#define FREAD 1
#define FWRITE 2
#define O_CREAT 0x200
#define O_TRUNC 0x400
#define O_NOFOLLOW 0x100
#define IO_SYNC 4
#define __unused __attribute__((unused))
#define LCK_GRP_DECLARE(v, n) int v
#define LCK_MTX_DECLARE(v, g) int v
static inline void lck_mtx_lock(int *l) {(void)l;}
static inline void lck_mtx_unlock(int *l) {(void)l;}
vfs_context_t vfs_context_kernel(void); kauth_cred_t vfs_context_ucred(vfs_context_t); proc_t vfs_context_proc(vfs_context_t);
int vnode_open(const char *, int, int, int, vnode_t *, vfs_context_t); int vnode_close(vnode_t, int, vfs_context_t);
int vn_rdwr(enum uio_rw, vnode_t, caddr_t, int, long long, enum uio_seg, int, kauth_cred_t, int *, proc_t);
thread_call_t thread_call_allocate(thread_call_func_t, thread_call_param_t); bool thread_call_enter(thread_call_t);
void clock_set_calendar_microtime(clock_sec_t, clock_usec_t);
int PE_parse_boot_argn(const char *, void *, int);
'''
TEST = r'''
#include <sys/param.h>
#include <assert.h>
#include <stdlib.h>
long cas_rtc_get(void); void cas_rtc_set(long); int cas_rtc_attach(void);
extern volatile int cas_rtc_status, cas_rtc_apid, cas_rtc_saves, cas_rtc_save_error;
extern volatile int64_t cas_rtc_offset;
static uint8_t core[0x2000] __attribute__((aligned(4096))), obs[0x1000] __attribute__((aligned(4096)));
static int maps; static uintptr_t obs_page;
vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size) {
 ++maps;
 if (phys == 0xc440000 && size == 0x2000) return (vm_offset_t)core;
 obs_page = phys; return (vm_offset_t)obs;
}
static volatile uint32_t *reg(unsigned off) {return (volatile uint32_t *)(obs + 0x80 * 7 % 0x1000 + off);}
static char file[64]; static int file_len = -1, file_writes; static long calendar = -1; static int calendar_sets;
static long long clock_arg; static int rtc_arg = 1, have_clock;
vfs_context_t vfs_context_kernel(void) {return (void *)1;}
kauth_cred_t vfs_context_ucred(vfs_context_t c) {return c;}
proc_t vfs_context_proc(vfs_context_t c) {return c;}
int vnode_open(const char *path, int mode, int cmode, int flags, vnode_t *vp, vfs_context_t c) {
 (void)cmode; (void)flags; (void)c;
 assert(!strcmp(path, "/private/var/db/.cas-rtc"));
 if (!(mode & O_CREAT) && file_len < 0) return ENOENT;
 if (mode & O_TRUNC) file_len = 0;
 *vp = (vnode_t)file; return 0;
}
int vnode_close(vnode_t vp, int mode, vfs_context_t c) {(void)vp; (void)mode; (void)c; return 0;}
int vn_rdwr(enum uio_rw rw, vnode_t vp, caddr_t base, int len, long long off, enum uio_seg s, int io, kauth_cred_t cr, int *resid,
    proc_t p) {
 (void)vp; (void)off; (void)s; (void)io; (void)cr; (void)p;
 if (rw == UIO_READ) {int n = file_len < len ? file_len : len; memcpy(base, file, n); *resid = len - n;}
 else {memcpy(file, base, len); file_len = len; *resid = 0; ++file_writes;}
 return 0;
}
static thread_call_func_t saver_fn; static int pending;
thread_call_t thread_call_allocate(thread_call_func_t f, thread_call_param_t p) {(void)p; saver_fn = f; return (thread_call_t)1;}
bool thread_call_enter(thread_call_t t) {(void)t; ++pending; return true;}
void clock_set_calendar_microtime(clock_sec_t s, clock_usec_t u) {
 assert(!u); calendar = (long)s; ++calendar_sets; cas_rtc_set((long)s);   /* as PESetUTCTimeOfDay does */
}
int PE_parse_boot_argn(const char *name, void *out, int size) {
 if (!strcmp(name, "cas-rtc")) {assert(size == sizeof(int)); *(int *)out = rtc_arg; return 1;}
 if (!strcmp(name, "cas-clock") && have_clock) {assert(size == 8); *(uint64_t *)out = (uint64_t)clock_arg; return 1;}
 return 0;
}
static void set_counter(uint32_t v) {*reg(0x08) = 1; *reg(0x18) = v;}
int main(int argc, char **argv) {
 (void)argc;
 *(uint32_t *)core = 0x50020000;                                   /* arbiter v5 */
 *(uint32_t *)(core + 0x900 + 4 * 3) = 0x008u << 8;                /* PON */
 *(uint32_t *)(core + 0x900 + 4 * 7) = 0x060u << 8;                /* RTC at APID 7 */
 set_counter(0x40000080u);
 const int phase = atoi(argv[1]);
 if (phase == 0) {                               /* early read: 0, no PMIC access */
  assert(cas_rtc_get() == 0 && maps == 0);
  have_clock = 1; clock_arg = 1794635887;
  assert(cas_rtc_attach() == 1);
  assert(obs_page == 0xe600000 && cas_rtc_apid == 7);
  assert(cas_rtc_status == 3 && file_writes == 1 && file_len == 16 && !memcmp(file, "casrtc1", 8));
  assert(calendar == 1794635887 && calendar_sets == 1 && pending == 0);  /* its own set is not a new offset */
  assert(*reg(0x00) == ((1u << 27) | (0x48u << 4) | 0u));           /* last command: one byte at 0x48 */
  set_counter(0x40000080u + 100);                                       /* 100 s later */
  assert(cas_rtc_get() == 1794635887 + 100);
  cas_rtc_set(1800000000);                                           /* set on the device */
  assert(cas_rtc_status == 4 && pending == 1 && file_writes == 1);
  saver_fn(0, 0); assert(file_writes == 2 && cas_rtc_saves == 2);
  set_counter(0x40000080u + 356);                                    /* low byte keeps RTC_EN: RDATA0 doubles as ctrl */
  assert(cas_rtc_get() == 1800000000 + 256);
  cas_rtc_set(1800000000 + 257); assert(pending == 1);                /* 1 s: kept */
  fwrite(file, 1, 16, stdout);
 } else if (phase == 1) {                        /* next boot: the stored offset wins over an older cas-clock */
  fread(file, 1, 16, stdin); file_len = 16;
  have_clock = 1; clock_arg = 1794635887;
  set_counter(0x40000080u + 1024);
  assert(cas_rtc_attach() == 1 && cas_rtc_status == 2 && file_writes == 0);
  assert(calendar == 1800000000 - 100 + 1024);
 } else if (phase == 2) {                        /* no file and no cas-clock: calendar left alone */
  assert(cas_rtc_attach() == 0 && cas_rtc_status == 5 && calendar_sets == 0 && cas_rtc_get() == 0);
 } else if (phase == 3) {                        /* RTC_EN clear */
  have_clock = 1; clock_arg = 1794635887; set_counter(0x40000000u);
  assert(cas_rtc_attach() == 0 && cas_rtc_status == -4 && calendar_sets == 0);
 } else if (phase == 4) {                        /* a stored time behind cas-clock: the floor wins and is stored */
  fread(file, 1, 16, stdin); file_len = 16;
  have_clock = 1; clock_arg = 1900000000;
  assert(cas_rtc_attach() == 1 && cas_rtc_status == 3 && file_writes == 1 && calendar == 1900000000);
 } else if (phase == 5) {                        /* cas-rtc off: nothing */
  rtc_arg = 0; have_clock = 1;
  assert(cas_rtc_attach() == 0 && cas_rtc_get() == 0 && maps == 0 && cas_rtc_status == 0);
 }
 return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='cas-rtc-test-') as tmp:
    tmp = Path(tmp)
    for header in ('sys/param.h', 'sys/systm.h', 'sys/proc.h', 'sys/vnode.h', 'sys/fcntl.h', 'sys/kauth.h', 'kern/clock.h',
                   'kern/locks.h', 'kern/thread_call.h', 'pexpert/pexpert.h'):
        (tmp / header).parent.mkdir(parents=True, exist_ok=True)
        (tmp / header).write_text(STUB if header == 'sys/param.h' else '#include <sys/param.h>\n')
    (tmp / 'test.c').write_text(TEST)
    binary = tmp / 'test'
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-format', '-DCAS_RTC_BARRIER()=__sync_synchronize()', '-fsanitize=address,undefined',
                    '-I', str(tmp), '-I', str(ROOT / 'package'), str(ROOT / 'package/CasRtc.c'), str(tmp / 'test.c'),
                    '-o', str(binary)], check=True)
    r = subprocess.run([str(binary), '0'], capture_output=True)
    sys.stderr.write(r.stderr.decode(errors='replace')[-800:]); r.check_returncode(); first = r.stdout[-16:]   # after the file's own printf lines
    assert len(first) == 16
    behind = first[:8] + (int.from_bytes(first[8:], 'little', signed=True) - 10 ** 8).to_bytes(8, 'little', signed=True)
    for phase, stdin in ((1, first), (2, b''), (3, b''), (4, behind), (5, b'')):
        subprocess.run([str(binary), str(phase)], check=True, input=stdin)
print('test-cas-rtc: PASS (6 phases)')
