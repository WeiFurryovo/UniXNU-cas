// SPDX-License-Identifier: MIT
// cas-rtc=1: the wall clock from the PM8150 RTC.
//
// The PMIC's RTC counts seconds while the battery holds, but on Qualcomm phones only the secure side may write it; Android
// kept the difference to real time in /data (time_daemon), which is gone. So the count is only a running second counter here,
// and the offset to real time lives in this Data volume, /private/var/db/.cas-rtc:
//   - before launchd (cas_rtc_attach, from sheng_boot_watchdog_policy) the stored offset is read and the calendar is set to
//     counter + offset. With no file, or when that is earlier than cas-clock=, the offset is taken from cas-clock (the image's
//     build time: a floor, minutes behind at worst) and stored;
//   - a time set later (Settings > General > Date & Time, through settimeofday -> PESetUTCTimeOfDay) becomes the new offset and
//     is stored from a thread call.
// IOPlatformExpert::getGMTTimeOfDay / setGMTTimeOfDay call cas_rtc_get / cas_rtc_set (cas-rtc.patch). Before the offset is
// known cas_rtc_get answers 0, which is what the platform answered before, so the calendar is unchanged until Data mounts.
// The PMIC is not touched before cas_rtc_attach: clock_initialize_calendar's early read gets 0 without a transfer.
//
// The RTC (live FDT qcom,pm8150_rtc, "qcom,pm8941-rtc", alarm interrupt on peripheral 0x61) sits at SID 0 0x6000:
// ctrl 0x46 (bit 7 RTC_EN) and the 32-bit count at 0x48..0x4b, little-endian (rtc-pm8xxx.c pm8941_regs). Reads go through
// this EE's observer channel, as the vendor arbiter driver's reads do (pmic_arb_offset_v5, PMIC_ARB_CHANNEL_OBS:
// 0x10000 * ee + 0x80 * apid, ee 0), so they need no write ownership of the APID. Only reads: nothing here writes the PMIC.
//
// cas_rtc_status: 0 off, 2 offset from Data, 3 offset from cas-clock (stored),
// 4 offset from a time set on the device, 5 no offset (no file and no cas-clock); negative: -1 arbiter version unknown,
// -2 no APID for the RTC, -3 transfer failed, -4 RTC not enabled, -5 mapping failed.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread_call.h>
#include <pexpert/pexpert.h>
#include "ButtonsCore.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
#ifndef CAS_RTC_BARRIER   // scripts/test-cas-rtc.py builds this file for the host
#define CAS_RTC_BARRIER() __asm__ volatile("dsb sy" ::: "memory")
#endif

enum {kRtcPpid = 0x060, kCtrl = 0x46, kRead = 0x48, kEnable = 0x80};
static const char kPath[] = "/private/var/db/.cas-rtc";
static const char kMagic[8] = "casrtc1";

volatile int cas_rtc_status, cas_rtc_apid = -1, cas_rtc_saves, cas_rtc_save_error;
volatile uint32_t cas_rtc_raw;
volatile int64_t cas_rtc_offset;
static volatile uint32_t *observer;
static int enabled = -1, known;
static thread_call_t saver;
LCK_GRP_DECLARE(cas_rtc_group, "cas-rtc");
LCK_MTX_DECLARE(cas_rtc_lock, &cas_rtc_group);

static int on(void) {
 if (enabled < 0) {int v = 0; enabled = PE_parse_boot_argn("cas-rtc", &v, sizeof(v)) && v == 1;}
 return enabled;
}

// The core window (version and APID map) is only needed to find the APID; the observer page stays mapped.
static int map(void) {
 if (observer) return 0;
 volatile uint32_t *core = (volatile uint32_t *)ml_io_map(BT_CORE, 0x2000);
 if (!core) return -5;
 struct bt_layout layout = bt_layout_for(core[0]);
 if (!layout.apid_stride) return -1;
 const uint32_t apids = bt_map_capacity(&layout);
 int apid = -1;
 for (uint32_t i = 0; i < apids && apid < 0; ++i) {
  const uint32_t entry = core[bt_map_offset(&layout, i) / 4];
  if (entry && bt_entry_ppid(entry) == kRtcPpid) apid = (int)i;
 }
 if (apid < 0) return -2;
 const uint64_t phys = BT_OBSRVR + bt_observer_offset(&layout, (uint32_t)apid);
 const vm_offset_t page = ml_io_map((vm_offset_t)(phys & ~0xfffull), 0x1000);
 if (!page) return -5;
 cas_rtc_apid = apid;
 observer = (volatile uint32_t *)(page + (phys & 0xfff));
 return 0;
}

// count bytes (1..4) from addr in one command; RDATA0 holds them little-endian.
static int transfer(uint8_t addr, unsigned count, uint32_t *value) {
 observer[0x00 / 4] = bt_command(false, addr) | (count - 1);
 CAS_RTC_BARRIER();
 for (uint32_t n = 0; n < 100000; ++n) {
  const int result = bt_status_result(observer[0x08 / 4]);
  if (result == BT_NOT_DONE) continue;
  if (result != BT_OK) return -3;
  *value = observer[0x18 / 4];
  return 0;
 }
 return -3;
}

// The count, re-read when its low byte moved between the two reads (rtc-pm8xxx.c does the same against a carry).
static int counter(uint32_t *secs) {
 uint32_t ctrl = 0, value = 0, low = 0;
 int error = map();
 if (!error) error = transfer(kCtrl, 1, &ctrl);
 if (!error && !(ctrl & kEnable)) error = -4;
 if (!error) error = transfer(kRead, 4, &value);
 if (!error) error = transfer(kRead, 1, &low);
 if (!error && (low & 0xff) != (value & 0xff)) error = transfer(kRead, 4, &value);
 if (error) {cas_rtc_status = error; return error;}
 cas_rtc_raw = value;
 *secs = value;
 return 0;
}

static int stored(int64_t *offset) {
 vfs_context_t ctx = vfs_context_kernel();
 vnode_t vp = NULLVP;
 char record[16] = {0};
 int resid = 0, error = vnode_open(kPath, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
 if (error) return error;
 error = vn_rdwr(UIO_READ, vp, (caddr_t)record, sizeof(record), 0, UIO_SYSSPACE, 0, vfs_context_ucred(ctx), &resid,
     vfs_context_proc(ctx));
 vnode_close(vp, FREAD, ctx);
 if (!error && (resid || memcmp(record, kMagic, sizeof(kMagic)))) error = EINVAL;
 if (!error) memcpy(offset, record + 8, sizeof(*offset));
 return error;
}

static void save(int64_t offset) {
 vfs_context_t ctx = vfs_context_kernel();
 vnode_t vp = NULLVP;
 char record[16];
 int resid = 0, error;
 memcpy(record, kMagic, sizeof(kMagic));
 memcpy(record + 8, &offset, sizeof(offset));
 error = vnode_open(kPath, FWRITE | O_CREAT | O_TRUNC | O_NOFOLLOW, 0644, 0, &vp, ctx);
 if (!error) {
  error = vn_rdwr(UIO_WRITE, vp, (caddr_t)record, sizeof(record), 0, UIO_SYSSPACE, IO_SYNC, vfs_context_ucred(ctx), &resid,
      vfs_context_proc(ctx));
  if (!error && resid) error = EIO;
  int closed = vnode_close(vp, FWRITE, ctx);
  if (!error) error = closed;
 }
 cas_rtc_save_error = error;
 if (!error) ++cas_rtc_saves;
}

static void save_later(thread_call_param_t p0 __unused, thread_call_param_t p1 __unused) {
 save(cas_rtc_offset);
}

long cas_rtc_get(void) {
 uint32_t secs = 0;
 long now = 0;
 if (!on()) return 0;
 lck_mtx_lock(&cas_rtc_lock);
 if (known && !counter(&secs)) now = (long)((int64_t)secs + cas_rtc_offset);
 lck_mtx_unlock(&cas_rtc_lock);
 return now;
}

void cas_rtc_set(long now) {
 uint32_t secs = 0;
 int changed = 0;
 if (!on()) return;
 lck_mtx_lock(&cas_rtc_lock);
 if (known && !counter(&secs)) {
  const int64_t offset = (int64_t)now - (int64_t)secs;
  // The calendar set from cas_rtc_attach itself, and small corrections, keep the stored offset.
  if (offset > cas_rtc_offset + 1 || offset < cas_rtc_offset - 1) {cas_rtc_offset = offset; cas_rtc_status = 4; changed = 1;}
 }
 lck_mtx_unlock(&cas_rtc_lock);
 if (changed && saver) thread_call_enter(saver);
}

// Before launchd: nonzero when the calendar was set from the counter (then cas-clock's plain floor is not needed).
int cas_rtc_attach(void) {
 uint32_t secs = 0;
 uint64_t floor = 0;
 int64_t offset = 0;
 if (!on()) return 0;
 if (!PE_parse_boot_argn("cas-clock", &floor, sizeof(floor))) floor = 0;
 lck_mtx_lock(&cas_rtc_lock);
 int error = counter(&secs), have = 0, store = 0, status = 0;
 if (!error) {
  if (!stored(&offset)) {have = 1; status = 2;}
  if (floor && (!have || (int64_t)secs + offset < (int64_t)floor)) {offset = (int64_t)floor - (int64_t)secs; have = store = 1; status = 3;}
  if (have) {cas_rtc_offset = offset; known = 1;}
  cas_rtc_status = have ? status : 5;
 }
 lck_mtx_unlock(&cas_rtc_lock);
 if (error || !have) {printf("cas-rtc: no calendar (%d)\n", error ? error : 5); return 0;}
 if (!saver) saver = thread_call_allocate(save_later, NULL);
 if (store) save(offset);
 clock_set_calendar_microtime((clock_sec_t)((int64_t)secs + offset), 0);
 printf("cas-rtc: counter %u offset %lld status %d saved %d\n", secs, offset, status, cas_rtc_save_error);
 return 1;
}
