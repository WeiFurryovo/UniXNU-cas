// SPDX-License-Identifier: MIT
// From UniXNU-sheng@08cde20edc3254ed6f7df8d0f5384fb887786e8f package/BootWatchdogPolicy.c; the additions are the call to
// cas_ca_prefs_plant() and cas_location_prefs_plant() (CaPrefs.c, cas-fb-8bit, cas-loc), cas_rtc_attach() (CasRtc.c, cas-rtc), cas_clock_floor() (cas-clock) and
// cas_data_migrate() (cas-migrate) and the BlueTool overlay (cas-hci), which need
// the same moment: Data mounted, nothing running yet.
// Explicit temporary bring-up policy for an unavailable watchdog backend.
// Runs after writable scratch Data mounts, before the unchanged launchd exec.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <sys/mount.h>
#include <sys/vnode.h>
#include <pexpert/pexpert.h>
#include <kern/clock.h>

static const char policy_head[] =
 "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
 "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
 "<plist version=\"1.0\"><dict>";
static const char policy_watchdogd[]="<key>com.apple.watchdogd</key><true/>";
// Bring-up isolation: hardware stacks show identityservicesd, contextstored and locationd in a
// cycle of synchronous XPC waits. A disabled job makes its Mach service lookups fail instead of hang.
// sheng-disable-jobs=<label>[,<label>...] (restricted label characters, bounded length).
static const char policy_tail[]="</dict></plist>\n";
// sheng-lite=1: jobs that only reach for the network, iCloud or the photo library and have nothing to do on this tablet (no radios, no accounts),
// all of which start at the first boot of a fresh Data and compete with SpringBoard for the CPU and for memory. The first four are the
// cycle of synchronous XPC waits the isolation work found. Labels are the ones in the target's own LaunchDaemons.
static const char lite_jobs[]=
 "com.apple.identityservicesd,com.apple.locationd,com.apple.CommCenter,com.apple.bluetoothd,"
 "com.apple.photoanalysisd,com.apple.mediaanalysisd,com.apple.mediastream.mstreamd,com.apple.icloud.searchpartyd,"
 "com.apple.findmy.findmybeaconingd,com.apple.familycircled,com.apple.financed,com.apple.softwareupdateservicesd,"
 "com.apple.ndoagent,com.apple.biomesyncd,com.apple.email.maild,com.apple.amsengagementd,com.apple.adid,com.apple.eyereliefd,"
 // Crash or respawn loops seen on hardware (int-176): fairplayd.A2 is KeepAlive and exits at once (22 launches in 6 minutes), passd crashes,
 // obliteration is a data-wipe daemon with nothing to do here. iconservicesagent also dies in CI::GLContext::init, but disabling it leaves
 // the icons missing (seen on hardware), so it stays enabled. coreduetd keeps one thread above 50 % of a core for the whole boot
 // (the kernel's "burning CPU" report in i480 to i556), holding a big core and the P domain at its top clock.
 // lskdd returns -42660 from main at once when IOKit has no com_apple_driver_FairPlayIOKit, before it checks in its xpc activity, so
 // from about 8 minutes on launchd starts it again every second (ThrottleInterval 0; bt-001: wait status 0xff595c00 each time).
 "com.apple.fairplayd.A2,com.apple.passd,com.apple.mobile.obliteration,com.apple.coreduetd,com.apple.lskdd";
// cas-keep=<label>[,<label>...]: labels of the sheng-lite list that stay enabled, "com.apple." optional; same characters and length
// as sheng-disable-jobs. CommCenter: Settings' Privacy list asks it for the subscriptions and drops the Location Services row when
// the call fails (PUIPrivacyController refreshLocationServicesAvailable); without a baseband its non-cellular job runs.
static char policy[2048],jobs[200],keep[200];
volatile int sheng_watchdog_policy_status=-1;
extern void cas_ca_prefs_plant(void *process,uint64_t scratch);
extern void cas_location_prefs_plant(void *process,uint64_t scratch);
extern int cas_rtc_attach(void);

// sheng-setup=1 or sheng-data-reset=2 (the install entry's "show Hello" choice): remove Setup's completion flags once, so this boot shows the Hello page.
// iPadOS writes them again when Setup finishes, so later boots do not show it. Absent files are fine.
static int sheng_boot_setup_reset(proc_t p,uint64_t scratch) {
 static const char *const files[]={
  "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist",
  "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.notbackedup.plist"};
 for(unsigned i=0;i<sizeof(files)/sizeof(files[0]);++i) {
  int32_t result=0;
  int error=copyout(files[i],scratch,strlen(files[i])+1);
  if(error)return error;
  struct unlink_args rm={.path=scratch};
  error=unlink(p,&rm,&result);
  if(error && error!=ENOENT)return error;
 }
 return 0;
}

// True if the label c..e is one of the comma-separated labels in list, which may leave out a leading "com.apple.".
static int listed(const char *list,const char *c,const char *e) {
 const size_t apple=10;   // strlen("com.apple.")
 for(const char *l=list;*l;) {
  const char *m=l;while(*m && *m!=',')++m;
  if(m-l==e-c && !strncmp(l,c,(size_t)(e-c)))return 1;
  if((size_t)(e-c)==apple+(size_t)(m-l) && !strncmp(c,"com.apple.",apple) && !strncmp(l,c+apple,(size_t)(m-l)))return 1;
  l=*m?m+1:m;
 }
 return 0;
}

// One comma-separated label at *c into the policy as a disabled key, unless it is in keep; advances *c past it. A label without
// a dot is Apple's: "com.apple." goes in front (sheng-disable-jobs=cryptexd,routined).
static int append_job(const char **cursor,const char *keep) {
 const char *c=*cursor,*e=c;while(*e && *e!=',')++e;
 int dotted=0;for(const char *d=c;d<e;++d)if(*d=='.')dotted=1;
 if(e>c && !listed(keep,c,e)) {
  if(strlcat(policy,dotted?"<key>":"<key>com.apple.",sizeof(policy))>=sizeof(policy))return EINVAL;
  size_t at=strlen(policy);if(at+(size_t)(e-c)+1>=sizeof(policy))return EINVAL;
  memcpy(policy+at,c,(size_t)(e-c));policy[at+(size_t)(e-c)]=0;
  if(strlcat(policy,"</key><true/>",sizeof(policy))>=sizeof(policy))return EINVAL;
 }
 *cursor=*e?e+1:e;return 0;
}

// cas-clock=<seconds since 1970>: this board has no clock driver, so the calendar starts at 0 (31 December 1969 west of
// Greenwich) on every boot. Before launchd starts it is moved forward to at least that time; a later calendar is left alone.
volatile uint64_t cas_clock_floor_set;
static void cas_clock_floor(void) {
 uint64_t floor=0;clock_sec_t secs=0;clock_usec_t usecs=0;
 if(!PE_parse_boot_argn("cas-clock",&floor,sizeof(floor)) || !floor)return;
 clock_get_calendar_microtime(&secs,&usecs);
 if((uint64_t)secs>=floor)return;
 clock_set_calendar_microtime((clock_sec_t)floor,0);
 cas_clock_floor_set=floor;
 printf("cas-clock: calendar %lu -> %llu\n",(unsigned long)secs,floor);
}

// cas-migrate=1: run iPadOS's first-boot data migration once more. The skip-Setup seed records LastSystemVersion in
// com.apple.migration so that no boot migrates; but the deletable system apps (Weather, Calendar, ... and their widgets) that
// sheng-staged-apps=1 copies into Data are installed only by that migration (SystemAppMigrator). Moving the file aside makes the
// next launchd see what a restore leaves: no record, so it migrates and writes the record again. Once per Data volume:
// /private/var/db/.cas-migrate marks it. Status: 1 moved aside, 2 done on an earlier boot, 3 no record to move, else an errno.
volatile int cas_migrate_status;
static void cas_data_migrate(proc_t p,uint64_t scratch) {
 static const char marker[]="/private/var/db/.cas-migrate";
 static const char record[]="/private/var/mobile/Library/Preferences/com.apple.migration.plist";
 static const char aside[]="/private/var/mobile/Library/Preferences/com.apple.migration.plist.cas-old";
 int enabled=0,error;int32_t result=0;
 if(!PE_parse_boot_argn("cas-migrate",&enabled,sizeof(enabled)) || enabled!=1)return;
 if((error=copyout(marker,scratch,sizeof(marker)))){cas_migrate_status=error;return;}
 struct open_args mark={.path=scratch,.flags=O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,.mode=0644};
 if((error=open(p,&mark,&result))){cas_migrate_status=error==EEXIST?2:error;return;}
 {struct close_args cl={.fd=result};(void)sys_close(p,&cl,&result);}
 if((error=copyout(record,scratch,sizeof(record))) || (error=copyout(aside,scratch+0x200,sizeof(aside)))){cas_migrate_status=error;return;}
 struct rename_args mv={.from=scratch,.to=scratch+0x200};
 error=rename(p,&mv,&result);
 cas_migrate_status=!error?1:error==ENOENT?3:error;
 printf("cas-migrate: %d\n",cas_migrate_status);
}

// cas-hci=1: the addon's bluetooth-bin (scripts/build-bluetool.py: cas's BlueTool, which starts the QCA6390 controller through
// QbtTransport.c's kern.qbt_power_on) goes over /usr/sbin as a read-only union, so launchd's unchanged com.apple.BlueTool job runs it
// in place of the stock Broadcom-only BlueTool. The bindfs mount is the GPU addon's (patches/xnu/zzy-native-gpu-addon-mount.patch,
// native_bindfs_boot_mount). Its stage (1 source found, 2 mounted, 3 lower bluetoothd visible, 4 marker visible) and error go to the
// boot log and the Wi-Fi log; a failure leaves the stock BlueTool and never stops the boot.
extern volatile int native_bindfs_boot_mount;
extern int mount(proc_t,struct mount_args *,int32_t *);
extern void cas_wifi_logf(int level,const char *format,...) __attribute__((weak_import));
volatile int cas_bluetool_stage,cas_bluetool_status;
static int cas_bluetool_lookup(const char *path) {
 vnode_t vp=NULLVP;
 int error=vnode_lookup(path,0,&vp,vfs_context_current());
 if(!error)vnode_put(vp);
 return error;
}
static void cas_bluetool_mount(proc_t p,uint64_t scratch) {
 static const char source[]="/private/var/ngpu/bluetooth-bin",point[]="/usr/sbin";
 int error=cas_bluetool_lookup(source);
 if(!error) {
  cas_bluetool_stage=1;
  // Clear of the cache-mount slots at +0x400..+0x6ff and of the fstat buffer at +0x800.
  struct mount_args request={.type=scratch+0xc00,.path=scratch+0xc20,.flags=MNT_RDONLY|MNT_UNION,.data=scratch+0xd00};
  int32_t result=0;
  if(!(error=copyout("bindfs",request.type,7)) && !(error=copyout(point,request.path,sizeof(point))) &&
     !(error=copyout(source,request.data,sizeof(source)))) {
   native_bindfs_boot_mount=1;
   error=mount(p,&request,&result);
   native_bindfs_boot_mount=0;
  }
 }
 if(!error){cas_bluetool_stage=2;error=cas_bluetool_lookup("/usr/sbin/bluetoothd");}
 if(!error){cas_bluetool_stage=3;error=cas_bluetool_lookup("/usr/sbin/CasBlueTool.runtime");}
 if(!error)cas_bluetool_stage=4;
 cas_bluetool_status=error;
 printf("cas-bluetool: stage %d error %d\n",cas_bluetool_stage,error);
 if(&cas_wifi_logf)cas_wifi_logf(8,"bt: BlueTool overlay stage %d error %d",cas_bluetool_stage,error);
}

// cas-audio>=3: mount the addon's audio directory (ShengAudio.driver, scripts/build-audio-hal.py) over
// /System/Library/Audio/Plug-Ins/HAL as a read-only union so audiomxd/mediaserverd loads the HAL plug-in.
volatile int cas_audio_hal_stage,cas_audio_hal_status;
static void cas_audio_hal_mount(proc_t p,uint64_t scratch) {
 static const char source[]="/private/var/ngpu/audio",point[]="/System/Library/Audio/Plug-Ins/HAL";
 int error=cas_bluetool_lookup(source);
 if(!error) {
  cas_audio_hal_stage=1;
  struct mount_args request={.type=scratch+0xc00,.path=scratch+0xc20,.flags=MNT_RDONLY|MNT_UNION,.data=scratch+0xd00};
  int32_t result=0;
  if(!(error=copyout("bindfs",request.type,7)) && !(error=copyout(point,request.path,sizeof(point))) &&
     !(error=copyout(source,request.data,sizeof(source)))) {
   native_bindfs_boot_mount=1;
   error=mount(p,&request,&result);
   native_bindfs_boot_mount=0;
  }
 }
 if(!error){cas_audio_hal_stage=2;error=cas_bluetool_lookup("/System/Library/Audio/Plug-Ins/HAL/BuiltinAudioPlugin.driver");}
 if(!error){cas_audio_hal_stage=3;error=cas_bluetool_lookup("/System/Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Info.plist");}
 if(!error)cas_audio_hal_stage=4;
 cas_audio_hal_status=error;
 printf("cas-audio-hal: stage %d error %d\n",cas_audio_hal_stage,error);
 if(&cas_wifi_logf)cas_wifi_logf(8,"audio: HAL overlay stage %d error %d",cas_audio_hal_stage,error);
}

int sheng_boot_watchdog_policy(void *process, uint64_t scratch) {
 proc_t p=process;
 int enabled=0,error=0,fd=-1;int32_t result=0;
 cas_ca_prefs_plant(process,scratch);   // does nothing without cas-fb-8bit; its failures never stop the boot
 cas_location_prefs_plant(process,scratch);   // the same for cas-loc
 if(!cas_rtc_attach())cas_clock_floor(); // cas-rtc (CasRtc.c) keeps the time across boots; else cas-clock is a plain floor
 cas_data_migrate(p,scratch);           // does nothing without cas-migrate
 PE_parse_boot_argn("sheng-disable-watchdogd",&enabled,sizeof(enabled));
 if(!PE_parse_boot_argn("sheng-disable-jobs",jobs,sizeof(jobs)))jobs[0]=0;jobs[sizeof(jobs)-1]=0;
 int lite=0;PE_parse_boot_argn("sheng-lite",&lite,sizeof(lite));if(lite!=1)lite=0;
 if(!PE_parse_boot_argn("cas-keep",keep,sizeof(keep)))keep[0]=0;keep[sizeof(keep)-1]=0;
 // cas-loc=1 turns the location services on (CaPrefs.c), which only locationd can act on: it stays enabled with it.
 unsigned loc=0;
 if(PE_parse_boot_argn("cas-loc",&loc,sizeof(loc)) && loc==1 && strlcat(keep,keep[0]?",locationd":"locationd",sizeof(keep))>=sizeof(keep))
  return EINVAL;
 // cas-hci=1 gives bluetoothd a controller (WifiProbe.c's stage 3, UART.SK): it stays enabled with it.
 unsigned hci=0;
 if(PE_parse_boot_argn("cas-hci",&hci,sizeof(hci)) && hci==1 && strlcat(keep,keep[0]?",bluetoothd":"bluetoothd",sizeof(keep))>=sizeof(keep))
  return EINVAL;
 if(hci==1)cas_bluetool_mount(p,scratch);
 unsigned audio_mode=0;
 if(PE_parse_boot_argn("cas-audio",&audio_mode,sizeof(audio_mode)) && audio_mode>=3u)cas_audio_hal_mount(p,scratch);
 if(enabled!=1)enabled=0;
 for(const char *c=jobs;*c;++c)if(!((*c>='a'&&*c<='z')||(*c>='A'&&*c<='Z')||(*c>='0'&&*c<='9')||*c=='.'||*c=='-'||*c==','))return EINVAL;
 for(const char *c=keep;*c;++c)if(!((*c>='a'&&*c<='z')||(*c>='A'&&*c<='Z')||(*c>='0'&&*c<='9')||*c=='.'||*c=='-'||*c==','))return EINVAL;
 int setup=0,reset=0;
 PE_parse_boot_argn("sheng-setup",&setup,sizeof(setup));
 PE_parse_boot_argn("sheng-data-reset",&reset,sizeof(reset));   // 2 = erase Data and show the Hello page; 1 = erase Data, Setup stays skipped
 if(reset==2)setup=1;
 if(setup==1 && (error=sheng_boot_setup_reset(p,scratch))) {
  sheng_watchdog_policy_status=error;
  printf("sheng setup flags reset failed: %d\n",error);
  return error;
 }
 if(setup==1)printf("sheng setup flags reset: Hello page on this boot\n");
 if(!enabled && !jobs[0] && !lite)return 0;
 policy[0]=0;strlcat(policy,policy_head,sizeof(policy));
 if(enabled)strlcat(policy,policy_watchdogd,sizeof(policy));
 if(lite)for(const char *c=lite_jobs;*c;) {if((error=append_job(&c,keep)))return error;}
 for(const char *c=jobs;*c;) {if((error=append_job(&c,"")))return error;}
 strlcat(policy,policy_tail,sizeof(policy));
 const char *directory="/private/var/db/com.apple.xpc.launchd";
 const char *path="/private/var/db/com.apple.xpc.launchd/disabled.plist";
 if((error=copyout(directory,scratch,strlen(directory)+1)))goto done;
 struct mkdir_args md={.path=scratch,.mode=0755};
 error=mkdir(p,&md,&result);
 if(error && error!=EEXIST)goto done;
 if((error=copyout(path,scratch,strlen(path)+1)))goto done;
 // With persistent Data the previous boot's file is there: this policy is rewritten in place on every boot (it must follow the
 // boot arguments). Symlinks are still refused (O_NOFOLLOW) and the fstat check below insists on a root-owned regular file.
 struct open_args op={.path=scratch,.flags=O_WRONLY|O_CREAT|O_TRUNC|O_NOFOLLOW,.mode=0644};
 if((error=open(p,&op,&result)))goto done;
 fd=result;
 // The scratch page keeps the cache-mount environment slots at +0x400, so the policy (the lite list makes it longer than 0x200 bytes) goes
 // out in pieces through the 0x200 bytes at +0x200.
 for(size_t sent=0,total=strlen(policy);sent<total;) {
  size_t piece=total-sent<0x1f0?total-sent:0x1f0;
  if((error=copyout(policy+sent,scratch+0x200,piece)))goto done;
  struct write_args wr={.fd=fd,.cbuf=scratch+0x200,.nbyte=piece};
  user_ssize_t written=0;
  if((error=write(p,&wr,&written)))goto done;
  if(written!=(user_ssize_t)piece){error=EIO;goto done;}
  sent+=piece;
 }
 struct fchown_args owner={.fd=fd,.uid=0,.gid=0};
 if((error=fchown(p,&owner,&result)))goto done;
 struct fchmod_args mode={.fd=fd,.mode=0644};
 if((error=fchmod(p,&mode,&result)))goto done;
 struct fsync_args sync={.fd=fd};
 if((error=fsync(p,&sync,&result)))goto done;
 // Preserve the cache-mount environment slots at +0x400, +0x500, +0x600.
 struct fstat64_args sa={.fd=fd,.ub=scratch+0x800};struct stat64 st={0};
 if((error=sys_fstat64(p,&sa,&result)) || (error=copyin(sa.ub,&st,sizeof(st))))goto done;
 if(st.st_uid!=0 || st.st_gid!=0 || !S_ISREG(st.st_mode) || (st.st_mode&0777)!=0644 || st.st_size!=(off_t)(strlen(policy)))error=EINVAL;
 done:
 if(fd>=0){struct close_args cl={.fd=fd};int e=sys_close(p,&cl,&result);if(!error)error=e;}
 // A real empty migration marker selects the qualified modern override loader.
 if(!error) {
  const char *marker="/private/var/db/com.apple.xpc.launchd/disabled.migrated";
  error=copyout(marker,scratch,strlen(marker)+1);
  if(!error) {
   struct open_args mark={.path=scratch,.flags=O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,.mode=0644};
   error=open(p,&mark,&result);
   if(!error){struct close_args cl={.fd=result};error=sys_close(p,&cl,&result);}
   else if(error==EEXIST)error=0;
  }
 }
 sheng_watchdog_policy_status=error;
 printf("sheng bring-up watchdogd launch policy: %d (hardware watchdog not implemented)\n",error);
 return error;
}
