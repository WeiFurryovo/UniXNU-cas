// SPDX-License-Identifier: MIT
// cas-fb-8bit: sets CAEnableDeepFramebuffer in the render server's preferences on the live Data volume.
//
// QuartzCore (21H461) decides once, when backboardd starts, whether the display gets a 10-bit "deep" framebuffer: the
// MobileGestalt answer for the J120 identity says yes, and CFPreferencesGetAppBooleanValue("CAEnableDeepFramebuffer",
// kCFPreferencesCurrentApplication) overrides it when the key exists. Upstream carries the key in the Data seed; this board's
// seed predates that and must stay byte-identical (the persistent store is bound to it), so the key is planted here instead:
// after the Data volume mounts and before launchd is exec'd, which is before cfprefsd or backboardd can read or write the file.
//
//   1  com.apple.backboardd (mobile): false     2  the same file: true (what a deep display does anyway; the way back)
//   3  that and mobile's .GlobalPreferences: false     4  both: true
//
// The existing file is merged, not replaced (CaPrefsMerge.h): the result goes to a temporary file beside it, is read back and
// compared, and is renamed over the original. Whatever fails leaves the original alone and never stops the boot.
// cas_ca_prefs_status[file]: 0 not attempted, 1 already that value, 2 merged into the existing file, 3 file created,
// 4 read-back differs, 5 open failed, 6 read failed, 7 not a binary plist this code accepts, 8 write or rename failed,
// 9 larger than the buffer, a not a regular file.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <pexpert/pexpert.h>
#include "CaPrefsMerge.h"

enum {kPiece=0x1f0,kLimit=32768,kMobile=501};
static uint8_t before[kLimit],after[kLimit+128];
volatile uint32_t cas_ca_prefs_mode,cas_ca_prefs_status[2];

static void closeFile(proc_t p,int fd) {int32_t result=0;struct close_args cl={.fd=fd};(void)sys_close(p,&cl,&result);}
static void removeFile(proc_t p,uint64_t scratch,const char *path) {
 int32_t result=0;
 if(copyout(path,scratch,strlen(path)+1))return;
 struct unlink_args rm={.path=scratch};
 (void)unlink(p,&rm,&result);
}
static int openFile(proc_t p,uint64_t scratch,const char *path,int flags,int *fd) {
 int32_t result=-1;
 int error=copyout(path,scratch,strlen(path)+1);
 if(error)return error;
 struct open_args op={.path=scratch,.flags=flags,.mode=0600};
 if((error=open(p,&op,&result)))return error;
 *fd=result;return 0;
}
static int statFile(proc_t p,uint64_t scratch,int fd,struct stat64 *st) {
 // The scratch page keeps the cache-mount environment slots at +0x400, +0x500 and +0x600: paths go to +0, data to +0x200, this to +0x800.
 int32_t result=0;struct fstat64_args sa={.fd=fd,.ub=scratch+0x800};
 int error=sys_fstat64(p,&sa,&result);
 return error?error:copyin(sa.ub,st,sizeof(*st));
}
static int readFile(proc_t p,uint64_t scratch,int fd,uint8_t *to,size_t size) {
 for(size_t got=0;got<size;) {
  const size_t piece=size-got<kPiece?size-got:kPiece;user_ssize_t count=0;
  struct read_args rd={.fd=fd,.cbuf=scratch+0x200,.nbyte=piece};
  int error=read(p,&rd,&count);
  if(error)return error;
  if(count<=0 || (size_t)count>piece)return EIO;
  if((error=copyin(scratch+0x200,to+got,(size_t)count)))return error;
  got+=(size_t)count;
 }
 return 0;
}
static int writeFile(proc_t p,uint64_t scratch,int fd,const uint8_t *from,size_t size) {
 for(size_t sent=0;sent<size;) {
  const size_t piece=size-sent<kPiece?size-sent:kPiece;user_ssize_t count=0;
  int error=copyout(from+sent,scratch+0x200,piece);
  if(error)return error;
  struct write_args wr={.fd=fd,.cbuf=scratch+0x200,.nbyte=piece};
  if((error=write(p,&wr,&count)))return error;
  if(count!=(user_ssize_t)piece)return EIO;
  sent+=piece;
 }
 return 0;
}

static unsigned plant(proc_t p,uint64_t scratch,const char *path,const char *temporary,const char *key,int value) {
 int fd=-1,error;int32_t result=0;
 size_t size=sizeof(ca_prefs_empty),merged=0;
 uid_t uid=kMobile;gid_t gid=kMobile;mode_t mode=0600;unsigned created=1;
 struct stat64 st={0};
 error=openFile(p,scratch,path,O_RDONLY|O_NOFOLLOW,&fd);
 if(error && error!=ENOENT)return 5;
 if(!error) {
  created=0;
  if(statFile(p,scratch,fd,&st)){closeFile(p,fd);return 6;}
  if(!S_ISREG(st.st_mode)){closeFile(p,fd);return 0xa;}
  if(st.st_size<0 || st.st_size>(off_t)sizeof(before)){closeFile(p,fd);return 9;}
  size=(size_t)st.st_size;uid=st.st_uid;gid=st.st_gid;mode=st.st_mode&0777;
  error=readFile(p,scratch,fd,before,size);
  closeFile(p,fd);
  if(error)return 6;
 }
 // No file, or an empty one: start from an empty dictionary.
 if(created || !size){memcpy(before,ca_prefs_empty,sizeof(ca_prefs_empty));size=sizeof(ca_prefs_empty);}
 switch(ca_prefs_merge(before,size,key,strlen(key),value,after,sizeof(after),&merged)) {
  case CA_PREFS_SATISFIED:return 1;
  case CA_PREFS_CHANGED:break;
  default:return 7;
 }
 if(openFile(p,scratch,temporary,O_WRONLY|O_CREAT|O_TRUNC|O_NOFOLLOW,&fd))return 8;
 error=writeFile(p,scratch,fd,after,merged);
 if(!error){struct fchown_args owner={.fd=fd,.uid=uid,.gid=gid};error=fchown(p,&owner,&result);}
 if(!error){struct fchmod_args bits={.fd=fd,.mode=mode};error=fchmod(p,&bits,&result);}
 if(!error){struct fsync_args sync={.fd=fd};error=fsync(p,&sync,&result);}
 closeFile(p,fd);
 if(error){removeFile(p,scratch,temporary);return 8;}
 // Read back what the volume holds before it replaces anything.
 if(openFile(p,scratch,temporary,O_RDONLY|O_NOFOLLOW,&fd)){removeFile(p,scratch,temporary);return 4;}
 error=statFile(p,scratch,fd,&st);
 if(!error && (!S_ISREG(st.st_mode) || st.st_size!=(off_t)merged || st.st_uid!=uid || st.st_gid!=gid || (st.st_mode&0777)!=mode))error=EINVAL;
 if(!error)error=readFile(p,scratch,fd,before,merged);
 closeFile(p,fd);
 if(error || memcmp(before,after,merged)){removeFile(p,scratch,temporary);return 4;}
 error=copyout(temporary,scratch,strlen(temporary)+1);
 if(!error)error=copyout(path,scratch+0x200,strlen(path)+1);
 if(!error){struct rename_args mv={.from=scratch,.to=scratch+0x200};error=rename(p,&mv,&result);}
 if(error){removeFile(p,scratch,temporary);return 8;}
 return created?3:2;
}

void cas_ca_prefs_plant(void *process,uint64_t scratch) {
 static const char key[]="CAEnableDeepFramebuffer";
 unsigned mode=0;
 if(!PE_parse_boot_argn("cas-fb-8bit",&mode,sizeof(mode)) || mode<1 || mode>4)return;
 const int value=(mode==2 || mode==4);
 cas_ca_prefs_status[0]=plant(process,scratch,"/private/var/mobile/Library/Preferences/com.apple.backboardd.plist",
  "/private/var/mobile/Library/Preferences/com.apple.backboardd.plist.cas-new",key,value);
 if(mode>=3)cas_ca_prefs_status[1]=plant(process,scratch,"/private/var/mobile/Library/Preferences/.GlobalPreferences.plist",
  "/private/var/mobile/Library/Preferences/.GlobalPreferences.plist.cas-new",key,value);
 cas_ca_prefs_mode=mode;
 printf("cas-fb-8bit=%u: CAEnableDeepFramebuffer=%s backboardd %x global %x\n",mode,value?"true":"false",
  cas_ca_prefs_status[0],cas_ca_prefs_status[1]);
}

// cas-loc: the location services switch. locationd reads it when it starts (and on the darwin notification
// "com.apple.locationd/prefs") as CFPreferencesCopyValue("LocationServicesEnabledIn8.0", "com.apple.locationd", "mobile",
// kCFPreferencesAnyHost); a missing key reads as off, and Settings has no switch to turn it on with here. 1 true, 2 false.
// Under sheng-lite, cas-loc=1 also keeps locationd enabled (BootWatchdogPolicy.c).
volatile uint32_t cas_location_prefs_mode,cas_location_prefs_status;
void cas_location_prefs_plant(void *process,uint64_t scratch) {
 unsigned mode=0;
 if(!PE_parse_boot_argn("cas-loc",&mode,sizeof(mode)) || mode<1 || mode>2)return;
 cas_location_prefs_status=plant(process,scratch,"/private/var/mobile/Library/Preferences/com.apple.locationd.plist",
  "/private/var/mobile/Library/Preferences/com.apple.locationd.plist.cas-new","LocationServicesEnabledIn8.0",mode==1);
 cas_location_prefs_mode=mode;
 printf("cas-loc=%u: LocationServicesEnabledIn8.0=%s %x\n",mode,mode==1?"true":"false",cas_location_prefs_status);
}
