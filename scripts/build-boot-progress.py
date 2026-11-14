#!/usr/bin/env python3
"""Build libBootProgress.a for CONFIG_XNU_BOOT_PROGRESS=y (build-xnu-4k-baseline.sh runs this by name).

The source is the self-contained observer of UniXNU-ishtar (kits/cas/BootProgressMin.c): it implements the
thirteen entry points of zzz-boot-progress.patch with nothing outside the kernel image, draws into the frame
buffer the video console reported, and redirects the console to that panel. That makes a hang visible: the
last stage, the console lines before it and an interrupt counter stay on screen. The full sheng monitor
reads counters of drivers this board does not build.

Adapted from UniXNU-ishtar scripts/build-boot-progress-min.py: the glyph table comes from the uefi-cas
checkout beside the framework, and the undefined-symbol gate checks against this board's previous kernel.
"""
import hashlib
import json
import os
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'build/boot-progress'
SOURCE = ROOT / 'kits/cas/BootProgressMin.c'
RECORD = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/startup.o.json'
AR = next((c for c in ('llvm-ar', 'ar') if shutil.which(c)), 'ar')
NM = next((c for c in ('llvm-nm', 'nm') if shutil.which(c)), 'nm')
# The tree sits at <workspace>/UniXNU/out/<board>/<profile>/<board>/tree; uefi-cas is a workspace sibling.
FONT_PATH = 'Silicon/Silicium/SiliciumPkg/Library/FrameBufferSerialPortLib/Font.h'
candidates = [Path(os.environ['UNIXNU_UEFI_ROOT'])] if os.environ.get('UNIXNU_UEFI_ROOT') else []
candidates += [parent / 'uefi-cas' for parent in ROOT.parents]
FONT = next((c / FONT_PATH for c in candidates if (c / FONT_PATH).is_file()), None)
if FONT is None:
    raise SystemExit('no uefi-cas checkout with ' + FONT_PATH + ' (set UNIXNU_UEFI_ROOT): the panel needs its 5x12 glyphs')

OUT.mkdir(parents=True, exist_ok=True)
record = json.loads(RECORD.read_text().strip().rstrip(','))
obj = OUT / 'BootProgressMin.o'
command = []
args = record['arguments']
index = 0
while index < len(args):
    arg = args[index]
    if arg == record['file']:
        command.append(str(SOURCE))
    elif arg in ('-o', '-MF', '-MT', '-MJ'):
        if arg == '-o':
            command += ['-o', str(obj)]
        index += 1
    elif arg == '-Xclang' and args[index + 1].startswith('-W'):
        index += 1
    elif arg == '-D' and args[index + 1].startswith('XNU_BOOT_PROGRESS='):
        index += 1
    elif not arg.startswith(('-W', '-DXNU_BOOT_PROGRESS=')):
        command.append(arg)
    index += 1
command += ['-DXNU_BOOT_PROGRESS=1', '-mgeneral-regs-only', '-Wall', '-Wextra', '-Werror',
            '-I', str(ROOT / '.cache/xnu-work/osfmk'), '-I', str(FONT.parent)]
subprocess.run(command, cwd=record['directory'], check=True, timeout=120)
(OUT / 'compile-command.json').write_text(json.dumps(command, indent=2) + '\n')
# cas-wifi (WifiProbe.c): the Wi-Fi stage-1 reads, called from the banner thread; Mach-side code, BootProgressMin's flags.
wifi_source = ROOT / 'kits/cas/WifiProbe.c'
wifi_obj = OUT / 'WifiProbe.o'
wifi_command = [str(wifi_source) if arg == str(SOURCE) else str(wifi_obj) if arg == str(obj) else arg for arg in command]
assert wifi_command.count(str(wifi_source)) == 1 and wifi_command.count(str(wifi_obj)) == 1
subprocess.run(wifi_command, cwd=record['directory'], check=True, timeout=120)
# sheng-log=1 (CasLog.c): the UFS diagnostic log, started from the banner; same flags.
log_source = ROOT / 'kits/cas/CasLog.c'
log_obj = OUT / 'CasLog.o'
log_command = [str(log_source) if arg == str(SOURCE) else str(log_obj) if arg == str(obj) else arg for arg in command]
assert log_command.count(str(log_source)) == 1 and log_command.count(str(log_obj)) == 1
subprocess.run(log_command, cwd=record['directory'], check=True, timeout=120)
# cas-wifi=5/6's image: the QCA6390's amss20.bin, from this phone's modem partition through local.toml [cas] qca6390_firmware.
# Stage 5 hands PBL its first 512 KiB (MHI's SBL size) over BHI, stage 6 the whole file over BHIe. Copied into build/ and
# pulled in with .incbin, never committed; without the input the image is empty and stage 5 stops before touching the endpoint.
QCA6390_AMSS_SHA256 = 'f58883ed331082bc5cda639f95029375da1a231fbfa00d994c3d3e09ed19464f'


def qca6390_image():
    value = os.environ.get('CAS_QCA6390_FIRMWARE')
    if not value:
        local = (ROOT / 'kits/cas').resolve().parent / 'local.toml'
        if local.is_file():
            import tomllib
            value = tomllib.loads(local.read_text()).get('cas', {}).get('qca6390_firmware')
    if not value:
        return b''
    image = (Path(os.path.expandvars(value)).expanduser() / 'amss20.bin').read_bytes()
    if hashlib.sha256(image).hexdigest() != QCA6390_AMSS_SHA256:
        raise SystemExit('amss20.bin does not match the SHA-256 recorded in proprietary-files.txt')
    return image


fw = qca6390_image()
fw_blob = OUT / 'amss20.bin'
fw_blob.write_bytes(fw)
assert '"' not in str(fw_blob) and '\\' not in str(fw_blob)
fw_source = OUT / 'CasQca6390Fw.c'
fw_source.write_text('\n'.join([
    '#include <stdint.h>',
    '// Generated by scripts/build-boot-progress.py from amss20.bin (sha256 ' + QCA6390_AMSS_SHA256 + '); not a source file.',
    f'const uint32_t cas_qca6390_fw_size = {len(fw)};',
    '__asm__(".section __TEXT,__const\\n.p2align 12\\n.globl _cas_qca6390_fw\\n_cas_qca6390_fw:\\n.incbin \\"' + str(fw_blob) +
    '\\"\\n.p2align 2\\n");',
]) + '\n')
fw_obj = OUT / 'CasQca6390Fw.o'
fw_command = [str(fw_source) if arg == str(SOURCE) else str(fw_obj) if arg == str(obj) else arg for arg in command]
subprocess.run(fw_command, cwd=record['directory'], check=True, timeout=300)

# zzz-boot-progress.patch calls sheng_boot_watchdog_policy() after the owner Data mount (kern_exec.c). The sheng
# implementation is used unchanged; it does nothing without its sheng-* boot arguments. It is BSD code, so it
# takes kern_exec.o's flags.
policy_source = ROOT / 'kits/cas/BootWatchdogPolicy.c'
policy_obj = OUT / 'BootWatchdogPolicy.o'
policy_record = json.loads((ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json')
                           .read_text().strip().rstrip(','))
policy_command = []
args = policy_record['arguments']
index = 0
while index < len(args):
    arg = args[index]
    if arg == policy_record['file']:
        policy_command.append(str(policy_source))
    elif arg in ('-o', '-MF', '-MT', '-MJ'):
        if arg == '-o':
            policy_command += ['-o', str(policy_obj)]
        index += 1
    elif arg == '-Xclang' and args[index + 1].startswith('-W'):
        index += 1
    elif not arg.startswith('-W'):
        policy_command.append(arg)
    index += 1
policy_command += ['-mgeneral-regs-only', '-Wall', '-Wextra', '-Werror']
subprocess.run(policy_command, cwd=policy_record['directory'], check=True, timeout=120)
# cas-fb-8bit (CaPrefs.c with CaPrefsMerge.h beside it) is called from the policy and is the same kind of code: same flags.
prefs_source = ROOT / 'kits/cas/CaPrefs.c'
prefs_obj = OUT / 'CaPrefs.o'
prefs_command = [str(prefs_source) if arg == str(policy_source) else str(prefs_obj) if arg == str(policy_obj) else arg
                 for arg in policy_command]
assert prefs_command.count(str(prefs_source)) == 1 and prefs_command.count(str(prefs_obj)) == 1
subprocess.run(prefs_command, cwd=policy_record['directory'], check=True, timeout=120)
# cas-rtc (CasRtc.c, ButtonsCore.h's arbiter arithmetic beside it): called from the policy and from IOPlatformExpert
# (cas-rtc.patch); BSD code as well (vnode KPI), same flags.
rtc_source = ROOT / 'kits/cas/CasRtc.c'
rtc_obj = OUT / 'CasRtc.o'
rtc_command = [str(rtc_source) if arg == str(policy_source) else str(rtc_obj) if arg == str(policy_obj) else arg
               for arg in policy_command]
assert rtc_command.count(str(rtc_source)) == 1 and rtc_command.count(str(rtc_obj)) == 1
subprocess.run(rtc_command, cwd=policy_record['directory'], check=True, timeout=120)

# The archive is force-loaded, so everything its objects import must already be in the kernel or in the archive itself. Weak
# imports (the touch driver's umi_touch_snapshot, linked from the display archive when touch is built) may be absent.
KERNEL = ROOT.parent / 'kernel/kernel.macho'
objects = (obj, policy_obj, prefs_obj, rtc_obj, wifi_obj, log_obj, fw_obj)
undefined = sorted({line.split()[-1] for o in objects
                    for line in subprocess.run([NM, '-m', '-u', str(o)], capture_output=True, text=True,
                                               check=True).stdout.splitlines() if line.strip() and ' weak ' not in line})
provided = {'memset', 'memcpy', 'memmove', '___stack_chk_fail', '___stack_chk_guard', '_physmap_base'}
if KERNEL.is_file():
    provided |= {line.split()[-1] for line in subprocess.run([NM, '--defined-only', str(KERNEL)], capture_output=True,
                                                               text=True, check=False).stdout.splitlines()
                 if len(line.split()) >= 3}
own = {line.split()[-1] for o in objects for line in subprocess.run([NM, '--defined-only', str(o)], capture_output=True,
                                                                     text=True, check=True).stdout.splitlines()
       if len(line.split()) >= 3}
undefined = [name for name in undefined if name not in own]
unexpected = [name for name in undefined if name not in provided]
if unexpected:
    raise SystemExit('BootProgressMin.o needs symbols this build does not provide: ' + ', '.join(unexpected))

archive = OUT / 'libBootProgress.a'
archive.unlink(missing_ok=True)
subprocess.run([AR, 'rcs', str(archive), *map(str, objects)], check=True, timeout=30)
(OUT / 'build-report.json').write_text(json.dumps({
    'source_sha256': hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
    'font_sha256': hashlib.sha256(FONT.read_bytes()).hexdigest(),
    'watchdog_policy_sha256': hashlib.sha256(policy_source.read_bytes()).hexdigest(),
    'ca_prefs_sha256': hashlib.sha256(prefs_source.read_bytes()).hexdigest(),
    'cas_rtc_sha256': hashlib.sha256(rtc_source.read_bytes()).hexdigest(),
    'wifi_probe_sha256': hashlib.sha256(wifi_source.read_bytes()).hexdigest(),
    'cas_log_sha256': hashlib.sha256(log_source.read_bytes()).hexdigest(),
    'qca6390_fw_bytes': len(fw),
    'ca_prefs_merge_sha256': hashlib.sha256((ROOT / 'kits/cas/CaPrefsMerge.h').read_bytes()).hexdigest(),
    'archive_sha256': hashlib.sha256(archive.read_bytes()).hexdigest(),
    'undefined_symbols': undefined,
}, indent=2) + '\n')
print(f'boot progress: {obj.stat().st_size} B observer and the watchdog policy archived, {len(undefined)} allowed undefined symbol(s)')
