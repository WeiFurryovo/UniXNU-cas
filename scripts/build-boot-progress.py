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
# cas-audio=1 (CasAudio.c): the speaker amplifiers' I2C probe, started beside the log; same flags.
audio_source = ROOT / 'kits/cas/CasAudio.c'
audio_obj = OUT / 'CasAudio.o'
audio_command = [str(audio_source) if arg == str(SOURCE) else str(audio_obj) if arg == str(obj) else arg for arg in command]
assert audio_command.count(str(audio_source)) == 1 and audio_command.count(str(audio_obj)) == 1
subprocess.run(audio_command, cwd=record['directory'], check=True, timeout=120)
# cas-adsp (AdspProbe.cpp, in the display archive): the audio DSP's protocol cores from UniXNU-sheng (kits/cas/adsp, firmware
# images, SMEM, SMP2P, GLINK, AOSS QMP, RPMh, the IPC router and its link); plain C without kernel headers, same flags.
adsp_objects = []
for name in ('QcomMdt', 'QcomSmem', 'QcomSmp2p', 'QcomGlink', 'QcomQmp', 'QcomRpmh', 'QcomQrtr', 'ShengQrtr', 'CasApr', 'CasCs35l41'):
    adsp_source = ROOT / 'kits/cas/adsp' / (name + '.c')
    adsp_obj = OUT / (name + '.o')
    adsp_command = [str(adsp_source) if arg == str(SOURCE) else str(adsp_obj) if arg == str(obj) else arg for arg in command]
    assert adsp_command.count(str(adsp_source)) == 1 and adsp_command.count(str(adsp_obj)) == 1
    subprocess.run(adsp_command, cwd=record['directory'], check=True, timeout=120)
    adsp_objects.append(adsp_obj)
# cas-wifi=5/6's image: the QCA6390's amss20.bin, from this phone's modem partition through local.toml [cas] qca6390_firmware.
# Stage 5 hands PBL its first 512 KiB (MHI's SBL size) over BHI, stage 6 the whole file over BHIe; cas-wifi=7's module also
# takes m3.bin and the board file bd_j1s.elf (cas is J1S) from the same directory. Copied into build/ and pulled in with
# .incbin, never committed; without the input the files are empty and stage 5 stops before touching the endpoint.
QCA6390_FILES = (('fw', 'amss20.bin', 'f58883ed331082bc5cda639f95029375da1a231fbfa00d994c3d3e09ed19464f'),
                 ('m3', 'm3.bin', '8c9fba0aeaad8079fe3c0e5d6ac3928f93369313f610b104bffc2f6363ae7b78'),
                 ('bdf', 'bd_j1s.elf', '18ff7b7f918117d875512096f9eff4de3d00d41ddb01591640a1c46076e13717'))
# With local.toml [cas] qca6390_linux_firmware (or CAS_QCA6390_LINUX_FIRMWARE), the firmware and m3.bin come instead from
# linux-firmware's ath11k/QCA6390/hw2.0 (WLAN.HST.1.0.1-05266-QCAHSTSWPLZ_V2_TO_X86-1), the build ath11k's host capabilities
# are written for; this phone's amss20.bin, built for cnss2, crashes (wdog or kernel error) once ath11k hands it host memory.
# The board file stays this phone's.
QCA6390_LINUX_FILES = (('fw', 'amss.bin', '8ab2a06422e3989012df423bb6a156fde2c3feb4cd5db4c5d3588f674dc872ff'),
                       ('m3', 'm3.bin', '1921d25edb52f90a7a0acc7275861e14399f904d579aae9f7ab1c4d28533fad6'))


def local_setting(environment, key):
    value = os.environ.get(environment)
    if not value:
        local = (ROOT / 'kits/cas').resolve().parent / 'local.toml'
        if local.is_file():
            import tomllib
            value = tomllib.loads(local.read_text()).get('cas', {}).get(key)
    return Path(os.path.expandvars(value)).expanduser() if value else None


def qca6390_file(directory, name, digest):
    if directory is None:
        return b''
    data = (directory / name).read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise SystemExit(name + ' does not match the SHA-256 recorded in proprietary-files.txt')
    return data


fw_directory = local_setting('CAS_QCA6390_FIRMWARE', 'qca6390_firmware')
linux_directory = local_setting('CAS_QCA6390_LINUX_FIRMWARE', 'qca6390_linux_firmware')
linux_files = {symbol: (name, digest) for symbol, name, digest in QCA6390_LINUX_FILES}
fw_source = OUT / 'CasQca6390Fw.c'
fw_lines = ['#include <stdint.h>', '// Generated by scripts/build-boot-progress.py from the QCA6390 files below; not a source file.']
fw_bytes = {}
for symbol, name, digest in QCA6390_FILES:
    directory = fw_directory
    if linux_directory is not None and symbol in linux_files:
        (name, digest), directory = linux_files[symbol], linux_directory
    data = qca6390_file(directory, name, digest)
    fw_bytes[name] = len(data)
    blob = OUT / name
    blob.write_bytes(data)
    assert '"' not in str(blob) and '\\' not in str(blob)
    fw_lines += [f'// {name}: sha256 {digest}' if data else f'// {name}: not configured',
                 f'const uint32_t cas_qca6390_{symbol}_size = {len(data)};',
                 '__asm__(".section __TEXT,__const\\n.p2align 12\\n.globl _cas_qca6390_' + symbol + '\\n_cas_qca6390_' + symbol +
                 ':\\n.incbin \\"' + str(blob) + '\\"\\n.p2align 2\\n");']
# WifiProbe.c's Bluetooth stage 2: the QCA6390's ROM 2.0 rampatch and NVM from this phone's bluetooth partition, through
# local.toml [cas] qca6390_bt_firmware (CAS_QCA6390_BT_FIRMWARE); empty without it, and stage 2 then stops after stage 1.
QCA6390_BT_FILES = (('bt_patch', 'htbtfw20.tlv', 'f91d12f083b25a7607839a83a3355ec6cbd589346853a4324f728138371436cf'),
                    ('bt_nvm', 'htnv20.bin', '7357f445b61276093820c8ec4a53e4988be286bbbc728b3e3527c5f146cfc182'))
bt_directory = local_setting('CAS_QCA6390_BT_FIRMWARE', 'qca6390_bt_firmware')
for symbol, name, digest in QCA6390_BT_FILES:
    data = qca6390_file(bt_directory, name, digest)
    fw_bytes[name] = len(data)
    blob = OUT / name
    blob.write_bytes(data)
    assert '"' not in str(blob) and '\\' not in str(blob)
    fw_lines += [f'// {name}: sha256 {digest}' if data else f'// {name}: not configured',
                 f'const uint32_t cas_qca6390_{symbol}_size = {len(data)};',
                 '__asm__(".section __TEXT,__const\\n.p2align 2\\n.globl _cas_qca6390_' + symbol + '\\n_cas_qca6390_' + symbol +
                 ':\\n.incbin \\"' + str(blob) + '\\"\\n.p2align 2\\n");']
fw_source.write_text('\n'.join(fw_lines) + '\n')
fw_obj = OUT / 'CasQca6390Fw.o'
fw_command = [str(fw_source) if arg == str(SOURCE) else str(fw_obj) if arg == str(obj) else arg for arg in command]
subprocess.run(fw_command, cwd=record['directory'], check=True, timeout=300)

# cas-wifi=7 (WifiAth11k.c): the board under the Wi-Fi module's ath11k, BootProgressMin's flags. The module (UniXNU's
# Ath12kWifi with its ath11k manifest) comes from local.toml [cas] ath11k_wifi or CAS_ATH11K_WIFI; scripts/build-ath11k-wifi.py
# compiles it for this kernel's target and its objects join the archive. Without it WifiAth11k.c is built with
# CAS_NO_ATH11K and cas-wifi=7 stops at step -30.
module = local_setting('CAS_ATH11K_WIFI', 'ath11k_wifi')
if module is not None and not (module / 'tools/sources-ath11k.txt').is_file():
    raise SystemExit(f'{module} has no tools/sources-ath11k.txt')
ath11k_source = ROOT / 'kits/cas/WifiAth11k.c'
ath11k_obj = OUT / 'WifiAth11k.o'
ath11k_command = [str(ath11k_source) if arg == str(SOURCE) else str(ath11k_obj) if arg == str(obj) else arg for arg in command]
ath11k_command += ['-I', str(module / 'include')] if module else ['-DCAS_NO_ATH11K']
assert ath11k_command.count(str(ath11k_source)) == 1 and ath11k_command.count(str(ath11k_obj)) == 1
subprocess.run(ath11k_command, cwd=record['directory'], check=True, timeout=120)
module_objects = []
if module:
    target = next(arg.split('=', 1)[1] for arg in command if arg.startswith('--target='))
    listed = subprocess.run(['python3', str(ROOT / 'scripts/build-ath11k-wifi.py'), str(module), str(OUT / 'ath11k-wifi'),
                             command[0], target], check=True, capture_output=True, text=True, timeout=1800).stdout
    module_objects = [Path(line.split(' ', 1)[1]) for line in listed.splitlines() if line.startswith('OBJ ')]

# cas-wifi-join (WifiAth11k.c): the network to join, from local.toml [cas] wifi_join or CAS_WIFI_JOIN, a wpa_passphrase file
# outside every repository. Only its ssid="..." and psk=<64 hex digits> lines are read (the PMK, not the passphrase) and
# neither is printed; the generated CasWifiJoin.c is private to this build directory. Without it the SSID is empty and
# cas-wifi-join does nothing. The handshake (WifiWpa.c) uses the module's src/nw_crypto.c, built here beside it.
join_file = local_setting('CAS_WIFI_JOIN', 'wifi_join')
join_ssid, join_pmk = b'', bytes(32)
if join_file is not None:
    for line in join_file.read_text().splitlines():
        line = line.strip()
        if line.startswith('ssid="') and line.endswith('"'):
            join_ssid = line[6:-1].encode()
        elif line.startswith('psk=') and len(line) == 68:
            join_pmk = bytes.fromhex(line[4:])
    if not 0 < len(join_ssid) <= 32 or join_pmk == bytes(32):
        raise SystemExit('wifi_join: expected ssid="..." and psk=<64 hex digits> (wpa_passphrase output)')
join_source = OUT / 'CasWifiJoin.c'
join_source.unlink(missing_ok=True)
fd = os.open(join_source, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
with os.fdopen(fd, 'w') as f:
    f.write('#include <stdint.h>\n// Generated by scripts/build-boot-progress.py from local.toml [cas] wifi_join; private, not a source file.\n'
            f'const uint32_t cas_wifi_join_ssid_len = {len(join_ssid)};\n'
            'const uint8_t cas_wifi_join_ssid[32] = {' + ','.join(map(str, join_ssid.ljust(32, b'\0'))) + '};\n'
            'const uint8_t cas_wifi_join_pmk[32] = {' + ','.join(map(str, join_pmk)) + '};\n')
join_objects = []
if module:
    for source in (join_source, ROOT / 'kits/cas/WifiWpa.c', module / 'src/nw_crypto.c'):
        target_obj = OUT / (source.stem + '.o')
        compile_command = [str(source) if arg == str(SOURCE) else str(target_obj) if arg == str(obj) else arg for arg in command]
        compile_command += ['-I', str(module / 'src'), '-I', str(ROOT / 'kits/cas')]
        subprocess.run(compile_command, cwd=record['directory'], check=True, timeout=120)
        join_objects.append(target_obj)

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
# cas-hci=1 (WifiProbe.c's Bluetooth stage 3): the UART.SK kernel pipe Apple's bluetoothd opens, QcaBluetooth's transport
# (QbtTransport.c, APSL-2.0, see QbtTransport.c.license); kernel control, Skywalk and sysctl KPIs, so BSD code as well.
qbt_source = ROOT / 'kits/cas/QbtTransport.c'
qbt_obj = OUT / 'QbtTransport.o'
qbt_command = [str(qbt_source) if arg == str(policy_source) else str(qbt_obj) if arg == str(policy_obj) else arg
               for arg in policy_command]
assert qbt_command.count(str(qbt_source)) == 1 and qbt_command.count(str(qbt_obj)) == 1
subprocess.run(qbt_command, cwd=policy_record['directory'], check=True, timeout=120)
# cas-adsp's firmware file reader (AdspFirmware.c, from UniXNU-sheng): the VFS KPI, so BSD code as well.
adsp_fw_source = ROOT / 'kits/cas/AdspFirmware.c'
adsp_fw_obj = OUT / 'AdspFirmware.o'
adsp_fw_command = [str(adsp_fw_source) if arg == str(policy_source) else str(adsp_fw_obj) if arg == str(policy_obj) else arg
                   for arg in policy_command]
assert adsp_fw_command.count(str(adsp_fw_source)) == 1 and adsp_fw_command.count(str(adsp_fw_obj)) == 1
subprocess.run(adsp_fw_command, cwd=policy_record['directory'], check=True, timeout=120)

# The archive is force-loaded, so everything its objects import must already be in the kernel or in the archive itself. Weak
# imports (the touch driver's umi_touch_snapshot, linked from the display archive when touch is built) may be absent.
KERNEL = ROOT.parent / 'kernel/kernel.macho'
objects = (obj, policy_obj, prefs_obj, rtc_obj, qbt_obj, adsp_fw_obj, wifi_obj, log_obj, audio_obj, *adsp_objects, fw_obj, ath11k_obj,
           *join_objects, *module_objects)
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
    'qbt_transport_sha256': hashlib.sha256(qbt_source.read_bytes()).hexdigest(),
    'wifi_probe_sha256': hashlib.sha256(wifi_source.read_bytes()).hexdigest(),
    'cas_log_sha256': hashlib.sha256(log_source.read_bytes()).hexdigest(),
    'cas_audio_sha256': hashlib.sha256(audio_source.read_bytes()).hexdigest(),
    'adsp_sha256': {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in [adsp_fw_source, *sorted((ROOT / 'kits/cas/adsp').glob('*.[ch]'))]},
    'qca6390_bytes': fw_bytes,
    'wifi_ath11k_sha256': hashlib.sha256(ath11k_source.read_bytes()).hexdigest(),
    'ath11k_module_objects': len(module_objects),
    'wifi_wpa_sha256': hashlib.sha256((ROOT / 'kits/cas/WifiWpa.c').read_bytes()).hexdigest(),
    'wifi_join_configured': bool(join_ssid),
    'ca_prefs_merge_sha256': hashlib.sha256((ROOT / 'kits/cas/CaPrefsMerge.h').read_bytes()).hexdigest(),
    'archive_sha256': hashlib.sha256(archive.read_bytes()).hexdigest(),
    'undefined_symbols': undefined,
}, indent=2) + '\n')
print(f'boot progress: {obj.stat().st_size} B observer and the watchdog policy archived, {len(undefined)} allowed undefined symbol(s)')
