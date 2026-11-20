#!/usr/bin/env python3
"""Compile the Wi-Fi module's ath11k manifest (Ath12kWifi's tools/sources-ath11k.txt) to kernel objects for cas-wifi=7.

  build-ath11k-wifi.py <module dir> <output dir> <clang> <target>

Prints one line "OBJ <path>" per object. The module lays out its generated trees with tools/prepare.sh first (which runs
tools/prepare-ath11k.sh). The flags are the module's own (its libc shim, -O2, no floating point registers); the tree flags
are those of the module's tools/link-check-ath11k.sh. Every global the objects define is then renamed to _nwk<name>, except
the module's entry points (_nw_wifi_*), so names such as kfree or sock_release cannot meet the kernel's.
"""
import collections
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

module = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
clang, target = sys.argv[3], sys.argv[4]
NM = shutil.which('llvm-nm')
OBJCOPY = shutil.which('llvm-objcopy')
if not NM or not OBJCOPY:
    raise SystemExit('llvm-nm and llvm-objcopy are needed')
if out.exists():
    shutil.rmtree(out)
out.mkdir(parents=True)
subprocess.run(['bash', str(module / 'tools/prepare.sh')], check=True, stdout=subprocess.DEVNULL, timeout=600)
resource = subprocess.run([clang, '-print-resource-dir'], check=True, capture_output=True, text=True).stdout.strip() + '/include'
flags = ['-target', target, '-mkernel', '-O2', '-g0', '-ffreestanding', '-fno-builtin', '-fno-common', '-fno-strict-aliasing',
         '-fwrapv', '-fno-stack-protector', '-fno-delete-null-pointer-checks', '-mgeneral-regs-only', '-momit-leaf-frame-pointer',
         '-std=gnu11', '-w', '-Wno-incompatible-pointer-types', '-Wno-pointer-sign', '-Wno-macro-redefined',
         '-DCONFIG_CFG80211=1', '-DCONFIG_MAC80211=1', '-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0', '-DCONFIG_MAC80211_RC_DEFAULT=""',
         '-nostdinc', '-isystem', str(module / 'shim/libc'), '-isystem', resource, '-include', 'lx_pci.h',
         '-I', str(module / 'shim/include'), '-I', str(module / 'include'), '-I', str(module / 'src'),
         '-I', str(module / 'out/pinned'), '-I', str(module / 'out')]
ath11k = ['-I', str(module / 'out/ath11k-src'), '-include', 'lx_ath11k.h', '-DCONFIG_ATH11K_DEBUG']

jobs = []
for line in (module / 'tools/sources-ath11k.txt').read_text().splitlines():
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    tree, name = line.split(':', 1) if ':' in line else ('', line)
    extra = []
    if tree in ('mac80211', 'cfg80211'):
        src, extra = module / 'out' / tree / name, ['-I', str(module / 'out' / tree)]
    elif tree == 'crypto':
        src, extra = module / 'out/crypto' / name, ['-I', str(module / 'shim/crypto'), '-I', str(module / 'out/crypto')]
    elif tree == 'generated':
        src = module / 'out' / name
    elif tree == 'mhi':
        src, extra = module / 'out/mhi-src' / name, ['-I', str(module / 'out/mhi-src')]
    elif tree == 'qmi':
        src = module / 'deps/linux/drivers/soc/qcom' / name
    elif tree == 'ath11k':
        src, extra = module / 'out/ath11k-src' / name, list(ath11k)
    elif not tree:
        src = module / name
    else:
        raise SystemExit(f'unknown tree in the manifest: {line}')
    if line.startswith('src/') and line.endswith('_ath11k.c'):
        extra += ath11k
    elif line == 'src/nw_crypto_mac80211.c':
        extra += ['-I', str(module / 'shim/crypto'), '-I', str(module / 'out/crypto'), '-I', str(module / 'out/mac80211')]
    elif line == 'src/nw_fils.c':
        extra += ['-I', str(module / 'out/mac80211')]
    elif line.startswith('src/nw_cfg80211_'):
        extra += ['-I', str(module / 'out/cfg80211')]
    elif line == 'crypto:aes-siv.c':
        extra += ['-Daes_siv_encrypt=nw_aes_siv_encrypt', '-Daes_siv_decrypt=nw_aes_siv_decrypt']
    jobs.append((src, out / f'{tree or "src"}_{src.stem}.o', extra))


def build(job):
    src, obj, extra = job
    r = subprocess.run([clang, '-c', *extra, *flags, str(src), '-o', str(obj)], capture_output=True, text=True, timeout=600)
    if r.returncode:
        sys.stderr.write(r.stderr)
        raise SystemExit(f'compile failed: {src}')
    return obj


with ThreadPoolExecutor(8) as pool:
    objs = list(pool.map(build, jobs))
if len(set(objs)) != len(objs):
    raise SystemExit('two manifest entries give the same object name')

names, defined = set(), []
for o in objs:
    for line in subprocess.run([NM, '-g', '--defined-only', str(o)], check=True, capture_output=True, text=True).stdout.splitlines():
        parts = line.split()
        if len(parts) == 3:
            defined.append(parts[2])
            if not parts[2].startswith('_nw_wifi_'):
                names.add(parts[2])
twice = sorted(n for n, k in collections.Counter(defined).items() if k > 1)
if twice:
    raise SystemExit('defined more than once: ' + ' '.join(twice))
mapping = out / 'rename.txt'
mapping.write_text(''.join(f'{n} _nwk{n}\n' for n in sorted(names)))
for o in objs:
    subprocess.run([OBJCOPY, f'--redefine-syms={mapping}', str(o)], check=True)
for o in objs:
    print(f'OBJ {o}')
