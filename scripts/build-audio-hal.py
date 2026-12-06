#!/usr/bin/env python3
"""Build cas's CoreAudio AudioServerPlugIn (package/hal/ShengAudioPlugIn.c) as an iPadOS 17 MH_BUNDLE on Linux,
ad-hoc signed with Info.plist + CodeResources hashes (matching NativeAdrenoMetal.bundle's CodeDirectory layout).

usage: build-audio-hal.py OUT_DIR [--addon IN.bin OUT.bin --trust IN.bin OUT.bin]

Writes OUT_DIR/audio/ShengAudio.driver/{ShengAudio,Info.plist,_CodeSignature/CodeResources} and OUT_DIR/audio-hal.json.
--addon copies OUT_DIR/audio into a GPU addon under prefix `audio` (UniXNU/scripts/addon-add-dir.py).
--trust replaces the last owner module of an owner trust bundle with its hashes plus ShengAudio's CDHash."""
import base64
import hashlib
import json
import shutil
import struct
import subprocess
import sys
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / 'package/hal/ShengAudioPlugIn.c'
PLIST = ROOT / 'package/hal/Info.plist'
IDENT = 'org.unixnu.sheng.audio'
PAGE = 4096

LIBSYSTEM_SYMBOLS = [
    '_dlsym', '_mach_absolute_time', '_mach_port_deallocate', '_mach_task_self_', '_mach_thread_self',
    '_mach_timebase_info', '_memset', '_powf', '_pthread_mutex_lock', '_pthread_mutex_unlock',
    '_sqrtf', '_fabsf', '_fminf', '_thread_info', '_thread_policy_get', 'dyld_stub_binder',
]
CF_SYMBOLS = [
    '___CFConstantStringClassReference', '_CFEqual', '_CFRelease', '_CFStringCompare',
    '_CFUUIDCreateFromUUIDBytes', '_CFUUIDGetConstantUUIDWithBytes',
]
IOKIT_SYMBOLS = [
    '_IOConnectCallScalarMethod', '_IOConnectMapMemory64', '_IOObjectRelease',
    '_IOServiceClose', '_IOServiceGetMatchingService', '_IOServiceMatching', '_IOServiceOpen',
]


def run(*command):
    subprocess.run(command, check=True)


def write_tbd(path, install_name, current_ver, compat_ver, symbols):
    path.write_text(
        f"--- !tapi-tbd\ntbd-version: 4\ntargets: [ arm64-ios ]\n"
        f"install-name: '{install_name}'\n"
        f"current-version: {current_ver}\ncompatibility-version: {compat_ver}\n"
        f"exports:\n  - targets: [ arm64-ios ]\n    symbols: [ {', '.join(symbols)} ]\n...\n"
    )


def make_code_resources(info_plist_bytes):
    sha1_b64 = base64.b64encode(hashlib.sha1(info_plist_bytes).digest()).decode('ascii')
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">\n'
        '<plist version="1.0">\n'
        '<dict>\n'
        '\t<key>files</key>\n'
        '\t<dict>\n'
        '\t\t<key>Info.plist</key>\n'
        '\t\t<data>\n'
        f'\t\t{sha1_b64}\n'
        '\t\t</data>\n'
        '\t</dict>\n'
        '\t<key>files2</key>\n'
        '\t<dict/>\n'
        '\t<key>rules</key>\n'
        '\t<dict>\n'
        '\t\t<key>^.*</key>\n'
        '\t\t<true/>\n'
        '\t\t<key>^.*\\.lproj/</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>optional</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>1000</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^.*\\.lproj/locversion.plist$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>omit</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>1100</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^Base\\.lproj/</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>1010</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^version.plist$</key>\n'
        '\t\t<true/>\n'
        '\t</dict>\n'
        '\t<key>rules2</key>\n'
        '\t<dict>\n'
        '\t\t<key>.*\\.dSYM($|/)</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>11</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^(.*/)?\\.DS_Store$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>omit</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>2000</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^.*</key>\n'
        '\t\t<true/>\n'
        '\t\t<key>^.*\\.lproj/</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>optional</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>1000</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^.*\\.lproj/locversion.plist$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>omit</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>1100</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^Base\\.lproj/</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>1010</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^Info\\.plist$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>omit</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>20</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^PkgInfo$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>omit</key>\n'
        '\t\t\t<true/>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>20</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^embedded\\.provisionprofile$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>20</real>\n'
        '\t\t</dict>\n'
        '\t\t<key>^version\\.plist$</key>\n'
        '\t\t<dict>\n'
        '\t\t\t<key>weight</key>\n'
        '\t\t\t<real>20</real>\n'
        '\t\t</dict>\n'
        '\t</dict>\n'
        '</dict>\n'
        '</plist>\n'
    ).encode('utf-8')


def load_commands(m):
    assert struct.unpack_from('<I', m)[0] == 0xfeedfacf, 'not a 64-bit Mach-O'
    ncmds, at = struct.unpack_from('<I', m, 16)[0], 32
    for _ in range(ncmds):
        cmd, size = struct.unpack_from('<II', m, at)
        yield at, cmd, size
        at += size


def sign_bundle(path, info_plist_bytes, code_resources_bytes):
    """Ad-hoc sign an MH_BUNDLE matching NativeAdrenoMetal.bundle's CodeDirectory:
    ver=0x20400, flags=0x2 (CS_ADHOC), nspec=3 (slot -3 CodeResources, -2 empty requirements, -1 Info.plist),
    execSegFlags=0 (not main binary), 4 KiB pages."""
    m = bytearray(path.read_bytes())
    assert struct.unpack_from('<I', m, 12)[0] == 8, 'expected MH_BUNDLE (filetype=8)'
    sig = linkedit = text = None
    for at, cmd, _ in load_commands(m):
        if cmd == 0x1d:
            sig = at
        elif cmd == 0x19:
            name = m[at + 8:at + 24].rstrip(b'\0')
            if name == b'__LINKEDIT':
                linkedit = at
            elif name == b'__TEXT':
                text = at
    assert sig and linkedit and text, 'missing LC_CODE_SIGNATURE, __LINKEDIT or __TEXT'
    offset = struct.unpack_from('<I', m, sig + 8)[0]
    le_fileoff, le_filesize = struct.unpack_from('<QQ', m, linkedit + 40)
    assert le_fileoff + le_filesize == len(m) and offset >= le_fileoff, 'signature is not at end of __LINKEDIT'
    text_fileoff, text_filesize = struct.unpack_from('<QQ', m, text + 40)
    del m[offset:]

    requirements = struct.pack('>III', 0xfade0c01, 12, 0)
    cms = struct.pack('>II', 0xfade0b01, 8)
    ident = IDENT.encode() + b'\0'
    pages = (offset + PAGE - 1) // PAGE
    nspec = 3
    header = 88
    hash_offset = header + len(ident) + nspec * 32
    cd_length = hash_offset + pages * 32
    count = 3
    index = 12 + 8 * count
    total = index + cd_length + len(requirements) + len(cms)
    total += -total % 16

    struct.pack_into('<I', m, sig + 12, total)
    struct.pack_into('<QQ', m, linkedit + 40, le_fileoff, offset + total - le_fileoff)
    vmsize = struct.unpack_from('<Q', m, linkedit + 32)[0]
    need = (offset + total - le_fileoff + 0x3fff) & ~0x3fff
    struct.pack_into('<Q', m, linkedit + 32, max(vmsize, need))

    code = [hashlib.sha256(bytes(m[i * PAGE:min((i + 1) * PAGE, offset)])).digest() for i in range(pages)]
    # Special slots in order -3, -2, -1: CodeResources, Requirements, Info.plist
    special = [
        hashlib.sha256(code_resources_bytes).digest(),
        hashlib.sha256(requirements).digest(),
        hashlib.sha256(info_plist_bytes).digest(),
    ]
    cd = struct.pack('>IIIIIIIIIBBBBIIIIQQQQ', 0xfade0c02, cd_length, 0x20400, 0x2, hash_offset, header, nspec, pages, offset,
                     32, 2, 0, 12, 0, 0, 0, 0, 0, text_fileoff, text_filesize, 0)
    assert len(cd) == header
    cd += ident + b''.join(special) + b''.join(code)
    assert len(cd) == cd_length

    blobs = [(0, cd), (2, requirements), (0x10000, cms)]
    head, body, at = b'', b'', index
    for kind, blob in blobs:
        head += struct.pack('>II', kind, at)
        body += blob
        at += len(blob)
    superblob = struct.pack('>III', 0xfade0cc0, total, count) + head + body
    superblob += bytes(total - len(superblob))
    path.write_bytes(bytes(m) + superblob)
    return hashlib.sha256(cd).digest()[:20]


def trust_replace_last(source, out, extra):
    data = source.read_bytes()
    count = struct.unpack_from('<I', data)[0]
    starts = list(struct.unpack_from(f'<{count}I', data, 4)) + [len(data)]
    modules = [data[starts[i]:starts[i + 1]] for i in range(count)]
    version, _, entries = struct.unpack_from('<I16sI', modules[-1])
    assert version == 2 and count >= 2, 'the last module is not an owner module'
    hashes = sorted({modules[-1][24 + 24 * i:44 + 24 * i] for i in range(entries)} | {extra})
    ident = uuid.uuid5(uuid.NAMESPACE_URL, 'org.unixnu.owner:' + ''.join(h.hex() for h in hashes)).bytes
    modules[-1] = struct.pack('<I16sI', 2, ident, len(hashes)) + b''.join(h + bytes([2, 0, 0, 0]) for h in hashes)
    cursor, offsets = 4 + 4 * len(modules), []
    for module in modules:
        offsets.append(cursor)
        cursor += len(module)
    out.write_bytes(struct.pack(f'<{len(modules) + 1}I', len(modules), *offsets) + b''.join(modules))
    return [h.hex() for h in hashes]


def main():
    args = sys.argv[1:]
    if not args or args[0].startswith('-'):
        sys.exit(__doc__)
    out = Path(args.pop(0)).resolve()
    addon = trust = None
    while args:
        flag = args.pop(0)
        if flag == '--addon':
            addon = (Path(args.pop(0)), Path(args.pop(0)))
        elif flag == '--trust':
            trust = (Path(args.pop(0)), Path(args.pop(0)))
        else:
            sys.exit(__doc__)
    work = out / 'work'
    audio_dir = out / 'audio'
    bundle = audio_dir / 'ShengAudio.driver'
    shutil.rmtree(bundle, ignore_errors=True)
    work.mkdir(parents=True, exist_ok=True)
    (bundle / '_CodeSignature').mkdir(parents=True, exist_ok=True)

    write_tbd(work / 'libSystem.tbd', '/usr/lib/libSystem.B.dylib', '1345.120.2', '1.0.0', LIBSYSTEM_SYMBOLS)
    write_tbd(work / 'CoreFoundation.tbd', '/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation',
              '2602.0.255', '150.0.0', CF_SYMBOLS)
    write_tbd(work / 'IOKit.tbd', '/System/Library/Frameworks/IOKit.framework/Versions/A/IOKit',
              '275.0.0', '1.0.0', IOKIT_SYMBOLS)

    run('clang', '-target', 'arm64-apple-ios17.0', '-ffreestanding', '-fno-stack-protector',
        '-O2', '-g0', '-fvisibility=hidden', '-Wall', '-Wextra', '-Werror',
        '-I', str(ROOT / 'package'), '-c', str(SOURCE), '-o', str(work / 'ShengAudioPlugIn.o'))

    exe = bundle / 'ShengAudio'
    run('ld64.lld', '-arch', 'arm64', '-bundle', '-platform_version', 'ios', '17.0', '17.7',
        '-adhoc_codesign', '-dead_strip', '-exported_symbol', '_ShengAudio_Create',
        '-o', str(exe), str(work / 'ShengAudioPlugIn.o'),
        str(work / 'CoreFoundation.tbd'), str(work / 'IOKit.tbd'), str(work / 'libSystem.tbd'))

    info_bytes = PLIST.read_bytes()
    (bundle / 'Info.plist').write_bytes(info_bytes)
    cr_bytes = make_code_resources(info_bytes)
    (bundle / '_CodeSignature/CodeResources').write_bytes(cr_bytes)

    cdhash = sign_bundle(exe, info_bytes, cr_bytes)
    exe.chmod(0o755)

    report = {
        'identifier': IDENT,
        'cdhash': cdhash.hex(),
        'bytes': exe.stat().st_size,
        'sha256': hashlib.sha256(exe.read_bytes()).hexdigest(),
        'source_sha256': hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
    }
    if addon:
        run(sys.executable, '-I', str(ROOT.parent / 'UniXNU/scripts/addon-add-dir.py'),
            str(addon[0]), str(addon[1]), 'audio', str(audio_dir))
        report['addon_sha256'] = hashlib.sha256(addon[1].read_bytes()).hexdigest()
    if trust:
        report['trust_hashes'] = trust_replace_last(trust[0], trust[1], cdhash)
        report['trust_sha256'] = hashlib.sha256(trust[1].read_bytes()).hexdigest()
    (out / 'audio-hal.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
