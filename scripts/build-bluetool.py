#!/usr/bin/env python3
"""Build cas's BlueTool (package/userland/BlueTool.c) for iPadOS 17 on Linux: clang and ld64.lld against a generated libSystem
stub, then an ad-hoc signature as `codesign -s - -i com.apple.BlueTool` writes it (no linker-signed flag, empty requirements).

usage: build-bluetool.py OUT_DIR [--addon IN.bin OUT.bin --trust IN.bin OUT.bin]

OUT_DIR/bin gets BlueTool (0755) and CasBlueTool.runtime (the marker the kernel's /usr/sbin overlay checks, BootWatchdogPolicy.c);
OUT_DIR/bluetool.json records the CDHash and hashes. --addon adds OUT_DIR/bin to a GPU addon as bluetooth-bin (UniXNU's
addon-add-dir.py); --trust replaces the last module of an owner trust bundle (trust-append-module.py's layout) with one that has
its hashes plus BlueTool's, so the kernel still sees one owner module."""
import hashlib
import json
import struct
import subprocess
import sys
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / 'package/userland/BlueTool.c'
IDENT = 'com.apple.BlueTool'
# Every import of BlueTool.c. libSystem re-exports libdispatch, libxpc, libsystem_blocks and libc on iOS.
SYMBOLS = ['___error', '_strcmp', '_sysctlbyname', '_dispatch_queue_create', '_dispatch_main', '__NSConcreteGlobalBlock',
           '__NSConcreteStackBlock', '__xpc_type_dictionary', '__xpc_type_connection', '_xpc_get_type', '_xpc_dictionary_create_reply',
           '_xpc_dictionary_get_string', '_xpc_dictionary_get_value', '_xpc_dictionary_set_int64', '_xpc_dictionary_set_string',
           '_xpc_dictionary_get_remote_connection', '_xpc_connection_send_message', '_xpc_release', '_xpc_connection_create_mach_service',
           '_xpc_connection_set_event_handler', '_xpc_connection_set_target_queue', '_xpc_connection_resume', 'dyld_stub_binder']
PAGE = 4096


def run(*command):
    subprocess.run(command, check=True)


def load_commands(m):
    assert struct.unpack_from('<I', m)[0] == 0xfeedfacf, 'not a 64-bit Mach-O'
    ncmds, at = struct.unpack_from('<I', m, 16)[0], 32
    for _ in range(ncmds):
        cmd, size = struct.unpack_from('<II', m, at)
        yield at, cmd, size
        at += size


def sign(path):
    """Replace the linker's signature with an ad-hoc one: CodeDirectory 0x20400 (SHA-256, 4 KiB pages, main-binary exec
    segment), empty requirements and the empty CMS wrapper. Returns the CDHash (first 20 bytes of the SHA-256)."""
    m = bytearray(path.read_bytes())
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
    assert le_fileoff + le_filesize == len(m) and offset >= le_fileoff, 'the signature is not the end of __LINKEDIT'
    text_fileoff, text_filesize = struct.unpack_from('<QQ', m, text + 40)
    del m[offset:]
    requirements = struct.pack('>III', 0xfade0c01, 12, 0)
    cms = struct.pack('>II', 0xfade0b01, 8)
    ident = IDENT.encode() + b'\0'
    pages = (offset + PAGE - 1) // PAGE
    header = 88
    hash_offset = header + len(ident) + 2 * 32
    cd_length = hash_offset + pages * 32
    count = 3
    index = 12 + 8 * count
    total = index + cd_length + len(requirements) + len(cms)
    total += -total % 16
    # The header page carries these sizes, so they go in before the page hashes.
    struct.pack_into('<I', m, sig + 12, total)
    struct.pack_into('<QQ', m, linkedit + 40, le_fileoff, offset + total - le_fileoff)
    vmsize = struct.unpack_from('<Q', m, linkedit + 32)[0]
    need = (offset + total - le_fileoff + 0x3fff) & ~0x3fff
    struct.pack_into('<Q', m, linkedit + 32, max(vmsize, need))
    code = [hashlib.sha256(bytes(m[i * PAGE:min((i + 1) * PAGE, offset)])).digest() for i in range(pages)]
    special = [hashlib.sha256(requirements).digest(), bytes(32)]   # slot -2 requirements, slot -1 Info.plist (none)
    cd = struct.pack('>IIIIIIIIIBBBBIIIIQQQQ', 0xfade0c02, cd_length, 0x20400, 0x2, hash_offset, header, 2, pages, offset,
                     32, 2, 0, 12, 0, 0, 0, 0, 0, text_fileoff, text_filesize, 1)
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
    hashes = {modules[-1][24 + 24 * i:44 + 24 * i] for i in range(entries)} | {extra}
    hashes = sorted(hashes)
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
    work, binary = out / 'work', out / 'bin'
    work.mkdir(parents=True, exist_ok=True)
    binary.mkdir(parents=True, exist_ok=True)
    (work / 'libSystem.tbd').write_text(
        "--- !tapi-tbd\ntbd-version: 4\ntargets: [ arm64-ios ]\ninstall-name: '/usr/lib/libSystem.B.dylib'\n"
        "current-version: 1345.120.2\nexports:\n  - targets: [ arm64-ios ]\n    symbols: [ " + ', '.join(SYMBOLS) + " ]\n...\n")
    run('clang', '-target', 'arm64-apple-ios17.0', '-ffreestanding', '-fblocks', '-fno-stack-protector', '-O2', '-Wall', '-Wextra',
        '-Werror', '-c', str(SOURCE), '-o', str(work / 'BlueTool.o'))
    tool = binary / 'BlueTool'
    run('ld64.lld', '-arch', 'arm64', '-platform_version', 'ios', '17.0', '17.7', '-adhoc_codesign', '-dead_strip',
        '-o', str(tool), str(work / 'BlueTool.o'), str(work / 'libSystem.tbd'))
    cdhash = sign(tool)
    tool.chmod(0o755)
    (binary / 'CasBlueTool.runtime').write_text('cas BlueTool overlay\n')
    report = {'identifier': IDENT, 'cdhash': cdhash.hex(), 'bytes': tool.stat().st_size,
              'sha256': hashlib.sha256(tool.read_bytes()).hexdigest(),
              'source_sha256': hashlib.sha256(SOURCE.read_bytes()).hexdigest()}
    if addon:
        run(sys.executable, '-I', str(ROOT.parent / 'UniXNU/scripts/addon-add-dir.py'), str(addon[0]), str(addon[1]),
            'bluetooth-bin', str(binary))
        report['addon_sha256'] = hashlib.sha256(addon[1].read_bytes()).hexdigest()
    if trust:
        report['trust_hashes'] = trust_replace_last(trust[0], trust[1], cdhash)
        report['trust_sha256'] = hashlib.sha256(trust[1].read_bytes()).hexdigest()
    (out / 'bluetool.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
