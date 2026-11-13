#!/usr/bin/env python3
"""Host-test package/CaPrefsMerge.h (the code CaPrefs.c runs in the kernel) under ASan/UBSan against plistlib."""
import datetime
import plistlib
import struct
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
KEY = 'CAEnableDeepFramebuffer'
CHANGED, SATISFIED, REJECTED = 0, 1, 2
harness = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "CaPrefsMerge.h"
// The structural rules CoreFoundation's binary plist reader applies before it looks at any object.
static int strict(const uint8_t *d, size_t n) {
    if (n < 42 || memcmp(d, "bplist00", 8)) return 0;
    const uint8_t *t = d + n - 32;
    const unsigned os = t[6], rs = t[7];
    const uint64_t count = ca_prefs_get(t + 8, 8), top = ca_prefs_get(t + 16, 8), table = ca_prefs_get(t + 24, 8);
    if (!os || !rs || os > 8 || rs > 8 || !count || top >= count || table < 9 || table > n - 32) return 0;
    if (table + count * os + 32 != n) return 0;
    if (rs < 8 && (1ull << (8 * rs)) <= count) return 0;
    if (os < 8 && (1ull << (8 * os)) <= table) return 0;
    for (uint64_t i = 0; i < count; ++i) {
        const uint64_t o = ca_prefs_get(d + table + i * os, os);
        if (o < 8 || o >= table) return 0;
    }
    return 1;
}
// Exact-size heap copies, so the sanitizer sees any access past the input or the output.
static int once(const uint8_t *data, size_t size, const char *key, int value, size_t capacity, uint8_t **result, size_t *resultSize) {
    uint8_t *in = malloc(size ? size : 1), *out = malloc(capacity ? capacity : 1);
    char *k = malloc(strlen(key));
    memcpy(in, data, size); memcpy(k, key, strlen(key)); memset(out, 0xa5, capacity);
    size_t produced = 0;
    const int r = ca_prefs_merge(in, size, k, strlen(key), value, out, capacity, &produced);
    if (r == CA_PREFS_CHANGED && (produced > capacity || !strict(out, produced))) {fprintf(stderr, "invalid output\n"); exit(3);}
    if (memcmp(in, data, size)) {fprintf(stderr, "input modified\n"); exit(3);}
    if (result && r == CA_PREFS_CHANGED) {*result = out; *resultSize = produced;} else free(out);
    free(in); free(k);
    return r;
}
int main(int argc, char **argv) {
    if (argc == 3 && !strcmp(argv[1], "empty")) {
        FILE *f = fopen(argv[2], "wb"); fwrite(ca_prefs_empty, 1, sizeof ca_prefs_empty, f); fclose(f); return 0;
    }
    if (argc < 6) return 4;
    FILE *f = fopen(argv[2], "rb"); if (!f) return 4;
    fseek(f, 0, SEEK_END); const long length = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *data = malloc(length ? (size_t)length : 1);
    if (fread(data, 1, (size_t)length, f) != (size_t)length) return 4;
    fclose(f);
    const char *key = argv[3]; const int value = atoi(argv[4]); const size_t capacity = strtoul(argv[5], 0, 0);
    if (!strcmp(argv[1], "merge")) {
        uint8_t *out = 0; size_t size = 0;
        const int r = once(data, (size_t)length, key, value, capacity, &out, &size);
        if (r == CA_PREFS_CHANGED) {FILE *o = fopen(argv[6], "wb"); fwrite(out, 1, size, o); fclose(o); free(out);}
        printf("%d\n", r);
        free(data);
        return 0;
    }
    // fuzz: every prefix, and every byte replaced by a few values; outputs are checked by strict() inside once().
    unsigned long runs = 0, changed = 0;
    for (long n = 0; n <= length; ++n, ++runs) changed += once(data, (size_t)n, key, value, capacity, 0, 0) == CA_PREFS_CHANGED;
    for (long i = 0; i < length; ++i) {
        const uint8_t original = data[i];
        const uint8_t tries[] = {0, 0xff, original ^ 1, original ^ 0x80, original + 1, original - 1, 0x0f, 0xd0, 0x5f, 0x10};
        for (unsigned t = 0; t < sizeof tries; ++t, ++runs) {
            data[i] = tries[t];
            changed += once(data, (size_t)length, key, value, capacity, 0, 0) == CA_PREFS_CHANGED;
        }
        data[i] = original;
    }
    printf("%lu %lu\n", runs, changed);
    free(data);
    return 0;
}
'''


def trailer(blob):
    offset_size, ref_size, count, top, table = struct.unpack('>6xBBQQQ', blob[-32:])
    return offset_size, ref_size, count, top, table


def strict(blob):
    offset_size, ref_size, count, top, table = trailer(blob)
    assert blob[:8] == b'bplist00' and count and top < count and table >= 9
    assert table + count * offset_size + 32 == len(blob)
    assert (1 << (8 * ref_size)) > count and (1 << (8 * offset_size)) > table
    for i in range(count):
        assert 8 <= int.from_bytes(blob[table + i * offset_size:table + (i + 1) * offset_size], 'big') < table


with tempfile.TemporaryDirectory(prefix='ca-prefs-') as td:
    td = Path(td)
    (td / 'harness.c').write_text(harness)
    binary = td / 'harness'
    subprocess.run(['clang', '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                    '-fno-sanitize-recover=all', '-I', str(root / 'package'), str(td / 'harness.c'), '-o', str(binary)],
                   check=True)
    serial = [0]

    def merge(blob, value, capacity=1 << 20, key=KEY):
        serial[0] += 1
        source, target = td / f'in-{serial[0]}', td / f'out-{serial[0]}'
        source.write_bytes(blob)
        run = subprocess.run([str(binary), 'merge', str(source), key, str(int(value)), str(capacity), str(target)],
                             capture_output=True, text=True)
        assert run.returncode == 0, run.stderr
        code = int(run.stdout)
        return code, target.read_bytes() if code == CHANGED else None

    def fuzz(blob, value):
        serial[0] += 1
        source = td / f'fuzz-{serial[0]}'
        source.write_bytes(blob)
        run = subprocess.run([str(binary), 'fuzz', str(source), KEY, str(int(value)), str(len(blob) + 64)],
                             capture_output=True, text=True)
        assert run.returncode == 0, run.stderr
        return [int(v) for v in run.stdout.split()]

    checks = 0

    def roundtrip(original, label):
        """Set false, set false again, flip to true and back: each file must read as the original plus the key."""
        global checks
        blob = plistlib.dumps(original, fmt=plistlib.FMT_BINARY, sort_keys=False)
        for step, value in enumerate((False, True, False, True)):
            if original.get(KEY) is value and step == 0:
                assert merge(blob, value)[0] == SATISFIED, label
                checks += 1
                continue
            code, out = merge(blob, value)
            assert code == CHANGED, (label, step, code)
            strict(out)
            expected = dict(original)
            expected[KEY] = value
            got = plistlib.loads(out)
            assert got == expected and got[KEY] is value, (label, step)
            assert list(got)[:len(original)] == list(original) or KEY in original, label   # existing order is kept
            assert out[:trailer(blob)[4]] == blob[:trailer(blob)[4]], label                # the object area is untouched
            assert merge(out, value)[0] == SATISFIED, label
            blob = out
            checks += 4
        return blob

    subprocess.run([str(binary), 'empty', str(td / 'empty')], check=True)
    empty = (td / 'empty').read_bytes()
    assert plistlib.loads(empty) == {} and len(empty) == 42
    strict(empty)
    code, out = merge(empty, False)
    assert code == CHANGED and plistlib.loads(out) == {KEY: False}
    strict(out)
    checks += 2

    rich = {'BKDigitizer': {'a': [1, 2.5, 'x', b'\x00\x01', datetime.datetime(2026, 11, 13)], 'b': True},
            'unicode-中文': '中文', 'int': -5, 'big': 1 << 40, 'false': False, 'CAEnableDeepFramebuffe': 1,
            'CAEnableDeepFramebufferX': 2}
    samples = {
        'empty': {}, 'one': {'SBIdleTimer': 30}, 'already false': {KEY: False, 'x': 1}, 'already true': {'x': 1, KEY: True},
        'integer value': {KEY: 0}, 'string value': {KEY: 'NO'}, 'rich': rich,
        '14 keys': {f'k{i}': i for i in range(14)}, '15 keys': {f'k{i}': i for i in range(15)},
        '13 keys': {f'k{i}': i for i in range(13)}, '254 keys': {f'k{i}': 'v' for i in range(254)},
        '255 keys': {f'k{i}': 'v' for i in range(255)}, '300 keys': {f'key{i}': f'value{i}' for i in range(300)},
        'wide offsets': {'blob': bytes(70000), 'tail': 1}, 'two-byte offsets': {'blob': bytes(300)},
        'long key': {'k' * 300: 1}, 'key with long neighbour': {KEY + 'Extra': False, KEY[:-1]: True},
    }
    for label, original in samples.items():
        roundtrip(original, label)

    # One-byte references: the result may name at most 255 objects. Walk the object count across that edge.
    edge = set()
    for n in range(118, 134):
        original = {f'k{i}': i for i in range(n)}   # distinct keys and distinct integers
        blob = plistlib.dumps(original, fmt=plistlib.FMT_BINARY, sort_keys=False)
        _, ref_size, count, _, _ = trailer(blob)
        code, out = merge(blob, False)
        if ref_size == 1 and count + 3 > 255:
            assert code == REJECTED, (n, count)
            edge.add('rejected')
        else:
            assert code == CHANGED and plistlib.loads(out) == {**original, KEY: False}, (n, count)
            strict(out)
            edge.add(f'ref{ref_size}')
        checks += 1
    assert edge == {'rejected', 'ref1', 'ref2'}, edge

    # Flipping keeps appending until the one-byte references run out, then refuses instead of producing a bad file.
    blob, flips = plistlib.dumps({'a': 1}, fmt=plistlib.FMT_BINARY), 0
    while True:
        code, out = merge(blob, flips % 2 == 1)
        if code != CHANGED:
            assert code == REJECTED and trailer(blob)[2] + 2 > 255
            break
        strict(out)
        assert plistlib.loads(out) == {'a': 1, KEY: flips % 2 == 1}
        blob, flips = out, flips + 1
    assert flips > 100
    checks += flips

    # Capacity: one byte short is refused, the exact size is enough.
    sample = plistlib.dumps(rich, fmt=plistlib.FMT_BINARY, sort_keys=False)
    code, out = merge(sample, False)
    assert code == CHANGED and merge(sample, False, len(out) - 1)[0] == REJECTED and merge(sample, False, len(out))[1] == out
    checks += 3

    # Inputs that must be left alone.
    duplicate = plistlib.dumps({KEY[:-1] + 'R': 1, KEY: 2}, fmt=plistlib.FMT_BINARY, sort_keys=False)
    duplicate = duplicate.replace((KEY[:-1] + 'R').encode(), KEY.encode())
    refused = {
        'xml': plistlib.dumps({'a': 1}, fmt=plistlib.FMT_XML), 'array on top': plistlib.dumps([1, 2], fmt=plistlib.FMT_BINARY),
        'string on top': plistlib.dumps('x', fmt=plistlib.FMT_BINARY), 'version': b'bplist01' + sample[8:],
        'zero length': b'', 'garbage': bytes(range(256)) * 4, 'trailing byte': sample + b'\0', 'duplicate key': duplicate,
    }
    for label, blob in refused.items():
        assert merge(blob, False)[0] == REJECTED, label
        checks += 1
    assert merge(sample, False, key='')[0] == REJECTED and merge(sample, False, key='k' * 256)[0] == REJECTED
    checks += 2

    # Damaged inputs: no out-of-bounds access (the sanitizers abort), and whatever is still accepted is structurally valid.
    runs = 0
    for label in ('one', 'already true', 'rich', '15 keys', 'two-byte offsets'):
        for value in (False, True):
            total, accepted = fuzz(plistlib.dumps(samples[label], fmt=plistlib.FMT_BINARY, sort_keys=False), value)
            assert accepted < total
            runs += total
    total, accepted = fuzz(empty, False)
    runs += total

print(f'PASS: {checks} merge checks against plistlib, {runs} damaged inputs under ASan/UBSan')
