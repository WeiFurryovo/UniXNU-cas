// SPDX-License-Identifier: MIT
// Sets one boolean in the top-level dictionary of a binary property list (bplist00) without rewriting what is there: the object
// area is copied as it is, then a boolean, the key (when the dictionary lacks it) and a new top-level dictionary are appended, and
// the offset table and trailer are written again with the new dictionary as the top object. Anything this code does not fully
// understand is rejected, so the caller leaves the file alone. No allocation and no library calls: the kernel (CaPrefs.c) and the
// host test (scripts/test-ca-prefs.py) compile this same file.
#ifndef CA_PREFS_MERGE_H
#define CA_PREFS_MERGE_H
#include <stdint.h>
#include <stddef.h>

enum {CA_PREFS_CHANGED = 0, CA_PREFS_SATISFIED = 1, CA_PREFS_REJECTED = 2};

// An empty dictionary, for a preference file that does not exist yet: one object at offset 8, a one-byte offset table at 9.
static const uint8_t ca_prefs_empty[42] = {
    'b', 'p', 'l', 'i', 's', 't', '0', '0', 0xd0, 0x08,
    0, 0, 0, 0, 0, 0, 1, 1,  0, 0, 0, 0, 0, 0, 0, 1,  0, 0, 0, 0, 0, 0, 0, 0,  0, 0, 0, 0, 0, 0, 0, 9};

static uint64_t ca_prefs_get(const uint8_t *p, unsigned n) {
    uint64_t v = 0;
    while (n--) v = v << 8 | *p++;
    return v;
}
static void ca_prefs_put(uint8_t *p, unsigned n, uint64_t v) {
    while (n--) {p[n] = (uint8_t)v; v >>= 8;}
}
// A count that did not fit its marker's low nibble follows as an integer object (0x1k, 2^k bytes). *at moves past it.
static int ca_prefs_count(const uint8_t *in, uint64_t end, uint64_t *at, uint64_t *count) {
    if (*at >= end || (in[*at] & 0xf0) != 0x10 || (in[*at] & 0x0f) > 3) return 0;
    const unsigned bytes = 1u << (in[*at] & 0x0f);
    if (end - *at - 1 < bytes) return 0;
    *count = ca_prefs_get(in + *at + 1, bytes);
    *at += 1 + bytes;
    return 1;
}

// in/size: the whole file. key: ASCII, 1..255 bytes. out/capacity: where the new file goes when the result is CA_PREFS_CHANGED
// (*outSize bytes). CA_PREFS_SATISFIED: the key already holds that boolean, nothing was produced.
static int ca_prefs_merge(const uint8_t *in, size_t size, const char *key, size_t keyLength, int value,
                          uint8_t *out, size_t capacity, size_t *outSize) {
    static const char magic[8] = {'b', 'p', 'l', 'i', 's', 't', '0', '0'};
    if (size < 8 + 1 + 1 + 32 || size > 0x7fffffffu || !keyLength || keyLength > 255) return CA_PREFS_REJECTED;
    for (unsigned i = 0; i < 8; ++i) if (in[i] != (uint8_t)magic[i]) return CA_PREFS_REJECTED;
    const uint8_t *trailer = in + size - 32;
    const unsigned offsetSize = trailer[6], refSize = trailer[7];
    const uint64_t objects = ca_prefs_get(trailer + 8, 8), top = ca_prefs_get(trailer + 16, 8), table = ca_prefs_get(trailer + 24, 8);
    if (!offsetSize || offsetSize > 8 || !refSize || refSize > 8) return CA_PREFS_REJECTED;
    if (!objects || objects >= size || top >= objects || table < 9 || table > size - 32) return CA_PREFS_REJECTED;
    if (objects * offsetSize != size - 32 - table) return CA_PREFS_REJECTED;   // CoreFoundation insists on an exact fit too
#define CA_PREFS_OFFSET(index) ca_prefs_get(in + table + (index) * offsetSize, offsetSize)
    for (uint64_t i = 0; i < objects; ++i) {
        const uint64_t offset = CA_PREFS_OFFSET(i);
        if (offset < 8 || offset >= table) return CA_PREFS_REJECTED;
    }
    uint64_t at = CA_PREFS_OFFSET(top), count;
    if ((in[at] & 0xf0) != 0xd0) return CA_PREFS_REJECTED;
    count = in[at++] & 0x0f;
    if (count == 0x0f && !ca_prefs_count(in, table, &at, &count)) return CA_PREFS_REJECTED;
    if (count > (table - at) / (2 * refSize)) return CA_PREFS_REJECTED;
    const uint8_t *keys = in + at, *values = keys + count * refSize;
    uint64_t found = count;
    for (uint64_t i = 0; i < count; ++i) {
        const uint64_t keyRef = ca_prefs_get(keys + i * refSize, refSize), valueRef = ca_prefs_get(values + i * refSize, refSize);
        if (keyRef >= objects || valueRef >= objects) return CA_PREFS_REJECTED;
        uint64_t text = CA_PREFS_OFFSET(keyRef), length;
        if ((in[text] & 0xf0) != 0x50) continue;   // only an ASCII string can be this key
        length = in[text++] & 0x0f;
        if (length == 0x0f && !ca_prefs_count(in, table, &text, &length)) return CA_PREFS_REJECTED;
        if (length > table - text) return CA_PREFS_REJECTED;
        if (length != keyLength) continue;
        uint64_t same = 0;
        while (same < length && in[text + same] == (uint8_t)key[same]) ++same;
        if (same != length) continue;
        if (found != count) return CA_PREFS_REJECTED;   // the key twice: which one wins is not ours to decide
        found = i;
    }
    const int missing = found == count;
    if (!missing && in[CA_PREFS_OFFSET(ca_prefs_get(values + found * refSize, refSize))] == (value ? 0x09 : 0x08))
        return CA_PREFS_SATISFIED;

    const uint64_t newCount = count + (missing ? 1 : 0), newObjects = objects + 2 + (missing ? 1 : 0);
    if (newCount > 0xffff) return CA_PREFS_REJECTED;
    if (refSize < 8 && newObjects > (1ull << (8 * refSize)) - 1) return CA_PREFS_REJECTED;   // a reference could not name them
    const unsigned keyHeader = keyLength < 15 ? 1 : 3, dictHeader = newCount < 15 ? 1 : newCount < 256 ? 3 : 4;
    const uint64_t newTable = table + 1 + (missing ? keyHeader + keyLength : 0) + dictHeader + 2 * newCount * refSize;
    const unsigned newOffsetSize = newTable < 0x100 ? 1 : newTable < 0x10000 ? 2 : 4;
    const uint64_t total = newTable + newObjects * newOffsetSize + 32;
    if (total > capacity || total > 0x7fffffffu) return CA_PREFS_REJECTED;

    uint64_t w = 0, keyAt = 0;
    for (; w < table; ++w) out[w] = in[w];
    const uint64_t boolAt = w, boolIndex = objects, keyIndex = objects + 1, dictIndex = newObjects - 1;
    out[w++] = value ? 0x09 : 0x08;
    if (missing) {
        keyAt = w;
        if (keyLength < 15) out[w++] = (uint8_t)(0x50 | keyLength);
        else {out[w++] = 0x5f; out[w++] = 0x10; out[w++] = (uint8_t)keyLength;}
        for (size_t i = 0; i < keyLength; ++i) out[w++] = (uint8_t)key[i];
    }
    const uint64_t dictAt = w;
    if (newCount < 15) out[w++] = (uint8_t)(0xd0 | newCount);
    else if (newCount < 256) {out[w++] = 0xdf; out[w++] = 0x10; out[w++] = (uint8_t)newCount;}
    else {out[w++] = 0xdf; out[w++] = 0x11; ca_prefs_put(out + w, 2, newCount); w += 2;}
    for (uint64_t i = 0; i < count * refSize; ++i) out[w++] = keys[i];
    if (missing) {ca_prefs_put(out + w, refSize, keyIndex); w += refSize;}
    for (uint64_t i = 0; i < count; ++i, w += refSize)
        ca_prefs_put(out + w, refSize, i == found ? boolIndex : ca_prefs_get(values + i * refSize, refSize));
    if (missing) {ca_prefs_put(out + w, refSize, boolIndex); w += refSize;}
    for (uint64_t i = 0; i < objects; ++i, w += newOffsetSize) ca_prefs_put(out + w, newOffsetSize, CA_PREFS_OFFSET(i));
    ca_prefs_put(out + w, newOffsetSize, boolAt); w += newOffsetSize;
    if (missing) {ca_prefs_put(out + w, newOffsetSize, keyAt); w += newOffsetSize;}
    ca_prefs_put(out + w, newOffsetSize, dictAt); w += newOffsetSize;
#undef CA_PREFS_OFFSET
    for (unsigned i = 0; i < 6; ++i) out[w++] = trailer[i];
    out[w++] = (uint8_t)newOffsetSize;
    out[w++] = (uint8_t)refSize;
    ca_prefs_put(out + w, 8, newObjects); w += 8;
    ca_prefs_put(out + w, 8, dictIndex); w += 8;
    ca_prefs_put(out + w, 8, newTable); w += 8;
    *outSize = (size_t)w;
    return w == total ? CA_PREFS_CHANGED : CA_PREFS_REJECTED;
}
#endif
