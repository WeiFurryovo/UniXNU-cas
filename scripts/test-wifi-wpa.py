#!/usr/bin/env python3
"""Host test for package/WifiWpa.c (cas-wifi-join): builds the real file with the Wi-Fi module's src/nw_crypto.c under
ASan/UBSan and plays the access point.

The access point side is written here from IEEE 802.11-2016 12.7 (its own PTK derivation, MIC and RFC 3394 key wrap), so the
station's frames are checked against an independent reading. Known answers first: PBKDF2 (802.11 J.4: "password"/"IEEE"),
PRF-512 (J.3) and AES key wrap (RFC 3394 4.1). Checked then: the RSN element choice (CCMP/PSK, WPA3 transition, refusing TKIP
groups, SAE only and required management frame protection), messages 2 and 4 and their MICs, the GTK and its RSC, a repeated
message 1 keeping its SNonce, a repeated message 3 installing nothing, a wrong passphrase, a message 3 whose RSN element
differs from the beacon's, replays, group rekeys, and truncated frames.

The module checkout comes from CAS_ATH11K_WIFI or local.toml [cas] ath11k_wifi, as for the kernel build.
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def module_root():
    value = os.environ.get('CAS_ATH11K_WIFI')
    if not value:
        import tomllib
        local = ROOT / 'local.toml'
        value = tomllib.loads(local.read_text()).get('cas', {}).get('ath11k_wifi') if local.is_file() else None
    if not value:
        raise SystemExit('set CAS_ATH11K_WIFI or local.toml [cas] ath11k_wifi to the Wi-Fi module checkout')
    return Path(os.path.expandvars(value)).expanduser()


TEST = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "WifiWpa.h"
#include "nw_crypto.h"

static void hex(const char *s, uint8_t *out, size_t n) {for (size_t i = 0; i < n; ++i) sscanf(s + 2 * i, "%2hhx", &out[i]);}

// RFC 3394 key wrap, the access point's side.
static void wrap(const uint8_t kek[16], const uint8_t *in, size_t len, uint8_t *out) {
	uint32_t rk[44]; nw_aes128_expand(kek, rk);
	const size_t n = len / 8; uint8_t a[8], b[16];
	memset(a, 0xa6, 8); memcpy(out + 8, in, len);
	for (unsigned j = 0; j < 6; ++j) for (size_t i = 1; i <= n; ++i) {
		memcpy(b, a, 8); memcpy(b + 8, out + 8 * i, 8); nw_aes128_encrypt(rk, b, b);
		const uint64_t t = n * j + i; memcpy(a, b, 8);
		for (int k = 0; k < 8; ++k) a[7 - k] ^= (uint8_t)(t >> (8 * k));
		memcpy(out + 8 * i, b + 8, 8);
	}
	memcpy(out, a, 8);
}

struct ap {uint8_t pmk[32], addr[6], sta[6], anonce[32], ptk[48], gtk[16], ie[64]; size_t ie_len; uint64_t counter;};

static void ap_ptk(struct ap *ap, const uint8_t snonce[32]) {
	uint8_t d[76];
	if (memcmp(ap->addr, ap->sta, 6) < 0) {memcpy(d, ap->addr, 6); memcpy(d + 6, ap->sta, 6);}
	else {memcpy(d, ap->sta, 6); memcpy(d + 6, ap->addr, 6);}
	if (memcmp(ap->anonce, snonce, 32) < 0) {memcpy(d + 12, ap->anonce, 32); memcpy(d + 44, snonce, 32);}
	else {memcpy(d + 12, snonce, 32); memcpy(d + 44, ap->anonce, 32);}
	nw_prf(ap->pmk, 32, "Pairwise key expansion", d, 76, ap->ptk, 384);
}

static void sign(const uint8_t kck[16], uint8_t *f, size_t n) {
	uint8_t h[20]; memset(f + 81, 0, 16); nw_hmac_sha1(kck, 16, f, n, h); memcpy(f + 81, h, 16);
}

static bool mic_ok(const uint8_t kck[16], const uint8_t *f, size_t n) {
	uint8_t c[1024], h[20]; memcpy(c, f, n); memset(c + 81, 0, 16); nw_hmac_sha1(kck, 16, c, n, h); return !memcmp(h, f + 81, 16);
}

// An authenticator frame: key information, counter, nonce, RSC and (wrapped when kek is given) key data.
static size_t ap_frame(struct ap *ap, unsigned info, const uint8_t *nonce, const uint8_t rsc[6], const uint8_t *data, size_t n,
    bool encrypt, uint8_t *f) {
	uint8_t wrapped[256]; size_t dl = n;
	if (encrypt) {wrap(ap->ptk + 16, data, n, wrapped); dl = n + 8; data = wrapped;}
	memset(f, 0, 99);
	f[0] = 2; f[1] = 3; f[2] = (uint8_t)((95 + dl) >> 8); f[3] = (uint8_t)(95 + dl); f[4] = 2;
	f[5] = (uint8_t)(info >> 8); f[6] = (uint8_t)info; f[8] = 16;
	for (int i = 0; i < 8; ++i) f[9 + i] = (uint8_t)(ap->counter >> (56 - 8 * i));
	if (nonce) memcpy(f + 17, nonce, 32);
	if (rsc) memcpy(f + 65, rsc, 6);
	f[97] = (uint8_t)(dl >> 8); f[98] = (uint8_t)dl; if (dl) memcpy(f + 99, data, dl);
	if (info & 0x100) sign(ap->ptk, f, 99 + dl);
	return 99 + dl;
}

// RSN element, GTK KDE and padding, as message 3 and group message 1 carry them.
static size_t key_data(const struct ap *ap, unsigned id, const uint8_t gtk[16], bool with_ie, uint8_t *d) {
	size_t n = 0;
	if (with_ie) {memcpy(d, ap->ie, ap->ie_len); n = ap->ie_len;}
	const uint8_t kde[] = {0xdd, 22, 0x00, 0x0f, 0xac, 1, (uint8_t)id, 0};
	memcpy(d + n, kde, 8); memcpy(d + n + 8, gtk, 16); n += 24;
	if (n % 8) {d[n++] = 0xdd; while (n % 8) d[n++] = 0;}
	return n;
}

static const uint8_t ie_psk[] = {48, 20, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 2, 0x0c, 0};
static const uint8_t ie_transition[] = {48, 24, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 4, 2, 0, 0, 0x0f, 0xac, 2,
    0, 0x0f, 0xac, 8, 0x80, 0};

int main(void) {
	uint8_t out[1024], f[1024], plain[256], want[64], gtk2[16];
	size_t n, out_len;
	// Known answers.
	uint8_t pmk[32]; nw_pbkdf2_sha1("password", 8, (const uint8_t *)"IEEE", 4, 4096, pmk, 32);
	hex("f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e", want, 32); assert(!memcmp(pmk, want, 32));
	uint8_t key20[20], prf[64]; memset(key20, 0x0b, 20); nw_prf(key20, 20, "prefix", (const uint8_t *)"Hi There", 8, prf, 512);
	hex("bcd4c650b30b9684951829e0d75f9d54b862175ed9f00606e17d8da35402ffee75df78c3d31e0f889f012120c0862beb67753e7439ae242edb8373698356cf5a",
	    want, 64);
	assert(!memcmp(prf, want, 64));
	uint8_t kek[16], key16[16], wrapped[24];
	hex("000102030405060708090a0b0c0d0e0f", kek, 16); hex("00112233445566778899aabbccddeeff", key16, 16);
	wrap(kek, key16, 16, wrapped); hex("1fa68b0a8112b447aef34bd8fb5a7b829d3e862371d2cfe5", want, 24); assert(!memcmp(wrapped, want, 24));
	assert(!nw_aes_unwrap(kek, wrapped, 24, plain) && !memcmp(plain, key16, 16));

	// RSN element choice.
	struct cas_wpa w; memset(&w, 0, sizeof w);
	assert(cas_wpa_select(&w, ie_psk, sizeof ie_psk) && w.ie_len == 22 && w.ap_ie_len == sizeof ie_psk);
	static const uint8_t ours[] = {48, 20, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 4, 1, 0, 0, 0x0f, 0xac, 2, 0, 0};
	assert(!memcmp(w.ie, ours, 22));
	assert(cas_wpa_select(&w, ie_transition, sizeof ie_transition));
	uint8_t bad[32]; memcpy(bad, ie_psk, sizeof ie_psk); bad[7] = 2; assert(!cas_wpa_select(&w, bad, sizeof ie_psk));   // TKIP group
	memcpy(bad, ie_psk, sizeof ie_psk); bad[19] = 8; assert(!cas_wpa_select(&w, bad, sizeof ie_psk));                    // SAE only
	memcpy(bad, ie_psk, sizeof ie_psk); bad[20] = 0x40; assert(!cas_wpa_select(&w, bad, sizeof ie_psk));                 // MFPR
	memcpy(bad, ie_psk, sizeof ie_psk); bad[13] = 2; assert(!cas_wpa_select(&w, bad, sizeof ie_psk));                    // TKIP pairwise
	assert(!cas_wpa_select(&w, ie_psk, sizeof ie_psk - 1));
	for (size_t k = 0; k < sizeof ie_psk; ++k) {memcpy(bad, ie_psk, sizeof ie_psk); bad[1] = (uint8_t)k; (void)cas_wpa_select(&w, bad, k + 2);}

	// The 4-way handshake.
	struct ap ap; memset(&ap, 0, sizeof ap);
	nw_pbkdf2_sha1("correct horse", 13, (const uint8_t *)"example", 7, 4096, ap.pmk, 32);
	hex("cc11223344aa", ap.addr, 6); hex("02ca5a000001", ap.sta, 6); memcpy(ap.ie, ie_psk, sizeof ie_psk); ap.ie_len = sizeof ie_psk;
	for (int i = 0; i < 32; ++i) ap.anonce[i] = (uint8_t)(0x40 + i);
	for (int i = 0; i < 16; ++i) ap.gtk[i] = (uint8_t)(0x90 + i);
	memset(&w, 0, sizeof w); memcpy(w.pmk, ap.pmk, 32); memcpy(w.own, ap.sta, 6); memcpy(w.ap, ap.addr, 6);
	assert(cas_wpa_select(&w, ie_psk, sizeof ie_psk)); cas_wpa_reset(&w);
	uint8_t snonce[32], snonce2[32]; for (int i = 0; i < 32; ++i) {snonce[i] = (uint8_t)(0xa0 + i); snonce2[i] = (uint8_t)i;}

	ap.counter = 1;
	n = ap_frame(&ap, 0x008a, ap.anonce, 0, 0, 0, false, f);
	assert(cas_wpa_rx(&w, f, n, snonce, out, sizeof out, &out_len) == CAS_WPA_MSG2);
	assert(out[1] == 3 && out[4] == 2 && out[5] == 0x01 && out[6] == 0x0a && !memcmp(out + 17, snonce, 32));
	assert(out_len == 99 + 22 && out[98] == 22 && !memcmp(out + 99, ours, 22) && (out[2] << 8 | out[3]) == (int)out_len - 4);
	assert(!memcmp(out + 9, f + 9, 8));
	ap_ptk(&ap, out + 17); assert(mic_ok(ap.ptk, out, out_len));
	// A repeated message 1 keeps the SNonce.
	ap.counter = 2; n = ap_frame(&ap, 0x008a, ap.anonce, 0, 0, 0, false, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_MSG2 && !memcmp(out + 17, snonce, 32));
	assert(mic_ok(ap.ptk, out, out_len));

	// Message 3 with a different RSN element: refused.
	uint8_t data[256], rsc[6] = {5, 4, 3, 2, 1, 0};
	struct ap other = ap; memcpy(other.ie, ie_transition, sizeof ie_transition); other.ie_len = sizeof ie_transition;
	ap.counter = 3; other.counter = 3;
	n = key_data(&other, 1, ap.gtk, true, data); n = ap_frame(&ap, 0x13ca, ap.anonce, rsc, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_BAD_FRAME && !w.installed);
	// A changed ANonce: refused.
	uint8_t anonce2[32]; memcpy(anonce2, ap.anonce, 32); anonce2[0] ^= 1;
	ap.counter = 3; n = key_data(&ap, 1, ap.gtk, true, data); n = ap_frame(&ap, 0x13ca, anonce2, rsc, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_BAD_FRAME);
	// Message 3 signed with another passphrase's PTK: the MIC fails.
	struct ap wrong = ap; nw_pbkdf2_sha1("wrong horse", 11, (const uint8_t *)"example", 7, 4096, wrong.pmk, 32); ap_ptk(&wrong, snonce);
	n = key_data(&wrong, 1, ap.gtk, true, data); n = ap_frame(&wrong, 0x13ca, ap.anonce, rsc, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_BAD_MIC);
	// A replayed counter: ignored.
	ap.counter = 1; n = key_data(&ap, 1, ap.gtk, true, data); n = ap_frame(&ap, 0x13ca, ap.anonce, rsc, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_IGNORED);
	// Message 3: message 4, the GTK and its RSC.
	ap.counter = 3; n = key_data(&ap, 1, ap.gtk, true, data); n = ap_frame(&ap, 0x13ca, ap.anonce, rsc, data, n, true, f);
	for (size_t k = 0; k < n; ++k) {size_t ol; struct cas_wpa c = w; (void)cas_wpa_rx(&c, f, k, snonce2, out, sizeof out, &ol);}
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_MSG4);
	assert(out_len == 99 && out[5] == 0x03 && out[6] == 0x0a && !memcmp(out + 9, f + 9, 8) && mic_ok(ap.ptk, out, out_len));
	assert(!memcmp(w.ptk + 32, ap.ptk + 32, 16) && w.gtk_idx == 1 && !memcmp(w.gtk, ap.gtk, 16) && !memcmp(w.gtk_rsc, rsc, 6));
	w.installed = true;
	// The same message 3 again (message 4 lost): answered, nothing installed.
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_IGNORED);
	ap.counter = 4; n = key_data(&ap, 1, ap.gtk, true, data); n = ap_frame(&ap, 0x13ca, ap.anonce, rsc, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_MSG4_AGAIN && mic_ok(ap.ptk, out, out_len));
	// A new message 1 once the keys are in: not handled (no PTK rekey).
	ap.counter = 5; n = ap_frame(&ap, 0x008a, ap.anonce, 0, 0, 0, false, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_IGNORED);

	// Group rekey.
	for (int i = 0; i < 16; ++i) gtk2[i] = (uint8_t)(0xc0 + i);
	uint8_t rsc2[6] = {9, 0, 0, 0, 0, 0};
	ap.counter = 6; n = key_data(&ap, 2, gtk2, false, data); n = ap_frame(&ap, 0x1382, 0, rsc2, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_GROUP);
	assert(out_len == 99 && out[5] == 0x03 && out[6] == 0x02 && mic_ok(ap.ptk, out, out_len));
	assert(w.gtk_idx == 2 && !memcmp(w.gtk, gtk2, 16) && !memcmp(w.gtk_rsc, rsc2, 6));
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_IGNORED);                 // same counter
	ap.counter = 7; n = key_data(&ap, 2, gtk2, false, data); n = ap_frame(&ap, 0x1382, 0, rsc2, data, n, true, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_GROUP_AGAIN);
	// A group frame with a bad wrap: refused.
	ap.counter = 8; n = key_data(&ap, 1, ap.gtk, false, data); n = ap_frame(&ap, 0x1382, 0, rsc2, data, n, true, f);
	f[99] ^= 1; sign(ap.ptk, f, n);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_BAD_FRAME);
	// Frames that are not key frames, or not for the station.
	f[1] = 0; assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_IGNORED);
	ap.counter = 9; n = ap_frame(&ap, 0x010a, ap.anonce, 0, 0, 0, false, f);
	assert(cas_wpa_rx(&w, f, n, snonce2, out, sizeof out, &out_len) == CAS_WPA_IGNORED);                 // no ACK bit
	srand(1);
	for (int i = 0; i < 20000; ++i) {
		size_t k = (size_t)(rand() % 400); for (size_t j = 0; j < k; ++j) f[j] = (uint8_t)rand();
		if (k > 4) {f[1] = 3; f[4] = 2; f[6] = (uint8_t)((f[6] & ~7) | 2);}
		struct cas_wpa c = w; (void)cas_wpa_rx(&c, f, k, snonce2, out, sizeof out, &out_len);
	}
	puts("PASS WifiWpa: known answers, RSN element choice, 4-way and group handshakes, replays, wrong passphrase, fuzz");
	return 0;
}
'''


def main():
    module = module_root()
    with tempfile.TemporaryDirectory() as tmp:
        test = Path(tmp) / 'test.c'
        test.write_text(TEST)
        binary = Path(tmp) / 'test'
        subprocess.run(['clang', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        '-fno-sanitize-recover=all', '-I', str(ROOT / 'package'), '-I', str(module / 'src'), str(test),
                        str(ROOT / 'package/WifiWpa.c'), str(module / 'src/nw_crypto.c'), '-o', str(binary)], check=True)
        sys.exit(subprocess.run([str(binary)]).returncode)


main()
