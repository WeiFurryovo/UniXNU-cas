// See WifiWpa.h. Frame layout (802.11-2016 12.7.2): EAPOL header (version, type 3, body length) and the key descriptor: type 2
// (RSN), key information, key length, replay counter, nonce, IV, RSC, reserved, MIC, key data length, key data.
#include "WifiWpa.h"
#include "nw_crypto.h"

extern void *memcpy(void *, const void *, size_t);
extern void *memset(void *, int, size_t);
extern int memcmp(const void *, const void *, size_t);

enum {
	kInfoVersion = 7, kInfoPairwise = 0x0008, kInfoAck = 0x0080, kInfoMic = 0x0100, kInfoSecure = 0x0200,
	kInfoEncrypted = 0x1000,
	kHeader = 99,                                      // EAPOL header and the key descriptor up to its key data
	kOffInfo = 5, kOffReplay = 9, kOffNonce = 17, kOffRsc = 65, kOffMic = 81, kOffDataLen = 97,
	kMfpRequired = 0x0040,
};

static uint32_t be16(const uint8_t *p) {return (uint32_t)p[0] << 8 | p[1];}
static uint64_t be64(const uint8_t *p) {uint64_t v = 0; for (int i = 0; i < 8; ++i) v = v << 8 | p[i]; return v;}
static uint32_t suite(const uint8_t *p) {return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];}
static void put_suite(uint8_t *p, uint32_t s) {p[0] = (uint8_t)(s >> 24); p[1] = (uint8_t)(s >> 16); p[2] = (uint8_t)(s >> 8); p[3] = (uint8_t)s;}

bool cas_wpa_select(struct cas_wpa *w, const uint8_t *ap_ie, size_t n) {
	// id 48, length, version 1, group suite, pairwise count and suites, AKM count and suites, then optional capabilities.
	if (n < 8 || n > kWpaIeMax || ap_ie[0] != 48 || ap_ie[1] + 2u != n || ap_ie[2] != 1 || ap_ie[3] != 0) return false;
	const uint8_t *p = ap_ie + 4, *end = ap_ie + n;
	if (suite(p) != kWpaCipherCcmp) return false;
	p += 4;
	bool ccmp = false, psk = false;
	if (end - p < 2) return false;
	unsigned count = p[0] | p[1] << 8;
	p += 2;
	if ((size_t)(end - p) < 4u * count) return false;
	for (unsigned i = 0; i < count; ++i, p += 4) ccmp |= suite(p) == kWpaCipherCcmp;
	if (end - p < 2) return false;
	count = p[0] | p[1] << 8;
	p += 2;
	if ((size_t)(end - p) < 4u * count) return false;
	for (unsigned i = 0; i < count; ++i, p += 4) psk |= suite(p) == kWpaAkmPsk;
	const unsigned caps = end - p >= 2 ? (unsigned)(p[0] | p[1] << 8) : 0;
	if (!ccmp || !psk || (caps & kMfpRequired)) return false;
	static const uint8_t head[] = {48, 20, 1, 0};
	uint8_t *o = w->ie;
	memcpy(o, head, 4);
	put_suite(o + 4, kWpaCipherCcmp);
	o[8] = 1; o[9] = 0; put_suite(o + 10, kWpaCipherCcmp);
	o[14] = 1; o[15] = 0; put_suite(o + 16, kWpaAkmPsk);
	o[20] = 0; o[21] = 0;                              // capabilities: no management frame protection, no PTKSA replay counters
	w->ie_len = 22;
	memcpy(w->ap_ie, ap_ie, n);
	w->ap_ie_len = n;
	return true;
}

void cas_wpa_reset(struct cas_wpa *w) {
	memset(w->anonce, 0, sizeof w->anonce); memset(w->snonce, 0, sizeof w->snonce); memset(w->ptk, 0, sizeof w->ptk);
	memset(w->gtk, 0, sizeof w->gtk); memset(w->gtk_rsc, 0, sizeof w->gtk_rsc);
	w->replay = 0; w->gtk_idx = 0;
	w->have_replay = w->ptk_ready = w->installed = false;
}

static void derive_ptk(struct cas_wpa *w) {
	uint8_t data[76];
	const bool own_low = memcmp(w->own, w->ap, 6) < 0;
	memcpy(data, own_low ? w->own : w->ap, 6); memcpy(data + 6, own_low ? w->ap : w->own, 6);
	const bool s_low = memcmp(w->snonce, w->anonce, 32) < 0;
	memcpy(data + 12, s_low ? w->snonce : w->anonce, 32); memcpy(data + 44, s_low ? w->anonce : w->snonce, 32);
	nw_prf(w->pmk, 32, "Pairwise key expansion", data, sizeof data, w->ptk, 384);
	memset(data, 0, sizeof data);
	w->ptk_ready = true;
}

static void mic(const uint8_t kck[16], const uint8_t *frame, size_t n, uint8_t out[16]) {
	uint8_t h[20];
	nw_hmac_sha1(kck, 16, frame, n, h);
	memcpy(out, h, 16);
	memset(h, 0, sizeof h);
}

// A reply: no nonce unless given, no key data unless given; signed with the KCK.
static size_t reply(const struct cas_wpa *w, const uint8_t *request, unsigned info, const uint8_t *nonce, const uint8_t *data,
    size_t data_len, uint8_t *out) {
	const size_t n = kHeader + data_len, body = n - 4;
	memset(out, 0, kHeader);
	out[0] = 1;                                        // EAPOL version 1, as wpa_supplicant sends by default
	out[1] = 3; out[2] = (uint8_t)(body >> 8); out[3] = (uint8_t)body;
	out[4] = 2;
	out[kOffInfo] = (uint8_t)(info >> 8); out[kOffInfo + 1] = (uint8_t)info;
	memcpy(out + kOffReplay, request + kOffReplay, 8);
	if (nonce) memcpy(out + kOffNonce, nonce, 32);
	out[kOffDataLen] = (uint8_t)(data_len >> 8); out[kOffDataLen + 1] = (uint8_t)data_len;
	if (data_len) memcpy(out + kHeader, data, data_len);
	mic(w->ptk, out, n, out + kOffMic);
	return n;
}

// The GTK KDE (dd, length, 00-0f-ac, type 1, key id, reserved, GTK) and, if wanted, the RSN element of unwrapped key data.
static bool parse_key_data(const uint8_t *p, size_t n, const uint8_t **gtk, size_t *gtk_len, uint32_t *gtk_idx,
    const uint8_t **rsn, size_t *rsn_len) {
	*gtk = 0; *rsn = 0;
	for (size_t i = 0; i + 2 <= n;) {
		const uint8_t t = p[i], l = p[i + 1];
		if (t == 0xdd && l == 0) break;                // padding
		if (i + 2 + l > n) return false;
		if (t == 48 && !*rsn) {*rsn = p + i; *rsn_len = 2u + l;}
		if (t == 0xdd && l >= 6 && p[i + 2] == 0x00 && p[i + 3] == 0x0f && p[i + 4] == 0xac && p[i + 5] == 1) {
			*gtk_idx = p[i + 6] & 3; *gtk = p + i + 8; *gtk_len = l - 6u;
		}
		i += 2u + l;
	}
	return true;
}

enum cas_wpa_result cas_wpa_rx(struct cas_wpa *w, const uint8_t *frame, size_t n, const uint8_t snonce[32], uint8_t *out,
    size_t cap, size_t *out_len) {
	*out_len = 0;
	if (n < kHeader || frame[1] != 3 || frame[4] != 2) return CAS_WPA_IGNORED;
	const size_t total = 4 + be16(frame + 2), data_len = be16(frame + kOffDataLen);
	if (total > n || total < kHeader + data_len || cap < kHeader + kWpaIeMax || total > 1024) return CAS_WPA_BAD_FRAME;
	const unsigned info = be16(frame + kOffInfo);
	if ((info & kInfoVersion) != 2) return CAS_WPA_BAD_FRAME;
	const bool pairwise = info & kInfoPairwise, ack = info & kInfoAck, signed_frame = info & kInfoMic;
	const uint64_t counter = be64(frame + kOffReplay);
	if (!ack) return CAS_WPA_IGNORED;                  // only the authenticator's frames ask for an answer

	if (pairwise && !signed_frame) {                   // message 1: the access point's nonce
		if (w->have_replay && counter < w->replay) return CAS_WPA_IGNORED;
		if (w->installed) return CAS_WPA_IGNORED;      // a new 4-way handshake (rekey) is not handled: stay on the keys
		// A repeated message 1 with the same nonce keeps the SNonce (and so the PTK) message 2 already went out with.
		if (!w->ptk_ready || memcmp(w->anonce, frame + kOffNonce, 32)) {
			memcpy(w->anonce, frame + kOffNonce, 32);
			memcpy(w->snonce, snonce, 32);
			derive_ptk(w);
		}
		w->replay = counter; w->have_replay = true;
		*out_len = reply(w, frame, 2 | kInfoPairwise | kInfoMic, w->snonce, w->ie, w->ie_len, out);
		return CAS_WPA_MSG2;
	}
	if (!signed_frame || !w->ptk_ready) return CAS_WPA_IGNORED;
	uint8_t copy[1024], want[16];
	memcpy(copy, frame, total);
	memset(copy + kOffMic, 0, 16);
	mic(w->ptk, copy, total, want);
	const bool good = !memcmp(want, frame + kOffMic, 16);
	memset(copy, 0, total);
	if (!good) return CAS_WPA_BAD_MIC;
	// Message 3 may repeat message 1's counter (some authenticators do); everything else has to move the counter on.
	if (w->have_replay && (counter < w->replay || (counter == w->replay && (w->installed || !pairwise)))) return CAS_WPA_IGNORED;

	uint8_t plain[512];
	const uint8_t *key_data = frame + kHeader;
	size_t key_len = data_len;
	if (info & kInfoEncrypted) {
		if (data_len < 16 || data_len % 8 || data_len - 8 > sizeof plain) return CAS_WPA_BAD_FRAME;
		if (nw_aes_unwrap(w->ptk + 16, frame + kHeader, data_len, plain)) return CAS_WPA_BAD_FRAME;
		key_data = plain; key_len = data_len - 8;
	} else if (data_len) {
		return CAS_WPA_BAD_FRAME;                      // RSN key data with a GTK is always wrapped
	}
	const uint8_t *gtk, *rsn;
	size_t gtk_len = 0, rsn_len = 0;
	uint32_t gtk_idx = 0;
	enum cas_wpa_result result = CAS_WPA_BAD_FRAME;
	if (!parse_key_data(key_data, key_len, &gtk, &gtk_len, &gtk_idx, &rsn, &rsn_len) || !gtk || gtk_len != 16 || !gtk_idx) goto done;

	if (pairwise) {                                    // message 3: install
		if (memcmp(w->anonce, frame + kOffNonce, 32)) goto done;
		if (!rsn || rsn_len != w->ap_ie_len || memcmp(rsn, w->ap_ie, rsn_len)) goto done;
		w->replay = counter; w->have_replay = true;
		*out_len = reply(w, frame, 2 | kInfoPairwise | kInfoMic | kInfoSecure, 0, 0, 0, out);
		if (w->installed) {result = CAS_WPA_MSG4_AGAIN; goto done;}
		memcpy(w->gtk, gtk, 16); w->gtk_idx = gtk_idx; memcpy(w->gtk_rsc, frame + kOffRsc, 6);
		result = CAS_WPA_MSG4;
		goto done;
	}
	// group message 1: a new GTK
	if (!w->installed) goto done;
	w->replay = counter;
	*out_len = reply(w, frame, 2 | kInfoMic | kInfoSecure, 0, 0, 0, out);
	if (gtk_idx == w->gtk_idx && !memcmp(gtk, w->gtk, 16)) {result = CAS_WPA_GROUP_AGAIN; goto done;}
	memcpy(w->gtk, gtk, 16); w->gtk_idx = gtk_idx; memcpy(w->gtk_rsc, frame + kOffRsc, 6);
	result = CAS_WPA_GROUP;
done:
	memset(plain, 0, sizeof plain);
	return result;
}
