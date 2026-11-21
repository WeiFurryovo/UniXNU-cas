// The station side of WPA2-Personal (IEEE 802.11-2016 12.7): the RSN element it asks for, the 4-way handshake and the group key
// handshake, CCMP only (key descriptor version 2, HMAC-SHA1 MIC, AES key wrap). No I/O: WifiAth11k.c moves the frames over the
// Wi-Fi module's control session and installs the keys. The primitives are the module's src/nw_crypto.c.
#ifndef CAS_WIFI_WPA_H
#define CAS_WIFI_WPA_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {kWpaIeMax = 64};
struct cas_wpa {
	uint8_t pmk[32], own[6], ap[6];
	uint8_t ie[kWpaIeMax];           // the RSN element this station sends in its association request and message 2
	uint8_t ap_ie[kWpaIeMax];        // the access point's, from its beacon; message 3 has to carry the same bytes
	size_t ie_len, ap_ie_len;
	uint8_t anonce[32], snonce[32], ptk[48];   // PTK: KCK 0..15, KEK 16..31, TK 32..47
	uint64_t replay;
	bool have_replay, ptk_ready, installed;
	uint8_t gtk[16], gtk_rsc[6];
	uint32_t gtk_idx;
};
enum cas_wpa_result {
	CAS_WPA_IGNORED,      // not a key frame of this handshake, or a replay: nothing to send
	CAS_WPA_MSG2,         // out holds message 2: send it unencrypted
	CAS_WPA_MSG4,         // out holds message 4: send it unencrypted, then install TK (ptk + 32) and the GTK and set installed
	CAS_WPA_MSG4_AGAIN,   // a repeated message 3: send message 4 again, install nothing (the keys are in)
	CAS_WPA_GROUP,        // out holds group message 2: send it encrypted, then install the new GTK
	CAS_WPA_GROUP_AGAIN,  // the GTK already installed: send group message 2, install nothing
	CAS_WPA_BAD_MIC,      // the frame failed its MIC: with message 3, a wrong passphrase
	CAS_WPA_BAD_FRAME,    // malformed, the nonce changed, the RSN element differs from the beacon's, or no GTK
};
enum {kWpaCipherCcmp = 0x000fac04, kWpaAkmPsk = 0x000fac02};

// Takes the access point's RSN element (with its id and length bytes). True if it offers CCMP pairwise, CCMP group and PSK
// without requiring management frame protection; then w->ie is this station's element and w->ap_ie a copy of the AP's.
bool cas_wpa_select(struct cas_wpa *w, const uint8_t *ap_ie, size_t n);
// Starts a handshake with the access point at w->ap: forgets the nonces, keys and replay counter.
void cas_wpa_reset(struct cas_wpa *w);
// One received EAPOL frame, from its version byte. snonce: 32 fresh random bytes (used only for a new message 1).
enum cas_wpa_result cas_wpa_rx(struct cas_wpa *w, const uint8_t *frame, size_t n, const uint8_t snonce[32], uint8_t *out,
    size_t cap, size_t *out_len);
#endif
