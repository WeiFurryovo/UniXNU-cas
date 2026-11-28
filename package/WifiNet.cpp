// SPDX-License-Identifier: BSD-2-Clause-Patent
// The WiFi module's network side: the Ethernet interface the system routes through, the registry entries by which the wireless daemon and
// the network configuration find a wireless interface, and the Apple80211 requests (ioctls on that interface) the daemon uses to scan,
// join and read state. Nothing here talks to the radio: it calls the module's station interface (nw_abi.h) and turns what it answers into
// the structures the system's wireless framework reads.
//
// Layouts below are those the framework reads and writes; where a field's meaning is not known it is left zero. Every request is written
// to the log (type, direction, length) and a request that is not handled is refused, so which ones the framework needs shows in the log.
//
// cas: UniXNU-sheng@08cde20 package/WifiNet.cpp (iPadOS 17.7.11, the 592-byte association request), under the ath11k board
// (WifiAth11k.c), which starts it with cas-wifi-net=1 once the radio is registered and serves the joins it asks for over the
// module's control session. Its log lines go to the board's (cas_wifi_logf). Changes: no join.txt (cas-wifi-join is the
// board's), no input-thread kicks, and two things for the first tests:
//  - cas-wifi-net-filter (default 1): only ARP, DHCP (UDP 67/68) and ICMP leave the interface; everything else the system
//    sends (once it has an address, every service goes online) is dropped and counted. 0 lets everything out.
//  - cas-wifi-ping=<n> (default 4): once en0 has an IPv4 address, n ICMP echo requests to the router the DHCP server named,
//    one a second, through a kernel ICMP datagram socket; their round trips go to the log. 0: none.
//  - cas-wifi-net-names=1 (default 0): the first DNS names looked up and TLS server names opened go to the log.
//  - cas-wifi-route=1 (default 0): from 30 s after en0 has an address, every 30 s an unscoped IPv4 default route
//    through the router the DHCP server named, if there is none (a path naming no interface, as Safari's, needs one).
// Steps (the board's): 37 en0 attached and the registry entries published, 38 en0 has an IPv4 address, 39 the router
// answered a ping, 40 a host outside the private ranges accepted a TCP connection (its SYN-ACK came in: with the filter off, the
// system is online); -37 the interface was not made, -39 no ping answered.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOUserClient.h>
#include <libkern/OSAtomic.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSerialize.h>
#include <sys/kern_event.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net/if_ether.h>
#include <net/kpi_interface.h>
extern "C" {
#include <net/init.h>
}
extern "C" {
#include <net/bpf.h>
}
#include <net/if_types.h>
#include <netinet/in.h>
#include <net/route.h>
#include <sys/mbuf.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <sys/systm.h>
#include <stdarg.h>
#include "nw_abi.h"

#include <sys/kpi_socket.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

extern "C" void cas_wifi_logf(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));   // WifiAth11k.c
extern "C" void cas_wifi_report_step(int step);                                                       // WifiAth11k.c
extern "C" volatile uint32_t cas_wifi_user_requests;   // WifiAth11k.c: the wireless daemon joined, left or switched the radio
extern "C" void cas_wifi_net_static_init(void) __asm__("__GLOBAL__sub_I_WifiNet.cpp");
extern kmod_info_t g_kernel_kmod_info;

#define SIOCSA80211 0x802869c8UL   // _IOW('i', 200, struct apple80211req)
#define SIOCGA80211 0xc02869c9UL   // _IOWR('i', 201, struct apple80211req)

// (the header declares it without C linkage; the symbol is the C one)
extern "C" int cas_kev_post(struct kev_msg *) __asm__("_kev_post_msg");

namespace {

struct apple80211req {
  char req_if_name[16];
  int32_t req_type;
  int32_t req_val;
  uint32_t req_len;
  user_addr_t req_data __attribute__((aligned(8)));
};

// request types
enum {
  kSsid = 1, kAuthType = 2, kCipherKey = 3, kChannel = 4, kPowerSave = 5, kTxPower = 7, kRate = 8, kBssid = 9, kScanReq = 10, kScanResult = 11,
  kCardCaps = 12, kState = 13, kPhyMode = 14, kOpMode = 15, kRssi = 16, kNoise = 17, kPower = 19, kAssociate = 20, kAssociateResult = 21,
  kDisassociate = 22, kSupportedChannels = 27, kLocale = 28, kDeauth = 29, kDriverVersion = 43, kHardwareVersion = 44, kCountryCode = 51,
  kRadioInfo = 54, kScanReqMultiple = 86, kScanCacheClear = 90, kCurrentNetwork = 103, kChannelsInfo = 207, kHwSupportedChannels = 254,
};
// events
enum { kEvPowerChanged = 1, kEvSsidChanged = 2, kEvBssidChanged = 3, kEvLinkChanged = 4, kEvAssocDone = 9, kEvScanDone = 10 };
// results of an association, as the framework numbers them
enum { kAssocOk = 1, kAssocFailed = 2, kAssocTimeout = 9, kAssocBadKey = 21 };

struct channel { uint32_t version, channel, flags; };
struct channels_list { uint32_t version, count; channel list[401]; uint32_t unused; };           // 4824 bytes
struct scan_result {                                                                              // 1164 bytes
  uint32_t version; channel ch; uint16_t noise_known; int16_t noise, snr, rssi; uint16_t beacon_interval, capability; uint8_t bssid[6];
  uint8_t rate_count, unused0; uint32_t rates[15]; uint8_t ssid_length, ssid[32], unused1[3]; uint32_t age_ms; uint8_t flags, unused2;
  uint16_t elements_length; uint8_t elements[1024];
};
struct assoc_request {                                                                            // 592 bytes
  uint32_t version; uint16_t mode, auth_lower, auth_upper, unused0; uint32_t ssid_length; uint8_t ssid[32]; uint8_t bssid[6], unused1[2];
  uint32_t key_version, key_length, key_cipher; uint16_t key_flags, key_index; uint8_t key[64]; uint8_t rest[0x250 - 0x88];
};
struct link_event { uint8_t down, unused0[3]; int32_t rssi; uint16_t snr, noise; uint8_t unused1[4]; uint8_t involuntary, unused2[3]; uint32_t reason, subreason; uint8_t unused3[4]; };
static_assert(sizeof(scan_result) == 1164 && __builtin_offsetof(scan_result, ssid_length) == 0x60 && __builtin_offsetof(scan_result, age_ms) == 0x84 &&
              __builtin_offsetof(scan_result, elements) == 0x8c, "scan result layout");
static_assert(sizeof(assoc_request) == 592 && __builtin_offsetof(assoc_request, key) == 0x48, "association layout");
static_assert(sizeof(channels_list) == 4824, "channel list layout");
static_assert(sizeof(link_event) == 32, "link event layout");

ifnet_t gIf;
uint8_t gMac[6];
bool gPower = true;
bool gKeyed;   // the last join used a passphrase
uint32_t gRxFrames, gRxErrors; int gRxLastError;
uint32_t gRxNoBuffer, gRxChains, gRxLongest;   // frames dropped for want of a buffer, frames that took a chain, the longest frame
uint32_t gFilter = 1, gPings = 4, gNames;        // cas-wifi-net-filter, cas-wifi-ping, cas-wifi-net-names
uint32_t gDefaultRoute;                          // cas-wifi-route
struct { uint32_t ip6, tcp, udp, other, shown; } gDropped;   // what the filter kept in
uint8_t gRouter[4];                              // the router of the last DHCP acknowledgement
int gAssocResult = kAssocOk;
unsigned gScanCursor, gScanning;
uint32_t gLogged[256 / 32];
// en0 is made at boot (net_init_run), long before the radio: the system's network configuration and wireless daemon look for their
// interfaces when they start. Until WifiAth11k.c has the module running (cas_wifi_net_start), nothing here calls it: the radio
// reads as idle with no networks, scans end at once and empty, joins fail and frames are not sent.
bool gReady;
bool ready() { return __atomic_load_n(&gReady, __ATOMIC_ACQUIRE); }
void sta(nw_wifi_status &st) {
  if (ready()) { nw_wifi_status_get(&st); return; }
  memset(&st, 0, sizeof st); st.state = NW_STA_IDLE; memcpy(st.mac, gMac, 6);
}
int bss_count() { return ready() ? nw_wifi_bss_count() : 0; }
void leave() { if (ready()) nw_wifi_disconnect(); }
// The wireless daemon asked to join, leave or switch the radio off: cas-wifi-join's unattended join steps aside. What it asks before the
// radio is up (it starts long before) changes nothing and does not count.
void note_user_request() { if (ready()) cas_wifi_user_requests = cas_wifi_user_requests + 1; }
uint32_t gEarlyDrops;   // frames the stack sent before the radio was up

void log(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void log(int level, const char *fmt, ...) {
  char line[160]; va_list ap; va_start(ap, fmt); vsnprintf(line, sizeof line, fmt, ap); va_end(ap);
  cas_wifi_logf(level, "%s", line);
}

// ---- events to the framework: class IEEE 802.11 (6), subclass 1, data starting with the interface name ----
void post_event(uint32_t code, const void *payload, size_t length) {
  uint8_t data[128]; if (length > sizeof data - 16) length = sizeof data - 16;
  memset(data, 0, 16); snprintf(reinterpret_cast<char *>(data), 16, "en0"); if (length) memcpy(data + 16, payload, length);
  struct kev_msg msg; memset(&msg, 0, sizeof msg);
  msg.vendor_code = KEV_VENDOR_APPLE; msg.kev_class = 6; msg.kev_subclass = 1; msg.event_code = code;
  msg.dv[0].data_length = static_cast<uint32_t>(16 + length); msg.dv[0].data_ptr = data;
  cas_kev_post(&msg);
}
// link state for the network configuration: the interface's flags and the stack's own link events
void post_link(bool up) {
  if (!gIf) return;
  ifnet_set_flags(gIf, up ? IFF_RUNNING : 0, IFF_RUNNING);
  struct { struct net_event_data data; } payload; memset(&payload, 0, sizeof payload);
  payload.data.if_family = IFNET_FAMILY_ETHERNET; payload.data.if_unit = 0; snprintf(payload.data.if_name, sizeof payload.data.if_name, "en");
  struct kev_msg msg; memset(&msg, 0, sizeof msg);
  msg.vendor_code = KEV_VENDOR_APPLE; msg.kev_class = KEV_NETWORK_CLASS; msg.kev_subclass = KEV_DL_SUBCLASS; msg.event_code = up ? KEV_DL_LINK_ON : KEV_DL_LINK_OFF;
  msg.dv[0].data_length = sizeof payload; msg.dv[0].data_ptr = &payload;
  cas_kev_post(&msg);
}

// ---- what the module tells us ----
void on_scan_done() { __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE); gScanCursor = 0; post_event(kEvScanDone, nullptr, 0); }
// A scan answered from the cache finishes after the time a short scan takes: answered at once, the daemon asks again straight away.
thread_call_t gCachedScan;
void cached_scan_done(thread_call_param_t, thread_call_param_t) { on_scan_done(); }
void on_connect_done(int result) {
  gAssocResult = result == NW_RES_OK ? kAssocOk : result == NW_RES_BAD_KEY ? kAssocBadKey : result == NW_RES_TIMEOUT ? kAssocTimeout : kAssocFailed;
  log(6, "wifi-net: join finished: module result %d", result);
  if (result == NW_RES_OK) { post_link(true); }
  post_event(kEvAssocDone, nullptr, 0);
  if (result == NW_RES_OK) {
    post_event(kEvSsidChanged, nullptr, 0); post_event(kEvBssidChanged, nullptr, 0);
    nw_wifi_status st; sta(st);
    link_event ev; memset(&ev, 0, sizeof ev); ev.rssi = st.signal_dbm; ev.noise = static_cast<uint16_t>(-95); ev.snr = static_cast<uint16_t>(st.signal_dbm + 95);
    post_event(kEvLinkChanged, &ev, sizeof ev);
  }
}
void on_link_lost(int reason) {
  log(6, "wifi-net: link lost: reason %d", reason);
  post_link(false);
  link_event ev; memset(&ev, 0, sizeof ev); ev.down = 1; ev.involuntary = 1; ev.reason = static_cast<uint32_t>(reason);
  post_event(kEvLinkChanged, &ev, sizeof ev);
}
// What the address configuration exchanges, as it crosses the interface: DHCP messages (type, transaction, offered address) and ARP, the first
// ones of each direction, and per-kind counts for the traffic line (of IPv4: TCP, TCP to or from port 443, DNS over UDP 53).
struct Kinds { uint32_t arp, ip4, dhcp, ip6, other, tcp, https, dns; } gKindsIn, gKindsOut;
bool gOnline;   // a SYN-ACK came in from a public address (step 40, from trafficLog)
bool is_public(const uint8_t *a) {
  return !(a[0] == 0 || a[0] == 10 || a[0] == 127 || a[0] >= 224 || (a[0] == 169 && a[1] == 254) || (a[0] == 172 && (a[1] & 0xf0) == 16) ||
           (a[0] == 192 && a[1] == 168) || (a[0] == 100 && (a[1] & 0xc0) == 64));
}
// Which names the system looks up and which servers it opens TLS to, the first of each: a query or answer's name (labels of the question,
// no compression there), and the server name of an outgoing TLS ClientHello (RFC 8446 4.1.2, extension 0). Bounded by n throughout.
// Only with cas-wifi-net-names=1: the names say what the user visits.
bool dns_name(const uint8_t *m, size_t n, size_t at, char *out, size_t cap) {
  size_t o = 0;
  for (unsigned labels = 0; at < n && labels < 64; ++labels) {
    const unsigned l = m[at++];
    if (!l) { if (!o) out[o++] = '.'; out[o] = 0; return true; }
    if ((l & 0xc0) || at + l > n || o + l + 2 > cap) return false;
    if (o) out[o++] = '.';
    for (unsigned i = 0; i < l; ++i) { const uint8_t c = m[at + i]; out[o++] = c > 32 && c < 127 ? static_cast<char>(c) : '?'; }
    at += l;
  }
  return false;
}
void note_dns(const uint8_t *m, size_t n, bool out) {
  static unsigned shown[2]; char name[100];
  if (n < 17 || shown[out] >= 48 || !dns_name(m, n, 12, name, sizeof name)) return;
  shown[out]++;
  log(6, "wifi-net: dns %s id %02x%02x %s rcode %u answers %u", out ? "query" : "answer", m[0], m[1], name, m[3] & 15u, m[6] << 8 | m[7]);
}
void note_sni(const uint8_t *r, size_t n) {
  static unsigned shown; if (shown >= 48) return;
  // record header (5), handshake header (4), version (2), random (32), then session id, cipher suites, compression, extensions
  if (n < 44 || r[0] != 0x16 || r[5] != 1) return;
  size_t at = 43;
  if (at + 1 > n) return; at += 1 + r[at];
  if (at + 2 > n) return; at += 2 + (r[at] << 8 | r[at + 1]);
  if (at + 1 > n) return; at += 1 + r[at];
  if (at + 2 > n) return; const size_t end = at + 2 + (r[at] << 8 | r[at + 1]); at += 2;
  while (at + 4 <= n && at + 4 <= end) {
    const unsigned type = r[at] << 8 | r[at + 1], len = r[at + 2] << 8 | r[at + 3]; at += 4;
    if (at + len > n) return;
    if (type == 0 && len >= 5 && r[at + 2] == 0) {
      const unsigned l = r[at + 3] << 8 | r[at + 4];
      if (5 + l > len) return;
      char name[100]; size_t o = 0;
      for (unsigned i = 0; i < l && o + 1 < sizeof name; ++i) { const uint8_t c = r[at + 5 + i]; name[o++] = c > 32 && c < 127 ? static_cast<char>(c) : '?'; }
      name[o] = 0; shown++; log(6, "wifi-net: tls to %s", name); return;
    }
    at += len;
  }
}
void note_frame(const uint8_t *e, size_t n, bool out) {
  Kinds &k = out ? gKindsOut : gKindsIn; const unsigned type = n >= 14 ? (e[12] << 8 | e[13]) : 0; const char *dir = out ? "out" : "in";
  if (type == 0x0806) {
    k.arp++; static unsigned shown[2];
    if (n >= 42 && shown[out]++ < 12) log(6, "wifi-net: arp %s op %u %u.%u.%u.%u asks %u.%u.%u.%u", dir, e[21], e[28], e[29], e[30], e[31], e[38], e[39], e[40], e[41]);
    return; }
  if (type == 0x86dd) { k.ip6++; return; }
  if (type != 0x0800 || n < 34) { k.other++; return; }
  k.ip4++; const uint8_t *ip = e + 14; const unsigned ihl = (ip[0] & 15) * 4;
  if (ip[9] == 6 && n >= 14 + ihl + 14) {
    const uint8_t *tcp = ip + ihl; const unsigned sp = tcp[0] << 8 | tcp[1], dp = tcp[2] << 8 | tcp[3];
    k.tcp++; if (sp == 443 || dp == 443) k.https++;
    const size_t data = 14 + ihl + (tcp[12] >> 4) * 4u;
    if (gNames && out && dp == 443 && n > data) note_sni(e + data, n - data);
    if (!out && (tcp[13] & 0x12) == 0x12 && is_public(ip + 12)) __atomic_store_n(&gOnline, true, __ATOMIC_RELEASE);
    return;
  }
  if (ip[9] != 17 || n < 14 + ihl + 8) return;
  const uint8_t *udp = ip + ihl; const unsigned sp = udp[0] << 8 | udp[1], dp = udp[2] << 8 | udp[3];
  if (sp == 53 || dp == 53) { k.dns++; if (gNames) note_dns(udp + 8, n - (14 + ihl + 8), out); }
  if (!((sp == 67 || sp == 68) && (dp == 67 || dp == 68))) return;
  k.dhcp++; const uint8_t *b = udp + 8; const size_t bl = n - (b - e); unsigned msg = 0;
  for (size_t o = 240; bl >= 240 && o + 2 <= bl && b[o] != 255; o += b[o] ? 2 + b[o + 1] : 1) if (b[o] == 53 && o + 2 < bl) { msg = b[o + 2]; break; }
  static unsigned shown[2]; if (shown[out]++ < 24 && bl >= 240)
    log(6, "wifi-net: dhcp %s type %u xid %02x%02x%02x%02x flags %02x%02x to %02x:%02x:%02x:%02x:%02x:%02x yiaddr %u.%u.%u.%u", dir, msg, b[4], b[5], b[6], b[7], b[10], b[11],
        e[0], e[1], e[2], e[3], e[4], e[5], b[16], b[17], b[18], b[19]);
  // An offer or acknowledgement: the network settings the server hands out (mask, router, name servers, lease), to tell a server that
  // gives no IPv4 name server from a client that drops one.
  if (out || (msg != 2 && msg != 5)) return;
  char opts[124]; int at = 0;   // fits the 160-byte log line
  for (size_t o = 240; o + 2 <= bl && b[o] != 255 && at >= 0 && at < static_cast<int>(sizeof opts) - 24; o += b[o] ? 2 + b[o + 1] : 1) {
    if (!b[o]) continue;
    const unsigned code = b[o], len = b[o + 1]; const uint8_t *v = b + o + 2;
    if (o + 2 + len > bl) break;
    if (code == 3 && len >= 4 && msg == 5) memcpy(gRouter, v, 4);
    if ((code == 1 || code == 3 || code == 6 || code == 54) && len >= 4)
      for (unsigned i = 0; i + 4 <= len && at < static_cast<int>(sizeof opts) - 24; i += 4)
        at += snprintf(opts + at, sizeof opts - at, " %u=%u.%u.%u.%u", code, v[i], v[i + 1], v[i + 2], v[i + 3]);
    else if (code == 51 && len == 4) at += snprintf(opts + at, sizeof opts - at, " 51=%u", v[0] << 24 | v[1] << 16 | v[2] << 8 | v[3]);
    else at += snprintf(opts + at, sizeof opts - at, " %u", code);
  }
  log(6, "wifi-net: dhcp %s type %u options%s", dir, msg, opts);
}
void on_rx(const uint8_t *eth, size_t length) {
  if (!gIf || length < 14) return;
  note_frame(eth, length, false);
  // Two bytes ahead of the Ethernet header put the IP header on a 4-byte boundary. The packet may come back as a chain (a frame larger
  // than one cluster, or no large cluster free): each buffer gets only what fits in it. Setting the whole length on the first one (as
  // before) let the stack read past that buffer's end (i469: a data abort in m_copydata reading across a page).
  enum : size_t { Align = 2 };
  mbuf_t m = nullptr;
  if (mbuf_allocpacket(MBUF_DONTWAIT, length + Align, nullptr, &m) || !m) { gRxNoBuffer++; return; }
  if (length > gRxLongest) gRxLongest = static_cast<uint32_t>(length);
  if (mbuf_next(m)) gRxChains++;
  size_t done = 0; bool first = true;
  for (mbuf_t n = m; n; n = mbuf_next(n)) {
    size_t room = mbuf_maxlen(n) - mbuf_leadingspace(n);
    if (first) { if (room < Align + 14) break; mbuf_setdata(n, static_cast<uint8_t *>(mbuf_datastart(n)) + mbuf_leadingspace(n) + Align, 0); room -= Align; }
    const size_t take = length - done < room ? length - done : room;
    memcpy(mbuf_data(n), eth + done, take); mbuf_setlen(n, take); done += take; first = false;
  }
  if (done != length) { gRxNoBuffer++; mbuf_freem(m); return; }
  mbuf_pkthdr_setlen(m, length); mbuf_pkthdr_setrcvif(m, gIf);
  mbuf_pkthdr_setheader(m, mbuf_data(m)); mbuf_adj(m, 14);   // the stack wants the Ethernet header apart from the payload
  // The stack does not show received frames to packet filters; the driver does. The address configuration resolves the router's
  // hardware address with ARP through one, and without the answer it waits 60 s and publishes the service unresolved.
  bpf_tap_in(gIf, DLT_EN10MB, m, mbuf_pkthdr_header(m), 14);
  struct ifnet_stat_increment_param inc; memset(&inc, 0, sizeof inc); inc.packets_in = 1; inc.bytes_in = static_cast<uint32_t>(length);
  const errno_t e = ifnet_input(gIf, m, &inc);
  if (e) { gRxErrors++; gRxLastError = e; } else gRxFrames++;
}
const struct nw_wifi_events gEvents = { .scan_done = on_scan_done, .connect_done = on_connect_done, .link_lost = on_link_lost, .rx = on_rx };

// ---- the interface ----
// cas-wifi-net-filter: true for what may leave (ARP, DHCP, ICMP); the rest is counted by kind, the first 16 logged.
bool allowed(const uint8_t *e, size_t n) {
  if (!gFilter) return true;
  const unsigned type = e[12] << 8 | e[13];
  if (type == 0x0806) return true;
  unsigned proto = 0, port = 0;
  if (type == 0x0800 && n >= 34) {
    const uint8_t *ip = e + 14; const unsigned ihl = (ip[0] & 15) * 4; proto = ip[9];
    if (proto == 1) return true;
    if (proto == 17 && n >= 14 + ihl + 8) {
      const unsigned sp = ip[ihl] << 8 | ip[ihl + 1]; port = ip[ihl + 2] << 8 | ip[ihl + 3];
      if ((sp == 68 && port == 67) || (sp == 67 && port == 68)) return true;
    }
    if (proto == 6) gDropped.tcp++; else if (proto == 17) gDropped.udp++; else gDropped.other++;
  } else if (type == 0x86dd) gDropped.ip6++;
  else gDropped.other++;
  if (gDropped.shown < 16) { gDropped.shown++; log(6, "wifi-net: filter drops type %04x proto %u port %u (%zu bytes)", type, proto, port, n); }
  return false;
}

errno_t if_output(ifnet_t, mbuf_t m) {
  size_t length = mbuf_pkthdr_len(m);
  if (length >= 14 && length <= 2000) {
    uint8_t frame[2000]; mbuf_copydata(m, 0, length, frame);
    note_frame(frame, length, true);
    bpf_tap_out(gIf, DLT_EN10MB, m, nullptr, 0);
    if (!ready()) gEarlyDrops++;
    else if (!allowed(frame, length)) {}
    else if (nw_wifi_tx(frame, length)) log(6, "wifi-net: a frame was dropped (queue full)");
    else ifnet_stat_increment_out(gIf, 1, static_cast<uint32_t>(length), 0);
  }
  mbuf_freem(m);
  return 0;
}
void if_event_stub(ifnet_t, const struct kev_msg *) {}

// ---- Apple80211 ----
void fill_channel(channel &c, uint32_t mhz) {
  c.version = 1;
  if (mhz >= 4900) { c.channel = (mhz - 5000) / 5; c.flags = 0x2 | 0x10; } else { c.channel = mhz == 2484 ? 14 : (mhz - 2407) / 5; c.flags = 0x2 | 0x8; }
}
void fill_result(scan_result &r, const nw_bss_info &b) {
  memset(&r, 0, sizeof r); r.version = 1; fill_channel(r.ch, b.freq_mhz); r.noise_known = 1; r.noise = -95; r.rssi = b.signal_dbm; r.snr = b.signal_dbm + 95;
  r.beacon_interval = b.beacon_int; r.capability = b.caps; memcpy(r.bssid, b.bssid, 6); r.ssid_length = b.ssid_len; memcpy(r.ssid, b.ssid, 32);
  r.age_ms = b.age_ms; r.elements_length = b.ie_len > sizeof r.elements ? sizeof r.elements : b.ie_len; memcpy(r.elements, b.ie, r.elements_length);
  r.rate_count = 0;
}
int copy_out(const apple80211req &rq, const void *src, size_t size) {
  if (rq.req_len == 0 || !rq.req_data) return EINVAL;
  return copyout(src, rq.req_data, rq.req_len < size ? rq.req_len : size);
}
// A get that gives no buffer takes a single value in req_val; one with a buffer gets {version, value}.
int answer_value(apple80211req &rq, uint32_t value) {
  if (rq.req_len == 0 || !rq.req_data) { rq.req_val = static_cast<int32_t>(value); return 0; }
  const uint32_t w[2] = { 1, value }; return copyout(w, rq.req_data, rq.req_len < sizeof w ? rq.req_len : sizeof w);
}
// The raw bytes, their length in req_len.
int answer_bytes(apple80211req &rq, const void *src, uint32_t size) {
  if (!rq.req_data) return EINVAL;
  const uint32_t n = rq.req_len < size ? rq.req_len : size; rq.req_len = size; return copyout(src, rq.req_data, n);
}
int copy_in(const apple80211req &rq, void *dst, size_t size) {
  if (!rq.req_data) return EINVAL;
  memset(dst, 0, size);
  return copyin(rq.req_data, dst, rq.req_len < size ? rq.req_len : size);
}
unsigned gResultsShown;
// The regulatory country as the access points announce it (802.11d: the Country element, id 7, of the strongest network that has one), else "XX".
void country(char cc[3]) {
  cc[0] = 'X'; cc[1] = 'X'; cc[2] = 0; int best = -200; nw_bss_info b;
  for (int i = 0, n = bss_count(); i < n; ++i) {
    if (nw_wifi_bss_get(i, &b) || b.signal_dbm <= best) continue;
    for (unsigned o = 0; o + 2 <= b.ie_len && o + 2 + b.ie[o + 1] <= b.ie_len; o += 2 + b.ie[o + 1])
      if (b.ie[o] == 7 && b.ie[o + 1] >= 2 && b.ie[o + 2] >= 'A' && b.ie[o + 2] <= 'Z' && b.ie[o + 3] >= 'A' && b.ie[o + 3] <= 'Z') {
        cc[0] = static_cast<char>(b.ie[o + 2]); cc[1] = static_cast<char>(b.ie[o + 3]); best = b.signal_dbm; break; }
  }
}
// Whether the association is protected: the last join the daemon asked for had a key, or (cas-wifi-join's, which the daemon did not ask
// for) the joined network announces RSN (element 48). An open answer makes the captive network support rank the interface Never.
bool keyed(const nw_wifi_status &st) {
  if (gKeyed) return true;
  if (st.state < NW_STA_ASSOC) return false;
  nw_bss_info b; static unsigned told;
  const int n = bss_count();
  for (int i = 0; i < n; ++i) {
    if (nw_wifi_bss_get(i, &b) || memcmp(b.bssid, st.bssid, 6)) continue;
    for (unsigned o = 0; o + 2 <= b.ie_len && o + 2 + b.ie[o + 1] <= b.ie_len; o += 2 + b.ie[o + 1]) if (b.ie[o] == 48) return true;
    if (told++ < 2) log(6, "wifi-net: joined network: no RSN in %u bytes of elements", b.ie_len);
    return false;
  }
  if (told++ < 2) log(6, "wifi-net: joined network not among the %d networks", n);
  return false;
}
int map_state(unsigned s) { switch (s) { case NW_STA_SCANNING: return 1; case NW_STA_AUTH: return 2; case NW_STA_ASSOC: case NW_STA_KEYS: return 3; case NW_STA_UP: return 4; default: return 0; } }

int apple80211(bool set, apple80211req &rq) {
  nw_wifi_status st; sta(st);
  const int type = rq.req_type;
  // (not on the stack: the largest answer is 4824 bytes)
  union Out { uint8_t raw[5120]; channels_list chans; scan_result res; };
  Out *outp = static_cast<Out *>(IOMallocData(sizeof(Out)));
  if (!outp) return ENOMEM;
  memset(outp, 0, sizeof(Out));
  struct Free { Out *p; ~Free() { IOFreeData(p, sizeof(Out)); } } freeOut{outp};
  Out &out = *outp;
  uint32_t *w = reinterpret_cast<uint32_t *>(out.raw);
  if (set) {
    switch (type) {
    case kPower: { uint32_t in[6]; if (copy_in(rq, in, sizeof in)) return EFAULT; gPower = in[2] != 0; if (!gPower) note_user_request();   // switching it on changes nothing
      log(6, "wifi-net: power set %u", in[2]); if (!gPower) leave(); post_event(kEvPowerChanged, nullptr, 0); return 0; }
    case kScanReq: case kScanReqMultiple: {
      uint8_t buf[0x80]; if (copy_in(rq, buf, sizeof buf)) return EFAULT;
      uint32_t ssidLength; memcpy(&ssidLength, buf + 16, 4); const uint8_t *ssid = buf + 20;
      // joining or joined: a scan takes the radio off channel for seconds and the access point's beacons and handshake frames are missed, so
      // the daemon gets the last results instead
      if (!ready() || (st.state >= NW_STA_AUTH && bss_count() > 0)) {   // before the radio: at once, empty
        if (!gCachedScan) gCachedScan = thread_call_allocate(cached_scan_done, nullptr);
        static unsigned answered; if (++answered <= 8 || answered % 64 == 0) log(6, "wifi-net: scan %u while joined: answered from the cache", answered);
        gScanning = 1; gScanCursor = 0; gResultsShown = 24; uint64_t at; clock_interval_to_deadline(2000, kMillisecondScale, &at); thread_call_enter_delayed(gCachedScan, at); return 0; }
      gScanning = 1; gScanCursor = 0; gResultsShown = 0; nw_wifi_scan(ssidLength && ssidLength <= 32 ? ssid : nullptr, ssidLength <= 32 ? ssidLength : 0); return 0; }
    case kAssociate: {
      assoc_request a; if (copy_in(rq, &a, sizeof a)) return EFAULT;
      if (a.ssid_length > 32) return EINVAL;
      const bool hasBssid = (a.bssid[0] | a.bssid[1] | a.bssid[2] | a.bssid[3] | a.bssid[4] | a.bssid[5]) != 0;
      const bool hasKey = a.key_length != 0 && a.key_length <= 64; char pass[65]; memset(pass, 0, sizeof pass); if (hasKey) memcpy(pass, a.key, a.key_length);
      // cipher 6: the daemon already derived the pairwise master key (32 bytes); the module takes it as 64 hex digits
      unsigned keyLength = a.key_length;
      if (hasKey && a.key_cipher == 6 && a.key_length == 32) { static const char hex[] = "0123456789abcdef"; for (int i = 0; i < 32; i++) { pass[2 * i] = hex[a.key[i] >> 4]; pass[2 * i + 1] = hex[a.key[i] & 15]; } keyLength = 64; }
      gAssocResult = kAssocFailed; note_user_request();
      log(6, "wifi-net: join: ssid length %u, bssid given %d, key length %u cipher %u", a.ssid_length, hasBssid, a.key_length, a.key_cipher);
      gKeyed = hasKey; int r = !ready() ? -1 : nw_wifi_connect(a.ssid, a.ssid_length, hasBssid ? a.bssid : nullptr, hasKey ? pass : nullptr, hasKey ? keyLength : 0);
      memset(pass, 0, sizeof pass); memset(&a, 0, sizeof a);
      return r ? EINVAL : 0; }
    case kDisassociate: case kDeauth: note_user_request(); log(6, "wifi-net: leave"); leave(); post_link(false); return 0;
    case kScanCacheClear: case kLocale: case kCountryCode: case kPowerSave: case kAuthType: case kCipherKey: return 0;
    default: return EOPNOTSUPP;
    }
  }
  switch (type) {
  case kPower: w[0] = 1; w[1] = 1; w[2] = gPower ? 1 : 0; return copy_out(rq, w, 24);
  case kState: return answer_value(rq, static_cast<uint32_t>(gPower ? map_state(st.state) : 0));
  case kOpMode: return answer_value(rq, 1);   // station
  case kAuthType: {   // {version, lower: open system, upper: WPA2 personal or none}
    w[0] = 1; w[1] = 1; w[2] = keyed(st) ? 0x8 : 0;
    static uint32_t told = ~0u; if (w[2] != told) { told = w[2]; log(6, "wifi-net: auth type answered: upper %x", w[2]); }
    return copy_out(rq, w, 12); }
  case kPowerSave: return answer_value(rq, 0);
  case kCardCaps: {   // a bitmap, bit n in byte n / 8: AES, AES-CCM, power management, short slot and preamble, WPA2, WME, short guard interval at 20 MHz
    static const uint8_t has[] = { 2, 3, 6, 9, 10, 14, 17, 19 };
    for (uint8_t b : has) out.raw[b / 8] |= static_cast<uint8_t>(1u << (b % 8));
    return answer_bytes(rq, out.raw, 12); }
  case kPhyMode: w[0] = 1; w[1] = 0x1 | 0x2 | 0x4 | 0x8 | 0x10 | 0x20 | 0x40; w[2] = st.state == NW_STA_UP ? 0x8 : 0; return copy_out(rq, w, 12);
  case kSsid: if (st.state < NW_STA_ASSOC) return ENOENT; return answer_bytes(rq, st.ssid, st.ssid_len);
  case kBssid: if (st.state < NW_STA_ASSOC) return ENOENT; return answer_bytes(rq, st.bssid, 6);
  case kChannel: if (st.state < NW_STA_AUTH) return ENOENT; w[0] = 1; fill_channel(*reinterpret_cast<channel *>(out.raw + 4), st.freq_mhz); return copy_out(rq, w, 16);
  case kRssi: case kNoise: {   // {version, radios, unit (0: dBm), per chain[4], aggregate, extension per chain[4], its aggregate}
    if (type == kRssi && st.state != NW_STA_UP) return ENOENT;
    const uint32_t v = static_cast<uint32_t>(type == kRssi ? static_cast<int32_t>(st.signal_dbm) : -95);
    w[0] = 1; w[1] = 1; w[2] = 0; for (int i = 3; i < 13; i++) w[i] = v; return copy_out(rq, w, 13 * 4); }
  case kRate: return answer_value(rq, st.state == NW_STA_UP ? 54 : 0);
  case kTxPower: return answer_value(rq, 15);
  case kDriverVersion: case kHardwareVersion: { const char *v = type == kDriverVersion ? "nativewifi 1" : "QCA6390"; strlcpy(reinterpret_cast<char *>(out.raw), v, 256); return copy_out(rq, out.raw, 256); }
  case kCountryCode: { char cc[3]; country(cc); return answer_bytes(rq, cc, 3); }   // the two letters and a NUL (the daemon asks with a 3-byte buffer)
  case kAssociateResult: return answer_value(rq, static_cast<uint32_t>(gAssocResult));
  case kSupportedChannels: case kHwSupportedChannels: {
    out.chans.version = 1; unsigned n = 0;
    static const uint16_t known[] = { 2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 5180, 5200, 5220, 5240, 5745, 5765, 5785, 5805, 5825 };
    for (uint16_t f : known) { fill_channel(*reinterpret_cast<channel *>(&out.chans.list[n]), f); out.chans.list[n].flags |= 0x80; n++; }
    out.chans.count = n; return copy_out(rq, &out.chans, sizeof out.chans); }
  case kScanResult: {
    nw_bss_info b; const int count = bss_count();
    if (gScanCursor >= static_cast<unsigned>(count) || nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) { gScanCursor = 0; return EIO; }   // after the last record
    gScanCursor++; fill_result(out.res, b);
    if (gResultsShown < 24) { ++gResultsShown; log(6, "wifi-net: scan result %u: %u MHz, %d dBm, %.*s", gScanCursor, b.freq_mhz, b.signal_dbm, b.ssid_len, reinterpret_cast<const char *>(b.ssid)); }
    return copy_out(rq, &out.res, sizeof out.res); }
  case kCurrentNetwork: {
    if (st.state < NW_STA_ASSOC) return ENOENT;
    nw_bss_info b; const int count = bss_count();
    for (int i = 0; i < count; i++) if (!nw_wifi_bss_get(i, &b) && !memcmp(b.bssid, st.bssid, 6)) { fill_result(out.res, b); return copy_out(rq, &out.res, sizeof out.res); }
    return ENOENT; }
  default: return EOPNOTSUPP;
  }
}

errno_t if_ioctl(ifnet_t, unsigned long cmd, void *data) {
  switch (cmd) {
  case SIOCGA80211: case SIOCSA80211: {
    apple80211req *rq = static_cast<apple80211req *>(data);
    const uint32_t len = rq->req_len; const int32_t val = rq->req_val;
    int e = apple80211(cmd == SIOCSA80211, *rq);
    // every request with its answer, for the first few hundred; then a type's first one only
    static unsigned shown; const int type = rq->req_type; const bool first = type >= 0 && type < 256 && !(gLogged[type / 32] & (1u << (type % 32)));
    if (type >= 0 && type < 256) gLogged[type / 32] |= 1u << (type % 32);
    if (shown < 300 || first) { ++shown; log(6, "wifi-net: request %u: type %d %s len %u val %d -> %d (len %u val %d)", shown, type, cmd == SIOCSA80211 ? "set" : "get", len, val, e, rq->req_len, rq->req_val); }
    return e;
  }
  case SIOCGIFMEDIA: {
    struct ifmediareq *m = static_cast<struct ifmediareq *>(data);
    nw_wifi_status st; sta(st);
    // the framework lists wireless interfaces by this media type
    m->ifm_current = IFM_IEEE80211 | IFM_AUTO; m->ifm_mask = 0; m->ifm_status = IFM_AVALID | (st.state == NW_STA_UP ? IFM_ACTIVE : 0);
    m->ifm_active = IFM_IEEE80211 | IFM_AUTO; m->ifm_count = 1;
    return 0;
  }
  case SIOCGIFDEVMTU: {
    // the device's MTU range, which the network configuration asks for: Ethernet's, fixed
    struct ifreq *r = static_cast<struct ifreq *>(data);
    r->ifr_devmtu.ifdm_current = 1500; r->ifr_devmtu.ifdm_min = 1280; r->ifr_devmtu.ifdm_max = 1500;
    return 0;
  }
  case SIOCSIFFLAGS: case SIOCSIFMTU: case SIOCADDMULTI: case SIOCDELMULTI: case SIOCSIFADDR: case SIOCSIFMEDIA: return 0;
  default: { static unsigned said; if (said++ < 16) log(6, "wifi-net: interface request %lx not handled", cmd); return EOPNOTSUPP; }
  }
}

// ---- registry entries (see the top of the file in the build: the classes are registered late) ----
}  // namespace

class IO80211Controller : public IOService { OSDeclareDefaultStructors(IO80211Controller); };
OSDefineMetaClassAndStructors(IO80211Controller, IOService);
class IONetworkInterface : public IOService { OSDeclareDefaultStructors(IONetworkInterface); };
OSDefineMetaClassAndStructors(IONetworkInterface, IOService);
// The system's network configuration and wireless daemon tell a wireless interface by its class name.
class IO80211Interface : public IONetworkInterface {
  OSDeclareDefaultStructors(IO80211Interface);
 public:
  IOReturn newUserClient(task_t, void *, UInt32 type, OSDictionary *, IOUserClient **) APPLE_KEXT_OVERRIDE {
    static unsigned said; if (said++ < 4) log(6, "wifi-net: a user client of type %u was asked for: none offered (ioctl path)", static_cast<unsigned>(type));
    return kIOReturnUnsupported;
  }
};
OSDefineMetaClassAndStructors(IO80211Interface, IONetworkInterface);

// The network configuration's interface namer waits for a service of this class, opens it and only then publishes that IOKit is quiet;
// everything that lists interfaces (the wireless daemon among them) waits for that. Interfaces here are named when they are made, so the
// commands it sends (as properties of its connection) are only logged.
class IONetworkStackUserClient : public IOUserClient {
  OSDeclareDefaultStructors(IONetworkStackUserClient);
 public:
  IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE {
    static unsigned said;
    if (said++ < 16) {
      char text[200] = "?";
      if (OSSerialize *s = OSSerialize::withCapacity(512)) { if (properties && properties->serialize(s)) strlcpy(text, s->text(), sizeof text); s->release(); }
      log(6, "wifi-net: network stack command %s", text);
    }
    return kIOReturnSuccess;
  }
  IOReturn clientClose() APPLE_KEXT_OVERRIDE { terminate(); return kIOReturnSuccess; }
};
OSDefineMetaClassAndStructors(IONetworkStackUserClient, IOUserClient);
class IONetworkStack : public IOService {
  OSDeclareDefaultStructors(IONetworkStack);
 public:
  IOReturn newUserClient(task_t task, void *security, UInt32 type, OSDictionary *, IOUserClient **handler) APPLE_KEXT_OVERRIDE {
    IONetworkStackUserClient *client = OSTypeAlloc(IONetworkStackUserClient);
    if (!client || !client->initWithTask(task, security, type)) { OSSafeReleaseNULL(client); return kIOReturnNoMemory; }
    if (!client->attach(this)) { client->release(); return kIOReturnError; }
    if (!client->start(this)) { client->detach(this); client->release(); return kIOReturnError; }
    log(6, "wifi-net: the network stack was opened (type %u)", static_cast<unsigned>(type));
    *handler = client; return kIOReturnSuccess;
  }
};
OSDefineMetaClassAndStructors(IONetworkStack, IOService);

namespace {

IOService *publish(IOService *service, IOService *provider, const char *name) {
  if (!service || !service->attach(provider)) { OSSafeReleaseNULL(service); return nullptr; }
  service->setName(name);
  if (!service->start(provider)) { service->detach(provider); service->release(); return nullptr; }
  service->registerService();
  return service;
}
void publish_registry(const char *ifname) {
  IOService *platform = IOService::getPlatform();
  if (IONetworkStack *stack = OSTypeAlloc(IONetworkStack)) {
    if (!stack->init() || !publish(stack, platform, "IONetworkStack")) log(3, "wifi-net: the network stack service did not start"); else stack->release(); }
  IO80211Controller *controller = OSTypeAlloc(IO80211Controller);
  IO80211Interface *wlan = OSTypeAlloc(IO80211Interface);
  if (!platform || !controller || !wlan || !controller->init() || !wlan->init()) { OSSafeReleaseNULL(controller); OSSafeReleaseNULL(wlan); log(3, "wifi-net: registry objects not made"); return; }
  if (OSData *mac = OSData::withBytes(gMac, 6)) { controller->setProperty("IOMACAddress", mac); mac->release(); }
  controller->setProperty("IOBuiltin", true);
  controller = static_cast<IO80211Controller *>(publish(controller, platform, "ShengWLANController"));
  if (!controller) { wlan->release(); log(3, "wifi-net: the controller did not start"); return; }
  wlan->setProperty("IOInterfaceName", ifname); wlan->setProperty("BSD Name", ifname); wlan->setProperty("IOInterfaceNamePrefix", "en");
  if (OSNumber *n = OSNumber::withNumber(static_cast<unsigned long long>(IFT_ETHER), 32)) { wlan->setProperty("IOInterfaceType", n); n->release(); }
  if (OSNumber *n = OSNumber::withNumber(0ULL, 32)) { wlan->setProperty("IOInterfaceUnit", n); n->release(); }
  wlan->setProperty("IOBuiltin", true); wlan->setProperty("IOPrimaryInterface", true); wlan->setProperty("IO80211InterfaceRole", "Infrastructure");
  if (!publish(wlan, controller, "ShengWLAN")) log(3, "wifi-net: the interface service did not start"); else wlan->release();
  controller->release();
}

// NECP's blanket drops (bsd/net/necp.c: a level set through net.necp.drop_all_level and the like lets only sessions of a
// better priority, and entitled processes, through) and TCP's own counts (tcpstat: connections initiated, established): an
// address and a working link but no connection tried tells a path the system refuses from frames that go missing.
extern "C" { extern uint32_t necp_drop_all_level, necp_drop_all_order, necp_drop_unentitled_order, necp_drop_management_order,
  necp_session_count; extern uint32_t tcpstat[3]; }

// en0's IPv4 addresses and packet counts, for the log.
void log_traffic() {
  if (!gIf) return;
  char text[64] = "none"; ifaddr_t *list = nullptr;
  if (!ifnet_get_address_list_family(gIf, &list, AF_INET) && list) {
    if (list[0]) { struct sockaddr_in a; memset(&a, 0, sizeof a);
      if (!ifaddr_address(list[0], reinterpret_cast<struct sockaddr *>(&a), sizeof a)) { const uint8_t *b = reinterpret_cast<const uint8_t *>(&a.sin_addr); snprintf(text, sizeof text, "%u.%u.%u.%u", b[0], b[1], b[2], b[3]); } }
    ifnet_free_address_list(list); }
  struct ifnet_stats_param stats; memset(&stats, 0, sizeof stats); ifnet_stat(gIf, &stats);
  char tx[160] = "(radio not up)"; if (ready()) nw_wifi_tx_reasons(tx, sizeof tx);
  log(6, "wifi-net: en0 address %s, packets in %llu out %llu; frames to the stack %u, refused %u (last %d)", text, static_cast<unsigned long long>(stats.packets_in),
      static_cast<unsigned long long>(stats.packets_out), gRxFrames, gRxErrors, gRxLastError);
  log(6, "wifi-net: tx %s", tx);
  log(6, "wifi-net: in arp %u ip4 %u (tcp %u https %u dns %u) dhcp %u ip6 %u other %u", gKindsIn.arp, gKindsIn.ip4, gKindsIn.tcp, gKindsIn.https,
      gKindsIn.dns, gKindsIn.dhcp, gKindsIn.ip6, gKindsIn.other);
  log(6, "wifi-net: out arp %u ip4 %u (tcp %u https %u dns %u) dhcp %u ip6 %u other %u", gKindsOut.arp, gKindsOut.ip4, gKindsOut.tcp, gKindsOut.https,
      gKindsOut.dns, gKindsOut.dhcp, gKindsOut.ip6, gKindsOut.other);
  struct ifnet_stats_param s; memset(&s, 0, sizeof s); ifnet_stat(gIf, &s);
  log(6, "wifi-net: bytes in %llu out %llu, online %d", static_cast<unsigned long long>(s.bytes_in), static_cast<unsigned long long>(s.bytes_out),
      __atomic_load_n(&gOnline, __ATOMIC_ACQUIRE));
  log(6, "wifi-net: filter dropped ip6 %u tcp %u udp %u other %u", gDropped.ip6, gDropped.tcp, gDropped.udp, gDropped.other);
  log(6, "wifi-net: rx no buffer %u, chained %u, longest frame %u", gRxNoBuffer, gRxChains, gRxLongest);
  log(6, "wifi-net: necp drop-all level %u order %u, unentitled order %u, management order %u, sessions %u; tcp connects tried %u, made %u",
      necp_drop_all_level, necp_drop_all_order, necp_drop_unentitled_order, necp_drop_management_order, necp_session_count, tcpstat[0], tcpstat[2]);
}

// IOKit's busy services: the network configuration waits for IOKit to be quiet before it names interfaces, and the wireless daemon waits
// for that. Logged each round until the registry is quiet once; leaves first (a busy service whose children are all quiet).
void log_busy() {
  static bool quietSeen; if (quietSeen) return;
  IOService *root = IOService::getServiceRoot(); if (!root) return;
  const UInt32 busy = root->getBusyState();
  if (!busy) { quietSeen = true; log(6, "wifi-net: IOKit is quiet"); return; }
  char line[110]; int at = snprintf(line, sizeof line, "wifi-net: IOKit busy %u:", static_cast<unsigned>(busy)); unsigned shown = 0;
  if (IORegistryIterator *it = IORegistryIterator::iterateOver(gIOServicePlane, kIORegistryIterateRecursively)) {
    while (OSObject *o = it->getNextObject()) {
      IOService *svc = OSDynamicCast(IOService, o); if (!svc || !svc->getBusyState()) continue;
      bool busyChild = false;
      if (OSIterator *ch = svc->getChildIterator(gIOServicePlane)) { while (OSObject *c = ch->getNextObject()) { IOService *cs = OSDynamicCast(IOService, c); if (cs && cs->getBusyState()) { busyChild = true; break; } } ch->release(); }
      if (busyChild) continue;
      if (at < static_cast<int>(sizeof line) - 2) at += snprintf(line + at, sizeof line - at, " %s(%s)", svc->getName(), svc->getMetaClass()->getClassName());
      if (++shown >= 6) break;
    }
    it->release();
  }
  log(6, "%s", line);
}

// en0's first IPv4 address, 0 without one.
uint32_t address4() {
  uint32_t value = 0; ifaddr_t *list = nullptr;
  if (!ifnet_get_address_list_family(gIf, &list, AF_INET) && list) {
    struct sockaddr_in a; memset(&a, 0, sizeof a);
    if (list[0] && !ifaddr_address(list[0], reinterpret_cast<struct sockaddr *>(&a), sizeof a)) value = a.sin_addr.s_addr;
    ifnet_free_address_list(list);
  }
  return value;
}

uint16_t checksum(const uint8_t *p, size_t n) {
  uint32_t sum = 0;
  for (size_t i = 0; i + 1 < n; i += 2) sum += static_cast<uint32_t>(p[i] << 8 | p[i + 1]);
  if (n & 1) sum += static_cast<uint32_t>(p[n - 1] << 8);
  while (sum >> 16) sum = (sum & 0xffff) + (sum >> 16);
  return static_cast<uint16_t>(~sum);
}

uint64_t now_us() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000; }

// cas-wifi-ping: echo requests to the router through a kernel ICMP datagram socket (the stack makes the IP header; the reply
// comes with its IP header). Step 39 on the first answer, -39 if none came.
void ping_router() {
  socket_t so = nullptr;
  errno_t e = sock_socket(PF_INET, SOCK_DGRAM, IPPROTO_ICMP, nullptr, nullptr, &so);
  if (e || !so) { log(3, "wifi-net: ping: no ICMP socket: %d", e); cas_wifi_report_step(-39); return; }
  struct timeval timeout = { 1, 0 };
  sock_setsockopt(so, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof timeout);
  struct sockaddr_in to; memset(&to, 0, sizeof to); to.sin_len = sizeof to; to.sin_family = AF_INET; memcpy(&to.sin_addr, gRouter, 4);
  unsigned answered = 0;
  for (unsigned seq = 1; seq <= gPings; ++seq) {
    uint8_t request[8 + 32]; memset(request, 0, sizeof request);
    request[0] = 8; request[4] = 0xca; request[5] = 0x5a; request[6] = static_cast<uint8_t>(seq >> 8); request[7] = static_cast<uint8_t>(seq);
    for (unsigned i = 8; i < sizeof request; ++i) request[i] = static_cast<uint8_t>(i);
    const uint16_t sum = checksum(request, sizeof request); request[2] = static_cast<uint8_t>(sum >> 8); request[3] = static_cast<uint8_t>(sum);
    struct iovec iov = { request, sizeof request }; struct msghdr msg; memset(&msg, 0, sizeof msg);
    msg.msg_name = &to; msg.msg_namelen = sizeof to; msg.msg_iov = &iov; msg.msg_iovlen = 1;
    size_t sent = 0; const uint64_t start = now_us();
    e = sock_send(so, &msg, 0, &sent);
    if (e) { log(4, "wifi-net: ping %u: send %d", seq, e); IOSleep(1000); continue; }
    bool got = false;
    while (!got && now_us() - start < 1000000) {
      uint8_t in[256]; struct iovec riov = { in, sizeof in }; struct msghdr r; memset(&r, 0, sizeof r); r.msg_iov = &riov; r.msg_iovlen = 1;
      size_t length = 0;
      if (sock_receive(so, &r, 0, &length)) break;   // the receive timeout
      const size_t at = length && (in[0] >> 4) == 4 ? (in[0] & 15u) * 4 : 0;
      if (length >= at + 8 && in[at] == 0 && in[at + 6] == request[6] && in[at + 7] == request[7]) got = true;
    }
    const uint64_t took = now_us() - start;
    if (got) { if (!answered++) cas_wifi_report_step(39); log(6, "wifi-net: ping %u: answer in %llu.%03llu ms", seq, took / 1000, took % 1000); }
    else log(4, "wifi-net: ping %u: no answer", seq);
    if (took < 1000000) IOSleep(static_cast<unsigned>((1000000 - took) / 1000));
  }
  sock_close(so);
  log(6, "wifi-net: ping: %u of %u answered", answered, gPings);
  if (!answered) cas_wifi_report_step(-39);
}

// cas-wifi-route: what a configuration daemon would send on a routing socket: add 0.0.0.0/0 through the router,
// unscoped. EEXIST: there is one already (the system's, or the last one added). Each new answer goes to the log.
void add_default_route() {
  static int last = -1;
  socket_t so = nullptr;
  errno_t e = sock_socket(PF_ROUTE, SOCK_RAW, 0, nullptr, nullptr, &so);
  if (e || !so) { if (last != 1000 + e) log(3, "wifi-net: default route: no routing socket: %d", e); last = 1000 + e; return; }
  struct { struct rt_msghdr h; struct sockaddr_in dst, gateway, mask; } m;
  memset(&m, 0, sizeof m);
  m.h.rtm_msglen = sizeof m; m.h.rtm_version = RTM_VERSION; m.h.rtm_type = RTM_ADD; m.h.rtm_seq = 1;
  m.h.rtm_flags = RTF_UP | RTF_GATEWAY | RTF_STATIC; m.h.rtm_addrs = RTA_DST | RTA_GATEWAY | RTA_NETMASK;
  m.dst.sin_len = m.gateway.sin_len = m.mask.sin_len = sizeof(struct sockaddr_in);
  m.dst.sin_family = m.gateway.sin_family = AF_INET; memcpy(&m.gateway.sin_addr, gRouter, 4);
  struct iovec iov = { &m, sizeof m }; struct msghdr msg; memset(&msg, 0, sizeof msg); msg.msg_iov = &iov; msg.msg_iovlen = 1;
  size_t sent = 0; e = sock_send(so, &msg, 0, &sent);
  sock_close(so);
  if (e != last) log(6, "wifi-net: default route through the router: %s (%d)", !e ? "added" : e == EEXIST ? "there is one" : "refused", e);
  last = e;
}

// Every second: IOKit's busy services until it is quiet, en0's address (step 38 on the first, then the pings); while joined,
// every 10 s the address, the packet counts and the kinds of traffic.
void trafficLog(void *, wait_result_t) {
  uint32_t had = 0; bool pinged = false, online = false; unsigned addressAt = 0;
  for (unsigned second = 1;; ++second) {
    IOSleep(1000); if (second % 3 == 0) log_busy();
    nw_wifi_status st; sta(st);
    const uint32_t now = address4();
    if (now != had) {
      const uint8_t *b = reinterpret_cast<const uint8_t *>(&now);
      log(6, "wifi-net: en0 address %u.%u.%u.%u, router %u.%u.%u.%u", b[0], b[1], b[2], b[3], gRouter[0], gRouter[1], gRouter[2], gRouter[3]);
      if (now && !had) cas_wifi_report_step(38);
      had = now; addressAt = second;
    }
    if (st.state != NW_STA_UP) continue;
    if (now && !pinged && gPings && (gRouter[0] | gRouter[1] | gRouter[2] | gRouter[3])) { pinged = true; ping_router(); }
    if (!online && __atomic_load_n(&gOnline, __ATOMIC_ACQUIRE)) { online = true; log(6, "wifi-net: a public host accepted a TCP connection"); cas_wifi_report_step(40); }
    if (second % 10 == 0) log_traffic();
    if (gDefaultRoute && now && (gRouter[0] | gRouter[1] | gRouter[2] | gRouter[3]) && second - addressAt >= 30 &&
        (second - addressAt) % 30 == 0) add_default_route();
  }
}

// cas-hci=1 (WifiProbe.c's Bluetooth stage 3): what Apple's bluetoothd looks for before it opens UART.SK. An IOService named
// "bluetooth" with transport-encoding (1, plain H4), and the device tree's bluetooth node (cas.dts: /arm-io/bluetooth; j120's
// is /arm-io/uart3/bluetooth, encoding 3 and 3000000 for its Broadcom part) with the speed the bring-up sets, 3200000 (bluetoothd's TIOCSETA must name it,
// QbtTransport.c refuses any other), and the controller's address. The kernel control is registered now, the controller
// pending until stage 3 reports (after the Wi-Fi's first frame).
extern "C" const uint8_t cas_bt_address[6];
extern "C" int qbt_transport_listen(uint32_t baud);
void bt_publish() {
  unsigned hci = 0;
  if (!PE_parse_boot_argn("cas-hci", &hci, sizeof hci) || hci != 1) return;
  const uint32_t encoding = 1, speed = 3200000;
  if (IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane)) {
    node->setProperty("transport-encoding", const_cast<uint32_t *>(&encoding), sizeof encoding);
    node->setProperty("transport-speed", const_cast<uint32_t *>(&speed), sizeof speed);
    node->setProperty("local-mac-address", const_cast<uint8_t *>(cas_bt_address), 6);
    node->release();
  } else log(4, "bt: no /arm-io/bluetooth in the device tree");
  IOService *nub = OSTypeAlloc(IOService);
  if (nub && nub->init()) {
    nub->setProperty("transport-encoding", const_cast<uint32_t *>(&encoding), sizeof encoding);
    nub->setProperty("transport-speed", const_cast<uint32_t *>(&speed), sizeof speed);
    nub->setProperty("local-mac-address", const_cast<uint8_t *>(cas_bt_address), 6);
    nub = publish(nub, IOService::getPlatform(), "bluetooth");
  } else OSSafeReleaseNULL(nub);
  const int e = qbt_transport_listen(speed);
  log(6, "bt: bluetooth service %s, UART.SK control %d", nub ? "published" : "not published", e);
}

// At boot, from net_init_run (cas_wifi_net_early registers it): the classes above register with the kernel's module (their
// initializer was taken out of __mod_init_func, as the other late classes'), then en0 and its registry entries are made, the
// link down. The hardware address is the one WifiAth11k.c gives the radio (cas-wifi-mac, default 02:ca:5a:00:00:01).
void net_early() {
  uint64_t mac = 0x02ca5a000001ull;
  PE_parse_boot_argn("cas-wifi-mac", &mac, sizeof mac);
  if (!(mac & 0xffffffffffffull)) mac = 0x02ca5a000001ull;
  for (int i = 0; i < 6; i++) gMac[i] = static_cast<uint8_t>(mac >> (40 - 8 * i));
  gMac[0] &= 0xfe;
  // The system's own record of the Wi-Fi address, as a boot loader leaves it: the wireless daemon derives every network's private address
  // from it (MobileGestalt WifiAddressData) and aborts a join without it (UniXNU-sheng's WifiProbe publishMac).
  if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
    if (!chosen->getProperty("mac-address-wifi0")) chosen->setProperty("mac-address-wifi0", gMac, sizeof gMac);
    chosen->release();
  }
  if (IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
    if (!wlan->getProperty("local-mac-address")) wlan->setProperty("local-mac-address", gMac, sizeof gMac);
    wlan->release();
  } else log(4, "wifi-net: no /arm-io/wlan in the device tree: launchd will not start the wireless daemon");
  bt_publish();
  PE_parse_boot_argn("cas-wifi-net-filter", &gFilter, sizeof gFilter);
  PE_parse_boot_argn("cas-wifi-net-names", &gNames, sizeof gNames);
  PE_parse_boot_argn("cas-wifi-ping", &gPings, sizeof gPings);
  PE_parse_boot_argn("cas-wifi-route", &gDefaultRoute, sizeof gDefaultRoute);
  if (gPings > 20) gPings = 20;
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) { log(3, "wifi-net: network classes: no module handle"); return; }
  cas_wifi_net_static_init();
  const OSReturn r = OSMetaClass::postModLoad(handle);
  if (r) { log(3, "wifi-net: network classes not registered: %d", static_cast<int>(r)); return; }
  struct ifnet_init_eparams p; memset(&p, 0, sizeof p);
  p.ver = IFNET_INIT_CURRENT_VERSION; p.len = sizeof p; p.flags = IFNET_INIT_LEGACY | IFNET_INIT_NX_NOAUTO; p.name = "en"; p.unit = 0; p.family = IFNET_FAMILY_ETHERNET; p.subfamily = IFNET_SUBFAMILY_WIFI; p.type = IFT_ETHER;
  p.output = if_output; p.demux = ether_demux; p.add_proto = ether_add_proto; p.del_proto = ether_del_proto; p.check_multi = ether_check_multi; p.framer = ether_frameout;
  p.ioctl = if_ioctl; p.event = if_event_stub; static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff }; p.broadcast_addr = bcast; p.broadcast_len = 6;
  // Without NX_NOAUTO the stack puts a compatibility nexus in front of a Wi-Fi "en" interface, and its input no longer goes through the
  // interface's own input thread.
  ifnet_t ifp = nullptr; errno_t e = ifnet_allocate_extended(&p, &ifp);
  if (e || !ifp) { log(3, "wifi-net: ifnet allocation failed: %d", e); return; }
  ifnet_set_mtu(ifp, 1500); ifnet_set_flags(ifp, IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST, 0xffff); ifnet_set_baudrate(ifp, 54000000ULL);
  ifnet_set_hdrlen(ifp, 14); ifnet_set_addrlen(ifp, 6); ifnet_set_eflags(ifp, IFEF_ENQUEUE_MULTI, IFEF_ENQUEUE_MULTI);
  e = ifnet_attach(ifp, nullptr);
  if (e) { log(3, "wifi-net: ifnet attach failed: %d", e); ifnet_release(ifp); return; }
  ifnet_set_lladdr(ifp, gMac, 6);
  // A driver of its own interface attaches the packet filter itself: the DHCP client sends through it while the interface has no address.
  e = bpf_attach(ifp, DLT_EN10MB, 14, nullptr, nullptr); if (e) log(3, "wifi-net: packet filter attach failed: %d", e);
  gIf = ifp; ifnet_set_flags(ifp, IFF_UP, IFF_UP);
  publish_registry("en0");
  { thread_t t = nullptr; if (kernel_thread_start(trafficLog, nullptr, &t) == KERN_SUCCESS) thread_deallocate(t); }
  log(6, "wifi-net: en0 made at boot, hardware address %02x:%02x:%02x:%02x:%02x:%02x, filter %u, pings %u", gMac[0], gMac[1], gMac[2], gMac[3],
      gMac[4], gMac[5], gFilter, gPings);
}

}  // namespace

// From the display's late probe (bsd_autoconf, before the network stack is up): with cas-wifi=7 and cas-wifi-net=1, en0 is made once
// net_init_run runs, after the Ethernet family and before the first process.
extern "C" void cas_wifi_net_early(void) {
  unsigned wifi = 0, net = 0;
  PE_parse_boot_argn("cas-wifi", &wifi, sizeof wifi);
  PE_parse_boot_argn("cas-wifi-net", &net, sizeof net);
  if (wifi != 7 || !net) return;
  const errno_t e = net_init_add(net_early);
  if (e) log(3, "wifi-net: net_init_add: %d", e);
}

// cas-wifi-join's join (the board's, not the daemon's) used a key: the auth type reads WPA2 personal as for one the daemon asked for.
extern "C" void cas_wifi_net_join_keyed(void) { gKeyed = true; }

// Once the module has a station interface (WifiAth11k.c, cas-wifi-net=1): en0's frames and requests go to it from now on.
// Step 37, or -37 without en0.
extern "C" void cas_wifi_net_start(const uint8_t mac[6]) {
  if (!gIf) { log(3, "wifi-net: no en0 (made at boot)"); cas_wifi_report_step(-37); return; }
  if (ready()) return;
  if (memcmp(mac, gMac, 6)) log(4, "wifi-net: the radio's address differs from en0's");
  nw_wifi_set_events(&gEvents);
  __atomic_store_n(&gReady, true, __ATOMIC_RELEASE);
  post_event(kEvPowerChanged, nullptr, 0);
  log(6, "wifi-net: en0 takes the radio (frames sent before: %u)", gEarlyDrops);
  cas_wifi_report_step(37);
}
