// SPDX-License-Identifier: GPL-3.0-or-later
// PCES: Commsol's Path Computation Element Service, the client side.
//
// One page, two ways in: the "PCES" tile in the app drawer (pick a target, then
// Start), and "PCES route" on a contact's action sheet (the same page, that contact
// already the target). A run is the four-step test the uConsole Console's PCES page
// does (meshcore-uconsole, meshcore/pces.py):
//
//   1. First hop R: the target's current first hop, then repeaters this radio hears
//      directly (Discover hits by SNR, then 0-hop repeater contacts). Up to 3, because
//      PCES must know R.
//   2. Server: a guest login to the PCES server (blank password = PCES-only guest at a
//      station) and INFO: is it there, how old is its data, what is its decode limit.
//   3. Route: PATH from R to the target -- a repeater / room: itself; a companion, which
//      never relays: its last relay. The next R is tried when PCES does not know one.
//   4. Accept: PCES's own data must back the route -- its weakest leg MARGIN_DB above the
//      decode limit INFO reported, and INFO's newest measurement at most MAX_DATA_AGE_MIN
//      old. Accepted: installed as the target's out path, the previous one kept for
//      Restore. Not accepted: shown, with "Use anyway".
//   (The uConsole also test-sends over the new route; here it stays "unverified" until
//   use confirms it -- MeshCore floods and relearns a route that stops delivering.)
//
// Automatic: when a PCES server's advert reaches us through relays, the client asks
// that server for the best path to itself, with the relay that handed us the advert as
// A (pcesAutoTick). Once per server per 6 hours, single attempt, only while nothing else
// holds the request slot. Installed when the server has no route yet; otherwise kept for
// the page.
//
// On-air etiquette, from the Commsol spec:
//   * nothing is sent except on Find Best Route / Server info, or a PCES server's advert -- never on
//     a timer and never in a loop over contacts;
//   * a request with no answer is retried, up to 3 tries per step: on LoRa that is almost
//     always a lost packet (a found PCES server is all but always up); a run tries at
//     most 3 first hops;
//   * at most one PCES request every 12 s (the server answers 5 a minute per client).
//
// Native firmware on purpose: Lua apps cannot transmit requests to nodes. It reuses what
// the repeater admin app sends (uiSendAdminLogin, uiSendBinaryRequest); replies are routed
// here from UITask::onAdminLoginResult / onBinaryReply. Codec and planning:
// src/helpers/PcesProto.h (host test test/test_pces_proto.cpp). Notes: PCES.md.
//
// NOT a normal header: UITask.cpp includes it once, right after RepeaterAdminApp.h, and
// it shares that translation unit's static helpers (settings kit, app page, popups).
#pragma once
#include <stdarg.h>
#include "helpers/PcesProto.h"
#include "helpers/PcesStats.h"

namespace {
namespace PP = PcesProto;

static constexpr uint32_t kPcesReqGapMs     = 12000;   // 5 a minute, the server's limit
static constexpr uint32_t kPcesLoginWaitMs  = 15000;   // per attempt
static constexpr uint32_t kPcesReplyWaitMs  = 20000;   // per attempt (under the UI slot's 45 s expiry)
static constexpr uint8_t  kPcesMaxAttempts  = 3;       // LoRa loses packets; a found server is up
static constexpr double   kPcesMoveKm       = 0.5;     // re-ask the server's route after we move this far
static constexpr uint32_t kPcesMoveCheckMs  = 30000;
static constexpr uint32_t kPcesMoveMinGapMs = 120000;  // at most one move-triggered ask per 2 min
static constexpr uint32_t kPcesAfterLoginMs = 2500;    // let the re-flooded login reply pass (#683)
static constexpr uint32_t kPcesSessionMs    = 15u * 60u * 1000u;
static constexpr uint32_t kPcesAutoEveryMs  = 6u * 60u * 60u * 1000u;   // re-ask a server after 6 h
static constexpr uint32_t kPcesAutoHoldMs   = 60000;   // a queued advert job waits this long
static constexpr int      kPcesMarginQ4     = 12;      // MARGIN_DB 3.0, in SNR x4 units
static constexpr uint16_t kPcesMaxDataAgeMin = 60;     // MAX_DATA_AGE_MIN
// MIN_METRIC: the weakest leg's SNR alone passes a leg measured once. Commsol 2026-11-29 answered
// a metric 1 route (legs measured 1 to 3 times, weakest 4 dB over the limit); on tank's data
// routes under 20 came back 13-18 % of the time, against 78 % at 80 and over.
static constexpr uint8_t  kPcesMinMetric    = 20;
static constexpr int      kPcesMaxFirstHops = 3;       // MAX_FIRST_HOPS
static constexpr int      kPcesLogMax       = 10;
static constexpr int      kPcesAcceptedMax  = 8;
static constexpr uint32_t kPcesTraceWaitMs  = 20000;   // out and back along the route
static constexpr uint32_t kPcesTraceGapMs   = 15000;   // every hop answers: same floor as a Lua ping
static constexpr int      kPcesBenchMax     = 100;     // samples per route, at most
static const uint8_t  kPcesBenchRounds[]  = { 10, 25, 50, 100 };   // per route
static const uint8_t  kPcesBenchGapS[]    = { 15, 30, 60 };        // between traces
static constexpr uint32_t kPcesDiscoverWaitMs = 30000;   // a flooded discovery's reply

enum PcesRun : uint8_t { PRUN_NONE = 0, PRUN_TEST, PRUN_INFO, PRUN_AUTO, PRUN_AB };   // PRUN_AB: autobench ask
// What the run waits for / does next.
enum PcesStep : uint8_t { PST_IDLE = 0, PST_LOGIN_WAIT, PST_INFO_SEND, PST_INFO_WAIT, PST_PATH_SEND, PST_PATH_WAIT };
enum PcesView : uint8_t { PV_MAIN = 0, PV_PICK };

struct PcesFirstHop { uint8_t hop[PP::MAX_WIDTH]; char name[24]; bool commsol; };
struct PcesAccepted {
  bool     used;
  uint8_t  pub[PUB_KEY_SIZE];
  uint8_t  old_len;                      // raw out_path_len before (OUT_PATH_UNKNOWN = none)
  uint8_t  old_path[MAX_PATH_SIZE];
  char     route_txt[48];
  uint8_t  metric;
  bool     backed;                       // passed step 4 (else "Use anyway")
  uint8_t  new_len;                      // the route PCES installed (raw out_path_len)
  uint8_t  new_path[MAX_PATH_SIZE];
};
// "Compare routes": the default route vs the PCES route, by traces along each.
struct PcesSample { uint16_t rtt_ms; int8_t weakest4; uint8_t ok; };
struct PcesCmpSide { uint8_t len; uint8_t path[MAX_PATH_SIZE]; uint8_t sent, back; PcesSample s[kPcesBenchMax]; };

struct PcesState {
  bool     open;
  uint8_t  view;
  // Server.
  uint8_t  server[PUB_KEY_SIZE];
  bool     have_server, server_marked, server_saved, prefs_loaded;
  uint8_t  session_server[PUB_KEY_SIZE];
  uint32_t session_ms;
  bool     session_valid;
  // Target.
  uint8_t  target[PUB_KEY_SIZE];
  bool     have_target;
  // The run in progress.
  uint8_t  run, step, next_step;          // next_step: what follows a login
  uint8_t  attempt;                      // tries of the current step (retried on no answer)
  uint8_t  hop_exclude[PUB_KEY_SIZE];    // never a first hop: the target / the server itself
  bool     hop_exclude_set;
  // Location-triggered re-asks of the best path to the PCES server.
  bool     mv_have;
  uint8_t  mv_srv[PUB_KEY_SIZE];
  double   mv_self_lat, mv_self_lon;    // where we were at the last ask
  uint32_t mv_check_ms, mv_last_ask_ms;
  bool     mv_ask;                       // the auto run in flight was a move re-ask
  // Return-path seed after a route is installed: (guest login, then) one PATH packet.
  uint8_t  seed_step;                    // 0 idle, 1 waiting for the login, 2 send at seed_at
  uint8_t  seed_pub[PUB_KEY_SIZE];
  uint32_t seed_deadline, seed_at;
  uint8_t  seed_attempt;
  bool     seed_log;                     // say what happened on the page log
  uint8_t  req_server[PUB_KEY_SIZE];     // who the login / request in flight went to
  uint32_t deadline, send_at, last_req_ms;
  bool     have_last_req;
  uint8_t  req[24], req_len;
  PcesFirstHop hops[kPcesMaxFirstHops];
  uint8_t  n_hops, hop_i, width;
  // PATH BOTH WAYS first (a route whose reverse is safe to seed); one plain PATH after.
  bool     ask_both;                     // the PATH request to send is PATH BOTH WAYS
  bool     both_unsupported;             // the server predates it: plain PATH from every first hop
  int8_t   one_way_hop;                  // first hop PCES knows but has no both-ways path from (-1: none)
  bool     b_is_contact;
  uint8_t  b[PP::MAX_NODE], blen;
  PP::Plan plan;
  bool     have_info;
  PP::InfoAnswer info;
  bool     have_answer;
  PP::PathAnswer ans;
  uint8_t  answer_for[PUB_KEY_SIZE];
  uint8_t  route[PP::MAX_HOPS * PP::MAX_WIDTH];
  int      route_hops;                   // -1: the answer does not make a route
  bool     can_use_anyway;
  // Log of the last run, shown on the page.
  struct { char text[96]; uint8_t tone; } log[kPcesLogMax];
  uint8_t  n_log;
  // Routes PCES installed, for Restore (RAM: gone after a reboot).
  PcesAccepted accepted[kPcesAcceptedMax];
  // Advert-triggered asks.
  bool     auto_pending;
  uint8_t  auto_pub[PUB_KEY_SIZE], auto_hop[3], auto_width;
  uint32_t auto_seen_ms;
  struct { uint8_t pub4[4]; uint32_t ms; bool used; } asked[8];
  uint8_t  asked_next;
  bool     dirty;
  // "Trace route": out along the target's route and back, one SNR per hop.
  uint32_t trace_tag, trace_ms, trace_last_ms;
  // The page is rebuilt on every update: keep where the user had scrolled to.
  lv_coord_t keep_scroll;
  uint8_t  rendered_view;
  // Follow the run's log: on Find Best Route bring the first step to the top, then keep
  // the newest step in view as steps finish; stops when the run ends.
  bool     follow_log, follow_jump;
  // Compare routes.
  bool     cmp_active, cmp_done, cmp_waiting;
  uint16_t cmp_i;                        // turns taken so far (even: default, odd: PCES)
  uint32_t cmp_next_at, cmp_t0;
  uint8_t  bench_rounds_i, bench_gap_i;  // index into kPcesBenchRounds / kPcesBenchGapS
  char     bench_csv[64];                // the CSV this run appends to ("" = not saved)
  bool     bench_abba;                   // order ABBA (default, pces, pces, default, ...) not ABAB
  char     bench_extra[200];             // appended to the CSV header comment ("" = none)
  bool     state_loaded;                 // accepted routes + markers restored after boot
  bool     server_readded;               // the saved server was put back into contacts
  bool     server_info_ok;               // its name/type are stored with it
  uint32_t seen_feat1_gen, marks_saved_ms;
  bool     marks_dirty;
  // PCES servers already announced ("found" sound + toast once per server, ever).
  uint8_t  known_srv[16][4];
  uint8_t  n_known_srv;
  bool     bench_discovering;            // finding the default path first (flooded discovery)
  uint32_t bench_disc_deadline;
  char     bench_msg[120];               // why a benchmark did not start, or what it is doing
  uint8_t  cmp_for[PUB_KEY_SIZE];
  PcesCmpSide cmp[2];                    // 0 = default, 1 = PCES
};
PcesState* s_pces = nullptr;   // psAlloc: zero-initialised
lv_obj_t*  s_pces_root = nullptr;
lv_obj_t*  s_pces_page = nullptr;
lv_obj_t*  s_pces_log_first = nullptr;   // the current page's first / last log line
lv_obj_t*  s_pces_log_last = nullptr;
lv_timer_t* s_pces_timer = nullptr;   // the service tick: runs whether or not the page is open
char       s_pces_title[48] = "";

void pcesRender();   // fwd
void pcesBack();     // fwd
void pcesInstall(bool backed);   // fwd
void pcesCompareTick(uint32_t now);   // fwd
void pcesBenchMissed();              // fwd
#if PCES_AUTOBENCH
void pcesAbTick(uint32_t now);       // fwd
lv_obj_t* pcesText(lv_obj_t* parent, const char* text, const lv_font_t* f, uint32_t color);   // fwd
void pcesAbAnswer(bool ok);          // fwd
bool pcesAbStopping();               // fwd
void pcesAbTraceSent();              // fwd
void pcesAbLog(const char* fmt, ...);   // fwd
void pcesAbStartBench(ContactInfo* t);   // fwd
void pcesAbFinish(const char* why);   // fwd
#endif
void pcesBadgesChanged();            // fwd
const PcesAccepted* pcesAcceptedFor(const uint8_t* pub);   // fwd
void pcesSendLogin();                // fwd
void pcesMoveBaseline(const ContactInfo& srv);   // fwd
void pcesSeedStart(const ContactInfo& t, bool log);   // fwd
}  // namespace
static void openPcesTool();          // fwd
// Defined in UITask.cpp beside the UI data filesystem: appends a line to `path` (made
// relative to the UI data root, directories created); `fresh` truncates first.
static bool pcesCsvWrite(const char* path, const char* line, bool fresh);
static void pcesCsvFullPath(const char* rel, char* out, size_t cap);
namespace {

// ---- small helpers -------------------------------------------------------------------------
void pcesLog(uint8_t tone, const char* fmt, ...) {
  if (s_pces->n_log >= kPcesLogMax) {   // keep the newest
    memmove(&s_pces->log[0], &s_pces->log[1], sizeof(s_pces->log[0]) * (kPcesLogMax - 1));
    s_pces->n_log = kPcesLogMax - 1;
  }
  auto& l = s_pces->log[s_pces->n_log++];
  va_list ap; va_start(ap, fmt);
  vsnprintf(l.text, sizeof l.text, fmt, ap);
  va_end(ap);
  l.tone = tone;
  s_pces->dirty = true;
}
void pcesLogClear() { s_pces->n_log = 0; }

ContactInfo* pcesTarget() {
  return s_pces->have_target ? the_mesh.lookupContactByPubKey(s_pces->target, PUB_KEY_SIZE) : nullptr;
}
ContactInfo* pcesServer() {
  return s_pces->have_server ? the_mesh.lookupContactByPubKey(s_pces->server, PUB_KEY_SIZE) : nullptr;
}
// Tries per request step (login, INFO, PATH) before giving up: 3, or 10 for the autobench's
// unattended run (Mike, 2026-12-04).
uint8_t pcesStepAttempts() {
#if PCES_AUTOBENCH
  if (s_pces->run == PRUN_AB) return 10;
#endif
  return kPcesMaxAttempts;
}
bool pcesIsRelay(const ContactInfo& c) { return c.type == ADV_TYPE_REPEATER || c.type == ADV_TYPE_ROOM; }
bool pcesHasPath(const ContactInfo& c) { return c.out_path_len != OUT_PATH_UNKNOWN && mesh::Packet::isValidPathLen(c.out_path_len); }
const char* pcesName(const ContactInfo& c) { return contactShownName(c.id.pub_key, c.name); }

void pcesHex(const uint8_t* b, int n, char* out, size_t cap) {
  size_t o = 0; out[0] = 0;
  for (int i = 0; i < n && o + 3 <= cap; ++i) o += snprintf(out + o, cap - o, "%02X", b[i]);
}
// "3A7D > B41E", or the route's state when it has no relays.
void pcesFmtRoute(const uint8_t* path, int hops, int width, char* out, size_t cap) {
  if (hops < 0) { snprintf(out, cap, "%s", TR("None (floods)")); return; }
  if (hops == 0) { snprintf(out, cap, "%s", TR("Direct")); return; }
  size_t o = 0; out[0] = 0;
  for (int i = 0; i < hops && o + 12 < cap; ++i) {
    if (i) o += snprintf(out + o, cap - o, " > ");
    for (int k = 0; k < width; ++k) o += snprintf(out + o, cap - o, "%02X", path[i * width + k]);
  }
}
void pcesFmtContactRoute(const ContactInfo& c, char* out, size_t cap) {
  if (!pcesHasPath(c)) { pcesFmtRoute(nullptr, -1, 1, out, cap); return; }
  pcesFmtRoute(c.out_path, c.out_path_len & 63, (c.out_path_len >> 6) + 1, out, cap);
}
void pcesFmtSnr(int8_t snr4, char* out, size_t cap) {
  if (snr4 == PP::SNR_NONE) snprintf(out, cap, "-");
  else snprintf(out, cap, "%+.2f dB", snr4 / 4.0);
}

// ---- server --------------------------------------------------------------------------------
void pcesLoadSaved() {
  if (s_pces->prefs_loaded) return;
  s_pces->prefs_loaded = true;
#if defined(ESP32)
  uint8_t k[PUB_KEY_SIZE];
  if (touchPrefsGetPcesServer(k)) {
    memcpy(s_pces->server, k, PUB_KEY_SIZE);
    s_pces->have_server = s_pces->server_saved = true;
  }
#endif
}
// With the saved key: the server's type and name, so a server that has fallen out of
// the contact table (purged, or lost) can be put back and used at once.
struct PcesServerInfo { uint8_t ver; uint8_t pub[PUB_KEY_SIZE]; uint8_t type; char name[32]; };
void pcesSaveServer(const uint8_t* pub) {   // null = forget
#if defined(ESP32)
  touchPrefsSetPcesServer(pub);
  ContactInfo* c = pub ? the_mesh.lookupContactByPubKey(pub, PUB_KEY_SIZE) : nullptr;
  if (c) {
    PcesServerInfo si; memset(&si, 0, sizeof si);
    si.ver = 1; memcpy(si.pub, c->id.pub_key, PUB_KEY_SIZE); si.type = c->type;
    snprintf(si.name, sizeof si.name, "%s", c->name);
    touchPrefsSetPcesBlob("pces_si", &si, sizeof si);
  } else if (!pub) {
    touchPrefsSetPcesBlob("pces_si", nullptr, 0);
  }
#else
  (void)pub;
#endif
  s_pces->server_saved = pub != nullptr;
}
// The saved server is missing from contacts: add it back from what was saved with it
// (once per boot). Its next advert refreshes it as usual.
bool pcesReaddSavedServer() {
#if defined(ESP32)
  static bool tried = false;
  if (tried || !s_pces->server_saved || pcesServer()) return false;
  tried = true;
  PcesServerInfo si;
  if (touchPrefsGetPcesBlob("pces_si", &si, sizeof si) != sizeof si || si.ver != 1 ||
      memcmp(si.pub, s_pces->server, PUB_KEY_SIZE) != 0 || !si.name[0]) return false;
  si.name[sizeof si.name - 1] = 0;
  if (!the_mesh.uiAddDiscoveredContact(si.pub, si.type ? si.type : ADV_TYPE_REPEATER, si.name)) return false;
  s_pces->server_readded = true;
  pcesBadgesChanged();
  return true;
#else
  return false;
#endif
}
// The saved server if there is one (even while it is not a contact: the user chose
// it), else the first contact advertising "answers PCES".
void pcesFindServer() {
  pcesLoadSaved();
  if (s_pces->server_saved) {
    pcesReaddSavedServer();
    s_pces->server_marked = PP::answersPces(the_mesh.advertFeat1(s_pces->server));
    return;
  }
  if (s_pces->have_server && pcesServer()) {
    s_pces->server_marked = PP::answersPces(the_mesh.advertFeat1(s_pces->server));
    return;
  }
  s_pces->have_server = false;
  const uint32_t n = the_mesh.getNumContacts();
  for (uint32_t i = 0; i < n; ++i) {
    ContactInfo c;
    if (!the_mesh.getContactByIdx(i, c) || !pcesIsRelay(c)) continue;
    if (PP::answersPces(the_mesh.advertFeat1(c.id.pub_key))) {
      memcpy(s_pces->server, c.id.pub_key, PUB_KEY_SIZE);
      s_pces->have_server = s_pces->server_marked = true;
      return;
    }
  }
}

// A badge changed: rebuild Contacts now (if it is the open tab), not at the next 60 s
// refresh -- the stale flag alone only takes effect on the next rebuild.
void pcesBadgesChanged() {
  contactsListMarkStale();
  g_lv.dirty_contacts = true;
}

// The Contacts "PCES servers" filter: advertised servers, plus the one the user saved
// (its station may not send the marker).
bool pcesIsSavedServer(const uint8_t* pub) {
  return s_pces && s_pces->server_saved && memcmp(pub, s_pces->server, PUB_KEY_SIZE) == 0;
}

// ---- kept across reboots ---------------------------------------------------------------------
// Accepted routes (for Restore, the score badge and the benchmark) and the PCES server
// markers heard, in NVS. After a reboot a route PCES installed is pinned again only if
// it is still the contact's stored route.
static constexpr uint8_t kPcesAccVer = 1, kPcesMarkMax = 16;
struct PcesAccBlob { uint8_t ver, n; PcesAccepted e[kPcesAcceptedMax]; };
struct PcesMarkBlob { uint8_t ver, n; uint8_t pub4[kPcesMarkMax][4]; uint16_t f[kPcesMarkMax]; };
void pcesSaveAccepted() {
#if defined(ESP32)
  static PcesAccBlob b;
  memset(&b, 0, sizeof b);
  b.ver = kPcesAccVer;
  for (const auto& a : s_pces->accepted) if (a.used) b.e[b.n++] = a;
  touchPrefsSetPcesBlob("pces_acc", b.n ? &b : nullptr, b.n ? sizeof b : 0);
#endif
}
void pcesSaveMarks() {
#if defined(ESP32)
  PcesMarkBlob b;
  memset(&b, 0, sizeof b);
  b.ver = kPcesAccVer;
  b.n = (uint8_t)the_mesh.uiFeat1Markers(b.pub4, b.f, kPcesMarkMax);
  touchPrefsSetPcesBlob("pces_mk", b.n ? &b : nullptr, b.n ? sizeof b : 0);
#endif
}
// Note every PCES server in the marker cache; announce the ones not seen before.
void pcesNoteServers(bool announce) {
  uint8_t pub4[16][4]; uint16_t f[16];
  const int n = the_mesh.uiFeat1Markers(pub4, f, 16);
  for (int i = 0; i < n; ++i) {
    if (!PP::answersPces(f[i])) continue;
    bool known = false;
    for (int k = 0; k < s_pces->n_known_srv; ++k) if (memcmp(s_pces->known_srv[k], pub4[i], 4) == 0) known = true;
    if (known) continue;
    if (s_pces->n_known_srv < 16) memcpy(s_pces->known_srv[s_pces->n_known_srv++], pub4[i], 4);
    if (!announce || !g_lv.task) continue;
    ContactInfo* c = the_mesh.lookupContactByPubKey(pub4[i], 4);
    char msg[80];
    snprintf(msg, sizeof msg, TR("PCES server found: %s"), c ? pcesName(*c) : TR("(not in contacts)"));
    g_lv.task->showAlert(msg, 2600);
    if (!g_lv.task->isBuzzerQuiet() && !dndActive()) uiPlayPcesFound();   // Sound switch and DND honoured
  }
}

void pcesLoadState() {
  if (s_pces->state_loaded) return;
  s_pces->state_loaded = true;
#if defined(ESP32)
  static PcesAccBlob b;
  if (touchPrefsGetPcesBlob("pces_acc", &b, sizeof b) == sizeof b && b.ver == kPcesAccVer && b.n <= kPcesAcceptedMax) {
    for (int i = 0; i < b.n; ++i) {
      s_pces->accepted[i] = b.e[i];
      s_pces->accepted[i].used = true;
      // Pin again if the contact still has the route PCES gave it.
      ContactInfo* c = the_mesh.lookupContactByPubKey(b.e[i].pub, PUB_KEY_SIZE);
      if (c && c->out_path_len == b.e[i].new_len &&
          memcmp(c->out_path, b.e[i].new_path, (size_t)(b.e[i].new_len & 63) * ((b.e[i].new_len >> 6) + 1)) == 0)
        the_mesh.uiPinRoute(c->id.pub_key, true, b.e[i].metric);
    }
  }
  PcesMarkBlob m;
  if (touchPrefsGetPcesBlob("pces_mk", &m, sizeof m) == sizeof m && m.ver == kPcesAccVer && m.n <= kPcesMarkMax)
    for (int i = 0; i < m.n; ++i) the_mesh.uiSeedFeat1(m.pub4[i], m.f[i]);
#endif
  s_pces->seen_feat1_gen = the_mesh.feat1Generation();
  pcesNoteServers(false);   // servers known before the reboot are not "found" again
  // The saved server missing from contacts after the reboot: put it back now, not only
  // when the PCES page is opened, so Contacts and its filter show it.
  if (s_pces->server_saved && !pcesServer()) pcesReaddSavedServer();
  pcesBadgesChanged();   // badges from the restored state
}

// ---- the request engine --------------------------------------------------------------------
bool pcesSessionFresh(const uint8_t* srv) {
  return s_pces->session_valid && memcmp(s_pces->session_server, srv, PUB_KEY_SIZE) == 0 &&
         (uint32_t)(millis() - s_pces->session_ms) < kPcesSessionMs;
}
// The earliest moment the next PCES request may go: 12 s after the last one.
uint32_t pcesFloorAt() {
  return s_pces->have_last_req ? s_pces->last_req_ms + kPcesReqGapMs : millis();
}
void pcesEndRun() {
  if (s_pces->step == PST_INFO_WAIT || s_pces->step == PST_PATH_WAIT) the_mesh.cancelUIPingPending();
  s_pces->run = PRUN_NONE;
  s_pces->step = PST_IDLE;
  s_pces->dirty = true;
}
// Log in (unless a session is fresh), then do `next` at the next allowed moment.
void pcesBegin(uint8_t run, ContactInfo* srv, uint8_t next) {
  s_pces->run = run;
  s_pces->ask_both = true;
  s_pces->both_unsupported = false;
  s_pces->one_way_hop = -1;
  memcpy(s_pces->req_server, srv->id.pub_key, PUB_KEY_SIZE);
  if (pcesSessionFresh(srv->id.pub_key)) {
    s_pces->step = next;
    s_pces->send_at = pcesFloorAt();
    return;
  }
  s_pces->next_step = next;
  s_pces->attempt = 0;
  pcesSendLogin();
}
// (Re)send the guest login for the run in progress.
void pcesSendLogin() {
  ContactInfo* srv = the_mesh.lookupContactByPubKey(s_pces->req_server, PUB_KEY_SIZE);
  // Blank = PCES-only guest at a station. Keeps the stored route: the admin app's login
  // wipes it first, which would throw away a route PCES itself installed to the server.
  const int r = srv ? the_mesh.uiSendGuestLoginKeepPath(*srv) : MSG_SEND_FAILED;
  if (r != MSG_SEND_SENT_FLOOD && r != MSG_SEND_SENT_DIRECT) {
    if (s_pces->run != PRUN_AUTO) pcesLog(SET_TONE_DANGER, "%s", TR("Login not sent: radio busy."));
    pcesEndRun();
    return;
  }
  s_pces->attempt++;
  s_pces->step = PST_LOGIN_WAIT;
  s_pces->deadline = millis() + kPcesLoginWaitMs;
  if (s_pces->run != PRUN_AUTO) {
    if (s_pces->attempt == 1) pcesLog(SET_TONE_INFO, TR("Logging in to %s as a guest..."), pcesName(*srv));
    else pcesLog(SET_TONE_INFO, TR("No login reply (packet lost?): trying again, %u of %u..."), (unsigned)s_pces->attempt, (unsigned)pcesStepAttempts());
  }
}
bool pcesSend(uint8_t wait_step) {
  ContactInfo* srv = the_mesh.lookupContactByPubKey(s_pces->req_server, PUB_KEY_SIZE);
  if (!srv || the_mesh.hasUIRequestPending()) return false;
  const int r = the_mesh.uiSendBinaryRequest(*srv, s_pces->req, s_pces->req_len);
  if (r != MSG_SEND_SENT_FLOOD && r != MSG_SEND_SENT_DIRECT) return false;
  s_pces->step = wait_step;
  s_pces->deadline = millis() + kPcesReplyWaitMs;
  s_pces->last_req_ms = millis(); s_pces->have_last_req = true;
  s_pces->attempt++;
  return true;
}

// ---- step 1: first-hop candidates ----------------------------------------------------------
void pcesAddHop(const uint8_t* hop, const char* name) {
  if (s_pces->n_hops >= kPcesMaxFirstHops) return;
  for (int i = 0; i < s_pces->n_hops; ++i)
    if (memcmp(s_pces->hops[i].hop, hop, s_pces->width) == 0) return;
  // The target (or the server, for a path to it) is never its own first hop.
  if (s_pces->hop_exclude_set && memcmp(hop, s_pces->hop_exclude, s_pces->width) == 0) return;
  auto& h = s_pces->hops[s_pces->n_hops++];
  memcpy(h.hop, hop, s_pces->width);
  snprintf(h.name, sizeof h.name, "%s", name ? name : "");
  h.commsol = false;
}
const char* pcesNameForHop(const uint8_t* hop, uint8_t width) {
  const uint32_t n = the_mesh.getNumContacts();
  for (uint32_t i = 0; i < n; ++i) {
    ContactInfo c;
    if (the_mesh.getContactByIdx(i, c) && c.type == ADV_TYPE_REPEATER && memcmp(c.id.pub_key, hop, width) == 0)
      return contactShownName(c.id.pub_key, c.name);
  }
  return nullptr;
}
// Is this first hop (a `width`-byte hash) a Commsol node -- a PCES station's own identity?
bool pcesHopIsCommsol(const uint8_t* hop, uint8_t width) {
  const uint32_t n = the_mesh.getNumContacts();
  for (uint32_t i = 0; i < n; ++i) {
    ContactInfo c;
    if (the_mesh.getContactByIdx(i, c) && memcmp(c.id.pub_key, hop, width) == 0 &&
        PP::isCommsolNode(the_mesh.advertFeat1(c.id.pub_key)))
      return true;
  }
  return false;
}
// Up to kPcesMaxFirstHops first hops, from (in this order of preference):
//   1. the target's current first hop -- but when its stored route is the one PCES
//      installed, the first hop of the route before PCES, so a failed PCES route does not
//      keep feeding its own first hop back in;
//   2. repeaters this radio hears directly: Discover hits, best SNR first;
//   3. repeater contacts with a 0-hop route, most recently heard first.
// Commsol nodes (a PCES station's own identity: in monitor / no_tx mode it does not
// relay, and it is often the best-heard node) go after all ordinary candidates, never
// ahead of one (PcesProto::orderFirstHops).
void pcesFindFirstHops(const ContactInfo& t) {
  s_pces->n_hops = 0;
  struct Cand { uint8_t hop[PP::MAX_WIDTH]; char name[24]; uint16_t f1; };
  static Cand cand[16];
  int nc = 0;
  const uint8_t w = s_pces->width;
  auto add = [&](const uint8_t* hop, const char* name) {
    if (nc >= 16) return;
    for (int k = 0; k < nc; ++k) if (memcmp(cand[k].hop, hop, w) == 0) return;
    if (s_pces->hop_exclude_set && memcmp(hop, s_pces->hop_exclude, w) == 0) return;
    memcpy(cand[nc].hop, hop, w);
    snprintf(cand[nc].name, sizeof cand[nc].name, "%s", name ? name : "");
    cand[nc].f1 = pcesHopIsCommsol(hop, w) ? 0xC500 : 0;
    ++nc;
  };
  // 1. The target's first hop (or the one before PCES replaced its route).
  {
    uint8_t len = t.out_path_len;
    const uint8_t* path = t.out_path;
    if (const PcesAccepted* a = pcesAcceptedFor(t.id.pub_key)) {
      const bool is_pces_route = t.out_path_len == a->new_len &&
          memcmp(t.out_path, a->new_path, (size_t)(a->new_len & 63) * ((a->new_len >> 6) + 1)) == 0;
      if (is_pces_route) { len = a->old_len; path = a->old_path; }
    }
    const bool fixed = len != OUT_PATH_UNKNOWN && mesh::Packet::isValidPathLen(len);
    // Only at this run's width: a hash of another size is not this run's first hop.
    if (fixed && (len & 63) > 0 && (uint8_t)((len >> 6) + 1) == w) add(path, pcesNameForHop(path, w));
  }
  // 2. Repeaters this radio hears directly: Discover hits (heard direct), best SNR first.
  {
    MyMesh::DiscoverHit best[8]; int nb = 0;
    for (uint8_t i = 0; i < the_mesh.discoverCount() && nb < 8; ++i) {
      MyMesh::DiscoverHit h;
      // Heard directly: hop count 0 (the low 6 bits; the top 2 carry the hash size).
      if (the_mesh.discoverGet(i, h) && h.node_type == ADV_TYPE_REPEATER && (h.path_len & 63) == 0) best[nb++] = h;
    }
    for (int i = 0; i < nb; ++i)
      for (int j = i + 1; j < nb; ++j)
        if (best[j].our_snr_q4 > best[i].our_snr_q4) { MyMesh::DiscoverHit x = best[i]; best[i] = best[j]; best[j] = x; }
    for (int i = 0; i < nb; ++i) {
      ContactInfo* c = the_mesh.lookupContactByPubKey(best[i].pubkey, PUB_KEY_SIZE);
      add(best[i].pubkey, c ? pcesName(*c) : nullptr);
    }
  }
  // 3. Repeater contacts we reach directly (0-hop route), most recently heard first.
  {
    const uint32_t n = the_mesh.getNumContacts();
    for (int pass = 0; pass < 8 && nc < 16; ++pass) {
      int best = -1; uint32_t best_ts = 0; ContactInfo bc;
      for (uint32_t i = 0; i < n; ++i) {
        ContactInfo c;
        // Zero hops: the hop count (low 6 bits) is 0. The top 2 bits are the hash size, so a
        // direct route learned with 2-byte hashes is 0x40, not 0 (2026-11-29: NH-MANCH, direct,
        // was skipped). OUT_PATH_UNKNOWN (0xFF) has a count of 63, so it is skipped too.
        if (!the_mesh.getContactByIdx(i, c) || c.type != ADV_TYPE_REPEATER || (c.out_path_len & 63) != 0) continue;
        bool taken = false;
        for (int k = 0; k < nc; ++k) if (memcmp(cand[k].hop, c.id.pub_key, w) == 0) taken = true;
        if (taken) continue;
        if (best < 0 || c.last_advert_timestamp > best_ts) { best = (int)i; best_ts = c.last_advert_timestamp; bc = c; }
      }
      if (best < 0) break;
      add(bc.id.pub_key, pcesName(bc));
    }
  }
  // Ordinary repeaters first, Commsol nodes after; the first kPcesMaxFirstHops are asked.
  uint16_t f1[16]; uint8_t order[16];
  for (int k = 0; k < nc; ++k) f1[k] = cand[k].f1;
  PP::orderFirstHops(f1, nc, order);
  for (int k = 0; k < nc && s_pces->n_hops < kPcesMaxFirstHops; ++k) {
    const Cand& c = cand[order[k]];
    pcesAddHop(c.hop, c.name);
    if (s_pces->n_hops) s_pces->hops[s_pces->n_hops - 1].commsol = PP::isCommsolNode(c.f1);
  }
}

// ---- a test run -----------------------------------------------------------------------------
void pcesStartTest() {
  ContactInfo* t = pcesTarget();
  ContactInfo* srv = pcesServer();
  pcesLogClear();
  s_pces->have_answer = false; s_pces->can_use_anyway = false; s_pces->have_info = false;
  if (!t) { pcesLog(SET_TONE_WARN, "%s", TR("Choose a target first.")); return; }
  if (!srv) { pcesLog(SET_TONE_WARN, "%s", TR("No PCES server: pick one under PCES server.")); return; }
  if (memcmp(t->id.pub_key, srv->id.pub_key, PUB_KEY_SIZE) == 0) {
    pcesLog(SET_TONE_WARN, "%s", TR("The target is the PCES server itself: its route is asked automatically when its advert arrives."));
    return;
  }
  // Width: the target's stored hash size, else the one this node floods with.
  s_pces->width = pcesHasPath(*t) ? (uint8_t)((t->out_path_len >> 6) + 1)
                                  : (uint8_t)(the_mesh.getNodePrefs()->path_hash_mode + 1);
  if (s_pces->width > PP::MAX_WIDTH) s_pces->width = PP::MAX_WIDTH;
  // B: a relay is its own end; a companion's is its last relay.
  s_pces->b_is_contact = pcesIsRelay(*t);
  if (s_pces->b_is_contact) {
    memcpy(s_pces->b, t->id.pub_key, 4); s_pces->blen = 4;
  } else {
    const uint8_t th = pcesHasPath(*t) ? (uint8_t)(t->out_path_len & 63) : 0;
    if (th == 0) {
      pcesLog(SET_TONE_WARN, "%s", TR("A companion's route ends at its last relay, and none is known yet. Message it once so the mesh learns one, then tap Find Best Route."));
      return;
    }
    memcpy(s_pces->b, t->out_path + (size_t)(th - 1) * s_pces->width, s_pces->width);
    s_pces->blen = s_pces->width;
  }
  memcpy(s_pces->hop_exclude, t->id.pub_key, PUB_KEY_SIZE);
  s_pces->hop_exclude_set = s_pces->b_is_contact;
  pcesFindFirstHops(*t);
  char hx[12], line[96];
  if (s_pces->n_hops == 0) {
    pcesLog(SET_TONE_WARN, "%s", TR("1. First hop: no repeater is heard directly. Run Discover (or wait for adverts), then tap Find Best Route."));
    return;
  }
  size_t o = snprintf(line, sizeof line, "%s", TR("1. First hop:"));
  for (int i = 0; i < s_pces->n_hops; ++i) {
    pcesHex(s_pces->hops[i].hop, s_pces->width, hx, sizeof hx);
    o += snprintf(line + o, sizeof line - o, "%s %s%s%s%s", i ? "," : "", hx,
                  s_pces->hops[i].name[0] ? " (" : "", s_pces->hops[i].name, s_pces->hops[i].name[0] ? ")" : "");
    if (o >= sizeof line) break;
  }
  pcesLog(SET_TONE_HELP, "%s", line);
  s_pces->hop_i = 0;
  memcpy(s_pces->answer_for, t->id.pub_key, PUB_KEY_SIZE);
  pcesBegin(PRUN_TEST, srv, PST_INFO_SEND);
}

void pcesBuildPath(const uint8_t* a, uint8_t width, const uint8_t* b, uint8_t blen, bool b_is_contact) {
  PP::Plan& p = s_pces->plan;
  p = PP::Plan();
  p.width = width;
  memcpy(p.a, a, width); p.alen = width;
  if (blen) memcpy(p.b, b, blen);
  p.blen = blen;
  p.b_is_contact = b_is_contact;
  s_pces->req_len = (uint8_t)PP::encodePath(s_pces->req, p.a, p.alen, p.b, p.blen, p.width, s_pces->ask_both);
}

// Step 4 for a test run: does PCES's own data back the route?
void pcesAccept() {
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->answer_for, PUB_KEY_SIZE);
  if (!t) { pcesLog(SET_TONE_DANGER, "%s", TR("4. Target is no longer a contact.")); return; }
  const PP::PathAnswer& a = s_pces->ans;
  char snr[16], lim[16], rt[64];
  pcesFmtSnr(a.weakest_snr4, snr, sizeof snr);
  pcesFmtRoute(s_pces->route, s_pces->route_hops, s_pces->plan.width, rt, sizeof rt);
  pcesLog(SET_TONE_HELP, TR("3. Route %s, metric %u, weakest leg %s, %s"), rt, (unsigned)a.metric, snr,
          a.both_ways ? TR("good both ways") : TR("scored this way only"));
  const char* why = nullptr;
  char whyb[96];
  if (!s_pces->have_info) why = TR("no INFO from the server to judge it by");
  else if (a.weakest_snr4 == PP::SNR_NONE) why = TR("the weakest leg has no SNR");
  else if ((int)a.weakest_snr4 < (int)s_pces->info.decode_limit4 + kPcesMarginQ4) {
    pcesFmtSnr(s_pces->info.decode_limit4, lim, sizeof lim);
    snprintf(whyb, sizeof whyb, TR("weakest leg %s is less than 3 dB above the decode limit %s"), snr, lim);
    why = whyb;
  } else if (a.metric < kPcesMinMetric) {
    snprintf(whyb, sizeof whyb, TR("metric %u is under %u: PCES has too little or too weak data on this route"),
             (unsigned)a.metric, (unsigned)kPcesMinMetric);
    why = whyb;
  } else if (a.stale_leg) {
    // Commsol 2026-11-30: flags bit 2. A long-measured link keeps most of its metric for days
    // after nothing has crossed it, and it may have gone quiet because it broke.
    why = TR("a leg of the route is stale (not measured lately): PCES has no path over fresh links only");
  } else if (s_pces->info.newest_min > kPcesMaxDataAgeMin) {
    snprintf(whyb, sizeof whyb, TR("PCES's newest measurement is %u min old (max %u)"),
             (unsigned)s_pces->info.newest_min, (unsigned)kPcesMaxDataAgeMin);
    why = whyb;
  }
  if (why) {
    pcesLog(SET_TONE_WARN, TR("4. Not accepted: %s."), why);
    s_pces->can_use_anyway = true;
    return;
  }
  pcesInstall(true);
}

// Install the answer as the target's route, keeping the old one for Restore.
void pcesInstall(bool backed) {
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->answer_for, PUB_KEY_SIZE);
  if (!t || s_pces->route_hops < 0) return;
  PcesAccepted* slot = nullptr;
  for (auto& e : s_pces->accepted) if (e.used && memcmp(e.pub, t->id.pub_key, PUB_KEY_SIZE) == 0) slot = &e;   // keep the ORIGINAL
  if (!slot) {
    for (auto& e : s_pces->accepted) if (!e.used) { slot = &e; break; }
    if (!slot) {   // full: drop the oldest
      memmove(&s_pces->accepted[0], &s_pces->accepted[1], sizeof(PcesAccepted) * (kPcesAcceptedMax - 1));
      slot = &s_pces->accepted[kPcesAcceptedMax - 1];
    }
    memset(slot, 0, sizeof *slot);
    slot->used = true;
    memcpy(slot->pub, t->id.pub_key, PUB_KEY_SIZE);
    slot->old_len = t->out_path_len;
    memcpy(slot->old_path, t->out_path, sizeof slot->old_path);
  }
  pcesFmtRoute(s_pces->route, s_pces->route_hops, s_pces->plan.width, slot->route_txt, sizeof slot->route_txt);
  slot->metric = s_pces->ans.metric;
  slot->backed = backed;
  if (the_mesh.uiSetContactPath(t->id.pub_key, s_pces->route, (uint8_t)s_pces->route_hops, s_pces->plan.width)) {
    slot->new_len = t->out_path_len;
    memcpy(slot->new_path, t->out_path, sizeof slot->new_path);
    the_mesh.uiPinRoute(t->id.pub_key, true, s_pces->ans.metric);   // a failed Ping or a login must not wipe it
    pcesSaveAccepted();
    if (s_pces->ans.both_ways) {
      pcesSeedStart(*t, s_pces->run != PRUN_AUTO);   // and the far end's way back: the same route reversed
    } else if (s_pces->run != PRUN_AUTO) {
      // A plain PATH is scored in our direction only: its reverse was never checked.
      pcesLog(SET_TONE_INFO, TR("Return path not seeded: the route is scored this way only, so %s learns its own way back."),
              pcesName(*t));
    }
    pcesBadgesChanged();                    // the "PCES <score>" badge
    pcesLog(SET_TONE_OK, "%s", backed ? TR("4. Accepted and installed (unverified until used). Restore puts the old route back.")
                                      : TR("Installed anyway (unverified). Restore puts the old route back."));
  } else {
    pcesLog(SET_TONE_DANGER, "%s", TR("Route not installed: it does not fit."));
  }
  s_pces->can_use_anyway = false;
  s_pces->dirty = true;
}

// ---- automatic: best path to a PCES server whose advert we heard ---------------------------
bool pcesAskedRecently(const uint8_t* pub) {
  for (auto& a : s_pces->asked)
    if (a.used && memcmp(a.pub4, pub, 4) == 0) return (uint32_t)(millis() - a.ms) < kPcesAutoEveryMs;
  return false;
}
void pcesMarkAsked(const uint8_t* pub) {
  for (auto& a : s_pces->asked)
    if (a.used && memcmp(a.pub4, pub, 4) == 0) { a.ms = millis(); return; }
  auto& a = s_pces->asked[s_pces->asked_next];
  s_pces->asked_next = (uint8_t)((s_pces->asked_next + 1) % 8);
  memcpy(a.pub4, pub, 4); a.ms = millis(); a.used = true;
}
void pcesAutoAnswer() {
  ContactInfo* srv = the_mesh.lookupContactByPubKey(s_pces->req_server, PUB_KEY_SIZE);
  if (!srv || !g_lv.task || s_pces->route_hops < 0) return;
  memcpy(s_pces->answer_for, srv->id.pub_key, PUB_KEY_SIZE);
  s_pces->have_answer = true;
  char msg[96];
  // Thin data: the same metric floor as Find Best Route's step 4 (no INFO here, so that
  // floor is the check). Nothing installed; the answer stays on the page.
  if (s_pces->ans.metric < kPcesMinMetric) {
    snprintf(msg, sizeof msg, TR("PCES: best path to %s has metric %u (under %u): not installed."),
             pcesName(*srv), (unsigned)s_pces->ans.metric, (unsigned)kPcesMinMetric);
    g_lv.task->showAlert(msg, 2600);
    return;
  }
  if (s_pces->ans.stale_leg) {   // flags bit 2: no path over fresh links only
    snprintf(msg, sizeof msg, TR("PCES: best path to %s has a stale leg: not installed."), pcesName(*srv));
    g_lv.task->showAlert(msg, 2600);
    return;
  }
  // Install when there is no route yet, or when the route is one PCES installed earlier
  // (after a move it is likely stale). A route MeshCore learned itself is left alone.
  if (srv->out_path_len == OUT_PATH_UNKNOWN || the_mesh.uiRoutePinned(srv->id.pub_key)) {
    pcesInstall(true);
    snprintf(msg, sizeof msg, s_pces->mv_ask ? TR("PCES: moved, new route to %s (metric %u)")
                                             : TR("PCES: route to %s installed (metric %u)"),
             pcesName(*srv), (unsigned)s_pces->ans.metric);
  } else {
    snprintf(msg, sizeof msg, TR("PCES: best path to %s, metric %u. See PCES."), pcesName(*srv), (unsigned)s_pces->ans.metric);
  }
  g_lv.task->showAlert(msg, 2600);
}
void pcesAutoTick() {
  uint8_t pub[PUB_KEY_SIZE], hop[3], width = 0, hops = 0;
  if (the_mesh.takePcesAdvert(pub, hop, &width, &hops)) {
    if (!pcesAskedRecently(pub) && the_mesh.lookupContactByPubKey(pub, PUB_KEY_SIZE)) {
      memcpy(s_pces->auto_pub, pub, PUB_KEY_SIZE);
      memcpy(s_pces->auto_hop, hop, 3);
      s_pces->auto_width = width;
      s_pces->auto_seen_ms = millis();
      s_pces->auto_pending = true;
    }
  }
  if (!s_pces->auto_pending) return;
  if ((uint32_t)(millis() - s_pces->auto_seen_ms) > kPcesAutoHoldMs) { s_pces->auto_pending = false; return; }
  // Never under the user: not while the page is open or anything is in flight.
  if (s_pces->open || s_pces->run != PRUN_NONE || the_mesh.hasUIRequestPending()) return;
  if ((int32_t)(millis() - pcesFloorAt()) < 0) return;
  ContactInfo* srv = the_mesh.lookupContactByPubKey(s_pces->auto_pub, PUB_KEY_SIZE);
  s_pces->auto_pending = false;
  if (!srv) return;
  pcesMarkAsked(s_pces->auto_pub);   // asked, answered or not: once per server per 6 h
  s_pces->width = s_pces->auto_width;
  s_pces->have_answer = false;
  s_pces->n_hops = 1; s_pces->hop_i = 0;   // the relay that delivered the advert
  memcpy(s_pces->hops[0].hop, s_pces->auto_hop, s_pces->width);
  s_pces->hops[0].name[0] = 0;
  s_pces->mv_ask = false;
  pcesMoveBaseline(*srv);
  pcesBegin(PRUN_AUTO, srv, PST_PATH_SEND);
}

// ---- re-ask when this device moved more than kPcesMoveKm ---------------------------------
// The first hop to the server changes as we move (servers are fixed stations).
double pcesKm(double la1, double lo1, double la2, double lo2) {
  const double R = 6371.0, d2r = 0.017453292519943295;
  const double dla = (la2 - la1) * d2r, dlo = (lo2 - lo1) * d2r;
  const double a = sin(dla / 2) * sin(dla / 2) + cos(la1 * d2r) * cos(la2 * d2r) * sin(dlo / 2) * sin(dlo / 2);
  return 2 * R * atan2(sqrt(a), sqrt(1 - a));
}
// Where we were when the server's route was last asked.
void pcesMoveBaseline(const ContactInfo& srv) {
  memcpy(s_pces->mv_srv, srv.id.pub_key, PUB_KEY_SIZE);
  s_pces->mv_self_lat = g_lv.task ? g_lv.task->getNodeLat() : 0;
  s_pces->mv_self_lon = g_lv.task ? g_lv.task->getNodeLon() : 0;
  s_pces->mv_have = true;
}
void pcesMoveTick(uint32_t now) {
  if ((uint32_t)(now - s_pces->mv_check_ms) < kPcesMoveCheckMs) return;
  s_pces->mv_check_ms = now;
  ContactInfo* srv = pcesServer();
  if (!srv || !g_lv.task) return;
  const double sla = g_lv.task->getNodeLat(), slo = g_lv.task->getNodeLon();
  if (!s_pces->mv_have || memcmp(s_pces->mv_srv, srv->id.pub_key, PUB_KEY_SIZE) != 0) {
    pcesMoveBaseline(*srv);   // first sight of this server: start measuring from here
    return;
  }
  // PCES servers are fixed stations: only this device moving changes its first hop.
  if (sla == 0 && slo == 0) return;   // no position fix
  if (s_pces->mv_self_lat == 0 && s_pces->mv_self_lon == 0) {
    pcesMoveBaseline(*srv);   // our first fix since the last ask: measure from here
    return;
  }
  const double moved = pcesKm(s_pces->mv_self_lat, s_pces->mv_self_lon, sla, slo);
  if (moved <= kPcesMoveKm) return;
  // Moved: ask again -- never under the user, and not more than once per 2 min.
  if (s_pces->open || s_pces->run != PRUN_NONE || the_mesh.hasUIRequestPending()) return;
  if ((int32_t)(now - pcesFloorAt()) < 0) return;
  if (s_pces->mv_last_ask_ms && (uint32_t)(now - s_pces->mv_last_ask_ms) < kPcesMoveMinGapMs) return;
  s_pces->width = pcesHasPath(*srv) ? (uint8_t)((srv->out_path_len >> 6) + 1)
                                    : (uint8_t)(the_mesh.getNodePrefs()->path_hash_mode + 1);
  if (s_pces->width > PP::MAX_WIDTH) s_pces->width = PP::MAX_WIDTH;
  s_pces->b_is_contact = true;   // only for the exclusion below
  memcpy(s_pces->hop_exclude, srv->id.pub_key, PUB_KEY_SIZE);
  s_pces->hop_exclude_set = true;
  pcesFindFirstHops(*srv);
  if (s_pces->n_hops == 0) { pcesMoveBaseline(*srv); return; }   // nothing heard directly: wait for an advert
  s_pces->hop_i = 0;
  s_pces->mv_last_ask_ms = now;
  s_pces->mv_ask = true;
  s_pces->have_answer = false;
  pcesMoveBaseline(*srv);
  pcesBegin(PRUN_AUTO, srv, PST_PATH_SEND);
}

// ---- seed the far end's return path ------------------------------------------------------
// Installing a route only fixes our direction: the far end still answers along its own
// stored route to us, or floods. One standard PATH packet sent along the new route tells
// it to use the same route reversed (MyMesh::uiSeedReturnPath). A repeater or room keeps
// it only for a client on its access list, so a blank guest login goes first unless a
// guest session with it is fresh. Login retried like the rest (3 tries); the PATH packet
// goes once, 2.5 s after LOGIN_OK so it does not collide with the re-flooded login reply.
static constexpr uint32_t kPcesSeedLoginWaitMs = 15000;
void pcesSeedSend() {
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->seed_pub, PUB_KEY_SIZE);
  s_pces->seed_step = 0;
  if (!t) return;
  char rt[64];
  if (pcesHasPath(*t)) {
    const uint8_t n = t->out_path_len & 63, w = (uint8_t)((t->out_path_len >> 6) + 1);
    uint8_t rev[MAX_PATH_SIZE];
    for (uint8_t i = 0; i < n; ++i) memcpy(&rev[i * w], &t->out_path[(n - 1 - i) * w], w);
    pcesFmtRoute(rev, n, w, rt, sizeof rt);
  } else {
    snprintf(rt, sizeof rt, "-");
  }
  const bool ok = the_mesh.uiSeedReturnPath(t->id.pub_key);
  if (s_pces->seed_log) {
    if (ok) pcesLog(SET_TONE_OK, TR("Return path seeded: %s will reply via %s."), pcesName(*t), rt);
    else pcesLog(SET_TONE_WARN, "%s", TR("Return path not seeded: no fixed route to send it along."));
  }
}
void pcesSeedLogin() {
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->seed_pub, PUB_KEY_SIZE);
  const int r = t ? the_mesh.uiSendGuestLoginKeepPath(*t) : MSG_SEND_FAILED;
  if (r != MSG_SEND_SENT_FLOOD && r != MSG_SEND_SENT_DIRECT) {
    s_pces->seed_step = 0;
    if (s_pces->seed_log) pcesLog(SET_TONE_WARN, "%s", TR("Return path not seeded: login not sent."));
    return;
  }
  s_pces->seed_attempt++;
  s_pces->seed_step = 1;
  s_pces->seed_deadline = millis() + kPcesSeedLoginWaitMs;
}
void pcesSeedStart(const ContactInfo& t, bool log) {
  memcpy(s_pces->seed_pub, t.id.pub_key, PUB_KEY_SIZE);
  s_pces->seed_log = log;
  s_pces->seed_attempt = 0;
  if (pcesIsRelay(t) && !pcesSessionFresh(t.id.pub_key)) {
    if (log) pcesLog(SET_TONE_INFO, TR("Seeding the return path: logging in to %s as a guest first..."), pcesName(t));
    pcesSeedLogin();
  } else {
    s_pces->seed_step = 2;
    s_pces->seed_at = millis() + kPcesAfterLoginMs;
  }
}
void pcesSeedTick(uint32_t now) {
  if (s_pces->seed_step == 1 && (int32_t)(now - s_pces->seed_deadline) >= 0) {
    if (s_pces->seed_attempt < kPcesMaxAttempts) { pcesSeedLogin(); s_pces->dirty = true; return; }
    s_pces->seed_step = 0;
    if (s_pces->seed_log) pcesLog(SET_TONE_WARN, TR("Return path not seeded: no login reply after %u tries."), (unsigned)kPcesMaxAttempts);
  } else if (s_pces->seed_step == 2 && (int32_t)(now - s_pces->seed_at) >= 0) {
    pcesSeedSend();
    s_pces->dirty = true;
  }
}

// ---- replies (from UITask's mesh callbacks) ---------------------------------------------
bool pcesOnLoginResult(const ContactInfo& contact, bool success, uint8_t) {
  if (s_pces && s_pces->seed_step == 1 && memcmp(contact.id.pub_key, s_pces->seed_pub, PUB_KEY_SIZE) == 0 &&
      !(s_pces->step == PST_LOGIN_WAIT && memcmp(contact.id.pub_key, s_pces->req_server, PUB_KEY_SIZE) == 0)) {
    if (success) {
      s_pces->seed_step = 2;
      s_pces->seed_at = millis() + kPcesAfterLoginMs;
    } else {
      s_pces->seed_step = 0;
      if (s_pces->seed_log) pcesLog(SET_TONE_WARN, "%s", TR("Return path not seeded: the login was refused."));
    }
    s_pces->dirty = true;
    return true;
  }
  if (!s_pces || s_pces->step != PST_LOGIN_WAIT ||
      memcmp(contact.id.pub_key, s_pces->req_server, PUB_KEY_SIZE) != 0) return false;
  if (!success) {
    if (s_pces->run != PRUN_AUTO) pcesLog(SET_TONE_DANGER, "%s", TR("Login refused by the PCES server."));
#if PCES_AUTOBENCH
    if (s_pces->run == PRUN_AB) { pcesEndRun(); pcesAbAnswer(false); return true; }
#endif
    pcesEndRun();
    return true;
  }
  memcpy(s_pces->session_server, s_pces->req_server, PUB_KEY_SIZE);
  s_pces->session_ms = millis(); s_pces->session_valid = true;
  s_pces->step = s_pces->next_step;   // what pcesBegin was asked to do next
  s_pces->attempt = 0;
  const uint32_t after = millis() + kPcesAfterLoginMs, floor_at = pcesFloorAt();
  s_pces->send_at = (int32_t)(after - floor_at) > 0 ? after : floor_at;
  if (s_pces->run != PRUN_AUTO) pcesLog(SET_TONE_HELP, "%s", TR("Logged in."));
  s_pces->dirty = true;
  return true;
}

// Send the next PATH request at the next allowed moment.
bool pcesSchedulePath() {
  s_pces->step = PST_PATH_SEND;
  s_pces->attempt = 0;
  s_pces->send_at = pcesFloorAt();
  return true;
}
// A PATH answer gave no route: what to ask next. PATH BOTH WAYS from every first hop; then,
// if PCES knew one of them, one plain PATH from it. A server from before PATH BOTH WAYS gets
// plain PATH from every first hop, as before it existed. Returns false when nothing is left.
// At most n_hops + 1 requests (with INFO, within the server's 5 a minute).
bool pcesNextPathRequest() {
  const bool log = s_pces->run != PRUN_AUTO;
  const uint8_t st = s_pces->ans.status;
  if (s_pces->ask_both && st == PP::ST_UNSUPPORTED) {
    s_pces->ask_both = false;
    s_pces->both_unsupported = true;
    if (log) pcesLog(SET_TONE_INFO, "%s", TR("3. This server has no PATH BOTH WAYS (older Commsol): asking a plain PATH; no return path will be seeded."));
    return pcesSchedulePath();   // the same first hop again
  }
  if (s_pces->ask_both) {
    if (st == PP::ST_NO_PATH && s_pces->one_way_hop < 0) s_pces->one_way_hop = (int8_t)s_pces->hop_i;
    if (++s_pces->hop_i < s_pces->n_hops) return pcesSchedulePath();
    if (s_pces->one_way_hop < 0) return false;
    s_pces->ask_both = false;
    s_pces->hop_i = (uint8_t)s_pces->one_way_hop;
    if (log) pcesLog(SET_TONE_INFO, "%s", TR("3. No path measured both ways: asking a plain PATH; no return path will be seeded."));
    return pcesSchedulePath();
  }
  if (s_pces->both_unsupported && ++s_pces->hop_i < s_pces->n_hops) return pcesSchedulePath();
  return false;   // the one plain PATH after "no path both ways" found nothing either
}

bool pcesOnBinaryReply(const ContactInfo& contact, const uint8_t* data, size_t len) {
  if (!s_pces || (s_pces->step != PST_INFO_WAIT && s_pces->step != PST_PATH_WAIT) ||
      memcmp(contact.id.pub_key, s_pces->req_server, PUB_KEY_SIZE) != 0) return false;
  s_pces->dirty = true;
  if (s_pces->step == PST_INFO_WAIT) {
    if (PP::decodeInfo(data, len, s_pces->info)) {
      s_pces->have_info = true;
      const PP::InfoAnswer& i = s_pces->info;
      char lim[16]; pcesFmtSnr(i.decode_limit4, lim, sizeof lim);
      pcesLog(SET_TONE_HELP, TR("2. Server: %u links over %u h, newest %u min old, SF%u, limit %s"),
              (unsigned)i.links, (unsigned)i.window_h, (unsigned)i.newest_min, (unsigned)i.sf, lim);
    } else {
      pcesLog(SET_TONE_WARN, TR("2. INFO: %s"), TR(PP::statusText(s_pces->info.status)));
    }
    if (s_pces->run == PRUN_INFO) { pcesEndRun(); return true; }
    s_pces->step = PST_PATH_SEND;
    s_pces->attempt = 0;
    s_pces->send_at = pcesFloorAt();
    return true;
  }
  // PATH
  const bool ok = PP::decodePath(data, len, s_pces->plan.width, s_pces->ans);
  if (ok) s_pces->route_hops = PP::routeFromAnswer(s_pces->plan, s_pces->ans, s_pces->route);
#if PCES_AUTOBENCH
  if (s_pces->run == PRUN_AB) { pcesEndRun(); pcesAbAnswer(ok && s_pces->route_hops >= 0); return true; }
#endif
  if (s_pces->run == PRUN_AUTO) {
    if (ok && s_pces->route_hops >= 0) { pcesAutoAnswer(); pcesEndRun(); return true; }
    if (!pcesNextPathRequest()) pcesEndRun();   // PCES has nothing from that first hop: the next request
    return true;
  }
  if (ok && s_pces->route_hops >= 0) {
    s_pces->have_answer = true;
    pcesAccept();
    pcesEndRun();
    return true;
  }
  char hx[12]; pcesHex(s_pces->hops[s_pces->hop_i].hop, s_pces->width, hx, sizeof hx);
  if (!ok && s_pces->ans.status == PP::ST_A_UNKNOWN && s_pces->hops[s_pces->hop_i].commsol)
    pcesLog(SET_TONE_WARN, TR("3. %s (PCES station): not relaying, trying the next first hop"), hx);
  else
    pcesLog(SET_TONE_WARN, TR("3. From %s: %s"), hx,
            ok ? TR("answer does not start at that hop") : TR(PP::statusText(s_pces->ans.status)));
  // PCES does not know this first hop (or has no path from it): the next request.
  if (!pcesNextPathRequest()) {
    pcesLog(SET_TONE_WARN, "%s", TR("No route found from any first hop."));
    pcesEndRun();
  }
  return true;
}

// ---- the service tick ---------------------------------------------------------------------
void pcesTimerCb(lv_timer_t*) {
  if (!s_pces) return;
  const uint32_t now = millis();
  pcesLoadState();
#if defined(ESP32)
  // A server saved by an older build has no name/type stored with it: add them once the
  // contact is there, so it can be put back later if it goes missing.
  if (s_pces->server_saved && !s_pces->server_info_ok) {
    PcesServerInfo si;
    const bool have = touchPrefsGetPcesBlob("pces_si", &si, sizeof si) == sizeof si && si.ver == 1 &&
                      memcmp(si.pub, s_pces->server, PUB_KEY_SIZE) == 0;
    if (have) s_pces->server_info_ok = true;
    else if (pcesServer()) { pcesSaveServer(s_pces->server); s_pces->server_info_ok = true; }
  }
#endif
  // A PCES marker appeared or changed (an advert): redraw the badges now, and save the
  // markers -- at most once a minute, they only change when a node changes its advert.
  if (the_mesh.feat1Generation() != s_pces->seen_feat1_gen) {
    s_pces->seen_feat1_gen = the_mesh.feat1Generation();
    pcesBadgesChanged();
    pcesNoteServers(true);   // a new PCES server: toast + its own chime
    s_pces->marks_dirty = true;
    if (s_pces->open) s_pces->dirty = true;
  }
  if (s_pces->marks_dirty && (uint32_t)(now - s_pces->marks_saved_ms) > 60000u) {
    s_pces->marks_dirty = false; s_pces->marks_saved_ms = now;
    pcesSaveMarks();
  }
  switch (s_pces->step) {
    case PST_LOGIN_WAIT:
    case PST_INFO_WAIT:
    case PST_PATH_WAIT:
      if ((int32_t)(now - s_pces->deadline) >= 0) {
        // No answer. A found PCES server is all but always up, so this is almost always a
        // lost packet (ours or the reply): try again, up to kPcesMaxAttempts per step.
        const bool login = s_pces->step == PST_LOGIN_WAIT;
        if (!login) the_mesh.cancelUIPingPending();   // free the slot; a late reply is ignored (tag)
        if (s_pces->attempt < pcesStepAttempts()) {
          if (login) {
            pcesSendLogin();
          } else {
            const bool info = s_pces->step == PST_INFO_WAIT;
            if (s_pces->run != PRUN_AUTO)
              pcesLog(SET_TONE_INFO, TR("No answer (packet lost?): asking again, %u of %u, after the 12 s gap..."),
                      (unsigned)(s_pces->attempt + 1), (unsigned)pcesStepAttempts());
            s_pces->step = info ? PST_INFO_SEND : PST_PATH_SEND;
            s_pces->send_at = pcesFloorAt();
          }
          s_pces->dirty = true;
          break;
        }
        s_pces->session_valid = false;   // a station restart, or a full client list, drops guests
        if (s_pces->run != PRUN_AUTO)
          pcesLog(SET_TONE_WARN, TR("No answer from PCES after %u tries: check the station is in range and running."),
                  (unsigned)pcesStepAttempts());
#if PCES_AUTOBENCH
        if (s_pces->run == PRUN_AB) { pcesAbLog("no answer from PCES after %u tries", (unsigned)pcesStepAttempts()); pcesEndRun(); pcesAbAnswer(false); break; }
#endif
        pcesEndRun();
      }
      break;
    case PST_INFO_SEND:
      if ((int32_t)(now - s_pces->send_at) >= 0) {
        s_pces->req_len = (uint8_t)PP::encodeInfo(s_pces->req);
        if (pcesSend(PST_INFO_WAIT)) { if (s_pces->run != PRUN_AUTO) pcesLog(SET_TONE_INFO, "%s", TR("2. Asking the server for INFO...")); }
        else s_pces->send_at = now + 1000;   // the UI slot is busy: try again shortly
        s_pces->dirty = true;
      }
      break;
    case PST_PATH_SEND:
      if ((int32_t)(now - s_pces->send_at) >= 0) {
        if (s_pces->run == PRUN_TEST)
          pcesBuildPath(s_pces->hops[s_pces->hop_i].hop, s_pces->width, s_pces->b, s_pces->blen, s_pces->b_is_contact);
        else if (s_pces->run == PRUN_AUTO)   // the best path from a first hop to the station itself
          pcesBuildPath(s_pces->hops[s_pces->hop_i].hop, s_pces->width, nullptr, 0, false);
        else if (s_pces->run == PRUN_AB)     // autobench: PATH BOTH WAYS from the first hop to the target
          pcesBuildPath(s_pces->hops[0].hop, s_pces->width, s_pces->b, s_pces->blen, true);
        if (pcesSend(PST_PATH_WAIT)) {
          if (s_pces->run == PRUN_TEST) {
            char a[12], b[20];
            pcesHex(s_pces->plan.a, s_pces->plan.alen, a, sizeof a);
            pcesHex(s_pces->plan.b, s_pces->plan.blen, b, sizeof b);
            pcesLog(SET_TONE_INFO, TR("3. Asking %s %s > %s..."), s_pces->ask_both ? "PATH BOTH WAYS" : "PATH", a, b);
          }
        } else {
          s_pces->send_at = now + 1000;
        }
        s_pces->dirty = true;
      }
      break;
    default:
      break;
  }
  if (s_pces->trace_tag && (uint32_t)(now - s_pces->trace_ms) >= kPcesTraceWaitMs) {
    s_pces->trace_tag = 0;
    if (s_pces->cmp_waiting) pcesBenchMissed();   // not back
    else pcesLog(SET_TONE_WARN, "%s", TR("Trace: no reply in 20 s. A hop on this route may not be reachable."));
  }
  pcesCompareTick(now);
#if PCES_AUTOBENCH
  // The autobench build transmits only its own run: no automatic asks, move re-asks or
  // return-path seeds (nothing is installed, so there is nothing to seed).
  pcesAbTick(now);
#else
  pcesSeedTick(now);
  if (s_pces->run == PRUN_NONE && s_pces->seed_step == 0) pcesAutoTick();
  if (s_pces->run == PRUN_NONE && s_pces->seed_step == 0) pcesMoveTick(now);
#endif
  if (s_pces->dirty) { s_pces->dirty = false; if (s_pces->open) pcesRender(); }
}

// ---- trace route -----------------------------------------------------------------------------
// A TRACE out along `path` (raw out_path_len `len`) to contact `t` and back. A repeater /
// room turns the trace itself; a companion never relays a trace, so its trace turns at the
// route's last relay. Returns the tag (0 = not sent); `why` says why not.
uint32_t pcesTraceAlong(const ContactInfo& t, uint8_t len, const uint8_t* path, const char** why) {
  ContactInfo turn = t;
  turn.out_path_len = len;
  memcpy(turn.out_path, path, sizeof turn.out_path);
  const bool has = len != OUT_PATH_UNKNOWN && mesh::Packet::isValidPathLen(len);
  const uint8_t hops = has ? (uint8_t)(len & 63) : 0;
  if (!pcesIsRelay(t)) {
    if (hops == 0) { *why = TR("no route through relays to trace"); return 0; }
    const uint8_t w = (uint8_t)((len >> 6) + 1);
    memset(turn.id.pub_key, 0, PUB_KEY_SIZE);
    memcpy(turn.id.pub_key, path + (size_t)(hops - 1) * w, w);
    turn.out_path_len = (uint8_t)(((w - 1) << 6) | (hops - 1));
  } else if (!has) {
    *why = TR("it floods: no fixed route to trace");
    return 0;
  }
  const uint32_t tag = the_mesh.uiSendTraceRoute(turn);
  if (!tag) *why = TR("radio busy or route too long");
  return tag;
}
bool pcesTraceBusy() { return s_pces->trace_tag || s_ui_ping_deadline_ms != 0; }

void pcesTraceCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  ContactInfo* t = pcesTarget();
  if (!t) return;
  const uint32_t now = millis();
  if (pcesTraceBusy() || s_pces->cmp_active) { pcesLog(SET_TONE_WARN, "%s", TR("A trace or ping is already waiting.")); pcesRender(); return; }
  if (s_pces->trace_last_ms && (uint32_t)(now - s_pces->trace_last_ms) < kPcesTraceGapMs) {
    pcesLog(SET_TONE_WARN, TR("Wait %u s: every hop answers a trace."), (unsigned)((kPcesTraceGapMs - (now - s_pces->trace_last_ms) + 999) / 1000));
    pcesRender(); return;
  }
  const char* why = nullptr;
  const uint32_t tag = pcesTraceAlong(*t, t->out_path_len, t->out_path, &why);
  if (!tag) { pcesLog(SET_TONE_WARN, TR("Trace not sent: %s."), why); pcesRender(); return; }
  char rt[64]; pcesFmtContactRoute(*t, rt, sizeof rt);
  s_pces->trace_tag = tag; s_pces->trace_ms = now; s_pces->trace_last_ms = now;
  pcesLog(SET_TONE_INFO, TR("Trace: out along %s and back..."), rt);
  pcesRender();
}

// ---- benchmark: the default route vs the PCES route (a dev tool) -------------------------
// Traces along each, alternating (default first), N per route, a fixed gap apart. Same test
// both ways: delivered or not, round trip, weakest hop SNR (every hop's reading, out and
// back). Statistics as samples come in (PcesStats.h), every sample appended to a CSV on the
// UI data filesystem for offline analysis. Nothing is installed or changed. Runs with the
// page closed; one trace at a time, shared with "Trace route".
const PcesAccepted* pcesAcceptedFor(const uint8_t* pub) {
  for (const auto& a : s_pces->accepted) if (a.used && memcmp(a.pub, pub, PUB_KEY_SIZE) == 0) return &a;
  return nullptr;
}
// The two routes for a target: (default, PCES). From the accepted list when PCES
// installed a route; else the stored route vs the last answer for this target.
bool pcesCmpRoutes(const ContactInfo& t, uint8_t* dlen, uint8_t* dpath, uint8_t* plen, uint8_t* ppath) {
  if (const PcesAccepted* a = pcesAcceptedFor(t.id.pub_key)) {
    *dlen = a->old_len; memcpy(dpath, a->old_path, MAX_PATH_SIZE);
    *plen = a->new_len; memcpy(ppath, a->new_path, MAX_PATH_SIZE);
    return true;
  }
  if (s_pces->have_answer && s_pces->route_hops >= 0 && memcmp(s_pces->answer_for, t.id.pub_key, PUB_KEY_SIZE) == 0) {
    *dlen = t.out_path_len; memcpy(dpath, t.out_path, MAX_PATH_SIZE);
    *plen = (uint8_t)(((s_pces->plan.width - 1) << 6) | s_pces->route_hops);
    memset(ppath, 0, MAX_PATH_SIZE);
    memcpy(ppath, s_pces->route, (size_t)s_pces->route_hops * s_pces->plan.width);
    return true;
  }
  return false;
}
bool pcesFloods(uint8_t len) { return len == OUT_PATH_UNKNOWN || !mesh::Packet::isValidPathLen(len); }
uint8_t pcesBenchRounds() { return kPcesBenchRounds[s_pces->bench_rounds_i % (sizeof kPcesBenchRounds)]; }
uint32_t pcesBenchGapMs() { return 1000u * kPcesBenchGapS[s_pces->bench_gap_i % (sizeof kPcesBenchGapS)]; }
// Which route turn i samples: 0 default, 1 PCES. ABAB, or ABBA blocks (D P P D ...).
int pcesBenchSide(uint32_t i) {
  if (!s_pces->bench_abba) return (int)(i & 1);
  const uint32_t r = i % 4;
  return (r == 1 || r == 2) ? 1 : 0;
}

void pcesBenchCsvSample(int side, const PcesSample& sm, const char* hops_txt) {
  if (!s_pces->bench_csv[0]) return;
  char line[160];
  if (sm.ok)
    snprintf(line, sizeof line, "%u,%lu,%s,1,%u,%.2f,%s\n", (unsigned)s_pces->cmp_i, (unsigned long)(millis() - s_pces->cmp_t0),
             side ? "pces" : "default", (unsigned)sm.rtt_ms, sm.weakest4 / 4.0, hops_txt ? hops_txt : "");
  else
    snprintf(line, sizeof line, "%u,%lu,%s,0,,,\n", (unsigned)s_pces->cmp_i, (unsigned long)(millis() - s_pces->cmp_t0),
             side ? "pces" : "default");
  if (!pcesCsvWrite(s_pces->bench_csv, line, false)) s_pces->bench_csv[0] = 0;   // stop trying
}

bool pcesSameRoute(const PcesCmpSide& a, const PcesCmpSide& b) {
  if (a.len != b.len) return false;
  const int n = (a.len & 63) * ((a.len >> 6) + 1);
  return memcmp(a.path, b.path, n) == 0;
}
// With both routes fixed: start sampling, or say why not.
void pcesBenchBegin() {
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->cmp_for, PUB_KEY_SIZE);
  auto& d = s_pces->cmp[0]; auto& p = s_pces->cmp[1];
  s_pces->bench_discovering = false;
  if (!t) { snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s", TR("Target is no longer a contact.")); s_pces->dirty = true; return; }
  if (pcesSameRoute(d, p)) {
    snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s", TR("The default path is the PCES route: nothing to compare."));
    s_pces->dirty = true;
    return;
  }
  if (!pcesIsRelay(*t) && (d.len & 63) == 0) {
    snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s", TR("The default path is direct (no relays): a companion does not relay a trace, so there is nothing to sample."));
    s_pces->dirty = true;
    return;
  }
  s_pces->bench_msg[0] = 0;
  s_pces->cmp_active = true; s_pces->cmp_done = false; s_pces->cmp_waiting = false;
  s_pces->cmp_i = 0;
  s_pces->cmp_t0 = millis();
  const uint32_t floor_at = s_pces->trace_last_ms ? s_pces->trace_last_ms + kPcesTraceGapMs : millis();
  s_pces->cmp_next_at = (int32_t)(floor_at - millis()) > 0 ? floor_at : millis();
  // CSV: /pces/bench-<clock>.csv, a commented header, then one row per sample.
  const uint32_t now_s = the_mesh.getRTCClock() ? the_mesh.getRTCClock()->getCurrentTime() : 0;
  {
    unsigned long stamp = now_s ? now_s : millis() / 1000;
    snprintf(s_pces->bench_csv, sizeof s_pces->bench_csv, "/pces/bench-%lu.csv", stamp);
    for (int k = 0; k < 20 && pcesFileExists(s_pces->bench_csv); ++k)   // never append to an older run
      snprintf(s_pces->bench_csv, sizeof s_pces->bench_csv, "/pces/bench-%lu.csv", ++stamp);
  }
  char dr[64], pr[64], head[520];
  pcesFmtRoute(d.path, d.len & 63, (d.len >> 6) + 1, dr, sizeof dr);
  pcesFmtRoute(p.path, p.len & 63, (p.len >> 6) + 1, pr, sizeof pr);
  snprintf(head, sizeof head,
           "# PCES route benchmark: target=%s, default=%s, pces=%s, rounds=%u per route, gap=%lu s, epoch=%lu%s%s\n"
           "seq,ms,route,delivered,rtt_ms,weakest_snr_db,hop_snrs_db\n",
           pcesName(*t), dr, pr, (unsigned)pcesBenchRounds(), (unsigned long)(pcesBenchGapMs() / 1000), (unsigned long)now_s,
           s_pces->bench_extra[0] ? ", " : "", s_pces->bench_extra);
  if (!pcesCsvWrite(s_pces->bench_csv, head, true)) s_pces->bench_csv[0] = 0;
  s_pces->dirty = true;
}
// The default side is MeshCore's own fixed path to the target, never a flood. When none
// is known, find it first with a flooded discovery (MyMesh::uiDiscoverPath): the reply
// carries the path back, and the target's stored route is left as it was.
void pcesCompareCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  ContactInfo* t = pcesTarget();
  if (!t || s_pces->cmp_active || s_pces->bench_discovering || s_pces->run != PRUN_NONE) return;
  auto& d = s_pces->cmp[0]; auto& p = s_pces->cmp[1];
  memset(s_pces->cmp, 0, sizeof s_pces->cmp);
  s_pces->bench_csv[0] = 0;
  s_pces->cmp_done = false;
  if (!pcesCmpRoutes(*t, &d.len, d.path, &p.len, p.path)) return;
  memcpy(s_pces->cmp_for, t->id.pub_key, PUB_KEY_SIZE);
  if (!pcesFloods(d.len)) { pcesBenchBegin(); pcesRender(); return; }
  if (the_mesh.hasUIRequestPending()) {
    snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s", TR("Another request is in flight. Try again shortly."));
    pcesRender(); return;
  }
  const int r = the_mesh.uiDiscoverPath(*t);
  if (r != MSG_SEND_SENT_FLOOD && r != MSG_SEND_SENT_DIRECT) {
    snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s", TR("Path discovery not sent: radio busy."));
    pcesRender(); return;
  }
  s_pces->bench_discovering = true;
  s_pces->bench_disc_deadline = millis() + kPcesDiscoverWaitMs;
  snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s",
           TR("No fixed default path: finding the one MeshCore would learn (one flooded discovery)..."));
  pcesRender();
}
void pcesCompareStopCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  s_pces->cmp_active = false; s_pces->cmp_waiting = false; s_pces->trace_tag = 0;
  if (s_pces->bench_discovering) { s_pces->bench_discovering = false; the_mesh.uiCancelPathDiscovery(); s_pces->bench_msg[0] = 0; }
  else s_pces->cmp_done = true;
  pcesRender();
}
void pcesBenchRoundsCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces || s_pces->cmp_active) return;
  s_pces->bench_rounds_i = (uint8_t)((s_pces->bench_rounds_i + 1) % sizeof kPcesBenchRounds);
  pcesRender();
}
void pcesBenchGapCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces || s_pces->cmp_active) return;
  s_pces->bench_gap_i = (uint8_t)((s_pces->bench_gap_i + 1) % sizeof kPcesBenchGapS);
  pcesRender();
}
// A trace the benchmark sent got no answer in time.
void pcesBenchMissed() {
  PcesCmpSide& side = s_pces->cmp[pcesBenchSide(s_pces->cmp_i - 1)];
  PcesSample sm{0, 0, 0};
  if (side.sent > 0 && side.sent <= kPcesBenchMax) side.s[side.sent - 1] = sm;
  pcesBenchCsvSample(pcesBenchSide(s_pces->cmp_i - 1), sm, nullptr);
  s_pces->cmp_waiting = false;
  s_pces->dirty = true;
}
// One step of a benchmark, from the service tick.
void pcesCompareTick(uint32_t now) {
  if (s_pces->bench_discovering) {
    auto& d = s_pces->cmp[0];
    if (the_mesh.uiTakeDiscoveredPath(&d.len, d.path)) {
      pcesBenchBegin();
    } else if ((int32_t)(now - s_pces->bench_disc_deadline) >= 0) {
      the_mesh.uiCancelPathDiscovery();
      s_pces->bench_discovering = false;
      snprintf(s_pces->bench_msg, sizeof s_pces->bench_msg, "%s",
               TR("Path discovery got no reply in 30 s: no default path to compare with. Not retried."));
      s_pces->dirty = true;
    }
    return;
  }
  if (!s_pces->cmp_active || s_pces->cmp_waiting) return;
#if PCES_AUTOBENCH
  if (pcesAbStopping()) { s_pces->cmp_active = false; s_pces->cmp_done = true; s_pces->dirty = true; return; }
#endif
  if (s_pces->cmp_i >= 2u * pcesBenchRounds()) { s_pces->cmp_active = false; s_pces->cmp_done = true; s_pces->dirty = true; return; }
  if ((int32_t)(now - s_pces->cmp_next_at) < 0 || pcesTraceBusy()) return;
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->cmp_for, PUB_KEY_SIZE);
  if (!t) { s_pces->cmp_active = false; s_pces->cmp_done = true; s_pces->dirty = true; return; }
  const int which = pcesBenchSide(s_pces->cmp_i);
  PcesCmpSide& side = s_pces->cmp[which];
  const char* why = nullptr;
  const uint32_t tag = pcesTraceAlong(*t, side.len, side.path, &why);
  ++s_pces->cmp_i;
  s_pces->cmp_next_at = now + pcesBenchGapMs();
  if (side.sent < kPcesBenchMax) side.sent++;
  if (!tag) { pcesBenchMissed(); s_pces->cmp_waiting = false; return; }   // not sent counts as not back
#if PCES_AUTOBENCH
  pcesAbTraceSent();
#endif
  s_pces->trace_tag = tag; s_pces->trace_ms = now; s_pces->trace_last_ms = now;
  s_pces->cmp_waiting = true;
  s_pces->dirty = true;
}

bool pcesOnTraceResult(uint32_t tag, int8_t their_snr, int8_t our_snr, uint8_t extra_hops, const int8_t* extra) {
  if (!s_pces || !tag || tag != s_pces->trace_tag) return false;
  s_pces->trace_tag = 0;
  const uint32_t rtt = millis() - s_pces->trace_ms;
  if (s_pces->cmp_waiting) {   // a benchmark trace: record the sample
    const int which = pcesBenchSide(s_pces->cmp_i - 1);
    PcesCmpSide& side = s_pces->cmp[which];
    int8_t w = their_snr < our_snr ? their_snr : our_snr;
    char hops[96]; size_t o = snprintf(hops, sizeof hops, "%.2f", their_snr / 4.0);
    for (int i = 0; i < extra_hops && extra; ++i) {
      if (extra[i] < w) w = extra[i];
      if (o < sizeof hops) o += snprintf(hops + o, sizeof hops - o, " %.2f", extra[i] / 4.0);
    }
    if (o < sizeof hops) snprintf(hops + o, sizeof hops - o, " %.2f", our_snr / 4.0);
    PcesSample sm{ (uint16_t)(rtt > 65535 ? 65535 : rtt), w, 1 };
    if (side.sent > 0 && side.sent <= kPcesBenchMax) side.s[side.sent - 1] = sm;
    side.back++;
    pcesBenchCsvSample(which, sm, hops);
    s_pces->cmp_waiting = false;
    s_pces->dirty = true;
    return true;
  }
  char line[96], v[12];
  size_t o = snprintf(line, sizeof line, TR("Trace back in %u ms. SNR per hop:"), (unsigned)rtt);
  pcesFmtSnr(their_snr, v, sizeof v);
  o += snprintf(line + o, sizeof line - o, " %s", v);
  for (int i = 0; i < extra_hops && extra && o < sizeof line; ++i) {
    pcesFmtSnr(extra[i], v, sizeof v);
    o += snprintf(line + o, sizeof line - o, ", %s", v);
  }
  if (o < sizeof line) { pcesFmtSnr(our_snr, v, sizeof v); snprintf(line + o, sizeof line - o, TR(" (us: %s)"), v); }
  pcesLog(SET_TONE_OK, "%s", line);
  return true;
}

#if PCES_AUTOBENCH
// ---- PCES autobench: a one-off unattended route benchmark at boot (PCES_AUTOBENCH builds) --
// Mike's request via the Commsol session (2026-12-01; target list 2026-12-03): confirm
// "PCES route vs MeshCore's default path" on a fixed list of targets, first hop 5F21, with
// ABBA ordering. Never built into the normal firmware. (Steps below as first written; the
// current rule is in PCES.md "Autobench" and at the top of each run log.)
//  1. Waits until the PCES server's advert (marker 0xC5xx, PCES bit) is heard live; gives
//     up after 10 min.
//  2. Targets, by a fixed rule logged at the top of the run log: Mike's six earlier
//     repeaters first, then other repeater contacts in key order, up to 10 targets. A
//     target qualifies only if it has a stored fixed route, PCES answers PATH BOTH WAYS
//     (op 3) for it, and that path differs from the stored route. No discovery floods.
//  3. Per target: one PATH BOTH WAYS ask right before its rounds (used as given, stale
//     flag recorded), then 25 traces per route, ABBA, 30 s apart, 20 s timeout, through
//     the route benchmark. Nothing is installed; the contact is left as it was.
//  4. One CSV per target (the benchmark's format, plus pces_metric, pces_flags, pces_hops,
//     both_ways, build) and one run log.
//  5. Budget: at most 10 PCES asks (each up to 3 tries on no answer), 600 traces in all.
//  6. Done: "done" and totals on screen, nothing more sent. Runs once per build: the run
//     writes /pces/autobench.done; create /pces/autobench.go (any content) to run again.
#ifndef PCES_BUILD_ID
#define PCES_BUILD_ID "unknown"
#endif
static const char* const kAbBuild = PCES_BUILD_ID " " __DATE__ " " __TIME__;
// The target list (Commsol session, 2026-12-03: two-way best paths from 5F21, in this
// order). Matched by the 2-byte key prefix; the name settles a prefix clash and is logged.
struct AbTarget { uint16_t key; const char* name; };
// HUD-Alpine-RPT (9307), first on Commsol's list, was removed at Mike's request (2026-12-04).
static const AbTarget kAbTargets[] = {
  { 0xE4A6, "NH - Page Road" },      { 0x09EB, "LDRY-North Tree" },
  { 0x3347, "PEP-NVARC" },           { 0xF7C3, "NH-MANCH" },        { 0x5348, "Signals.2.NoWeare" },
  { 0x486C, "Burns Hill Repeater" }, { 0x52DF, "GOFF" },            { 0x57EB, "Lowell Beta" },
  { 0x7623, "Parmesan" } };
static constexpr uint16_t kAbFirstHop = 0x5F21;   // NH-NASH-Greeley: the T-Deck's first hop
static constexpr int      kAbMaxTargets  = (int)(sizeof kAbTargets / sizeof kAbTargets[0]);   // one pass
static constexpr int      kAbMaxAsks     = 100;     // direct to the station next door: cheap
static constexpr uint32_t kAbMaxTraces   = 600;
static constexpr uint32_t kAbWaitMs      = 10u * 60u * 1000u;
static constexpr int      kAbMaxFloods   = 100;      // path discoveries (one flood each, retries included)
static constexpr int      kAbDiscTries   = 10;      // discovery attempts per target
static constexpr uint32_t kAbDiscRetryMs = 10000;   // pause before a retry
static constexpr uint32_t kAbDiscWaitMs  = 45000;   // a discovery's reply (a login across the mesh)   // other targets: advert heard this recently
enum AbPhase : uint8_t { AB_OFF = 0, AB_CHECK, AB_WAIT_SERVER, AB_NEXT, AB_DISC_START, AB_DISCOVER, AB_ASKING, AB_RUNNING, AB_DONE };
struct PcesAb {
  uint8_t  phase;
  uint32_t t0, deadline;
  uint16_t cand[64]; int n_cand, cand_i;   // contact indexes, in the fixed order
  int      targets, asks, floods;
  int      pass;                                 // 1 = the first time through the list
  uint32_t pass_work;                            // asks + floods + traces at the pass's start
  uint8_t  dlen; uint8_t dpath[MAX_PATH_SIZE];   // this target's default (MeshCore) path
  const char* dsrc;                              // "stored", "pre-pces", "discovered"
  bool     need_disc;
  int      disc_try;                             // discovery attempts for this target                            // default path unknown: discover after PCES answers
  uint8_t  tpub[PUB_KEY_SIZE];
  uint32_t until;
  uint32_t traces;
  int      back[2], sent[2];              // run totals, 0 default / 1 PCES
  bool     stop;
  bool     skip;                                 // Skip target: end this target, go to the next
  char     log[48];
  char     msg[120];
  char     tname[40];
};
PcesAb s_ab;
bool s_ab_force = false;   // "Run again": start without the done-flag check

void pcesAbLog(const char* fmt, ...) {
  char line[768];
  va_list ap; va_start(ap, fmt);
  vsnprintf(line, sizeof line - 1, fmt, ap);
  va_end(ap);
  strncat(line, "\n", sizeof line - strlen(line) - 1);
  if (s_ab.log[0]) pcesCsvWrite(s_ab.log, line, false);
}
bool pcesAbStopping() { return s_ab.stop || s_ab.skip || s_ab.traces >= kAbMaxTraces; }
void pcesAbTraceSent() { s_ab.traces++; }
// The Stop button: the only way to end a run early (keys are left alone, so typing a reply
// or waking the screen does not stop it).
bool pcesAbStop() {
  if (s_ab.phase == AB_OFF || s_ab.phase == AB_DONE || s_ab.stop) return false;
  if (s_ab.phase == AB_ASKING || s_ab.phase == AB_DISC_START || s_ab.phase == AB_DISCOVER) {
    // Nothing to wait for: a request still retrying (up to 10 tries) or a discovery.
    if (s_ab.phase == AB_ASKING) pcesEndRun(); else the_mesh.uiCancelPathDiscovery();
    s_ab.stop = true;
    pcesAbLog("stop during %s: %s", s_ab.tname, s_ab.phase == AB_ASKING ? "PCES request abandoned" : "discovery abandoned");
    pcesAbFinish("stopped with the Stop button");
    return true;
  }
  s_ab.stop = true;
  snprintf(s_ab.msg, sizeof s_ab.msg, "%s", TR("Stopping after the current trace..."));
  if (s_pces) s_pces->dirty = true;
  return true;
}
// Skip target: tracing -> the benchmark ends after the trace in flight (its CSV is kept);
// asking PCES or discovering -> that step is abandoned now. Then the next target.
bool pcesAbSkip() {
  if (s_ab.stop || s_ab.skip) return false;
  switch (s_ab.phase) {
    case AB_RUNNING:
      s_ab.skip = true;
      snprintf(s_ab.msg, sizeof s_ab.msg, TR("Skipping %s after the current trace..."), s_ab.tname);
      break;
    case AB_ASKING:
      pcesEndRun();   // frees the request slot; a late reply is ignored
      pcesAbLog("skip %s: skipped by hand while asking PCES", s_ab.tname);
      s_ab.phase = AB_NEXT;
      break;
    case AB_DISC_START:
    case AB_DISCOVER:
      the_mesh.uiCancelPathDiscovery();
      pcesAbLog("skip %s: skipped by hand while discovering (try %d)", s_ab.tname, s_ab.disc_try);
      s_ab.phase = AB_NEXT;
      break;
    default:
      return false;
  }
  if (s_pces) s_pces->dirty = true;
  return true;
}
void pcesAbFinish(const char* why) {
  s_ab.phase = AB_DONE;
  snprintf(s_ab.msg, sizeof s_ab.msg, "%s", why);
  pcesAbLog("# done: %s. targets=%d asks=%d floods=%d traces=%lu default=%d/%d pces=%d/%d", why, s_ab.targets, s_ab.asks, s_ab.floods,
            (unsigned long)s_ab.traces, s_ab.back[0], s_ab.sent[0], s_ab.back[1], s_ab.sent[1]);
  // No second run on the next boot -- unless nothing was sent at all (the server was never
  // heard): then the next boot tries again.
  if (s_ab.asks > 0 || s_ab.floods > 0) pcesCsvWrite("/pces/autobench.done", kAbBuild, true);
  if (s_pces) s_pces->dirty = true;
}
// The fixed target list, in order: each found by its key prefix (a repeater contact).
void pcesAbOrder() {
  s_ab.n_cand = 0;
  const uint32_t n = the_mesh.getNumContacts();
  for (const AbTarget& want : kAbTargets) {
    int found = -1, matches = 0;
    for (uint32_t i = 0; i < n; ++i) {
      ContactInfo c;
      if (!the_mesh.getContactByIdx(i, c) || c.type != ADV_TYPE_REPEATER) continue;
      if (((uint16_t)c.id.pub_key[0] << 8 | c.id.pub_key[1]) != want.key) continue;
      matches++;
      // A prefix clash: the one whose name starts with the listed name wins.
      if (found < 0 || strncasecmp(c.name, want.name, strlen(want.name)) == 0) found = (int)i;
    }
    if (found < 0) { pcesAbLog("missing %04X %s: not a repeater contact", (unsigned)want.key, want.name); continue; }
    ContactInfo c; the_mesh.getContactByIdx((uint32_t)found, c);
    if (matches > 1) pcesAbLog("# %04X: %d repeater contacts share the prefix; using %s", (unsigned)want.key, matches, c.name);
    s_ab.cand[s_ab.n_cand++] = (uint16_t)found;
  }
  pcesAbLog("# order: the %d listed targets found (of %d), in list order", s_ab.n_cand, (int)(sizeof kAbTargets / sizeof kAbTargets[0]));
}
// The first hop for the ask: 5F21 (NH-NASH-Greeley, where Commsol's paths start) when it
// is a contact, else the Find Best Route candidates' first. Width = the ask's.
bool pcesAbFirstHop(const ContactInfo& t) {
  const uint32_t n = the_mesh.getNumContacts();
  for (uint32_t i = 0; i < n; ++i) {
    ContactInfo c;
    if (the_mesh.getContactByIdx(i, c) && c.type == ADV_TYPE_REPEATER &&
        ((uint16_t)c.id.pub_key[0] << 8 | c.id.pub_key[1]) == kAbFirstHop) {
      s_pces->n_hops = 1;
      memcpy(s_pces->hops[0].hop, c.id.pub_key, s_pces->width);
      snprintf(s_pces->hops[0].name, sizeof s_pces->hops[0].name, "%s", c.name);
      return true;
    }
  }
  memcpy(s_pces->hop_exclude, t.id.pub_key, PUB_KEY_SIZE);
  s_pces->hop_exclude_set = true;
  pcesFindFirstHops(t);
  return s_pces->n_hops > 0;
}
// The ask for the target in s_ab.tpub, once its default path is known.
void pcesAbAsk() {
  ContactInfo* srv = pcesServer();
  ContactInfo* tp = the_mesh.lookupContactByPubKey(s_ab.tpub, PUB_KEY_SIZE);
  s_ab.phase = AB_NEXT;
  if (!srv) { pcesAbFinish("PCES server no longer a contact"); return; }
  if (!tp) { pcesAbLog("skip %s: target gone", s_ab.tname); return; }
  if (s_ab.asks >= kAbMaxAsks) { pcesAbFinish("PCES ask budget (100) used"); return; }
  const ContactInfo& t = *tp;
  // Unknown default path: ask at 1-byte hashes, the width a discovery comes back at (the
  // touch UI's logins flood at UI_LOGIN_FLOOD_HASH_SIZE = 1).
  s_pces->width = s_ab.need_disc ? 1 : (uint8_t)((s_ab.dlen >> 6) + 1);
  if (s_pces->width > PP::MAX_WIDTH) { pcesAbLog("skip %s: default path uses %u-byte hashes", t.name, (unsigned)s_pces->width); return; }
  if (!pcesAbFirstHop(t)) { pcesAbLog("skip %s: no first hop known", t.name); return; }
  // Ask: B = the target itself (a repeater), A = the first hop, PATH BOTH WAYS.
  memcpy(s_pces->target, t.id.pub_key, PUB_KEY_SIZE);
  memcpy(s_pces->answer_for, t.id.pub_key, PUB_KEY_SIZE);
  s_pces->b_is_contact = true;
  memcpy(s_pces->b, t.id.pub_key, 4); s_pces->blen = 4;
  s_pces->ask_both = true;
  s_pces->hop_i = 0;
  s_pces->ans = PP::PathAnswer();   // no answer from an earlier ask can count for this one
  s_pces->route_hops = -1;
  s_ab.asks++;
  s_ab.phase = AB_ASKING;
  char hx[12]; pcesHex(s_pces->hops[0].hop, s_pces->width, hx, sizeof hx);
  snprintf(s_ab.msg, sizeof s_ab.msg, TR("Asking PCES for %s (from %s)..."), t.name, hx);
  pcesBegin(PRUN_AB, srv, PST_PATH_SEND);
  s_pces->dirty = true;
}
// Next candidate: find its default path (MeshCore's own: the stored route, the route an
// earlier PCES install replaced, or one path discovery), then ask PCES.
void pcesAbNext() {
  if (s_ab.stop) { pcesAbFinish("stopped with the Stop button"); return; }
  if (s_ab.traces >= kAbMaxTraces) { pcesAbFinish("trace cap (600) reached"); return; }
  if (s_ab.asks >= kAbMaxAsks) { pcesAbFinish("PCES ask budget (100) used"); return; }
  ContactInfo* srv = pcesServer();
  if (!srv) { pcesAbFinish("PCES server no longer a contact"); return; }
  while (s_ab.cand_i < s_ab.n_cand) {
    ContactInfo t;
    const int ci = s_ab.cand[s_ab.cand_i++];
    if (!the_mesh.getContactByIdx((uint32_t)ci, t)) continue;
    if (memcmp(t.id.pub_key, srv->id.pub_key, PUB_KEY_SIZE) == 0 || PP::isCommsolNode(the_mesh.advertFeat1(t.id.pub_key))) {
      pcesAbLog("skip %s: a PCES station's own identity", t.name); continue;
    }
    memcpy(s_ab.tpub, t.id.pub_key, PUB_KEY_SIZE);
    snprintf(s_ab.tname, sizeof s_ab.tname, "%s", t.name);
    uint8_t len = t.out_path_len; const uint8_t* path = t.out_path; s_ab.dsrc = "stored";
    if (const PcesAccepted* acc = pcesAcceptedFor(t.id.pub_key)) {
      if (acc->new_len == t.out_path_len &&
          memcmp(acc->new_path, t.out_path, (size_t)(t.out_path_len & 63) * ((t.out_path_len >> 6) + 1)) == 0) {
        len = acc->old_len; path = acc->old_path; s_ab.dsrc = "pre-pces";   // PCES's own install
      }
    }
    if (!pcesFloods(len)) {
      s_ab.need_disc = false;
      s_ab.dlen = len; memcpy(s_ab.dpath, path, MAX_PATH_SIZE);
      pcesAbAsk();
      return;
    }
    // MeshCore would flood. Ask PCES first; only if it has a path both ways is one
    // discovery spent to learn the path MeshCore would use.
    if (s_ab.floods >= kAbMaxFloods) {
      pcesAbLog("skip %s: no fixed default path and the discovery budget (%d) is used", t.name, kAbMaxFloods); continue;
    }
    s_ab.need_disc = true; s_ab.dsrc = "discovered"; s_ab.dlen = 0;
    pcesAbAsk();
    return;
  }
  // The end of the list: back to the first target, unless the pass did nothing at all
  // (every target missing or skipped without a request), which would only spin.
  const uint32_t work = (uint32_t)s_ab.asks + (uint32_t)s_ab.floods + s_ab.traces;
  if (work == s_ab.pass_work) { pcesAbFinish("a whole pass sent nothing: no target can run"); return; }
  s_ab.pass_work = work;
  s_ab.pass++;
  s_ab.cand_i = 0;
  pcesAbLog("# pass %d: back to the first target", s_ab.pass);
  s_pces->dirty = true;
}
// The ask's answer (or its failure).
void pcesAbAnswer(bool ok) {
  if (s_ab.phase != AB_ASKING) return;
  ContactInfo* t = the_mesh.lookupContactByPubKey(s_pces->answer_for, PUB_KEY_SIZE);
  s_ab.phase = AB_NEXT;
  if (!t) { pcesAbLog("skip %s: target gone", s_ab.tname); return; }
  if (ok && !s_pces->ans.both_ways) ok = false;   // only a PATH BOTH WAYS answer qualifies
  if (s_ab.stop) { pcesAbLog("stop before %s's rounds (Stop button)", t->name); return; }
  if (!ok) {
    pcesAbLog("skip %s: no PATH BOTH WAYS answer (%s)", t->name,
              s_pces->ans.status == PP::ST_OK ? "answer does not start at the first hop" : PP::statusText(s_pces->ans.status));
    return;
  }
  if (s_ab.need_disc) { s_ab.phase = AB_DISC_START; s_ab.disc_try = 0; s_ab.until = millis(); return; }   // PCES has a path: now the default
  pcesAbStartBench(t);
}
// Both paths known: compare, then run the target's rounds.
void pcesAbStartBench(ContactInfo* t) {
  s_ab.phase = AB_NEXT;
  auto& d = s_pces->cmp[0]; auto& p = s_pces->cmp[1];
  memset(s_pces->cmp, 0, sizeof s_pces->cmp);
  d.len = s_ab.dlen; memcpy(d.path, s_ab.dpath, MAX_PATH_SIZE);
  p.len = (uint8_t)(((s_pces->plan.width - 1) << 6) | s_pces->route_hops);
  memcpy(p.path, s_pces->route, (size_t)s_pces->route_hops * s_pces->plan.width);
  if (pcesSameRoute(d, p)) {
    char dr0[64]; pcesFmtRoute(d.path, d.len & 63, (d.len >> 6) + 1, dr0, sizeof dr0);
    pcesAbLog("skip %s: PCES path equals the default path (%s, %s)", t->name, s_ab.dsrc, dr0);
    return;
  }
  // Run its rounds through the route benchmark: 25 per route, ABBA, 30 s apart.
  const PP::PathAnswer& a = s_pces->ans;
  const uint8_t flags = a.flags;   // raw, as received
  snprintf(s_pces->bench_extra, sizeof s_pces->bench_extra,
           "pces_metric=%u, pces_flags=0x%02X, pces_hops=%u, both_ways=1, default_src=%s, build=%s",
           (unsigned)a.metric, (unsigned)flags, (unsigned)(p.len & 63), s_ab.dsrc, kAbBuild);   // hops = relays traced
  s_pces->bench_abba = true;
  s_pces->bench_rounds_i = 1;   // 25
  s_pces->bench_gap_i = 1;      // 30 s
  memcpy(s_pces->cmp_for, t->id.pub_key, PUB_KEY_SIZE);
  s_pces->cmp_done = false;
  pcesBenchBegin();
  if (!s_pces->cmp_active) { pcesAbLog("skip %s: %s", t->name, s_pces->bench_msg); return; }
  s_ab.targets++;
  char dr[64], pr[64];
  pcesFmtRoute(d.path, d.len & 63, (d.len >> 6) + 1, dr, sizeof dr);
  pcesFmtRoute(p.path, p.len & 63, (p.len >> 6) + 1, pr, sizeof pr);
  pcesAbLog("target %d: %s default=%s (%s) pces=%s metric=%u flags=0x%02X csv=%s", s_ab.targets, t->name, dr, s_ab.dsrc, pr,
            (unsigned)a.metric, (unsigned)flags, s_pces->bench_csv);
  snprintf(s_ab.msg, sizeof s_ab.msg, TR("Tracing: default %s vs PCES %s"), dr, pr);
  s_ab.phase = AB_RUNNING;
}
void pcesAbTick(uint32_t now) {
  switch (s_ab.phase) {
    case AB_OFF: {   // first tick after boot: run, or not
      s_ab.phase = AB_CHECK;
      char done[64];
      const bool go = pcesFileExists("/pces/autobench.go");
      const int dn = pcesFileRead("/pces/autobench.done", done, sizeof done - 1);
      if (dn > 0) done[dn] = 0;
      const bool ran = dn > 0 && strcmp(done, kAbBuild) == 0;   // a new build runs once more
      if (ran && !go && !s_ab_force) {
        s_ab.phase = AB_DONE;
        snprintf(s_ab.msg, sizeof s_ab.msg, "%s", TR("Autobench already ran on this build. Tap Run again to start a new run."));
        openPcesTool();   // so Run again is in front of the user
        return;
      }
      s_ab_force = false;
      if (go) pcesFileRemove("/pces/autobench.go");
      s_ab.t0 = now;
      s_ab.deadline = now + kAbWaitMs;
      const uint32_t now_s = the_mesh.getRTCClock() ? the_mesh.getRTCClock()->getCurrentTime() : 0;
      snprintf(s_ab.log, sizeof s_ab.log, "/pces/autobench-%lu.log", (unsigned long)(now_s ? now_s : now / 1000));
      pcesCsvWrite(s_ab.log, "", true);
      pcesAbLog("# PCES autobench, build %s, epoch %lu", kAbBuild, (unsigned long)now_s);
      pcesAbLog("# rule: Commsol's list (2026-12-03) less HUD-Alpine-RPT, %d targets in order, by key: E4A6 NH - Page Road, "
                "09EB LDRY-North Tree, 3347 PEP-NVARC, F7C3 NH-MANCH, 5348 Signals.2.NoWeare, 486C Burns Hill Repeater, "
                "52DF GOFF, 57EB Lowell Beta, 7623 Parmesan; first hop 5F21; run in order, then again from the first, until Stop or a cap. "
                "Default path: the stored route; the route an earlier PCES install replaced; else one path discovery "
                "(a flood; up to %d tries per target, %d floods in all), sent only after PCES answered PATH BOTH WAYS. Qualifies: PATH BOTH WAYS answered "
                "and different from the default path.", kAbMaxTargets, kAbDiscTries, kAbMaxFloods);
      pcesAbLog("# per target: 25 traces per route, ABBA, gap 30 s, timeout 20 s; each PCES request step tried up to 10 times; "
                "caps: %d PCES asks, %d discoveries, %lu traces", kAbMaxAsks, kAbMaxFloods, (unsigned long)kAbMaxTraces);
      s_ab.phase = AB_WAIT_SERVER;
      snprintf(s_ab.msg, sizeof s_ab.msg, "%s", TR("Looking for the PCES server (a saved one is used at once; else waiting up to 10 min for its advert)..."));
      openPcesTool();
      return;
    }
    case AB_WAIT_SERVER: {
      if (s_ab.stop) { pcesAbFinish("stopped with the Stop button"); return; }
      pcesFindServer();
      ContactInfo* srv = pcesServer();
      // A server already known -- saved, or marked PCES by an advert from before the
      // reboot (both persist) -- is used at once: a power cycle need not wait for its
      // next advert. Its requests retry on no answer as always. Only with no known server
      // does the run wait for a live advert.
      if (srv) {
        const bool heard = the_mesh.uiPcesHeardMs(srv->id.pub_key) != 0;
        pcesAbLog("# server %s: %s after %lu s", srv->name,
                  heard ? "advert heard" : s_pces->server_saved ? "saved server, used without waiting for an advert"
                                                                : "known from an earlier advert, used without waiting",
                  (unsigned long)((now - s_ab.t0) / 1000));
        pcesAbOrder();
        s_ab.pass = 1; s_ab.pass_work = 0;
        s_ab.phase = AB_NEXT;
        return;
      }
      if ((int32_t)(now - s_ab.deadline) >= 0) pcesAbFinish("the PCES server's advert was not heard in 10 min: nothing sent");
      return;
    }
    case AB_NEXT:
      if (s_pces->run == PRUN_NONE && !s_pces->cmp_active) pcesAbNext();
      return;
    case AB_DISC_START: {   // one discovery for the default path (PCES already answered)
      if (s_ab.stop) { pcesAbFinish("stopped with the Stop button"); return; }
      if ((int32_t)(now - s_ab.until) < 0) return;   // the pause before a retry
      if (s_ab.floods >= kAbMaxFloods) {
        pcesAbLog("skip %s: discovery budget (%d) used", s_ab.tname, kAbMaxFloods); s_ab.phase = AB_NEXT; return;
      }
      if (the_mesh.hasUIRequestPending()) return;   // the request slot: next tick
      ContactInfo* tp = the_mesh.lookupContactByPubKey(s_ab.tpub, PUB_KEY_SIZE);
      if (!tp) { pcesAbLog("skip %s: target gone", s_ab.tname); s_ab.phase = AB_NEXT; return; }
      const int r = the_mesh.uiDiscoverPath(*tp);
      if (r != MSG_SEND_SENT_FLOOD && r != MSG_SEND_SENT_DIRECT) {
        pcesAbLog("skip %s: path discovery not sent (radio busy)", s_ab.tname); s_ab.phase = AB_NEXT; return;
      }
      s_ab.floods++;
      s_ab.disc_try++;
      s_ab.phase = AB_DISCOVER;
      s_ab.until = now + kAbDiscWaitMs;
      snprintf(s_ab.msg, sizeof s_ab.msg, TR("PCES has a path; finding %s's default path (try %d of %d; discovery %d of %d)..."),
               s_ab.tname, s_ab.disc_try, kAbDiscTries, s_ab.floods, kAbMaxFloods);
      s_pces->dirty = true;
      return;
    }
    case AB_DISCOVER: {
      if (s_ab.stop) { the_mesh.uiCancelPathDiscovery(); pcesAbFinish("stopped with the Stop button"); return; }
      uint8_t len; uint8_t path[MAX_PATH_SIZE];
      if (the_mesh.uiTakeDiscoveredPath(&len, path)) {
        s_ab.dlen = len; memcpy(s_ab.dpath, path, MAX_PATH_SIZE);
        char dr[64]; pcesFmtRoute(path, len & 63, (len >> 6) + 1, dr, sizeof dr);
        pcesAbLog("%s: discovery found default path %s (try %d)", s_ab.tname, (len & 63) ? dr : "direct", s_ab.disc_try);
        ContactInfo* tp = the_mesh.lookupContactByPubKey(s_ab.tpub, PUB_KEY_SIZE);
        if (tp) pcesAbStartBench(tp);
        else { pcesAbLog("skip %s: target gone", s_ab.tname); s_ab.phase = AB_NEXT; }
      } else if ((int32_t)(now - s_ab.until) >= 0) {
        the_mesh.uiCancelPathDiscovery();
        if (s_ab.disc_try < kAbDiscTries && s_ab.floods < kAbMaxFloods) {
          pcesAbLog("%s: discovery try %d got no reply in %lu s, trying again", s_ab.tname, s_ab.disc_try,
                    (unsigned long)(kAbDiscWaitMs / 1000));
          s_ab.phase = AB_DISC_START; s_ab.until = now + kAbDiscRetryMs;
        } else {
          pcesAbLog("skip %s: path discovery got no reply in %d tries", s_ab.tname, s_ab.disc_try);
          s_ab.phase = AB_NEXT;
        }
      }
      return;
    }
    case AB_ASKING:   // the run ended without an answer callback (e.g. the login was never sent)
      if (s_pces->run == PRUN_NONE) { s_pces->ans.status = PP::ST_MALFORMED; pcesAbAnswer(false); }
      return;
    case AB_RUNNING:
      if (s_pces->cmp_done && !s_pces->cmp_active) {
        for (int k = 0; k < 2; ++k) { s_ab.back[k] += s_pces->cmp[k].back; s_ab.sent[k] += s_pces->cmp[k].sent; }
        pcesAbLog("done %s%s: default %u/%u, pces %u/%u", s_ab.tname, s_ab.skip ? " (skipped by hand)" : "", (unsigned)s_pces->cmp[0].back, (unsigned)s_pces->cmp[0].sent,
                  (unsigned)s_pces->cmp[1].back, (unsigned)s_pces->cmp[1].sent);
        s_pces->cmp_done = false;
        s_ab.skip = false;
        s_ab.phase = AB_NEXT;
      }
      return;
    default:
      return;
  }
}
// The status card at the top of the PCES page.
// "Run again" (a finished run): a fresh run from the start, server wait included. Nothing
// is in flight once a run is done, so the state is simply reset.
void pcesAbRestartCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  if (s_ab.phase != AB_DONE || s_pces->run != PRUN_NONE || s_pces->cmp_active) return;
  s_ab = PcesAb();          // phase AB_OFF: the next tick starts a new run, new log
  s_ab_force = true;
  s_pces->dirty = true;
}
void pcesAbRenderCard(lv_obj_t* page, char* buf, size_t cap) {
  if (s_ab.phase == AB_OFF) return;
  lv_obj_t* c = setCardIn(page, TR("Autobench (one-off build)"));
  if (s_ab.phase == AB_DONE) {   // a tap only, like Stop: keys never start or end a run
    lv_obj_t* again = setButton(c, UI_ICON_REFRESH_CW, "Run again", pcesAbRestartCb, nullptr, SET_PRIMARY);
    lv_obj_add_flag(again, NAV_SKIP_FLAG);
  } else {
    // Skip and Stop first, always both, always here: the lines below change length as the
    // run moves on, and a button that moved would take a tap meant for the other.
    // Taps only (NAV_SKIP): keyboard focus + Enter must never skip or stop.
    const bool on_target = s_ab.phase == AB_RUNNING || s_ab.phase == AB_ASKING ||
                           s_ab.phase == AB_DISC_START || s_ab.phase == AB_DISCOVER;
    lv_obj_t* skip = setButton(c, UI_ICON_CHEVRON_RIGHT, "Skip target", [](lv_event_t* e) {
      if (lv_event_get_code(e) == LV_EVENT_CLICKED) pcesAbSkip();
    });
    lv_obj_add_flag(skip, NAV_SKIP_FLAG);
    if (!on_target || s_ab.skip || s_ab.stop) lv_obj_add_state(skip, LV_STATE_DISABLED);
    lv_obj_t* stop = setButton(c, UI_ICON_X, "Stop autobench", [](lv_event_t* e) {
      if (lv_event_get_code(e) == LV_EVENT_CLICKED) pcesAbStop();
    }, nullptr, SET_DANGER);
    lv_obj_add_flag(stop, NAV_SKIP_FLAG);
    if (s_ab.stop) lv_obj_add_state(stop, LV_STATE_DISABLED);
  }
  pcesText(c, s_ab.msg, &g_font_12, s_ab.phase == AB_DONE ? COLOR_STATUS_OK : COLOR_STATUS_INFO);
  if (s_ab.phase == AB_RUNNING || s_ab.phase == AB_ASKING || s_ab.phase == AB_DISC_START || s_ab.phase == AB_DISCOVER) {
    snprintf(buf, cap, TR("Pass %d, target %d of %d: %s"), s_ab.pass, s_ab.cand_i, s_ab.n_cand, s_ab.tname);
    pcesText(c, buf, &g_font_semi_14, COLOR_TEXT);
    if (s_ab.phase == AB_RUNNING) {
      snprintf(buf, cap, TR("Round %u of %u"), (unsigned)s_pces->cmp_i, (unsigned)(2 * pcesBenchRounds()));
      pcesText(c, buf, &g_font_12, COLOR_TEXT);
      snprintf(buf, cap, TR("This target: default %u/%u back, PCES %u/%u back"),
               (unsigned)s_pces->cmp[0].back, (unsigned)s_pces->cmp[0].sent, (unsigned)s_pces->cmp[1].back, (unsigned)s_pces->cmp[1].sent);
      pcesText(c, buf, &g_font_12, COLOR_TEXT);
    }
  }
  snprintf(buf, cap, TR("Run: %d targets, %lu traces; default %d/%d, PCES %d/%d back"), s_ab.targets, (unsigned long)s_ab.traces,
           s_ab.back[0] + (s_ab.phase == AB_RUNNING ? s_pces->cmp[0].back : 0), s_ab.sent[0] + (s_ab.phase == AB_RUNNING ? s_pces->cmp[0].sent : 0),
           s_ab.back[1] + (s_ab.phase == AB_RUNNING ? s_pces->cmp[1].back : 0), s_ab.sent[1] + (s_ab.phase == AB_RUNNING ? s_pces->cmp[1].sent : 0));
  pcesText(c, buf, &g_font_12, COLOR_SUB);
  if (s_ab.phase == AB_DONE) pcesText(c, TR("Done. Nothing more is sent."), &g_font_semi_14, COLOR_STATUS_OK);
  else setNote(c, "Skip target moves to the next target, Stop ends the run: while tracing, after the trace in "
                  "flight; while asking PCES or discovering, at once. The CSVs are kept. Keys do neither.");
  if (s_ab.log[0]) { snprintf(buf, cap, TR("Log: %s"), s_ab.log); pcesText(c, buf, &g_font_12, COLOR_SUB); }
}
#endif  // PCES_AUTOBENCH

// ---- page actions ----------------------------------------------------------------------------
void pcesStartCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  if (s_pces->run != PRUN_NONE) return;
  pcesStartTest();
  s_pces->follow_log = true;
  s_pces->follow_jump = true;   // first render: the first step to the top
  pcesRender();
}
void pcesStopCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  if (s_pces->run == PRUN_NONE) return;
  pcesLog(SET_TONE_HELP, "%s", TR("Stopped. An answer still on its way is ignored."));
  pcesEndRun();
  pcesRender();
}
void pcesUseAnywayCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces || !s_pces->can_use_anyway) return;
  pcesInstall(false);
  pcesRender();
}
void pcesInfoCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces || s_pces->run != PRUN_NONE) return;
  ContactInfo* srv = pcesServer();
  if (!srv) return;
  pcesLogClear();
  s_pces->have_info = false;
  pcesBegin(PRUN_INFO, srv, PST_INFO_SEND);
  pcesRender();
}
void pcesRestoreCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  const int i = (int)(intptr_t)lv_event_get_user_data(e);
  if (i < 0 || i >= kPcesAcceptedMax || !s_pces->accepted[i].used) return;
  PcesAccepted& a = s_pces->accepted[i];
  bool ok;
  if (a.old_len == OUT_PATH_UNKNOWN || !mesh::Packet::isValidPathLen(a.old_len))
    ok = the_mesh.uiResetContactPath(a.pub);
  else
    ok = the_mesh.uiSetContactPath(a.pub, a.old_path, (uint8_t)(a.old_len & 63), (uint8_t)((a.old_len >> 6) + 1));
  the_mesh.uiPinRoute(a.pub, false);
  pcesBadgesChanged();
  pcesSaveAccepted();
  a.used = false;
  pcesLogClear();
  pcesLog(ok ? SET_TONE_OK : SET_TONE_DANGER, "%s", ok ? TR("Previous route restored.") : TR("Could not restore: contact gone."));
  pcesRender();
}
void pcesPickServerCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  ContactInfo c;
  if (!the_mesh.getContactByIdx((uint32_t)(uintptr_t)lv_event_get_user_data(e), c)) return;
  memcpy(s_pces->server, c.id.pub_key, PUB_KEY_SIZE);
  s_pces->have_server = true;
  s_pces->server_marked = PP::answersPces(the_mesh.advertFeat1(c.id.pub_key));
  pcesSaveServer(c.id.pub_key);
  pcesLogClear();
  pcesLog(SET_TONE_OK, "%s", TR("PCES server saved."));
  pcesRender();
}
void pcesForgetServerCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  pcesSaveServer(nullptr);
  s_pces->have_server = false;
  pcesFindServer();
  pcesLogClear();
  pcesLog(SET_TONE_INFO, "%s", s_pces->have_server ? TR("Saved server cleared. Using the one that advertises PCES.")
                                                   : TR("Saved server cleared."));
  pcesRender();
}
void pcesKeepServerCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  ContactInfo* srv = pcesServer();
  if (!srv) return;
#if defined(ESP32)
  if (touchPrefsSetFavorite(srv->id.pub_key, true)) {
    the_mesh.uiSetContactFavorite(srv->id.pub_key, true);   // never purged or evicted
    pcesLogClear();
    pcesLog(SET_TONE_OK, "%s", TR("Server is now a favourite: auto-purge and a full table never remove it."));
    pcesBadgesChanged();
  } else {
    pcesLogClear();
    pcesLog(SET_TONE_WARN, "%s", TR("Favourites are full."));
  }
#endif
  pcesRender();
}
void pcesPickTargetCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  s_pces->view = PV_PICK;
  pcesRender();
}
void pcesTargetChosenCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  ContactInfo c;
  if (the_mesh.getContactByIdx((uint32_t)(uintptr_t)lv_event_get_user_data(e), c)) {
    memcpy(s_pces->target, c.id.pub_key, PUB_KEY_SIZE);
    s_pces->have_target = true;
    pcesLogClear();
  }
  s_pces->view = PV_MAIN;
  pcesRender();
}
void pcesPickCancelCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_pces) return;
  s_pces->view = PV_MAIN;
  pcesRender();
}

// ---- page ----------------------------------------------------------------------------------
lv_obj_t* pcesText(lv_obj_t* parent, const char* text, const lv_font_t* f, uint32_t color) {
  lv_obj_t* l = lv_label_create(parent);
  lv_obj_set_width(l, s_settings_content_w);
  lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
  lv_label_set_text(l, text ? text : "");
  lv_obj_set_style_text_font(l, f, LV_PART_MAIN);
  lv_obj_set_style_text_color(l, lv_color_hex(color), LV_PART_MAIN);
  return l;
}
uint32_t pcesToneColor(uint8_t tone) {
  switch (tone) {
    case SET_TONE_OK: return COLOR_STATUS_OK;
    case SET_TONE_WARN: return COLOR_STATUS_WARN;
    case SET_TONE_DANGER: return COLOR_STATUS_DANGER;
    case SET_TONE_INFO: return COLOR_STATUS_INFO;
    default: return COLOR_SUB;
  }
}

void pcesNewPage() {
  // Same view: keep the scroll position across the rebuild; a different view starts at the top.
  if (s_pces_page && s_pces->rendered_view == s_pces->view) s_pces->keep_scroll = lv_obj_get_scroll_y(s_pces_page);
  else s_pces->keep_scroll = 0;
  s_pces->rendered_view = s_pces->view;
  if (s_pces_page) {
    lv_indev_t* a = lv_indev_get_act();
    if (a) lv_indev_wait_release(a);
    lv_obj_del_async(s_pces_page);   // async: this may run from a button on the old page
    s_pces_page = nullptr;
  }
  s_pces_page = lv_obj_create(s_pces_root);
  lv_obj_remove_style_all(s_pces_page);
  lv_obj_set_size(s_pces_page, lv_disp_get_hor_res(nullptr), appPageContentH());
  const lv_coord_t bar_cover = (lv_coord_t)(STATUSBAR_H * 2) - appPageContentTop();
  lv_obj_set_style_pad_top(s_pces_page, LV_MAX(0, bar_cover) + 8, LV_PART_MAIN);
  lv_obj_set_style_pad_bottom(s_pces_page, 12, LV_PART_MAIN);
  lv_obj_set_style_pad_left(s_pces_page, 8, LV_PART_MAIN);
  lv_obj_set_flex_flow(s_pces_page, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(s_pces_page, LV_DIR_VER);
}

void pcesRenderPicker() {
  s_pces_log_first = s_pces_log_last = nullptr;
  lv_obj_t* card = setCardIn(s_pces_page, TR("Choose a target"));
  setButton(card, UI_ICON_X, "Cancel", pcesPickCancelCb);
  // Most recently heard first; servers are not targets (their route is asked on their advert).
  const uint32_t n = the_mesh.getNumContacts();
  static uint16_t order[64];
  int m = 0;
  for (uint32_t i = 0; i < n && m < 64; ++i) {
    ContactInfo c;
    if (!the_mesh.getContactByIdx(i, c) || c.type == ADV_TYPE_NONE) continue;
    order[m++] = (uint16_t)i;
  }
  for (int i = 0; i < m; ++i)
    for (int j = i + 1; j < m; ++j) {
      ContactInfo a, b;
      the_mesh.getContactByIdx(order[i], a); the_mesh.getContactByIdx(order[j], b);
      if (b.last_advert_timestamp > a.last_advert_timestamp) { uint16_t x = order[i]; order[i] = order[j]; order[j] = x; }
    }
  char buf[80], rt[48];
  for (int i = 0; i < m; ++i) {
    ContactInfo c;
    if (!the_mesh.getContactByIdx(order[i], c)) continue;
    pcesFmtContactRoute(c, rt, sizeof rt);
    snprintf(buf, sizeof buf, "%s  (%s)", pcesName(c), rt);
    setButton(card, c.type == ADV_TYPE_REPEATER ? UI_ICON_RADIO_TOWER : c.type == ADV_TYPE_ROOM ? UI_ICON_USERS : UI_ICON_USER,
              buf, pcesTargetChosenCb, (void*)(uintptr_t)order[i]);
  }
  if (n > 64) setNote(card, "Showing the 64 first contacts. Use PCES route on a contact for any other.");
}

void pcesRenderMain();
void pcesRender() {
  if (!s_pces || !s_pces_root) return;
  pcesNewPage();
  if (s_pces->view == PV_PICK) pcesRenderPicker();
  else pcesRenderMain();
  if (g_statusbar.root) lv_obj_move_foreground(g_statusbar.root);
  if (s_pces->keep_scroll > 0) {
    lv_obj_update_layout(s_pces_page);
    lv_obj_scroll_to_y(s_pces_page, s_pces->keep_scroll, LV_ANIM_OFF);
  }
  if (s_pces->follow_log && s_pces->view == PV_MAIN && s_pces_log_first) {
    lv_obj_update_layout(s_pces_page);
    if (s_pces->follow_jump) {
      // Bring the first step to the top of the page.
      const lv_coord_t y = s_pces_log_first->coords.y1 - s_pces_page->coords.y1 + lv_obj_get_scroll_y(s_pces_page)
                           - lv_obj_get_style_pad_top(s_pces_page, LV_PART_MAIN);
      lv_obj_scroll_to_y(s_pces_page, LV_MAX(0, y), LV_ANIM_OFF);
      s_pces->follow_jump = false;
    } else if (s_pces_log_last) {
      lv_obj_scroll_to_view_recursive(s_pces_log_last, LV_ANIM_OFF);   // the newest step in view
    }
    if (s_pces->run == PRUN_NONE) s_pces->follow_log = false;   // the run is over: stop following
  }
}
void pcesRenderMain() {
  char buf[200];
  const bool running = s_pces->run != PRUN_NONE;
  ContactInfo* t = pcesTarget();

#if PCES_AUTOBENCH
  pcesAbRenderCard(s_pces_page, buf, sizeof buf);
#endif
  // Target and the run.
  lv_obj_t* card = setCardIn(s_pces_page, TR("Best path test"));
  if (t) {
    setInfoRow(card, TR("Target"), pcesName(*t));
    pcesFmtContactRoute(*t, buf, sizeof buf);
    setInfoRow(card, TR("Route now"), buf);
  } else {
    setInfoRow(card, TR("Target"), TR("None"));
  }
  setButton(card, UI_ICON_USER, t ? "Change target" : "Choose target", pcesPickTargetCb);
  if (running && s_pces->run != PRUN_AUTO) setButton(card, UI_ICON_X, "Stop", pcesStopCb, nullptr, SET_DANGER);
  else setButton(card, UI_ICON_ROUTE, "Find Best Route", pcesStartCb, nullptr, (t && !running) ? SET_PRIMARY : SET_NORMAL);
  if (t && (pcesIsRelay(*t) || (pcesHasPath(*t) && (t->out_path_len & 63) > 0)))
    setButton(card, UI_ICON_ACTIVITY, s_pces->trace_tag ? "Tracing..." : "Trace route", pcesTraceCb);
  if (running && s_pces->run == PRUN_AUTO)
    pcesText(card, TR("Asking a PCES server for the path to it (its advert just arrived)..."), &g_font_12, COLOR_SUB);
  s_pces_log_first = s_pces_log_last = nullptr;
  for (int i = 0; i < s_pces->n_log; ++i) {
    lv_obj_t* l = pcesText(card, s_pces->log[i].text, &g_font_12, pcesToneColor(s_pces->log[i].tone));
    if (!s_pces_log_first) s_pces_log_first = l;
    s_pces_log_last = l;
  }
  if (s_pces->can_use_anyway && !running)
    setButton(card, UI_ICON_CHECK, "Use anyway", pcesUseAnywayCb);
  if (!running && s_pces->n_log == 0)
    setNote(card, "Nothing is sent before Find Best Route. A run logs in to the server, asks INFO, then PATH from up to 3 "
                  "first hops (one request every 12 s), and installs the route only if PCES's own data backs it.");

  // The last answer, when it is for the target shown.
  if (s_pces->have_answer && t && memcmp(s_pces->answer_for, t->id.pub_key, PUB_KEY_SIZE) == 0) {
    lv_obj_t* ac = setCardIn(s_pces_page, TR("PCES answer"));
    const PP::PathAnswer& a = s_pces->ans;
    snprintf(buf, sizeof buf, "%u / 100", (unsigned)a.metric);
    pcesText(ac, buf, &g_font_semi_16, a.metric >= 50 ? COLOR_STATUS_OK : COLOR_STATUS_WARN);
    pcesFmtSnr(a.weakest_snr4, buf, sizeof buf);
    setInfoRow(ac, TR("Weakest leg"), buf);
    pcesFmtRoute(a.hop, a.hops, a.width, buf, sizeof buf);
    setInfoRow(ac, TR("PCES path"), buf);
  }

  // Benchmark: the default route vs the PCES route.
  if (t) {
    uint8_t dl, dp[MAX_PATH_SIZE], pl, pp[MAX_PATH_SIZE];
    const bool can = pcesCmpRoutes(*t, &dl, dp, &pl, pp);
    const bool mine = memcmp(s_pces->cmp_for, t->id.pub_key, PUB_KEY_SIZE) == 0 && (s_pces->cmp_active || s_pces->cmp_done);
    if (!can && !mine) {
      // Always shown for a target, so the tool is findable: what it needs first.
      lv_obj_t* cc = setCardIn(s_pces_page, TR("Route benchmark (dev)"));
      pcesFmtContactRoute(*t, buf, sizeof buf);
      setInfoRow(cc, TR("Default"), pcesHasPath(*t) ? buf : TR("none fixed: found on Run"));
      setInfoRow(cc, TR("PCES"), TR("none yet"));
      setNote(cc, "Needs a PCES route for this target first: tap Find Best Route above. The benchmark then "
                  "compares it with MeshCore's own fixed path over many traces.");
    }
    if (can || mine) {
      lv_obj_t* cc = setCardIn(s_pces_page, TR("Route benchmark (dev)"));
      const char* names[2] = { TR("Default"), TR("PCES") };
      if (const PcesAccepted* acc = pcesAcceptedFor(t->id.pub_key))
        if (!acc->backed)
          setNote(cc, "The PCES route failed the acceptance check and was installed with Use anyway: PCES's own "
                      "data does not back it, so a comparison mostly measures thin data.", SET_TONE_WARN);
      for (int k = 0; k < 2; ++k) {
        char rt[64];
        const uint8_t len = mine ? s_pces->cmp[k].len : (k ? pl : dl);
        const uint8_t* path = mine ? s_pces->cmp[k].path : (k ? pp : dp);
        if (pcesFloods(len)) snprintf(rt, sizeof rt, "%s", TR("none fixed: found on Run"));
        else pcesFmtRoute(path, len & 63, (len >> 6) + 1, rt, sizeof rt);
        setInfoRow(cc, names[k], rt);
      }
      if (s_pces->bench_msg[0] && memcmp(s_pces->cmp_for, t->id.pub_key, PUB_KEY_SIZE) == 0)
        pcesText(cc, s_pces->bench_msg, &g_font_12, s_pces->bench_discovering ? COLOR_STATUS_INFO : COLOR_STATUS_WARN);
      if (s_pces->bench_discovering) setButton(cc, UI_ICON_X, "Stop", pcesCompareStopCb, nullptr, SET_DANGER);
      if (mine) {
        namespace PST = PcesStats;   // not "PS": a xtensa register macro
        static double xs[kPcesBenchMax], scratch[kPcesBenchMax];
        PST::Summary rtt[2], snr[2];
        for (int k = 0; k < 2; ++k) {
          const PcesCmpSide& c = s_pces->cmp[k];
          int n = 0;
          for (int i = 0; i < c.sent && i < kPcesBenchMax; ++i) if (c.s[i].ok) xs[n++] = c.s[i].rtt_ms;
          rtt[k] = PST::summarize(xs, n, scratch);
          n = 0;
          for (int i = 0; i < c.sent && i < kPcesBenchMax; ++i) if (c.s[i].ok) xs[n++] = c.s[i].weakest4 / 4.0;
          snr[k] = PST::summarize(xs, n, scratch);
          // A side still waiting on its last trace counts that one as pending, not lost.
          const int done = c.sent - ((s_pces->cmp_waiting && (pcesBenchSide(s_pces->cmp_i - 1)) == k) ? 1 : 0);
          double lo, hi; PST::wilson(c.back, done, &lo, &hi);
          if (done <= 0) { snprintf(buf, sizeof buf, "%s: %s", names[k], TR("no samples yet")); }
          else snprintf(buf, sizeof buf, TR("%s: delivered %u/%u = %.0f%% (95%% CI %.0f-%.0f%%)"), names[k],
                        (unsigned)c.back, (unsigned)done, 100.0 * c.back / done, 100 * lo, 100 * hi);
          pcesText(cc, buf, &g_font_semi_14, COLOR_TEXT);
          if (rtt[k].n > 0) {
            snprintf(buf, sizeof buf, TR("  RTT ms: mean %.0f, sd %.0f, median %.0f, p90 %.0f"),
                     rtt[k].mean, rtt[k].sd, rtt[k].median, rtt[k].p90);
            pcesText(cc, buf, &g_font_12, COLOR_SUB);
            snprintf(buf, sizeof buf, TR("  Weakest hop dB: mean %+.2f, sd %.2f, worst %+.2f"),
                     snr[k].mean, snr[k].sd, snr[k].min);
            pcesText(cc, buf, &g_font_12, COLOR_SUB);
          }
        }
        // Differences, PCES minus default, with two-sided p.
        const PcesCmpSide& d = s_pces->cmp[0]; const PcesCmpSide& q = s_pces->cmp[1];
        const int dn = d.sent - ((s_pces->cmp_waiting && (pcesBenchSide(s_pces->cmp_i - 1)) == 0) ? 1 : 0);
        const int qn = q.sent - ((s_pces->cmp_waiting && (pcesBenchSide(s_pces->cmp_i - 1)) == 1) ? 1 : 0);
        if (dn > 0 && qn > 0) {
          double z, t1, t2, df1, df2;
          const double pd = PST::twoPropP(q.back, qn, d.back, dn, &z);
          const double ps = PST::welchP(snr[1], snr[0], &t1, &df1);
          const double pr = PST::welchP(rtt[1], rtt[0], &t2, &df2);
          auto pfmt = [](double p, char* o, size_t c) { if (isnan(p)) snprintf(o, c, "n/a"); else if (p < 0.001) snprintf(o, c, "<0.001"); else snprintf(o, c, "%.3f", p); };
          char a[12], b2[12], c2[12];
          pfmt(pd, a, sizeof a); pfmt(ps, b2, sizeof b2); pfmt(pr, c2, sizeof c2);
          snprintf(buf, sizeof buf, TR("PCES - default: delivery %+.0f pts (p %s), weakest hop %+.2f dB (p %s), RTT %+.0f ms (p %s)"),
                   100.0 * ((double)q.back / qn - (double)d.back / dn), a,
                   (snr[1].n && snr[0].n) ? snr[1].mean - snr[0].mean : 0.0, b2,
                   (rtt[1].n && rtt[0].n) ? rtt[1].mean - rtt[0].mean : 0.0, c2);
          pcesText(cc, buf, &g_font_12, COLOR_TEXT);
          // Plain words, only for what is significant at 5%.
          char sum[160]; size_t o = 0; sum[0] = 0;
          if (!isnan(pd) && pd < 0.05) o += snprintf(sum + o, sizeof sum - o, "%s", q.back * dn > d.back * qn ? TR("PCES delivers more. ") : TR("Default delivers more. "));
          if (!isnan(ps) && ps < 0.05 && o < sizeof sum) o += snprintf(sum + o, sizeof sum - o, "%s", snr[1].mean > snr[0].mean ? TR("PCES has the stronger weakest hop. ") : TR("Default has the stronger weakest hop. "));
          if (!isnan(pr) && pr < 0.05 && o < sizeof sum) o += snprintf(sum + o, sizeof sum - o, "%s", rtt[1].mean < rtt[0].mean ? TR("PCES is faster.") : TR("Default is faster."));
          if (!sum[0]) snprintf(sum, sizeof sum, "%s", (qn < 10 || dn < 10) ? TR("Too few samples to tell yet.") : TR("No significant difference (p < 0.05) so far."));
          pcesText(cc, sum, &g_font_semi_14, COLOR_STATUS_OK);
        }
        if (s_pces->cmp_active) {
          snprintf(buf, sizeof buf, TR("Sample %u of %u, one every %lu s..."), (unsigned)s_pces->cmp_i,
                   (unsigned)(2 * pcesBenchRounds()), (unsigned long)(pcesBenchGapMs() / 1000));
          pcesText(cc, buf, &g_font_12, COLOR_STATUS_INFO);
          setButton(cc, UI_ICON_X, "Stop benchmark", pcesCompareStopCb, nullptr, SET_DANGER);
        }
        if (s_pces->bench_csv[0]) {
          char root_path[96]; pcesCsvFullPath(s_pces->bench_csv, root_path, sizeof root_path);
          snprintf(buf, sizeof buf, TR("Samples saved to %s"), root_path);
          pcesText(cc, buf, &g_font_12, COLOR_SUB);
        }
      }
      if (!s_pces->cmp_active && !s_pces->bench_discovering) {
        snprintf(buf, sizeof buf, TR("Samples per route: %u"), (unsigned)pcesBenchRounds());
        setButton(cc, UI_ICON_SLIDERS_HORIZONTAL, buf, pcesBenchRoundsCb);
        snprintf(buf, sizeof buf, TR("Gap between traces: %u s"), (unsigned)(pcesBenchGapMs() / 1000));
        setButton(cc, UI_ICON_TIMER, buf, pcesBenchGapCb);
        snprintf(buf, sizeof buf, TR("Run benchmark (about %u min)"),
                 (unsigned)((2u * pcesBenchRounds() * pcesBenchGapMs() / 1000 + 59) / 60));
        setButton(cc, UI_ICON_ACTIVITY, buf, pcesCompareCb, nullptr, SET_PRIMARY);
        if (!mine)
          setNote(cc, "Compares the PCES route with MeshCore's own fixed path (never a flood); with none known, "
                      "Run first finds it with one flooded discovery. Then traces along each, alternating, and "
                      "statistics: delivery rate with a 95% interval, RTT and weakest-hop SNR, p-values for the "
                      "differences. Every sample goes to a CSV. Runs with the page closed. Nothing is changed.");
      }
    }
  }

  // Server.
  lv_obj_t* sc = setCardIn(s_pces_page, TR("PCES server"));
  ContactInfo* srv = pcesServer();
  if (!srv && s_pces->server_saved) {
    setNote(sc, "The saved PCES server is not in your contacts. It is used again once its advert is heard, or clear it.", SET_TONE_WARN);
    setButton(sc, UI_ICON_TRASH_2, "Clear saved server", pcesForgetServerCb, nullptr, SET_DANGER);
  }
  if (srv) {
    snprintf(buf, sizeof buf, "%s%s", pcesName(*srv), s_pces->server_marked ? "" : TR(" (no PCES marker)"));
    setInfoRow(sc, TR("Server"), buf);
    setInfoRow(sc, TR("Chosen"), s_pces->server_saved ? TR("Saved by you") : TR("Advertises PCES"));
    setButton(sc, UI_ICON_INFO, "Server info", pcesInfoCb);
    if (s_pces->server_saved) setButton(sc, UI_ICON_TRASH_2, "Clear saved server", pcesForgetServerCb, nullptr, SET_DANGER);
    // Server check: what this device knows about the server, to see why a badge, the
    // filter or the contact itself might go missing.
    {
      lv_obj_t* dc = setCardIn(s_pces_page, TR("Server check"));
      char hx[12]; pcesHex(srv->id.pub_key, 4, hx, sizeof hx);
      snprintf(buf, sizeof buf, "%s, %s", hx, srv->type == ADV_TYPE_REPEATER ? TR("repeater") : srv->type == ADV_TYPE_ROOM ? TR("room") : TR("other type"));
      setInfoRow(dc, TR("Contact"), buf);
      setInfoRow(dc, TR("Advertised name"), srv->name[0] ? srv->name : TR("(none: not kept at reboot)"));
      const uint16_t f1 = the_mesh.advertFeat1(srv->id.pub_key);
      if (f1) snprintf(buf, sizeof buf, "0x%04X%s", (unsigned)f1, PP::answersPces(f1) ? "" : TR(" (no PCES bit)"));
      else snprintf(buf, sizeof buf, "%s", TR("not heard (none in adverts since boot)"));
      setInfoRow(dc, TR("PCES marker"), buf);
      const uint32_t now_s = the_mesh.getRTCClock() ? the_mesh.getRTCClock()->getCurrentTime() : 0;
      if (srv->lastmod && now_s >= srv->lastmod) {
        const uint32_t a = now_s - srv->lastmod;
        if (a < 3600) snprintf(buf, sizeof buf, TR("%lu min ago"), (unsigned long)(a / 60));
        else if (a < 172800) snprintf(buf, sizeof buf, TR("%lu h ago"), (unsigned long)(a / 3600));
        else snprintf(buf, sizeof buf, TR("%lu days ago"), (unsigned long)(a / 86400));
      } else {
        snprintf(buf, sizeof buf, "%s", TR("unknown"));
      }
      setInfoRow(dc, TR("Last update"), buf);
      if (srv->last_advert_timestamp && now_s) {
        const long skew = (long)srv->last_advert_timestamp - (long)srv->lastmod;
        if (labs(skew) < 300) snprintf(buf, sizeof buf, "%s", TR("matches ours"));
        else snprintf(buf, sizeof buf, TR("%+ld min vs ours"), skew / 60);
        setInfoRow(dc, TR("Its advert clock"), buf);
      }
#if defined(ESP32)
      const bool fav = touchPrefsIsFavorite(srv->id.pub_key);
      setInfoRow(dc, TR("Favourite"), fav ? TR("yes") : TR("no"));
      if (touchPrefsGetContactPurge()) snprintf(buf, sizeof buf, TR("on, %u days"), (unsigned)touchPrefsGetContactPurgeDays());
      else snprintf(buf, sizeof buf, "%s", TR("off"));
      setInfoRow(dc, TR("Auto-purge"), buf);
      if (s_pces->server_readded)
        setNote(dc, "It was missing from contacts after the reboot and has been added back from the saved server.", SET_TONE_WARN);
      if (!fav) setButton(dc, UI_ICON_STAR, "Keep it (favourite)", pcesKeepServerCb);
#endif
    }
  } else if (!s_pces->server_saved) {
    setNote(sc, "No contact advertises PCES. Pick the Commsol station (or a room it hosts):");
  }
  // Other candidates: every repeater and room when none is set (the marker is optional),
  // only advertised servers once one is.
  int shown = 0;
  const uint32_t n = the_mesh.getNumContacts();
  for (uint32_t i = 0; i < n && shown < 12; ++i) {
    ContactInfo k;
    if (!the_mesh.getContactByIdx(i, k) || !pcesIsRelay(k)) continue;
    if (s_pces->have_server && memcmp(k.id.pub_key, s_pces->server, PUB_KEY_SIZE) == 0) continue;
    const bool marked = PP::answersPces(the_mesh.advertFeat1(k.id.pub_key));
    if (srv && !marked) continue;
    snprintf(buf, sizeof buf, "%s%s", pcesName(k), marked ? "  [PCES]" : "");
    setButton(sc, UI_ICON_ANTENNA, buf, pcesPickServerCb, (void*)(uintptr_t)i);
    ++shown;
  }

  // Routes PCES installed.
  bool any = false;
  for (const auto& a : s_pces->accepted) any |= a.used;
  if (any) {
    lv_obj_t* rc = setCardIn(s_pces_page, TR("Accepted PCES routes"));
    for (int i = 0; i < kPcesAcceptedMax; ++i) {
      const PcesAccepted& a = s_pces->accepted[i];
      if (!a.used) continue;
      ContactInfo* c = the_mesh.lookupContactByPubKey(a.pub, PUB_KEY_SIZE);
      snprintf(buf, sizeof buf, "%s: %s (%u%s)", c ? pcesName(*c) : "?", a.route_txt, (unsigned)a.metric,
               a.backed ? "" : TR(", used anyway"));
      pcesText(rc, buf, &g_font_12, COLOR_TEXT);
      setButton(rc, UI_ICON_HISTORY, "Restore", pcesRestoreCb, (void*)(intptr_t)i);
    }
    setNote(rc, "Kept until reboot.");
  }

  if (g_statusbar.root) lv_obj_move_foreground(g_statusbar.root);
}

// Closing only takes the page down: a run finishes in the background and the service
// tick keeps running.
void pcesClose() {
  if (!s_pces_root) return;
  if (s_pces) { s_pces->open = false; s_pces->view = PV_MAIN; }
  s_pces_page = nullptr;
  s_pces_log_first = s_pces_log_last = nullptr;   // their page is going
  popupClose(&s_pces_root);
  appPageEnd(pcesBack);
}
void pcesBack() {
  if (s_pces && s_pces->view == PV_PICK) { s_pces->view = PV_MAIN; pcesRender(); return; }
  pcesClose();
}

}  // namespace

// From UITask::loop: start the service tick once the UI is up (it is what notices PCES
// server adverts). Cheap after the first call.
static void pcesServiceEnsure() {
  if (s_pces_timer || !g_lv.task) return;
  if (!s_pces) s_pces = (PcesState*)psAlloc(sizeof(PcesState));
  if (!s_pces) return;
  pcesLoadSaved();
  s_pces_timer = lv_timer_create(pcesTimerCb, 250, nullptr);
}

// Open the PCES page; with a contact, that contact is the target.
static void openPcesFor(const ContactInfo* c) {
  pcesServiceEnsure();
  if (!s_pces) { if (g_lv.task) g_lv.task->showAlert(TR("Out of memory"), 1400); return; }
  pcesClose();
  if (c && !(s_pces->have_target && memcmp(s_pces->target, c->id.pub_key, PUB_KEY_SIZE) == 0)) {
    memcpy(s_pces->target, c->id.pub_key, PUB_KEY_SIZE);
    s_pces->have_target = true;
    if (s_pces->run == PRUN_NONE) pcesLogClear();
  }
  s_pces->open = true;
  s_pces->view = PV_MAIN;
  s_pces->dirty = false;
  pcesFindServer();
  snprintf(s_pces_title, sizeof s_pces_title, "%s", "PCES");
  s_pces_root = appPageCreateRoot(COLOR_BG);
  appPageBegin(s_pces_title, pcesBack);
  pcesRender();
}
static void openPces(const ContactInfo& c) { openPcesFor(&c); }
static void openPcesTool() { openPcesFor(nullptr); }
