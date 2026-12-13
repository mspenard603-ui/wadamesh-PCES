// SPDX-License-Identifier: GPL-3.0-or-later
//
// Host test for the PCES firmware-update sender (src/helpers/PcesOtaMota, PcesOtaSender) against
// the real receiver, PcesOta from PCES-Firmware (docs/pces/ota.md, docs/pces/ota-sender.md).
// Run from the repo root, with PCES pointing at a PCES-Firmware checkout and ED at MeshCore's
// lib/ed25519 (in .pio/libdeps/<env>/MeshCore/lib/ed25519):
//
//   PCES=../pces-fw ED=.pio/libdeps/LilyGo_TDeck_companion_radio_touch/MeshCore/lib/ed25519
//   for f in $ED/*.c; do gcc -c -O1 -I $ED $f -o /tmp/ed_$(basename $f .c).o; done
//   g++ -std=c++17 -Wall -I src/helpers -I $PCES/src -I $PCES/src/helpers -I $PCES/test/mocks -I $ED
//     test/test_pces_ota_sender.cpp src/helpers/PcesOtaMota.cpp src/helpers/PcesOtaSender.cpp
//     $PCES/src/helpers/ota/PcesOta.cpp $PCES/src/helpers/ota/MerkleTree.cpp
//     $PCES/src/helpers/ota/MotaContainer.cpp $PCES/src/Utils.cpp /tmp/ed_*.o -o /tmp/test_pces_ota_sender
//   /tmp/test_pces_ota_sender
//
// To also check .mota files made by PCES-Firmware's own tools (a real detools delta, full images,
// signed, and tampered copies), make them and pass the directory:
//
//   PCES=../pces-fw python3 test/gen_pces_mota_files.py /tmp/motas
//   /tmp/test_pces_ota_sender /tmp/motas
//
// The radio is simulated: requests and answers can be lost or delayed, the repeater checks the
// replay timestamp and answers only along a route it has stored, and either side can restart in
// the middle. The staged container must come out byte for byte the same as the .mota.

#include "PcesOtaMota.h"
#include "PcesOtaSender.h"

#include "ota/PcesOta.h"
#include "ota/MerkleTree.h"
#include "ota/Multihash.h"
#include "ota/OtaByteIO.h"
#include "ota/OtaFormat.h"

extern "C" {
#include "ed_25519.h"
}

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <vector>
#include <deque>
#include <string>

using namespace pces_ota;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static const uint32_t TARGET = 0x11223344;
static const char* HW = "Heltec_V4";
static const uint32_t ALL_CODECS = PCES_OTA_CODEC_BIT(mesh::ota::CODEC_FULL) |
                                   PCES_OTA_CODEC_BIT(mesh::ota::CODEC_DETOOLS_SEQUENTIAL);
static const uint32_t CLOCK_START = 1767000000;   // 2025-12-29
static const uint32_t PCES_V1_1_0 = (1u << 28) | (18u << 22) | (0u << 16) | (1u << 12) | (1u << 6) | 0u;

// ---- a .mota built the way tools/mota packs one --------------------------------------------------

struct Mota {
  std::vector<uint8_t> bytes;
  uint8_t mid[4];
  uint32_t block_count;
};

static uint8_t g_priv[64];
static uint8_t g_pub[32];

static Mota makeMota(uint32_t payload_size, uint8_t bsl, uint8_t codec, const uint8_t* base_hash,
                     uint8_t seed, bool sign) {
  Mota m;
  uint32_t block_size = 1u << bsl;
  m.block_count = (payload_size + block_size - 1) / block_size;
  std::vector<uint8_t> payload(payload_size);
  uint32_t x = 0x9E3779B9u ^ seed;
  for (uint32_t i = 0; i < payload_size; i++) {
    x = x * 1664525u + 1013904223u;
    payload[i] = (uint8_t)(x >> 24);
  }
  std::vector<uint8_t> leaves(m.block_count * 4);
  for (uint32_t b = 0; b < m.block_count; b++) {
    uint32_t len = block_size;
    if ((b + 1) * block_size > payload_size) {
      len = payload_size - b * block_size;
    }
    mesh::ota::merkle_leaf(&leaves[b * 4], &payload[b * block_size], len);
  }
  mesh::ota::merkle_root(m.mid, leaves.data(), m.block_count);

  uint8_t mf[MOTA_MANIFEST_LEN];
  memset(mf, 0, sizeof(mf));
  mf[0] = 2;
  mf[1] = (codec == MOTA_CODEC_FULL) ? MOTA_FLAG_FULL : 0;
  if (sign) {
    mf[1] |= MOTA_FLAG_SIGNED;
  }
  mf[2] = 0x12;
  mesh::ota::wr_u32le(mf + 3, TARGET);
  mesh::ota::wr_u32le(mf + 7, PCES_V1_1_0);
  mesh::ota::wr_u32le(mf + 11, payload_size);
  mesh::ota::wr_u32le(mf + 15, payload_size);
  mf[19] = bsl;
  memcpy(mf + 20, m.mid, 4);
  mesh::ota::mh32(mf + 24, payload.data(), payload_size);
  mf[56] = codec;
  memcpy(mf + 57, HW, strlen(HW));
  if (base_hash != NULL) {
    memcpy(mf + MF_BASE_HASH, base_hash, 8);
  }
  if (sign) {
    memcpy(mf + MF_SIGNER, g_pub, 32);
    ed25519_sign(mf + MF_SIGNATURE, mf, MOTA_SIGNED_LEN, g_pub, g_priv);
  }
  memset(mf + MF_APPROVAL, 0xFF, 4);

  uint32_t total = 8 + MOTA_MANIFEST_LEN + m.block_count * 4 + payload_size + 5;
  m.bytes.resize(total);
  memcpy(&m.bytes[0], "mOTA", 4);
  mesh::ota::wr_u32le(&m.bytes[4], total);
  memcpy(&m.bytes[8], mf, MOTA_MANIFEST_LEN);
  memcpy(&m.bytes[8 + MOTA_MANIFEST_LEN], leaves.data(), leaves.size());
  memcpy(&m.bytes[8 + MOTA_MANIFEST_LEN + leaves.size()], payload.data(), payload_size);
  memcpy(&m.bytes[total - 5], "vk496", 5);
  return m;
}

class MemSource : public MotaSource {
public:
  const std::vector<uint8_t>* bytes;
  bool fail;
  explicit MemSource(const std::vector<uint8_t>& b) : bytes(&b), fail(false) {}
  uint32_t size() override { return (uint32_t)bytes->size(); }
  bool read(uint32_t off, uint8_t* buf, uint32_t len) override {
    if (fail || (uint64_t)off + len > bytes->size()) {
      return false;
    }
    memcpy(buf, bytes->data() + off, len);
    return true;
  }
};

static bool verifySig(const uint8_t* sig, const uint8_t* msg, size_t len, const uint8_t* pub) {
  return ed25519_verify(sig, msg, len, pub) == 1;
}

static MotaCheckResult check(const std::vector<uint8_t>& bytes, MotaInfo& info) {
  MemSource src(bytes);
  uint8_t scratch[MOTA_SCRATCH_LEN];
  uint32_t bad = 0;
  return motaCheck(src, verifySig, scratch, info, bad);
}

// ---- a staging store that keeps only what reached "flash" across a reboot -------------------------

class FlashLikeStore : public mesh::ota::OtaStore {
  static const uint32_t CAP = 256 * 1024;
  static const uint32_t TRAILER = 5;
  std::vector<uint8_t> _ram;
  std::vector<uint8_t> _flash;
  uint32_t _total;
public:
  FlashLikeStore() : _ram(CAP, 0), _flash(CAP, 0), _total(0) {}
  bool begin(uint32_t total_size) override {
    if (total_size > CAP) {
      return false;
    }
    _total = total_size;
    memset(_ram.data(), 0xFF, total_size);
    memset(_flash.data(), 0xFF, total_size);
    return true;
  }
  bool write(uint32_t off, const uint8_t* d, uint32_t len) override {
    if ((uint64_t)off + len > _total) {
      return false;
    }
    memcpy(&_ram[off], d, len);
    return true;
  }
  bool read(uint32_t off, uint8_t* b, uint32_t len) const override {
    if ((uint64_t)off + len > _total) {
      return false;
    }
    memcpy(b, &_ram[off], len);
    return true;
  }
  uint32_t capacity() const override { return CAP; }
  uint32_t staged_size() const override { return _total; }
  void clear() override { _total = 0; }
  void checkpoint() override {
    if (_total > TRAILER) {
      memcpy(_flash.data(), _ram.data(), _total - TRAILER);
    }
  }
  void finalize() override { memcpy(_flash.data(), _ram.data(), _total); }
  bool reopen() override {
    memcpy(_ram.data(), _flash.data(), CAP);
    if (memcmp(_ram.data(), mesh::ota::MOTA_MAGIC, 4) != 0) {
      return false;
    }
    uint32_t t = mesh::ota::rd_u32le(&_ram[4]);
    if (t < 13 || t > CAP) {
      return false;
    }
    _total = t;
    return true;
  }
  const uint8_t* data() const { return _ram.data(); }
};

// ---- the simulated mesh: sender radio, one relay, the repeater ------------------------------------

static uint32_t g_rand = 12345;
static uint32_t rnd() {
  g_rand = g_rand * 1103515245u + 12345u;
  return (g_rand >> 8) & 0xFFFF;
}
static bool chance(double p) {
  return rnd() < (uint32_t)(p * 65536.0);
}

struct Delivery {
  uint32_t at_ms;
  int kind;          // 0 answer, 1 login result, 2 CLI reply, 3 TX done (tag: the TxKind)
  uint32_t tag;
  std::vector<uint8_t> data;
  bool ok;
  bool admin;
  std::string text;
};

class SimIo : public OtaSenderIo {
public:
  // The sender side.
  uint32_t ms;
  uint32_t clock_offset;
  uint32_t last_unique;
  const std::vector<uint8_t>* file;
  bool file_fails;
  OtaRoute contact_route;        // the stack's stored route to the repeater
  bool contact_route_known;
  OtaSenderState saved;
  bool have_saved;
  OtaSender* sender;
  FreshRoute fresh_answer;

  // The air.
  double loss_out;
  double loss_back;
  bool repeater_silent;
  std::deque<Delivery> queue;

  // The repeater.
  FlashLikeStore store;
  PcesOtaSelf self;
  PcesOta* rx;
  uint32_t rep_last_ts;
  bool rep_knows_us;             // we are in its ACL
  bool rep_route_known;          // it has a route back to us
  bool rep_admin_password_ok;
  bool rep_guest_only;
  bool rep_install_done;
  uint32_t rep_fw_version;
  // After `ota install` the repeater restarts: silent for rep_boot_ms, then running the new image
  // pending verify until an admin login (CLI commands don't confirm it).
  uint32_t rep_boot_ms;
  uint32_t rep_up_at_ms;
  bool rep_pending_verify;
  uint32_t rep_clock;            // set by `time`
  bool drop_time_replies;
  uint32_t install_reply_delay_ms;   // how long `ota install` takes to answer

  // What happened.
  int replay_drops;
  int floods;
  int requests;
  int fragments_sent;
  int logins;
  int seeds;
  int cli_sent;
  std::vector<uint32_t> window_starts;
  std::vector<std::string> cli_log;
  bool force_flood_next;
  bool drop_next_answer;
  bool drop_cli_replies;

  // Timing: when the radio reports TX done (or never), and when answers come back, counted from
  // the send.
  bool tx_reports;
  uint32_t tx_delay_ms;
  uint32_t answer_delay_ms;
  uint32_t login_delay_ms;

  SimIo()
      : ms(0), clock_offset(0), last_unique(0), file(NULL), file_fails(false),
        contact_route_known(true), have_saved(false), sender(NULL), fresh_answer(ROUTE_KEEP),
        loss_out(0), loss_back(0), repeater_silent(false), rx(NULL), rep_last_ts(0),
        rep_knows_us(false), rep_route_known(false), rep_admin_password_ok(true),
        rep_guest_only(false), rep_install_done(false), rep_fw_version(0x01120000),
        rep_boot_ms(60000), rep_up_at_ms(0), rep_pending_verify(false), rep_clock(0),
        drop_time_replies(false), install_reply_delay_ms(1500),
        replay_drops(0), floods(0), requests(0), fragments_sent(0), logins(0), seeds(0),
        cli_sent(0), force_flood_next(false), drop_next_answer(false), drop_cli_replies(false),
        tx_reports(true), tx_delay_ms(200), answer_delay_ms(800), login_delay_ms(1500) {
    memset(&contact_route, 0, sizeof(contact_route));
    contact_route.hops = 1;
    contact_route.hash_size = 1;
    contact_route.path[0] = 0x5F;
    memset(&saved, 0, sizeof(saved));
    self.fw.valid = true;
    self.fw.target_id = TARGET;
    self.fw.fw_version = 0x01120000;
    self.fw.body_len = 100000;
    for (int i = 0; i < 8; i++) {
      self.fw.body_hash[i] = (uint8_t)(0xA0 + i);
    }
    strcpy(self.fw.hw_id, HW);
    self.boot_state = PCES_OTA_BOOT_NORMAL;
    self.minutes_left = 0;
    rx = new PcesOta();
    rx->begin(&store, &self, ALL_CODECS);
  }
  ~SimIo() { delete rx; }

  bool booting() const { return ms < rep_up_at_ms; }

  void rebootRepeater() {
    delete rx;
    rx = new PcesOta();
    store.reopen();
    rx->begin(&store, &self, ALL_CODECS);
  }

  uint32_t nowMs() override { return ms; }
  uint32_t unixNow() override { return CLOCK_START + clock_offset + ms / 1000; }

  uint32_t uniqueTime() {
    uint32_t t = unixNow();
    if (t <= last_unique) {
      last_unique++;
      return last_unique;
    }
    last_unique = t;
    return t;
  }

  bool readFile(uint32_t off, uint8_t* buf, uint32_t len) override {
    if (file_fails || (uint64_t)off + len > file->size()) {
      return false;
    }
    memcpy(buf, file->data() + off, len);
    return true;
  }
  bool routeIs(const OtaRoute& r) override {
    return contact_route_known && routeEqual(contact_route, r);
  }
  bool setRoute(const OtaRoute& r) override {
    contact_route = r;
    contact_route_known = true;
    return true;
  }

  SendResult checkSend() {
    if (!contact_route_known) {
      return SEND_NO_ROUTE;
    }
    if (force_flood_next) {
      force_flood_next = false;
      floods++;
      return SEND_FLOOD;
    }
    return SEND_DIRECT;
  }

  void deliver(uint32_t delay, Delivery d) {
    d.at_ms = ms + delay;
    queue.push_back(d);
  }

  // The radio's TX done for a packet just queued.
  void reportTx(TxKind kind) {
    if (!tx_reports) {
      return;
    }
    Delivery d;
    d.kind = 3;
    d.tag = kind;
    d.ok = true;
    d.admin = false;
    deliver(tx_delay_ms, d);
  }

  SendResult sendPathSeed() override {
    SendResult r = checkSend();
    if (r != SEND_DIRECT) {
      return r;
    }
    seeds++;
    reportTx(TX_PATH);
    if (!repeater_silent && !chance(loss_out) && rep_knows_us) {
      rep_route_known = true;
    }
    return r;
  }

  SendResult sendAdminLogin(uint32_t& ts) override {
    SendResult r = checkSend();
    if (r != SEND_DIRECT) {
      return r;
    }
    logins++;
    reportTx(TX_LOGIN);
    uint32_t t = uniqueTime();
    ts = uniqueTime();   // as the device does: a value at least as new as the login's
    if (repeater_silent || booting() || chance(loss_out)) {
      return r;
    }
    if (t <= rep_last_ts) {
      replay_drops++;
      return r;
    }
    rep_last_ts = t;
    bool ok = rep_admin_password_ok;
    rep_knows_us = true;
    if (ok && !rep_guest_only) {
      rep_pending_verify = false;   // an admin login keeps the new image
    }
    Delivery d;
    d.kind = 1;
    d.ok = ok;
    d.admin = ok && !rep_guest_only;
    if (!rep_route_known) {
      // No route back: the answer floods, and its PATH replaces the stack's route.
      d.tag = 1;   // marks "flooded" for the delivery step
    } else {
      d.tag = 0;
    }
    if (!chance(loss_back)) {
      deliver(login_delay_ms, d);
    }
    return r;
  }

  SendResult sendRequest(const uint8_t* data, uint32_t len, uint32_t& tag) override {
    SendResult r = checkSend();
    if (r != SEND_DIRECT) {
      return r;
    }
    requests++;
    reportTx(TX_REQUEST);
    if (data[1] == OP_DATA) {
      fragments_sent++;
    }
    tag = uniqueTime();
    if (repeater_silent || booting() || chance(loss_out)) {
      return r;
    }
    if (tag <= rep_last_ts) {
      replay_drops++;
      return r;   // the replay check: no answer, nothing done
    }
    rep_last_ts = tag;
    if (!rep_route_known || !rep_knows_us) {
      return r;   // answered only to an admin with a route back
    }
    // As decrypted on the node: timestamp + request, zero-padded to the 16-byte cipher block.
    uint8_t req[200];
    memset(req, 0, sizeof(req));
    memcpy(req, data + 1, len - 1);
    size_t body = len - 1;
    size_t padded = ((4 + 1 + body + 15) / 16) * 16 - 4 - 1;
    uint8_t out[184];
    int n = rx->handle(req, padded, out, sizeof(out) - 4);
    if (n <= 0) {
      return r;
    }
    if (drop_next_answer) {
      drop_next_answer = false;
      return r;
    }
    if (chance(loss_back)) {
      return r;
    }
    Delivery d;
    d.kind = 0;
    d.tag = tag;
    d.data.assign(out, out + n);
    deliver(answer_delay_ms, d);
    return r;
  }

  SendResult sendCli(const char* text, uint32_t& ts) override {
    SendResult r = checkSend();
    if (r != SEND_DIRECT) {
      return r;
    }
    cli_sent++;
    reportTx(TX_CLI);
    cli_log.push_back(text);
    uint32_t t = uniqueTime();
    ts = uniqueTime();
    if (repeater_silent || booting() || chance(loss_out) || t <= rep_last_ts) {
      return r;
    }
    rep_last_ts = t;
    std::string cmd(text);
    std::string prefix = cmd.substr(0, 3);
    std::string body = cmd.substr(3);
    std::string reply;
    if (body == "ota install") {
      if (rx->state() != PCES_OTA_COMPLETE) {
        reply = "Err - nothing complete staged (idle)";
      } else {
        reply = "OK - verified; rebooting, log in within 30 min to keep it";
        rx->abort();
        rep_install_done = true;
        rep_fw_version = PCES_V1_1_0;
        rep_up_at_ms = ms + rep_boot_ms;
        rep_pending_verify = true;
        rep_clock = 0;   // no battery-backed clock
      }
    } else if (body == "ver") {
      if (rep_install_done) {
        reply = "v1.18.0-pces_v1.1.0 (Build: 6 Dec 2026)";
      } else {
        reply = "v1.18.0 (Build: 1 Dec 2026)";
      }
    } else if (body.compare(0, 5, "time ") == 0) {
      uint32_t t_set = (uint32_t)strtoul(body.c_str() + 5, NULL, 10);
      if (t_set < rep_clock) {
        reply = "Err - clock cannot go backwards";
      } else {
        rep_clock = t_set;
        reply = "OK - clock set: 12:00 - 8/12/2026 UTC";
      }
      if (drop_time_replies) {
        return r;
      }
    } else {
      reply = "Err - unknown";
    }
    if (drop_cli_replies) {
      return r;
    }
    Delivery d;
    d.kind = 2;
    d.text = prefix + reply;
    if (body == "ota install") {
      deliver(install_reply_delay_ms, d);
    } else {
      deliver(1500, d);
    }
    return r;
  }

  uint32_t airtimeMs(uint32_t packet_len) override {
    return 30 + packet_len;   // a rough fast setting; the pacing tests check the formula itself
  }

  FreshRoute freshRoute(OtaRoute& r) override {
    if (fresh_answer == ROUTE_READY) {
      r = contact_route;
    }
    return fresh_answer;
  }

  void saveState(const OtaSenderState& s) override {
    saved = s;
    have_saved = true;
  }

  std::vector<std::string> log;
  void logLine(const char* event, const char* detail) override {
    log.push_back(std::string(event) + "," + detail);
  }
  int logCount(const char* prefix) const {
    int n = 0;
    for (size_t i = 0; i < log.size(); i++) {
      if (log[i].compare(0, strlen(prefix), prefix) == 0) {
        n++;
      }
    }
    return n;
  }

  bool logContains(const char* text) const {
    for (size_t i = 0; i < log.size(); i++) {
      if (log[i].find(text) != std::string::npos) {
        return true;
      }
    }
    return false;
  }

  // Advance the simulation by one step.
  void step(uint32_t dt) {
    ms += dt;
    for (size_t i = 0; i < queue.size();) {
      if ((int32_t)(ms - queue[i].at_ms) >= 0) {
        Delivery d = queue[i];
        queue.erase(queue.begin() + i);
        if (sender == NULL) {
          continue;
        }
        if (d.kind == 0) {
          sender->onAnswer(d.tag, d.data.data(), (uint32_t)d.data.size());
        } else if (d.kind == 1) {
          if (d.tag == 1) {
            // The flooded answer came back inside a PATH: the stack replaced its route.
            contact_route.path[0] = 0x77;
          }
          sender->onLoginResult(d.ok, d.admin);
        } else if (d.kind == 2) {
          sender->onCliReply(d.text.c_str());
        } else {
          sender->onTxDone((TxKind)d.tag);
        }
      } else {
        i++;
      }
    }
    if (sender != NULL) {
      bool was_open = sender->windowOpen();
      sender->tick();
      if (!was_open && sender->windowOpen()) {
        window_starts.push_back(ms);
      }
    }
  }
};

static OtaRoute oneRelay() {
  OtaRoute r;
  memset(&r, 0, sizeof(r));
  r.hops = 1;
  r.hash_size = 1;
  r.path[0] = 0x5F;
  return r;
}

static const uint8_t REPEATER_PUB[32] = { 1, 2, 3, 4 };

// Runs until the phase is one of the end phases or the time runs out.
static void runUntil(SimIo& io, OtaSender& s, uint32_t limit_ms, OtaPhase until1, OtaPhase until2) {
  uint32_t end = io.ms + limit_ms;
  while ((int32_t)(io.ms - end) < 0) {
    io.step(100);
    OtaPhase p = s.phase();
    if (p == until1 || p == until2 || p == PH_STOPPED) {
      return;
    }
  }
}

static bool stagedEquals(SimIo& io, const Mota& m) {
  if (io.store.staged_size() != m.bytes.size()) {
    return false;
  }
  return memcmp(io.store.data(), m.bytes.data(), m.bytes.size()) == 0;
}

// ---- tests ---------------------------------------------------------------------------------------

static void testMerkleStream() {
  for (uint32_t count = 1; count <= 70; count++) {
    std::vector<uint8_t> leaves(count * 4);
    for (uint32_t i = 0; i < count * 4; i++) {
      leaves[i] = (uint8_t)(i * 37 + count);
    }
    uint8_t want[4];
    mesh::ota::merkle_root(want, leaves.data(), count);
    MerkleStream ms;
    for (uint32_t i = 0; i < count; i++) {
      ms.add(&leaves[i * 4]);
    }
    uint8_t got[4];
    CHECK(ms.root(got));
    CHECK(memcmp(got, want, 4) == 0);
  }
}

static void testFileChecks() {
  MotaInfo info;
  Mota full = makeMota(39 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 7, false);
  CHECK(check(full.bytes, info) == MOTA_OK);
  CHECK(info.block_count == 40);
  CHECK(info.isFull());
  CHECK(info.fragCount(39) == 3);
  CHECK(memcmp(info.mid, full.mid, 4) == 0);

  uint8_t base[8] = { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7 };
  Mota delta = makeMota(19 * 1024, 10, MOTA_CODEC_DETOOLS_SEQUENTIAL, base, 3, false);
  CHECK(check(delta.bytes, info) == MOTA_OK);
  CHECK(!info.isFull());
  CHECK(memcmp(info.base_hash, base, 8) == 0);

  Mota small_blocks = makeMota(1000, 7, MOTA_CODEC_FULL, NULL, 4, false);
  CHECK(check(small_blocks.bytes, info) == MOTA_OK);
  CHECK(info.block_count == 8);

  Mota signed_ok = makeMota(5000, 10, MOTA_CODEC_FULL, NULL, 5, true);
  CHECK(check(signed_ok.bytes, info) == MOTA_OK);
  CHECK(info.isSigned());
  {
    MemSource src(signed_ok.bytes);
    uint8_t scratch[MOTA_SCRATCH_LEN];
    uint32_t bad = 0;
    CHECK(motaCheck(src, NULL, scratch, info, bad) == MOTA_NO_VERIFIER);
  }
  std::vector<uint8_t> b;

  b = signed_ok.bytes;
  b[8 + MF_TARGET_ID] ^= 1;   // inside the signed region
  CHECK(check(b, info) == MOTA_BAD_SIGNATURE);

  b = full.bytes;
  b[b.size() - 6 - 700] ^= 0x10;   // a payload byte of a middle block
  CHECK(check(b, info) == MOTA_LEAF_MISMATCH);

  b = full.bytes;
  b[8 + MOTA_MANIFEST_LEN + 5] ^= 1;   // a leaf
  CHECK(check(b, info) == MOTA_BAD_ROOT);

  b = full.bytes;
  memset(&b[8 + MOTA_MANIFEST_LEN + 8], 0xFF, 4);
  CHECK(check(b, info) == MOTA_LEAF_ALL_ONES);

  b = full.bytes;
  memcpy(&b[8 + MF_APPROVAL], "APRV", 4);
  CHECK(check(b, info) == MOTA_ALREADY_APPROVED);

  b = full.bytes;
  b.push_back(0);
  CHECK(check(b, info) == MOTA_BAD_TOTAL);

  b = full.bytes;
  b.resize(b.size() - 100);
  CHECK(check(b, info) == MOTA_BAD_TOTAL);

  b = full.bytes;
  mesh::ota::wr_u32le(&b[4], (uint32_t)b.size());
  b[b.size() - 1] = 'x';
  CHECK(check(b, info) == MOTA_BAD_TRAILER);

  b = full.bytes;
  b[8 + MF_FLAGS] = 0;   // says delta, codec says full
  CHECK(check(b, info) == MOTA_FLAGS_CODEC_MISMATCH);

  b = full.bytes;
  b[8 + MF_IMAGE_HASH] ^= 1;
  CHECK(check(b, info) == MOTA_BAD_IMAGE_HASH);

  b = full.bytes;
  b[8 + MF_HASH_ALGO] = 0x13;
  CHECK(check(b, info) == MOTA_BAD_HASH_ALGO);

  b = full.bytes;
  b[8 + MF_BLOCK_SIZE_LOG2] = 11;
  CHECK(check(b, info) == MOTA_BAD_BLOCK_SIZE);

  b = full.bytes;
  mesh::ota::wr_u32le(&b[8 + MF_PAYLOAD_SIZE], 39 * 1024 + 301);
  CHECK(check(b, info) == MOTA_BAD_SIZES);

  b = full.bytes;
  b[0] = 'x';
  CHECK(check(b, info) == MOTA_BAD_MAGIC);

  b.assign(100, 0);
  CHECK(check(b, info) == MOTA_TOO_SHORT);

  char text[40];
  formatFwVersion(PCES_V1_1_0, text, sizeof(text));
  CHECK(strcmp(text, "v1.18.0-pces_v1.1.0") == 0);
  formatFwVersion(0x01120000, text, sizeof(text));
  CHECK(strcmp(text, "v1.18.0") == 0);
  formatFwVersion(0, text, sizeof(text));
  CHECK(strcmp(text, "unknown") == 0);
}

static void testPacing() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 1, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 6));
  // DATA of 137 bytes over one relay: (137 + 4) -> 144 + 16 + 1 = 161 bytes; airtime 191 ms here.
  // hop = 191 + 5 x 191 x 0.3 = 191 + 286 = 477; spacing = min(2, 3) x 477 x 2 = 1908.
  CHECK(s.requestSpacingMs(137) == 1908);
  // The answer leg is the largest answer, a full STATUS of 141 bytes, whatever was asked:
  // (141 + 4) -> 160 + 16 + 1 = 177 bytes, airtime 207, hop 207 + 310 = 517.
  // Timeout = 2 x 477 + 300 + 2 x 517 + 3000 = 5288.
  CHECK(s.answerTimeoutMs(137) == 5288);
  CHECK(s.windowIntervalMs() == 600000);
  s.setWindowsPerHour(7);   // not a divisor of 60: refused
  CHECK(s.windowIntervalMs() == 600000);
  s.setWindowsPerHour(60);
  CHECK(s.windowIntervalMs() == 60000);
}

// A clean transfer: every request and answer arrives.
static void testCleanTransfer() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(39 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 7, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  // Nothing goes on air before the operator's tap.
  for (int i = 0; i < 50; i++) {
    io.step(100);
  }
  CHECK(io.requests == 0);
  CHECK(io.logins == 0);
  s.resume();
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.replay_drops == 0);
  CHECK(io.floods == 0);
  // First login: login, then the PATH seed after it.
  CHECK(io.logins == 1);
  CHECK(io.seeds == 1);
  // Every fragment once: 39 blocks x 8 + 3.
  CHECK(io.fragments_sent == 39 * 8 + 3);
  // Windows no closer than the budget allows.
  for (size_t i = 1; i < io.window_starts.size(); i++) {
    CHECK(io.window_starts[i] - io.window_starts[i - 1] >= 60000);
  }
  CHECK(io.saved.phase == PH_COMPLETE);
  CHECK(io.saved.blocks_present == 40);
  // The log: one send line per request, a window line per window of requests, no line breaks.
  CHECK(io.logCount("send,") == io.requests);
  CHECK(io.logCount("start,") == 1);
  CHECK(io.logCount("login,") == 2);   // sent, answered
  CHECK(io.logCount("path_seed,") == 1);
  CHECK(io.logCount("answer,DATA status 0") == 40);
  // A TX done per packet (requests, the login, the seed), and the answers timed from it.
  CHECK(io.logCount("tx_done,") == io.requests + 2);
  CHECK(io.logContains("ms after TX done"));
  CHECK(!io.logContains("no TX done seen"));
  CHECK(io.logCount("late_answer,") == 0);
  for (size_t i = 0; i < io.log.size(); i++) {
    CHECK(io.log[i].find('\n') == std::string::npos);
  }
  if (getenv("OTA_PRINT_LOG")) {
    for (size_t i = 0; i < io.log.size() && i < 40; i++) {
      printf("  log: %s\n", io.log[i].c_str());
    }
  }
}

// Codec 3 (detools sequential with LZMA): the file passes the checks and its blocks go as they are.
// A repeater that applies it stages the file; one that can't refuses the manifest, and the session
// stops on that.
static void testCodecLzma() {
  for (int can = 1; can >= 0; can--) {
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    if (can) {
      delete io.rx;
      io.rx = new PcesOta();
      io.rx->begin(&io.store, &io.self, ALL_CODECS | PCES_OTA_CODEC_BIT(mesh::ota::CODEC_DETOOLS_SEQUENTIAL_LZMA));
    }
    Mota m = makeMota(3 * 1024 + 300, 10, MOTA_CODEC_DETOOLS_SEQUENTIAL_LZMA, io.self.fw.body_hash, 12, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(info.codec == MOTA_CODEC_DETOOLS_SEQUENTIAL_LZMA);
    CHECK(!info.isFull());
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    s.resume();
    runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
    if (can) {
      CHECK(s.phase() == PH_COMPLETE);
      CHECK(stagedEquals(io, m));
    } else {
      CHECK(s.phase() == PH_STOPPED);
      CHECK(s.stopReason() == STOP_BAD_MANIFEST);
    }
  }
  // Codec 4 is still unknown.
  Mota bad = makeMota(3 * 1024 + 300, 10, 4, NULL, 13, false);
  MotaInfo info;
  CHECK(check(bad.bytes, info) == MOTA_BAD_CODEC);
}

// The first MANIFEST half's answer is lost, the second's moves the session on: the window ends at
// once instead of waiting out the timeout for the first.
static void testManifestWindowEndsEarly() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 11, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 3600 * 1000u, PH_MANIFEST, PH_MANIFEST);
  CHECK(s.phase() == PH_MANIFEST);
  io.drop_next_answer = true;
  runUntil(io, s, 3600 * 1000u, PH_LEAVES, PH_LEAVES);
  CHECK(s.phase() == PH_LEAVES);
  CHECK(!s.windowOpen());
  CHECK(io.logCount("window_end,MANIFEST") == 0);
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
}

// Runs until the log has at least `count` lines starting with prefix, or the time runs out.
static void runUntilLogged(SimIo& io, uint32_t limit_ms, const char* prefix, int count) {
  uint32_t end = io.ms + limit_ms;
  while ((int32_t)(io.ms - end) < 0 && io.logCount(prefix) < count) {
    io.step(100);
  }
}

// The answer timer starts at the request's TX done, not when it was queued: a radio that takes
// long to send (a busy channel) doesn't make answers late.
static const uint32_t INFO_REQUEST_LEN = 1 + 1 + MOTA_MID_LEN;

static void testTimerFromTxDone() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 5, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  // Every packet leaves the radio 4 s after it was queued; the answer comes 500 ms before the
  // shortest timeout (INFO's) counted from there, so past any timeout counted from the queueing.
  io.tx_delay_ms = 4000;
  io.answer_delay_ms = 4000 + s.answerTimeoutMs(INFO_REQUEST_LEN) - 500;
  s.resume();
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.logCount("late_answer,") == 0);
  CHECK(io.logCount("no_answer,") == 0);
}

// The radio never reports TX done: the timer starts a while after the queueing instead.
static void testNoTxDoneReports() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 6, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  io.tx_reports = false;
  s.resume();
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.logCount("tx_done,") == 0);
  CHECK(io.logContains("no TX done seen"));
  CHECK(io.logCount("no_answer,") == 0);
}

// Every answer comes after its timeout (a slow relay): each still counts, the next window is
// planned from it, and the transfer completes without a quiet rest.
static void testLateAnswers() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(5 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 8, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  io.answer_delay_ms = io.tx_delay_ms + s.answerTimeoutMs(MAX_REQUEST_LEN) + 5000;
  s.resume();
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.logCount("late_answer,") > 0);
  CHECK(io.logContains("ms past the timeout"));
  CHECK(!io.logContains("not used"));
  CHECK(!io.logContains("quiet rest"));
  CHECK(s.state().quiet_windows == 0);
  // Every block once: the late DATA answers moved the transfer on, no window was sent again.
  CHECK(io.fragments_sent == 5 * 8 + 3);
}

// Two windows without an answer, then a third whose answer comes late: the quiet rest the third
// timeout started is called off, and the transfer goes on from that answer.
static void testLateAnswerCancelsQuietRest() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(9 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 9, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 3600 * 1000u, PH_DATA, PH_DATA);
  CHECK(s.phase() == PH_DATA);
  runUntilLogged(io, 3600 * 1000u, "answer,DATA", 2);
  io.repeater_silent = true;
  runUntilLogged(io, 3600 * 1000u, "no_answer,", 2);
  CHECK(io.logCount("no_answer,") == 2);
  io.repeater_silent = false;
  io.answer_delay_ms = io.tx_delay_ms + s.answerTimeoutMs(MAX_REQUEST_LEN) + 5000;
  runUntilLogged(io, 3600 * 1000u, "late_answer,DATA", 1);
  CHECK(io.logCount("no_answer,") == 3);
  CHECK(io.logContains("the quiet rest is called off"));
  CHECK(s.phase() == PH_DATA);
  io.answer_delay_ms = 800;
  int logins = io.logins;
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.logins == logins);   // no new login: the session stayed logged in
}

// A login answer after the login's timeout: the session goes on logged in, without a second login.
static void testLateLogin() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024 + 300, 10, MOTA_CODEC_FULL, NULL, 10, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 3600 * 1000u, PH_DATA, PH_DATA);
  CHECK(s.phase() == PH_DATA);
  // A pause and resume: the next login is a known one, with the plain timeout.
  s.pause();
  io.login_delay_ms = io.tx_delay_ms + s.answerTimeoutMs(MAX_REQUEST_LEN) + 5000;
  s.resume();
  runUntilLogged(io, 3600 * 1000u, "login,late answer", 1);
  CHECK(io.logContains("ms past the timeout"));
  CHECK(!io.logContains("late answer not used"));
  CHECK(io.logins == 2);
  io.login_delay_ms = 1500;
  runUntil(io, s, 6 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.logins == 2);
}

// Lossy air both ways, a repeater reboot in the middle, a sender restart in the middle.
static void testLossyWithReboots(uint32_t seed, double loss_out, double loss_back) {
  g_rand = seed;
  SimIo io;
  OtaSender* s = new OtaSender(io);
  io.sender = s;
  Mota m = makeMota(19 * 1024 + 500, 10, MOTA_CODEC_DETOOLS_SEQUENTIAL, io.self.fw.body_hash,
                    (uint8_t)seed, false);
  io.file = &m.bytes;
  io.loss_out = loss_out;
  io.loss_back = loss_back;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s->startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s->resume();

  // Until about half the blocks are in.
  uint32_t guard = 0;
  while (io.rx->have() < 10 && guard < 200000) {
    io.step(100);
    guard++;
    if (s->phase() == PH_STOPPED) {
      break;
    }
  }
  CHECK(s->phase() != PH_STOPPED);

  // The repeater restarts: its leaves were in RAM.
  io.rebootRepeater();
  CHECK(io.rx->state() == PCES_OTA_LEAVES);

  // A few windows later the sender restarts too: a new object from the saved state, its
  // unique-time counter back to zero.
  for (int i = 0; i < 3000; i++) {
    io.step(100);
  }
  CHECK(io.have_saved);
  OtaSenderState saved = io.saved;
  delete s;
  io.queue.clear();
  io.last_unique = 0;
  s = new OtaSender(io);
  io.sender = s;
  MotaInfo info2;
  CHECK(check(m.bytes, info2) == MOTA_OK);
  CHECK(s->load(saved, info2));
  CHECK(s->paused());
  int requests_before = io.requests;
  for (int i = 0; i < 100; i++) {
    io.step(100);
  }
  CHECK(io.requests == requests_before);   // nothing until the Resume tap
  s->resume();
  runUntil(io, *s, 24 * 3600 * 1000u, PH_COMPLETE, PH_COMPLETE);
  if (s->phase() != PH_COMPLETE) {
    printf("  seed %u stopped: %s / %s\n", seed, phaseText(s->phase()), stopText(s->stopReason()));
  }
  CHECK(s->phase() == PH_COMPLETE);
  CHECK(stagedEquals(io, m));
  CHECK(io.replay_drops == 0);
  CHECK(io.floods == 0);
  for (size_t i = 1; i < io.window_starts.size(); i++) {
    uint32_t gap = io.window_starts[i] - io.window_starts[i - 1];
    if (gap < 60000) {
      printf("  windows %u ms apart at %u ms\n", gap, io.window_starts[i]);
    }
    CHECK(gap >= 60000);
  }
  printf("  loss %.2f/%.2f seed %u: %d requests, %d fragments for %u blocks, %d logins, %.0f min\n",
         loss_out, loss_back, seed, io.requests, io.fragments_sent, m.block_count, io.logins,
         io.ms / 60000.0);
  delete s;
}

// An answer to a DATA window is lost: the next window is one probe fragment, the block's last.
static void testProbe() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(4 * 1024, 10, MOTA_CODEC_FULL, NULL, 9, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  while (s.phase() != PH_DATA && io.ms < 3600000) {
    io.step(100);
  }
  CHECK(s.phase() == PH_DATA);
  while (!s.windowOpen()) {
    io.step(100);
  }
  io.drop_next_answer = false;
  // Lose the answer of this window (its last request asks for it).
  int frag_before = io.fragments_sent;
  while (s.windowOpen()) {
    if (io.fragments_sent == frag_before + 7) {
      io.drop_next_answer = true;
    }
    io.step(100);
  }
  CHECK(io.fragments_sent == frag_before + 8);
  // The next window: one fragment.
  while (!s.windowOpen()) {
    io.step(100);
  }
  while (s.windowOpen()) {
    io.step(100);
  }
  CHECK(io.fragments_sent == frag_before + 9);
  CHECK(io.rx->have() == 1);
  runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(io.fragments_sent == 4 * 8 + 1);
}

// Stop rules from INFO and the sends.
static void testStops() {
  {
    // A delta made from another image: stopped after INFO, no manifest sent.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    uint8_t other[8] = { 9, 9, 9, 9, 9, 9, 9, 9 };
    Mota m = makeMota(3000, 10, MOTA_CODEC_DETOOLS_SEQUENTIAL, other, 1, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    s.resume();
    runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.phase() == PH_STOPPED);
    CHECK(s.stopReason() == STOP_WRONG_BASE);
    CHECK(io.requests == 1);
    CHECK(io.rx->state() == PCES_OTA_IDLE);
  }
  {
    // Larger than the repeater's staging store: the manifest is refused and nothing more is sent.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(300 * 1024, 10, MOTA_CODEC_FULL, NULL, 5, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    s.resume();
    runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.phase() == PH_STOPPED);
    CHECK(s.stopReason() == STOP_NO_FIT);
    CHECK(io.fragments_sent == 0);
  }
  {
    // Another firmware staged: stopped, it is the operator's to abort.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota other = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 2, false);
    Mota m = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 3, false);
    io.file = &other.bytes;
    MotaInfo oi;
    CHECK(check(other.bytes, oi) == MOTA_OK);
    // Stage the other one's manifest and leaves directly.
    {
      OtaSender s0(io);
      io.sender = &s0;
      CHECK(s0.startNew(oi, "o.mota", REPEATER_PUB, oneRelay(), 60));
      s0.resume();
      runUntil(io, s0, 3600000, PH_DATA, PH_DATA);
      CHECK(s0.phase() == PH_DATA);
      io.sender = &s;
      io.queue.clear();
    }
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    s.resume();
    runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.stopReason() == STOP_OTHER_STAGED);
    // The operator aborts it.
    s.abort();
    runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.stopReason() == STOP_ABORTED);
    CHECK(io.rx->state() == PCES_OTA_IDLE);
  }
  {
    // Abort mid-transfer at the default budget: done within a couple of minutes, not windows.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(8 * 1024, 10, MOTA_CODEC_FULL, NULL, 2, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 6));
    s.resume();
    runUntil(io, s, 120 * 60 * 1000u, PH_DATA, PH_DATA);
    CHECK(s.phase() == PH_DATA);
    // Into the middle of a window: the abort waits only for it to close.
    io.step(100);
    uint32_t asked = io.ms;
    s.abort();
    runUntil(io, s, 3 * 60 * 1000u, PH_STOPPED, PH_STOPPED);
    CHECK(s.stopReason() == STOP_ABORTED);
    CHECK(io.ms - asked < 2 * 60 * 1000u);
    CHECK(io.rx->state() == PCES_OTA_IDLE);
  }
  {
    // Abort from a paused session (not logged in): the login, then ABORT 30 s later, not a window later.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(8 * 1024, 10, MOTA_CODEC_FULL, NULL, 2, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 6));
    s.resume();
    runUntil(io, s, 120 * 60 * 1000u, PH_DATA, PH_DATA);
    s.pause();
    for (int i = 0; i < 100; i++) {
      io.step(100);
    }
    uint32_t asked = io.ms;
    s.abort();
    runUntil(io, s, 15 * 60 * 1000u, PH_STOPPED, PH_STOPPED);
    CHECK(s.stopReason() == STOP_ABORTED);
    CHECK(io.ms - asked < 2 * 60 * 1000u);
    CHECK(io.rx->state() == PCES_OTA_IDLE);
  }
  {
    // Abort with the repeater silent: three tries 30 s apart, then stopped, no quiet rest.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(8 * 1024, 10, MOTA_CODEC_FULL, NULL, 2, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 6));
    s.resume();
    runUntil(io, s, 120 * 60 * 1000u, PH_DATA, PH_DATA);
    io.repeater_silent = true;
    uint32_t asked = io.ms;
    s.abort();
    runUntil(io, s, 10 * 60 * 1000u, PH_STOPPED, PH_STOPPED);
    CHECK(s.stopReason() == STOP_ABORT_UNANSWERED);
    CHECK(io.ms - asked < 4 * 60 * 1000u);
  }
  {
    // No route stored: nothing is sent, the session stops.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 1, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    io.contact_route_known = false;
    s.resume();
    for (int i = 0; i < 100; i++) {
      io.step(100);
    }
    // The sender sets its route before the window, so it is known again; then it goes direct.
    CHECK(io.floods == 0);
  }
  {
    // A send that went out as a flood stops the session at once.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 1, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    s.resume();
    runUntil(io, s, 3600000, PH_MANIFEST, PH_MANIFEST);
    io.force_flood_next = true;
    runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.phase() == PH_STOPPED);
    CHECK(s.stopReason() == STOP_FLOOD);
    int r = io.requests;
    for (int i = 0; i < 10000; i++) {
      io.step(100);
    }
    CHECK(io.requests == r);
  }
  {
    // Guest only: no OTA answers, stop.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    io.rep_guest_only = true;
    Mota m = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 1, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    s.resume();
    runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.stopReason() == STOP_NOT_ADMIN);
    CHECK(io.requests == 0);
  }
  {
    // The clock not set: nothing goes out.
    SimIo io;
    OtaSender s(io);
    io.sender = &s;
    Mota m = makeMota(3000, 10, MOTA_CODEC_FULL, NULL, 1, false);
    io.file = &m.bytes;
    MotaInfo info;
    CHECK(check(m.bytes, info) == MOTA_OK);
    CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
    io.clock_offset = 0u - CLOCK_START + 1000;   // the clock reads 1970
    s.resume();
    runUntil(io, s, 600000, PH_COMPLETE, PH_COMPLETE);
    CHECK(s.stopReason() == STOP_CLOCK_NOT_SET);
    CHECK(io.logins == 0);
  }
}

// The repeater goes silent: three windows, 30 minutes' rest, a new login; after 24 hours, stop.
static void testQuietAndDay() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(8 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 3600000, PH_DATA, PH_DATA);
  io.repeater_silent = true;
  runUntil(io, s, 3600000, PH_QUIET_WAIT, PH_QUIET_WAIT);
  CHECK(s.phase() == PH_QUIET_WAIT);
  int logins = io.logins;
  int requests = io.requests;
  for (int i = 0; i < 29 * 600; i++) {
    io.step(100);
  }
  CHECK(io.requests == requests);   // nothing during the rest
  runUntil(io, s, 3 * 60 * 1000, PH_STOPPED, PH_STOPPED);
  for (int i = 0; i < 600; i++) {
    io.step(100);
  }
  CHECK(io.logins > logins);   // a new login after the rest
  runUntil(io, s, 30 * 3600 * 1000u, PH_STOPPED, PH_STOPPED);
  CHECK(s.stopReason() == STOP_NO_ANSWER_24H);
}

// The install: only after the operator's confirmation; lost answers handled as the spec says.
static void testInstall(bool lose_first_reply) {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  for (int i = 0; i < 10000; i++) {
    io.step(100);
  }
  CHECK(io.cli_sent == 0);   // never on its own
  int logins = io.logins;
  if (lose_first_reply) {
    io.drop_cli_replies = true;
  }
  s.confirmInstall();
  for (int i = 0; i < 300 && io.cli_sent == 0; i++) {
    io.step(100);
  }
  CHECK(io.cli_sent == 1);
  CHECK(io.rep_install_done);
  io.drop_cli_replies = false;
  runUntil(io, s, 3600000, PH_INSTALLED, PH_INSTALLED);
  CHECK(s.phase() == PH_INSTALLED);
  CHECK(io.logins > logins);   // logged in again after the restart (keeps an ESP32 image)
  CHECK(strstr(s.state().installed_version, "pces_v1.1.0") != NULL);
  CHECK(s.state().confirmed);
  CHECK(!io.rep_pending_verify);
  CHECK(s.state().clock_result == CLOCK_SET);
  CHECK(io.rep_clock >= CLOCK_START);
  if (lose_first_reply) {
    // `ota install` again, answered "nothing complete staged", then `time` and `ver`.
    CHECK(io.cli_sent == 4);
  } else {
    CHECK(io.cli_sent == 3);
  }
  for (size_t i = 0; i < io.cli_log.size(); i++) {
    printf("  cli: %s\n", io.cli_log[i].c_str());
  }
}

// Brings a session to PH_COMPLETE and confirms the install; returns when `ota install` has gone.
static void stageAndInstall(SimIo& io, OtaSender& s, Mota& m) {
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 3600000, PH_COMPLETE, PH_COMPLETE);
  CHECK(s.phase() == PH_COMPLETE);
  s.confirmInstall();
  for (int i = 0; i < 300 && io.cli_sent == 0; i++) {
    io.step(100);
  }
  CHECK(io.rep_install_done);
}

// The confirming logins' schedule: 90 s after the OK, a minute apart, then 5 minutes apart, the
// last well inside the hour.
static void testConfirmSchedule() {
  CHECK(confirmTryOffsetS(0) == 90);
  CHECK(confirmTryOffsetS(1) == 150);
  CHECK(confirmTryOffsetS(4) == 330);
  CHECK(confirmTryOffsetS(5) == 630);
  CHECK(confirmTryOffsetS(CONFIRM_TRIES - 1) < 3600);
}

// A repeater that takes 7 minutes to come back: the confirming logins keep trying, the one after
// it is up confirms the image, and then the clock and `ver`.
static void testConfirmSlowBoot() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  io.rep_boot_ms = 7 * 60 * 1000;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  stageAndInstall(io, s, m);
  uint32_t ok_ms = io.ms;
  int logins = io.logins;
  int seeds = io.seeds;
  runUntil(io, s, 3600000, PH_INSTALLED, PH_INSTALLED);
  CHECK(s.phase() == PH_INSTALLED);
  CHECK(s.state().confirmed);
  CHECK(!io.rep_pending_verify);
  // 90, 150, 210, 270, 330 s fail; 630 s is past the 7 minutes and answers.
  CHECK(s.state().confirm_tries == 6);
  CHECK(io.logins - logins == 6);
  CHECK(io.seeds > seeds);   // reverse(P) after the confirming login
  CHECK(io.ms - ok_ms > 630000);
  CHECK(s.state().clock_result == CLOCK_SET);
  CHECK(io.logContains("the install is confirmed"));
}

// Nothing answers in the hour after the OK: 13 logins, then the session stops and says so.
static void testConfirmNeverAnswered() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  io.rep_boot_ms = 2 * 3600 * 1000;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  stageAndInstall(io, s, m);
  uint32_t ok_ms = io.ms;
  int logins = io.logins;
  runUntil(io, s, 3 * 3600000u, PH_STOPPED, PH_STOPPED);
  CHECK(s.phase() == PH_STOPPED);
  CHECK(s.stopReason() == STOP_CONFIRM_UNANSWERED);
  CHECK(io.logins - logins == CONFIRM_TRIES);
  CHECK(io.ms - ok_ms >= 3600000);
  CHECK(io.ms - ok_ms < 3700000);
  CHECK(io.rep_pending_verify);
}

// `time` never answered: the install still ends, and the screen asks for `clock sync`.
static void testClockUnanswered() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  io.drop_time_replies = true;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  stageAndInstall(io, s, m);
  runUntil(io, s, 3600000, PH_INSTALLED, PH_INSTALLED);
  CHECK(s.phase() == PH_INSTALLED);
  CHECK(s.state().confirmed);
  CHECK(s.state().clock_result == CLOCK_NO_ANSWER);
  CHECK(s.state().time_tries == 3);
}

// `ota install` on an ESP32 answers after the install's checks (about 8 s on a G3 or V3, 24 s on
// an old V3): its timeout covers that, so the OK is taken in time and `ota install` isn't sent again.
static void testSlowInstallAnswer() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  io.install_reply_delay_ms = 24000;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  stageAndInstall(io, s, m);
  runUntil(io, s, 3600000, PH_INSTALLED, PH_INSTALLED);
  CHECK(s.phase() == PH_INSTALLED);
  CHECK(io.cli_log.size() == 3);   // `ota install`, `time`, `ver`
  CHECK(!io.logContains("late reply"));
  CHECK(!installedVersionDiffers(s.state()));
  CHECK(io.logContains("the version matches"));
}

// A release's delta name (71 characters) is kept whole in the saved session.
static void testLongFileName() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  const char* name = "SenseCap_Solar_repeater-v1.18.0-pces_v1.1.0-to-v1.18.0-pces_v1.1.1.mota";
  CHECK(strlen(name) < FILE_NAME_LEN);
  CHECK(s.startNew(info, name, REPEATER_PUB, oneRelay(), 60));
  CHECK(strcmp(s.state().file_name, name) == 0);
}

// `ver` against the file's version.
static void testVersionCompare() {
  OtaSenderState st;
  memset(&st, 0, sizeof(st));
  st.fw_version = PCES_V1_1_0;
  char expected[40];
  formatFwVersion(st.fw_version, expected, sizeof(expected));
  snprintf(st.installed_version, sizeof(st.installed_version), "%s (Build: 6 Dec 2026)", expected);
  CHECK(!installedVersionDiffers(st));
  snprintf(st.installed_version, sizeof(st.installed_version), "%s0 (Build: 6 Dec 2026)", expected);
  CHECK(installedVersionDiffers(st));
  snprintf(st.installed_version, sizeof(st.installed_version), "v1.18.0 (Build: 1 Dec 2026)");
  CHECK(installedVersionDiffers(st));
  st.installed_version[0] = '\0';
  CHECK(!installedVersionDiffers(st));
}

// Paused while confirming: Resume goes on with the logins, counted from the OK as before.
static void testConfirmResume() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  io.rep_boot_ms = 5 * 60 * 1000;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  stageAndInstall(io, s, m);
  for (int i = 0; i < 2000; i++) {
    io.step(100);   // 200 s: two tries gone
  }
  CHECK(s.state().install_step == INS_CONFIRM_WAIT || s.state().install_step == INS_CONFIRM_LOGIN);
  uint8_t tries = s.state().confirm_tries;
  CHECK(tries >= 2);
  s.pause();
  for (int i = 0; i < 600; i++) {
    io.step(100);
  }
  s.resume();
  runUntil(io, s, 3600000, PH_INSTALLED, PH_INSTALLED);
  CHECK(s.phase() == PH_INSTALLED);
  CHECK(s.state().confirmed);
  CHECK(s.state().confirm_tries > tries);
  CHECK(!io.rep_pending_verify);
}

// Other transmissions are held while a window is open, and not between windows.
static void testHoldFlag() {
  SimIo io;
  OtaSender s(io);
  io.sender = &s;
  Mota m = makeMota(3 * 1024, 10, MOTA_CODEC_FULL, NULL, 1, false);
  io.file = &m.bytes;
  MotaInfo info;
  CHECK(check(m.bytes, info) == MOTA_OK);
  CHECK(s.startNew(info, "t.mota", REPEATER_PUB, oneRelay(), 60));
  CHECK(!s.holdActive());   // paused
  s.resume();
  bool seen_hold_in_window = false;
  bool seen_free_between = false;
  for (int i = 0; i < 20000 && s.phase() != PH_COMPLETE; i++) {
    io.step(100);
    if (s.windowOpen() && s.holdActive()) {
      seen_hold_in_window = true;
    }
    if (!s.windowOpen() && !s.holdActive()) {
      seen_free_between = true;
    }
  }
  CHECK(seen_hold_in_window);
  CHECK(seen_free_between);
  CHECK(!s.holdActive());   // complete: nothing held
}


// ---- .mota files made by PCES-Firmware's tools/mota (motalib, make_delta) --------------------------
//
// With a directory argument, every file listed in <dir>/expected.txt ("<name> <result> <base hash
// hex or ->") is checked, and each one that should pass is then sent through the simulated repeater.

static std::vector<uint8_t> readWholeFile(const std::string& path) {
  std::vector<uint8_t> bytes;
  FILE* f = fopen(path.c_str(), "rb");
  if (f == NULL) {
    return bytes;
  }
  uint8_t buf[4096];
  size_t n = fread(buf, 1, sizeof(buf), f);
  while (n > 0) {
    bytes.insert(bytes.end(), buf, buf + n);
    n = fread(buf, 1, sizeof(buf), f);
  }
  fclose(f);
  return bytes;
}

static bool parseHex8(const char* text, uint8_t* out) {
  if (strlen(text) != 16) {
    return false;
  }
  for (int i = 0; i < 8; i++) {
    unsigned int v = 0;
    if (sscanf(text + i * 2, "%2x", &v) != 1) {
      return false;
    }
    out[i] = (uint8_t)v;
  }
  return true;
}

static const char* motaResultName(MotaCheckResult r) {
  switch (r) {
    case MOTA_OK:
      return "MOTA_OK";
    case MOTA_READ_ERROR:
      return "MOTA_READ_ERROR";
    case MOTA_TOO_SHORT:
      return "MOTA_TOO_SHORT";
    case MOTA_BAD_MAGIC:
      return "MOTA_BAD_MAGIC";
    case MOTA_BAD_TOTAL:
      return "MOTA_BAD_TOTAL";
    case MOTA_BAD_TRAILER:
      return "MOTA_BAD_TRAILER";
    case MOTA_BAD_FORMAT:
      return "MOTA_BAD_FORMAT";
    case MOTA_BAD_HASH_ALGO:
      return "MOTA_BAD_HASH_ALGO";
    case MOTA_BAD_BLOCK_SIZE:
      return "MOTA_BAD_BLOCK_SIZE";
    case MOTA_BAD_SIZES:
      return "MOTA_BAD_SIZES";
    case MOTA_TOO_MANY_BLOCKS:
      return "MOTA_TOO_MANY_BLOCKS";
    case MOTA_LEAF_MISMATCH:
      return "MOTA_LEAF_MISMATCH";
    case MOTA_LEAF_ALL_ONES:
      return "MOTA_LEAF_ALL_ONES";
    case MOTA_BAD_ROOT:
      return "MOTA_BAD_ROOT";
    case MOTA_ALREADY_APPROVED:
      return "MOTA_ALREADY_APPROVED";
    case MOTA_BAD_CODEC:
      return "MOTA_BAD_CODEC";
    case MOTA_FLAGS_CODEC_MISMATCH:
      return "MOTA_FLAGS_CODEC_MISMATCH";
    case MOTA_BAD_IMAGE_HASH:
      return "MOTA_BAD_IMAGE_HASH";
    case MOTA_NO_VERIFIER:
      return "MOTA_NO_VERIFIER";
    case MOTA_BAD_SIGNATURE:
      return "MOTA_BAD_SIGNATURE";
  }
  return "?";
}

static void sendRealFile(const std::vector<uint8_t>& bytes, const MotaInfo& info,
                         const char* base_hex, const char* name) {
  SimIo io;
  // The repeater runs the image the delta was made from, and stages every codec.
  if (strcmp(base_hex, "-") != 0) {
    parseHex8(base_hex, io.self.fw.body_hash);
  }
  io.self.fw.target_id = info.target_id;
  snprintf(io.self.fw.hw_id, sizeof(io.self.fw.hw_id), "%s", info.hw_id);
  uint32_t codecs = ALL_CODECS | PCES_OTA_CODEC_BIT(mesh::ota::CODEC_DETOOLS_INPLACE);
  delete io.rx;
  io.rx = new PcesOta();
  io.rx->begin(&io.store, &io.self, codecs);

  OtaSender s(io);
  io.sender = &s;
  io.file = &bytes;
  CHECK(s.startNew(info, name, REPEATER_PUB, oneRelay(), 60));
  s.resume();
  runUntil(io, s, 48 * 3600 * 1000u, PH_COMPLETE, PH_STOPPED);
  if (s.phase() != PH_COMPLETE) {
    printf("  %s: phase %d, stop reason %d\n", name, (int)s.phase(), (int)s.stopReason());
  }
  CHECK(s.phase() == PH_COMPLETE);
  CHECK(io.floods == 0);
  CHECK(io.replay_drops == 0);
  Mota m;
  m.bytes = bytes;
  memcpy(m.mid, info.mid, 4);
  m.block_count = info.block_count;
  CHECK(stagedEquals(io, m));
  printf("  %s: %u blocks staged, %d requests, %u min\n", name, (unsigned)info.block_count,
         io.requests, (unsigned)(io.ms / 60000));
}

static void testRealFiles(const char* dir) {
  std::string list_path = std::string(dir) + "/expected.txt";
  FILE* list = fopen(list_path.c_str(), "r");
  CHECK(list != NULL);
  if (list == NULL) {
    return;
  }
  char name[128];
  char expected[64];
  char base_hex[32];
  int files = 0;
  while (fscanf(list, "%127s %63s %31s", name, expected, base_hex) == 3) {
    files++;
    std::vector<uint8_t> bytes = readWholeFile(std::string(dir) + "/" + name + ".mota");
    CHECK(!bytes.empty());
    MotaInfo info;
    MotaCheckResult r = check(bytes, info);
    const char* got = motaResultName(r);
    if (strcmp(got, expected) != 0) {
      printf("  %s: expected %s, got %s (%s)\n", name, expected, got, motaCheckText(r));
      fails++;
      continue;
    }
    if (r == MOTA_OK) {
      char version[32];
      formatFwVersion(info.fw_version, version, sizeof(version));
      printf("  %s: ok, %s, codec %u, %u blocks of %u\n", name, version, (unsigned)info.codec,
             (unsigned)info.block_count, (unsigned)info.block_size);
      sendRealFile(bytes, info, base_hex, name);
    }
  }
  fclose(list);
  CHECK(files > 0);
}

int main(int argc, char** argv) {
  uint8_t seed[32];
  for (int i = 0; i < 32; i++) {
    seed[i] = (uint8_t)(i * 7 + 1);
  }
  ed25519_create_keypair(g_pub, g_priv, seed);

  testMerkleStream();
  testFileChecks();
  testPacing();
  testCleanTransfer();
  testTimerFromTxDone();
  testNoTxDoneReports();
  testLateAnswers();
  testLateAnswerCancelsQuietRest();
  testLateLogin();
  testManifestWindowEndsEarly();
  testCodecLzma();
  testProbe();
  testStops();
  testQuietAndDay();
  testInstall(false);
  testInstall(true);
  testConfirmSchedule();
  testConfirmSlowBoot();
  testConfirmNeverAnswered();
  testClockUnanswered();
  testConfirmResume();
  testSlowInstallAnswer();
  testVersionCompare();
  testLongFileName();
  testHoldFlag();
  testLossyWithReboots(1, 0.10, 0.25);
  testLossyWithReboots(2, 0.20, 0.35);
  testLossyWithReboots(3, 0.05, 0.50);
  testLossyWithReboots(4, 0.30, 0.30);
  if (argc > 1) {
    testRealFiles(argv[1]);
  }

  if (fails == 0) {
    printf("all passed\n");
    return 0;
  }
  printf("%d failed\n", fails);
  return 1;
}
