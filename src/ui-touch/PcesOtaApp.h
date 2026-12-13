// SPDX-License-Identifier: GPL-3.0-or-later
//
// Firmware update app: sends a PCES `.mota` to one PCES repeater over the mesh, standalone (no
// server, no Internet). The session itself is src/helpers/PcesOtaSender (the sender spec,
// PCES-Firmware docs/pces/ota-sender.md); this file is its device side: the file on the SD card,
// the repeater contact and its route, the admin login, the screen, and the state kept in NVS.
//
// NOT a normal header: like RepeaterAdminApp.h and PcesApp.h it is included once by UITask.cpp
// and shares that translation unit's statics (the settings kit, the confirm popup, PCES's state).
//
// Rules this file keeps:
//   - nothing goes on air before the operator's Start or Resume tap; a session saved before a
//     restart comes back paused;
//   - every request, login and PATH goes direct along the route chosen here; with no route stored
//     nothing is sent and the session stops;
//   - the install is sent only after the operator confirms the version on screen.

#if CAP_SD && defined(ESP32)

namespace {

static const char* const kOtaDir = "/OTA";
// The session log: one line per event, appended; renamed to the .old file past the size limit.
static const char* const kOtaLogPath = "/OTA/ota_log.csv";
static const char* const kOtaLogOldPath = "/OTA/ota_log.old.csv";
static const uint32_t kOtaLogMaxBytes = 512 * 1024;
static const char* const kOtaStateKey = "ota_s";
static constexpr uint32_t kOtaTickMs = 250;
static constexpr uint32_t kOtaLabelRefreshMs = 1000;
static constexpr int kOtaMaxFiles = 24;
static constexpr int kOtaMaxRepeaters = 64;
// "/OTA/" and the longest file name.
static constexpr int kOtaPathLen = 8 + pces_ota::FILE_NAME_LEN;
static constexpr int kOtaPasswordLen = 16;
static const uint8_t kOtaBudgets[] = { 1, 2, 3, 4, 5, 6, 10, 12, 15, 20, 30, 60 };
static constexpr int kOtaBudgetCount = sizeof(kOtaBudgets) / sizeof(kOtaBudgets[0]);
static constexpr int kOtaDefaultBudgetIdx = 5;   // 6 windows an hour

enum OtaView : uint8_t {
  OV_MAIN = 0,
  OV_PICK_FILE,
  OV_PICK_REPEATER,
};

struct OtaFileEntry {
  char name[pces_ota::FILE_NAME_LEN];
  uint32_t size;
};

// The radio stack, clock, file and NVS, as the sender needs them.
class OtaDeviceIo : public pces_ota::OtaSenderIo {
public:
  uint8_t pub[PUB_KEY_SIZE];
  char password[kOtaPasswordLen];
  char path[kOtaPathLen];
  File file;
  bool file_open;

  OtaDeviceIo() : file_open(false) {
    memset(pub, 0, sizeof(pub));
    password[0] = 0;
    path[0] = 0;
  }

  void setFile(const char* name) {
    closeFile();
    snprintf(path, sizeof(path), "%s/%s", kOtaDir, name);
  }

  void closeFile() {
    if (file_open) {
      file.close();
    }
    file_open = false;
  }

  uint32_t fileSize() {
    if (!openFile()) {
      return 0;
    }
    return (uint32_t)file.size();
  }

  bool openFile() {
    if (file_open) {
      return true;
    }
    if (path[0] == 0) {
      return false;
    }
    file = SD.open(path, FILE_READ);
    file_open = (bool)file;
    return file_open;
  }

  uint32_t nowMs() override { return millis(); }
  uint32_t unixNow() override { return the_mesh.uiUnixNow(); }

  bool readFile(uint32_t offset, uint8_t* buf, uint32_t len) override {
    // One retry with the file opened again: the card may have been remounted.
    for (int attempt = 0; attempt < 2; attempt++) {
      if (!openFile()) {
        return false;
      }
      if (file.seek(offset) && file.read(buf, len) == (int)len) {
        return true;
      }
      closeFile();
    }
    return false;
  }

  // One CSV line: UTC time, unix seconds, uptime in ms, event, detail (quoted).
  void logLine(const char* event, const char* detail) override {
    File log = SD.open(kOtaLogPath, FILE_APPEND);
    if (!log) {
      SD.mkdir(kOtaDir);
      log = SD.open(kOtaLogPath, FILE_APPEND);
      if (!log) {
        return;
      }
    }
    if (log.size() == 0) {
      log.print("utc,unix,uptime_ms,event,detail\n");
    }
    const uint32_t unix_now = the_mesh.uiUnixNow();
    const time_t t = (time_t)unix_now;
    struct tm utc;
    gmtime_r(&t, &utc);
    char when[24];
    strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", &utc);
    char quoted[180];
    size_t n = 0;
    for (const char* c = detail; *c != 0 && n + 1 < sizeof(quoted); c++) {
      // A double quote would end the CSV field early.
      quoted[n] = (*c == '"') ? '\'' : *c;
      n++;
    }
    quoted[n] = 0;
    char line[260];
    snprintf(line, sizeof(line), "%s,%lu,%lu,%s,\"%s\"\n", when, (unsigned long)unix_now,
             (unsigned long)millis(), event, quoted);
    log.print(line);
    const bool too_big = log.size() > kOtaLogMaxBytes;
    log.close();
    if (too_big) {
      SD.remove(kOtaLogOldPath);
      SD.rename(kOtaLogPath, kOtaLogOldPath);
    }
  }

  bool routeIs(const pces_ota::OtaRoute& r) override {
    pces_ota::OtaRoute now;
    if (!the_mesh.uiOtaGetRoute(pub, now)) {
      return false;
    }
    return pces_ota::routeEqual(now, r);
  }
  bool setRoute(const pces_ota::OtaRoute& r) override { return the_mesh.uiOtaSetRoute(pub, r); }

  pces_ota::SendResult sendPathSeed() override { return the_mesh.uiOtaSendPathSeed(pub); }

  pces_ota::SendResult sendAdminLogin(uint32_t& ts) override {
    if (password[0] == 0) {
      return pces_ota::SEND_FAILED;
    }
    return the_mesh.uiOtaSendAdminLogin(pub, password, ts);
  }

  pces_ota::SendResult sendRequest(const uint8_t* data, uint32_t len, uint32_t& tag) override {
    return the_mesh.uiOtaSendRequest(pub, data, (uint8_t)len, tag);
  }

  pces_ota::SendResult sendCli(const char* text, uint32_t& ts) override {
    return the_mesh.uiOtaSendCli(pub, text, ts);
  }

  uint32_t airtimeMs(uint32_t packet_len) override { return the_mesh.uiAirtimeMs(packet_len); }

  // After a quiet spell: a route PCES installed since (pinned) comes first. Otherwise the route
  // the repeater's last advert took, reversed, when it differs from the stored one: P has just
  // gone unanswered three windows in a row. Otherwise P stays.
  pces_ota::FreshRoute freshRoute(pces_ota::OtaRoute& r) override {
    if (the_mesh.uiRoutePinned(pub) && the_mesh.uiOtaGetRoute(pub, r)) {
      return pces_ota::ROUTE_READY;
    }
    pces_ota::OtaRoute heard;
    if (!the_mesh.uiOtaAdvertRoute(pub, heard)) {
      return pces_ota::ROUTE_KEEP;
    }
    pces_ota::OtaRoute stored;
    if (the_mesh.uiOtaGetRoute(pub, stored) && pces_ota::routeEqual(stored, heard)) {
      return pces_ota::ROUTE_KEEP;
    }
    r = heard;
    return pces_ota::ROUTE_READY;
  }

  void saveState(const pces_ota::OtaSenderState& s) override {
    touchPrefsSetPcesBlob(kOtaStateKey, &s, sizeof(s));
  }
};

// The file adapter for the checks.
class OtaFileSource : public pces_ota::MotaSource {
public:
  OtaDeviceIo& io;
  explicit OtaFileSource(OtaDeviceIo& d) : io(d) {}
  uint32_t size() override { return io.fileSize(); }
  bool read(uint32_t offset, uint8_t* buf, uint32_t len) override { return io.readFile(offset, buf, len); }
};

static bool otaVerifySignature(const uint8_t* sig, const uint8_t* msg, size_t len, const uint8_t* pub) {
  mesh::Identity id(pub);
  return id.verify(sig, msg, (int)len);
}

struct OtaApp {
  pces_ota::OtaSender* sender;
  OtaView view;
  bool open;
  bool loaded;

  // Setup.
  char file_name[pces_ota::FILE_NAME_LEN];
  bool file_checked;
  pces_ota::MotaCheckResult check;
  uint32_t bad_index;
  pces_ota::MotaInfo info;
  uint8_t repeater[PUB_KEY_SIZE];
  bool have_repeater;
  int budget_idx;
  char message[160];

  // A saved session whose file could not be checked again.
  bool saved_unusable;
  pces_ota::OtaSenderState saved;

  // Lists for the pickers.
  OtaFileEntry files[kOtaMaxFiles];
  int n_files;
  int n_names_too_long;   // .mota files left out of the list: name too long

  // What the screen last showed, to rebuild it only on a change.
  uint32_t shown_signature;
  uint32_t label_refresh_ms;

  // The install's confirm outcome last seen (OtaConfirmOutcome), so a change shows a toast once.
  bool confirm_outcome_known;
  uint8_t confirm_outcome;
};

enum OtaConfirmOutcome : uint8_t {
  OTA_CONFIRM_PENDING = 0,
  OTA_CONFIRM_DONE,
  OTA_CONFIRM_UNANSWERED,
};

static OtaApp* s_ota = nullptr;
static OtaDeviceIo* s_ota_io = nullptr;
static lv_timer_t* s_ota_timer = nullptr;
static lv_obj_t* s_ota_root = nullptr;
static lv_obj_t* s_ota_page = nullptr;
static lv_obj_t* s_ota_pw_ta = nullptr;
static lv_obj_t* s_ota_route_ta = nullptr;
static lv_obj_t* s_ota_next_label = nullptr;
static char s_ota_title[24];

void otaRender();
void otaBack();
void otaClose();

ContactInfo* otaRepeaterContact() {
  if (!s_ota) {
    return nullptr;
  }
  const uint8_t* pub = s_ota->have_repeater ? s_ota->repeater : nullptr;
  if (s_ota->sender) {
    pub = s_ota->sender->state().repeater_pub;
  }
  if (!pub) {
    return nullptr;
  }
  return the_mesh.lookupContactByPubKey(pub, PUB_KEY_SIZE);
}

void otaFmtRoute(const pces_ota::OtaRoute& r, char* out, size_t cap) {
  pcesFmtRoute(r.path, r.hops, r.hash_size, out, cap);
}

bool otaClockSet() {
  // The same floor as the sender: a clock before 2025 is not set.
  return the_mesh.uiUnixNow() >= 1735689600u;
}

// ---- the session ------------------------------------------------------------------------

void otaDeleteSender() {
  if (s_ota && s_ota->sender) {
    delete s_ota->sender;
    s_ota->sender = nullptr;
  }
  if (s_ota_io) {
    s_ota_io->closeFile();
  }
  g_pces_ota_tx_hold = false;
}

// Checks the chosen file (the whole of it, block by block from the card).
void otaCheckFile(const char* name) {
  snprintf(s_ota->file_name, sizeof(s_ota->file_name), "%s", name);
  s_ota_io->setFile(name);
  OtaFileSource src(*s_ota_io);
  uint8_t* scratch = (uint8_t*)malloc(pces_ota::MOTA_SCRATCH_LEN);
  if (!scratch) {
    s_ota->file_checked = false;
    snprintf(s_ota->message, sizeof(s_ota->message), "%s", TR("Out of memory"));
    return;
  }
  s_ota->check = pces_ota::motaCheck(src, otaVerifySignature, scratch, s_ota->info, s_ota->bad_index);
  free(scratch);
  s_ota->file_checked = true;
}

// At the first open: a session saved before a restart comes back, paused.
void otaLoadSaved() {
  if (s_ota->loaded) {
    return;
  }
  s_ota->loaded = true;
  pces_ota::OtaSenderState st;
  size_t n = touchPrefsGetPcesBlob(kOtaStateKey, &st, sizeof(st));
  if (n != sizeof(st) || st.version != pces_ota::STATE_VERSION) {
    return;
  }
  if (st.phase == pces_ota::PH_NONE) {
    return;
  }
  memcpy(s_ota_io->pub, st.repeater_pub, PUB_KEY_SIZE);
  st.file_name[pces_ota::FILE_NAME_LEN - 1] = 0;
  otaCheckFile(st.file_name);
  s_ota->sender = new pces_ota::OtaSender(*s_ota_io);
  s_ota->confirm_outcome_known = false;
  bool ok = s_ota->check == pces_ota::MOTA_OK && s_ota->sender->load(st, s_ota->info);
  if (!ok) {
    otaDeleteSender();
    s_ota->saved_unusable = true;
    s_ota->saved = st;
    return;
  }
  char saved_pw[TOUCH_REPEATER_PW_LEN];
  if (touchPrefsGetRepeaterPassword(st.repeater_pub, saved_pw, sizeof(saved_pw)) > 0) {
    snprintf(s_ota_io->password, sizeof(s_ota_io->password), "%s", saved_pw);
  }
}

void otaForgetSession() {
  otaDeleteSender();
  touchPrefsSetPcesBlob(kOtaStateKey, nullptr, 0);
  s_ota->saved_unusable = false;
  s_ota->message[0] = 0;
}

bool otaSessionRunning() {
  if (!s_ota || !s_ota->sender) {
    return false;
  }
  return s_ota->sender->active() && !s_ota->sender->paused();
}

// ---- reply hooks (from UITask's mesh callbacks) ---------------------------------------------

bool otaIsRepeater(const ContactInfo& contact) {
  if (!s_ota || !s_ota->sender) {
    return false;
  }
  return memcmp(contact.id.pub_key, s_ota->sender->state().repeater_pub, PUB_KEY_SIZE) == 0;
}

bool otaOnAnswer(const ContactInfo& contact, uint32_t tag, const uint8_t* data, size_t len) {
  if (!otaIsRepeater(contact)) {
    return false;
  }
  return s_ota->sender->onAnswer(tag, data, (uint32_t)len);
}

bool otaOnLoginResult(const ContactInfo& contact, bool success, uint8_t perms) {
  if (!otaIsRepeater(contact)) {
    return false;
  }
  pces_ota::OtaSender* s = s_ota->sender;
  // Admin: the login's permission byte, or the ACL role a LOGIN_OK of the new format carries.
  bool admin = perms == 1;
  const MyMesh::UiLoginInfo& li = the_mesh.uiLastLoginInfo();
  if (li.valid && memcmp(li.pub4, contact.id.pub_key, 4) == 0) {
    if (RAP::aclRole(li.acl) == RAP::ROLE_ADMIN) {
      admin = true;
    }
  }
  // The sender takes it while its login awaits an answer, also after the login's timeout.
  return s->onLoginResult(success, admin);
}

// A packet to the repeater left the radio: the sender's answer timer starts. A failed send is
// only logged; the sender's own timeout covers it.
void otaOnTxDone(uint8_t payload_type, bool sent) {
  if (!s_ota || !s_ota->sender || !s_ota_io) {
    return;
  }
  pces_ota::TxKind kind;
  const char* name;
  if (payload_type == PAYLOAD_TYPE_REQ) {
    kind = pces_ota::TX_REQUEST;
    name = "request";
  } else if (payload_type == PAYLOAD_TYPE_ANON_REQ) {
    kind = pces_ota::TX_LOGIN;
    name = "login";
  } else if (payload_type == PAYLOAD_TYPE_TXT_MSG) {
    kind = pces_ota::TX_CLI;
    name = "cli";
  } else if (payload_type == PAYLOAD_TYPE_PATH) {
    kind = pces_ota::TX_PATH;
    name = "path seed";
  } else {
    return;   // an ACK or other traffic to the repeater: not the session's
  }
  if (!sent) {
    s_ota_io->logLine("tx_failed", name);
    return;
  }
  s_ota->sender->onTxDone(kind);
}

bool otaOnCliReply(const ContactInfo& contact, const char* text) {
  if (!otaIsRepeater(contact)) {
    return false;
  }
  return s_ota->sender->onCliReply(text);
}

// ---- the service tick ---------------------------------------------------------------------

// After the install: the confirming logins, and how setting the clock went.
void otaRenderConfirm(lv_obj_t* card, const pces_ota::OtaSenderState& st) {
  char buf[96];
  bool confirming = st.install_step == pces_ota::INS_CONFIRM_WAIT || st.install_step == pces_ota::INS_CONFIRM_LOGIN;
  if (confirming) {
    snprintf(buf, sizeof(buf), TR("%u of %u tried"), (unsigned)st.confirm_tries, (unsigned)pces_ota::CONFIRM_TRIES);
    setInfoRow(card, TR("Confirm logins"), buf);
  }
  if (st.confirmed) {
    snprintf(buf, sizeof(buf), TR("Yes, admin login %u"), (unsigned)st.confirm_tries);
    setInfoRow(card, TR("Confirmed"), buf);
  }
  switch ((pces_ota::ClockResult)st.clock_result) {
    case pces_ota::CLOCK_SET:
      setInfoRow(card, TR("Its clock"), TR("Set"));
      break;
    case pces_ota::CLOCK_ALREADY_LATER:
      setInfoRow(card, TR("Its clock"), TR("Already set later"));
      break;
    case pces_ota::CLOCK_NO_ANSWER:
      setInfoRow(card, TR("Its clock"), TR("No answer: send `clock sync` on it"));
      break;
    case pces_ota::CLOCK_REFUSED:
      setInfoRow(card, TR("Its clock"), TR("Refused (see the log): send `clock sync` on it"));
      break;
    default:
      break;
  }
}

// The install step in words. The login step names what follows it.
const char* otaInstallStepText(pces_ota::InstallStep step, uint8_t next) {
  switch (step) {
    case pces_ota::INS_SEND:
      return TR("Sending `ota install`");
    case pces_ota::INS_WAIT_REPLY:
      return TR("Waiting for its reply");
    case pces_ota::INS_WAIT_REBOOT:
      return TR("Waiting 2 min for the repeater to restart");
    case pces_ota::INS_LOGIN:
      if (next == pces_ota::INS_SEND) {
        return TR("Logging in again, then `ota install` again");
      }
      if (next == pces_ota::INS_SEND_TIME) {
        return TR("Logging in again, then its clock");
      }
      return TR("Logging in again, then `ver`");
    case pces_ota::INS_SEND_VER:
    case pces_ota::INS_WAIT_VER:
      return TR("Asking its version (`ver`)");
    case pces_ota::INS_CONFIRM_WAIT:
      return TR("Waiting for it to restart, then logging in to confirm");
    case pces_ota::INS_CONFIRM_LOGIN:
      return TR("Logging in to confirm the new image");
    case pces_ota::INS_SEND_TIME:
    case pces_ota::INS_WAIT_TIME:
      return TR("Setting its clock (`time`)");
    default:
      return "";
  }
}

uint32_t otaSignature() {
  // What the screen shows, folded: a change rebuilds it.
  uint32_t sig = s_ota->view;
  if (s_ota->sender) {
    const pces_ota::OtaSender* s = s_ota->sender;
    sig = sig * 31 + s->phase();
    sig = sig * 31 + s->stopReason();
    sig = sig * 31 + (s->paused() ? 1 : 0);
    sig = sig * 31 + s->state().blocks_present;
    sig = sig * 31 + s->leavesConfirmed();
    sig = sig * 31 + s->state().answers;
    sig = sig * 31 + s->state().windows_sent;
    sig = sig * 31 + s->state().install_step;
    sig = sig * 31 + s->state().confirm_tries;
    sig = sig * 31 + (s->repeaterInfo().known ? 1 : 0);
  } else {
    sig = sig * 31 + 7;
  }
  return sig;
}

// Tells the operator, wherever they are on the device, when the install was confirmed or when
// nothing logged in within the hour. The outcome the session already had when it was loaded
// is not announced again.
void otaAnnounceConfirm() {
  pces_ota::OtaSender* s = s_ota->sender;
  uint8_t outcome = OTA_CONFIRM_PENDING;
  if (s->state().confirmed) {
    outcome = OTA_CONFIRM_DONE;
  } else if (s->phase() == pces_ota::PH_STOPPED && s->stopReason() == pces_ota::STOP_CONFIRM_UNANSWERED) {
    outcome = OTA_CONFIRM_UNANSWERED;
  }
  bool changed = s_ota->confirm_outcome_known && outcome != s_ota->confirm_outcome;
  s_ota->confirm_outcome_known = true;
  s_ota->confirm_outcome = outcome;
  if (!changed || !g_lv.task) {
    return;
  }
  if (outcome == OTA_CONFIRM_DONE) {
    g_lv.task->showAlert(TR("Firmware update: the repeater took the login, so it keeps the new image"), 4000);
  } else if (outcome == OTA_CONFIRM_UNANSWERED) {
    g_lv.task->showAlert(TR("Firmware update: no login answered within the hour after the install"), 4000);
  }
}

void otaTimerCb(lv_timer_t*) {
  if (!s_ota) {
    return;
  }
  if (s_ota->sender) {
    s_ota->sender->tick();
    otaAnnounceConfirm();
    g_pces_ota_tx_hold = s_ota->sender->holdActive();
    the_mesh.uiOtaProtect(s_ota->sender->state().repeater_pub, otaSessionRunning());
  } else {
    g_pces_ota_tx_hold = false;
    the_mesh.uiOtaProtect(s_ota_io->pub, false);
  }
  if (!s_ota->open || !s_ota_page) {
    return;
  }
  uint32_t sig = otaSignature();
  if (sig != s_ota->shown_signature) {
    otaRender();
    return;
  }
  uint32_t now = millis();
  if ((int32_t)(now - s_ota->label_refresh_ms) >= 0 && s_ota_next_label && s_ota->sender) {
    s_ota->label_refresh_ms = now + kOtaLabelRefreshMs;
    char buf[48];
    if (s_ota->sender->windowOpen()) {
      snprintf(buf, sizeof(buf), "%s", TR("Sending / waiting for the answer"));
    } else {
      uint32_t secs = s_ota->sender->secondsToNextWindow();
      snprintf(buf, sizeof(buf), "%u:%02u", (unsigned)(secs / 60), (unsigned)(secs % 60));
    }
    setLabelIfChanged(s_ota_next_label, buf);
  }
}

// ---- callbacks ----------------------------------------------------------------------------

void otaPickFileCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  // List the .mota files in /OTA (made if missing).
  s_ota->n_files = 0;
  s_ota->n_names_too_long = 0;
  SD.mkdir(kOtaDir);
  File dir = SD.open(kOtaDir);
  if (dir && dir.isDirectory()) {
    File f = dir.openNextFile();
    while (f && s_ota->n_files < kOtaMaxFiles) {
      const char* full = f.name();
      const char* base = strrchr(full, '/');
      if (base) {
        base++;
      } else {
        base = full;
      }
      size_t len = strlen(base);
      bool is_mota = len > 5 && strcasecmp(base + len - 5, ".mota") == 0;
      bool fits = len < pces_ota::FILE_NAME_LEN;
      if (!f.isDirectory() && is_mota && fits) {
        OtaFileEntry& fe = s_ota->files[s_ota->n_files];
        snprintf(fe.name, sizeof(fe.name), "%s", base);
        fe.size = (uint32_t)f.size();
        s_ota->n_files++;
      } else if (!f.isDirectory() && is_mota) {
        s_ota->n_names_too_long++;
      }
      f.close();
      f = dir.openNextFile();
    }
    dir.close();
  }
  s_ota->view = OV_PICK_FILE;
  otaRender();
}

void otaFileChosenCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  int i = (int)(intptr_t)lv_event_get_user_data(e);
  if (i >= 0 && i < s_ota->n_files) {
    otaCheckFile(s_ota->files[i].name);
  }
  s_ota->view = OV_MAIN;
  otaRender();
}

void otaPickRepeaterCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  s_ota->view = OV_PICK_REPEATER;
  otaRender();
}

void otaRepeaterChosenCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  ContactInfo c;
  if (the_mesh.getContactByIdx((uint32_t)(uintptr_t)lv_event_get_user_data(e), c)) {
    memcpy(s_ota->repeater, c.id.pub_key, PUB_KEY_SIZE);
    s_ota->have_repeater = true;
    memcpy(s_ota_io->pub, c.id.pub_key, PUB_KEY_SIZE);
    s_ota_io->password[0] = 0;
    char saved_pw[TOUCH_REPEATER_PW_LEN];
    if (touchPrefsGetRepeaterPassword(c.id.pub_key, saved_pw, sizeof(saved_pw)) > 0) {
      snprintf(s_ota_io->password, sizeof(s_ota_io->password), "%s", saved_pw);
    }
    // No stored route: take the one its last advert came over, reversed. Nothing goes on air.
    pces_ota::OtaRoute stored;
    pces_ota::OtaRoute heard;
    if (!the_mesh.uiOtaGetRoute(c.id.pub_key, stored) && the_mesh.uiOtaAdvertRoute(c.id.pub_key, heard)) {
      the_mesh.uiOtaSetRoute(c.id.pub_key, heard);
    }
  }
  s_ota->view = OV_MAIN;
  otaRender();
}

void otaPickCancelCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  s_ota->view = OV_MAIN;
  otaRender();
}

void otaAskPcesCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  ContactInfo* c = otaRepeaterContact();
  if (!c) {
    return;
  }
  // PCES takes the status bar's Back over; were this page left open under it, closing PCES would
  // leave this page with no way back. So this page closes first (the session goes on ticking), and
  // the Firmware tile brings it back.
  ContactInfo target = *c;
  otaClose();
  openPcesFor(&target);
}

// A route typed as hex hops, e.g. "5F,A2" or "5f21 a2b3" (every hop the same width).
bool otaParseRoute(const char* text, pces_ota::OtaRoute& r) {
  memset(&r, 0, sizeof(r));
  int width = 0;
  const char* p = text;
  while (*p) {
    while (*p == ' ' || *p == ',' || *p == '>' || *p == '-') {
      p++;
    }
    if (!*p) {
      break;
    }
    int digits = 0;
    uint8_t hop[3];
    while (isxdigit((unsigned char)*p) && digits < 6) {
      int v = isdigit((unsigned char)*p) ? *p - '0' : (tolower((unsigned char)*p) - 'a' + 10);
      if (digits % 2 == 0) {
        hop[digits / 2] = (uint8_t)(v << 4);
      } else {
        hop[digits / 2] |= (uint8_t)v;
      }
      digits++;
      p++;
    }
    if (digits == 0 || digits % 2 != 0 || isxdigit((unsigned char)*p)) {
      return false;
    }
    int w = digits / 2;
    if (width == 0) {
      width = w;
    }
    if (w != width || (r.hops + 1) * width > (int)pces_ota::MAX_ROUTE_BYTES) {
      return false;
    }
    memcpy(&r.path[r.hops * width], hop, (size_t)width);
    r.hops++;
    if (*p && *p != ' ' && *p != ',' && *p != '>' && *p != '-') {
      return false;
    }
  }
  if (width == 0) {
    width = 1;   // an empty route: the repeater is a direct neighbour
  }
  r.hash_size = (uint8_t)width;
  return true;
}

void otaUseAdvertRouteCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota || !s_ota->have_repeater) {
    return;
  }
  pces_ota::OtaRoute heard;
  if (the_mesh.uiOtaAdvertRoute(s_ota->repeater, heard)) {
    the_mesh.uiOtaSetRoute(s_ota->repeater, heard);
  }
  otaRender();
}

void otaSetRouteCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota || !s_ota_route_ta) {
    return;
  }
  ContactInfo* c = otaRepeaterContact();
  pces_ota::OtaRoute r;
  if (!c || !otaParseRoute(lv_textarea_get_text(s_ota_route_ta), r)) {
    snprintf(s_ota->message, sizeof(s_ota->message), "%s",
             TR("Route not understood: hops in hex, all the same width, e.g. 5F,A2."));
  } else if (!the_mesh.uiOtaSetRoute(c->id.pub_key, r)) {
    snprintf(s_ota->message, sizeof(s_ota->message), "%s", TR("Route not set: it does not fit."));
  } else {
    s_ota->message[0] = 0;
    if (s_ota->sender) {
      s_ota->sender->setRoute(r);
    }
  }
  otaRender();
}

void otaBudgetCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED || !s_ota) {
    return;
  }
  lv_obj_t* dd = lv_event_get_target(e);
  int i = (int)lv_dropdown_get_selected(dd);
  if (i < 0 || i >= kOtaBudgetCount) {
    return;
  }
  s_ota->budget_idx = i;
  if (s_ota->sender) {
    s_ota->sender->setWindowsPerHour(kOtaBudgets[i]);
  }
}

// The admin password the Repeater admin app saved for this repeater ("Remember"), when the one here
// is empty. Looked up each time, so one saved after the repeater was chosen here is found too.
// The repeater's name in the log, as the sender knows it only by its key.
void otaLogRepeater() {
  ContactInfo* c = otaRepeaterContact();
  char detail[64];
  if (c) {
    snprintf(detail, sizeof(detail), "%s (%02x%02x%02x%02x)", c->name, c->id.pub_key[0], c->id.pub_key[1],
             c->id.pub_key[2], c->id.pub_key[3]);
  } else {
    snprintf(detail, sizeof(detail), "%s", "not in contacts");
  }
  s_ota_io->logLine("repeater", detail);
}

void otaFillSavedPassword() {
  if (s_ota_io->password[0] != 0) {
    return;
  }
  char saved[TOUCH_REPEATER_PW_LEN];
  if (touchPrefsGetRepeaterPassword(s_ota_io->pub, saved, sizeof(saved)) > 0) {
    snprintf(s_ota_io->password, sizeof(s_ota_io->password), "%s", saved);
  }
}

void otaTakePassword() {
  if (s_ota_pw_ta) {
    snprintf(s_ota_io->password, sizeof(s_ota_io->password), "%s", lv_textarea_get_text(s_ota_pw_ta));
  }
  otaFillSavedPassword();
}

void otaStartCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  otaTakePassword();
  ContactInfo* c = otaRepeaterContact();
  pces_ota::OtaRoute route;
  if (!c || !the_mesh.uiOtaGetRoute(c->id.pub_key, route)) {
    snprintf(s_ota->message, sizeof(s_ota->message), "%s", TR("No route stored for the repeater."));
    otaRender();
    return;
  }
  if (s_ota_io->password[0] == 0) {
    snprintf(s_ota->message, sizeof(s_ota->message), "%s", TR("The admin password is needed."));
    otaRender();
    return;
  }
  otaDeleteSender();
  s_ota_io->setFile(s_ota->file_name);
  memcpy(s_ota_io->pub, c->id.pub_key, PUB_KEY_SIZE);
  s_ota->sender = new pces_ota::OtaSender(*s_ota_io);
  s_ota->confirm_outcome_known = false;
  bool ok = s_ota->sender->startNew(s_ota->info, s_ota->file_name, c->id.pub_key, route,
                                    kOtaBudgets[s_ota->budget_idx]);
  if (!ok) {
    otaDeleteSender();
    snprintf(s_ota->message, sizeof(s_ota->message), "%s", TR("Out of memory"));
    otaRender();
    return;
  }
  s_ota->message[0] = 0;
  otaLogRepeater();
  s_ota->sender->resume();
  otaRender();
}

void otaResumeCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota || !s_ota->sender) {
    return;
  }
  otaTakePassword();
  if (s_ota_io->password[0] == 0) {
    snprintf(s_ota->message, sizeof(s_ota->message), "%s", TR("The admin password is needed."));
    otaRender();
    return;
  }
  s_ota->message[0] = 0;
  otaLogRepeater();
  s_ota->sender->resume();
  otaRender();
}

void otaPauseCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota || !s_ota->sender) {
    return;
  }
  s_ota->sender->pause();
  g_pces_ota_tx_hold = false;
  otaRender();
}

void otaAbortConfirmed() {
  if (!s_ota || !s_ota->sender) {
    return;
  }
  otaTakePassword();
  s_ota->sender->abort();
  otaRender();
}

void otaAbortCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota || !s_ota->sender) {
    return;
  }
  showConfirm(TR("Abort: the repeater drops the staged firmware. Send ABORT now?"), TR("Abort"),
              otaAbortConfirmed);
}

void otaInstallConfirmed() {
  if (!s_ota || !s_ota->sender) {
    return;
  }
  otaTakePassword();
  s_ota->sender->confirmInstall();
  otaRender();
}

void otaInstallCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota || !s_ota->sender) {
    return;
  }
  static char msg[200];
  char ver[40];
  pces_ota::formatFwVersion(s_ota->sender->file().fw_version, ver, sizeof(ver));
  ContactInfo* c = otaRepeaterContact();
  const char* name = TR("the repeater");
  if (c) {
    name = pcesName(*c);
  }
  snprintf(msg, sizeof(msg), TR("Install %s on %s? It checks the staged firmware, restarts and installs it."),
           ver, name);
  showConfirm(msg, TR("Install"), otaInstallConfirmed);
}

void otaForgetConfirmed() {
  if (!s_ota) {
    return;
  }
  otaForgetSession();
  otaRender();
}

// Always there: it needs nothing from the repeater. A running session asks first, as whatever the
// repeater has staged stays there.
void otaForgetCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED || !s_ota) {
    return;
  }
  if (otaSessionRunning()) {
    showConfirm(TR("Stop sending and close this session? Nothing more goes to the repeater; what it has "
                   "staged stays until ABORT or `ota abort` there."),
                TR("Close"), otaForgetConfirmed);
    return;
  }
  otaForgetConfirmed();
}

// ---- page ---------------------------------------------------------------------------------

void otaNewPage() {
  if (s_ota_page) {
    lv_indev_t* a = lv_indev_get_act();
    if (a) {
      lv_indev_wait_release(a);
    }
    lv_obj_del_async(s_ota_page);   // async: this may run from a button on the old page
    s_ota_page = nullptr;
  }
  s_ota_pw_ta = nullptr;
  s_ota_route_ta = nullptr;
  s_ota_next_label = nullptr;
  s_ota_page = lv_obj_create(s_ota_root);
  lv_obj_remove_style_all(s_ota_page);
  lv_obj_set_size(s_ota_page, lv_disp_get_hor_res(nullptr), appPageContentH());
  const lv_coord_t bar_cover = (lv_coord_t)(STATUSBAR_H * 2) - appPageContentTop();
  lv_obj_set_style_pad_top(s_ota_page, LV_MAX(0, bar_cover) + 8, LV_PART_MAIN);
  lv_obj_set_style_pad_bottom(s_ota_page, 12, LV_PART_MAIN);
  lv_obj_set_style_pad_left(s_ota_page, 8, LV_PART_MAIN);
  lv_obj_set_flex_flow(s_ota_page, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(s_ota_page, LV_DIR_VER);
}

void otaRenderFilePicker() {
  lv_obj_t* card = setCardIn(s_ota_page, TR("Choose a .mota file"));
  setButton(card, UI_ICON_X, "Cancel", otaPickCancelCb);
  if (s_ota->n_names_too_long > 0) {
    char note[120];
    snprintf(note, sizeof(note), TR("%d .mota file(s) not listed: the name is over %u characters. Rename it shorter."),
             s_ota->n_names_too_long, (unsigned)(pces_ota::FILE_NAME_LEN - 1));
    setNote(card, note, SET_TONE_DANGER);
  }
  if (s_ota->n_files == 0) {
    setNote(card, "No .mota files in /OTA on the SD card. Copy them there (from a release's deltas folder, "
                  "or made with make_delta.py) and come back.");
    return;
  }
  char buf[pces_ota::FILE_NAME_LEN + 24];
  for (int i = 0; i < s_ota->n_files; i++) {
    snprintf(buf, sizeof(buf), "%s  (%u B)", s_ota->files[i].name, (unsigned)s_ota->files[i].size);
    setButton(card, UI_ICON_FILE_TEXT, buf, otaFileChosenCb, (void*)(intptr_t)i);
  }
}

void otaRenderRepeaterPicker() {
  lv_obj_t* card = setCardIn(s_ota_page, TR("Choose the repeater (favourites)"));
  setButton(card, UI_ICON_X, "Cancel", otaPickCancelCb);
  const uint32_t n = the_mesh.getNumContacts();
  char buf[96];
  char rt[48];
  int shown = 0;
  for (uint32_t i = 0; i < n && shown < kOtaMaxRepeaters; i++) {
    ContactInfo c;
    if (!the_mesh.getContactByIdx(i, c) || c.type != ADV_TYPE_REPEATER) {
      continue;
    }
    // Only favourites: a busy mesh lists far too many repeaters to pick from.
    if (!touchPrefsIsFavorite(c.id.pub_key)) {
      continue;
    }
    pcesFmtContactRoute(c, rt, sizeof(rt));
    snprintf(buf, sizeof(buf), "%s  (%s)", pcesName(c), rt);
    setButton(card, UI_ICON_RADIO_TOWER, buf, otaRepeaterChosenCb, (void*)(uintptr_t)i);
    shown++;
  }
  if (shown == 0) {
    setNote(card, "No favourite repeaters. Star the repeater in Contacts, then come back here.");
  }
}

void otaRenderFileInfo(lv_obj_t* card, const pces_ota::MotaInfo& info) {
  char buf[96];
  pces_ota::formatFwVersion(info.fw_version, buf, sizeof(buf));
  setInfoRow(card, TR("Version"), buf);
  snprintf(buf, sizeof(buf), "%08lx  %s", (unsigned long)info.target_id, info.hw_id);
  setInfoRow(card, TR("Target"), buf);
  if (info.isFull()) {
    setInfoRow(card, TR("Kind"), TR("Full image"));
  } else {
    char hex[20];
    pces_ota::formatHex(info.base_hash, pces_ota::MOTA_BASE_HASH_LEN, hex, sizeof(hex));
    snprintf(buf, sizeof(buf), TR("Delta from body %s"), hex);
    setInfoRow(card, TR("Kind"), buf);
  }
  snprintf(buf, sizeof(buf), TR("%u of %u B"), (unsigned)info.block_count, (unsigned)info.block_size);
  setInfoRow(card, TR("Blocks"), buf);
  setInfoRow(card, TR("Signed"), info.isSigned() ? TR("Yes, signature verified") : TR("No"));
}

void otaRenderRouteRows(lv_obj_t* card, ContactInfo* c) {
  char buf[96];
  pces_ota::OtaRoute r;
  if (c && the_mesh.uiOtaGetRoute(c->id.pub_key, r)) {
    otaFmtRoute(r, buf, sizeof(buf));
    if (r.hops == 0) {
      snprintf(buf, sizeof(buf), "%s", TR("Direct (a neighbour)"));
    }
    setInfoRow(card, TR("Route P"), buf);
    if (the_mesh.uiRoutePinned(c->id.pub_key)) {
      setNote(card, "The route PCES installed.", SET_TONE_INFO);
    } else {
      setNote(card, "A route the mesh learned, from an advert, or entered here. It works as it is; one PCES "
                    "measured both ways is the surest.", SET_TONE_INFO);
    }
  } else {
    setInfoRow(card, TR("Route P"), TR("None"));
    setNote(card, "No stored route: a request would flood, so nothing can be sent. Use the advert's route, "
                  "ask PCES, or enter one.",
            SET_TONE_DANGER);
  }
  pces_ota::OtaRoute heard;
  if (c && the_mesh.uiOtaAdvertRoute(c->id.pub_key, heard)) {
    pces_ota::OtaRoute stored;
    const bool have_stored = the_mesh.uiOtaGetRoute(c->id.pub_key, stored);
    if (heard.hops == 0) {
      snprintf(buf, sizeof(buf), "%s", TR("Direct (a neighbour)"));
    } else {
      otaFmtRoute(heard, buf, sizeof(buf));
    }
    setInfoRow(card, TR("Its last advert"), buf);
    if (!have_stored || !pces_ota::routeEqual(stored, heard)) {
      setButton(card, UI_ICON_ROUTE, "Use the advert's route", otaUseAdvertRouteCb);
    }
  }
  setButton(card, UI_ICON_ROUTE, "Ask PCES for a route (opens PCES)", otaAskPcesCb);
  s_ota_route_ta = setField(card, "Enter a route", "Hops in hex, e.g. 5F,A2 (empty: direct)", 60);
  setButton(card, UI_ICON_CHECK, "Set this route", otaSetRouteCb);
}

void otaRenderPassword(lv_obj_t* card) {
  otaFillSavedPassword();
  s_ota_pw_ta = setField(card, "Admin password", "Up to 15 characters", 15);
  lv_textarea_set_password_mode(s_ota_pw_ta, true);
  lv_textarea_set_text(s_ota_pw_ta, s_ota_io->password);
  char saved[TOUCH_REPEATER_PW_LEN];
  const bool have_saved = touchPrefsGetRepeaterPassword(s_ota_io->pub, saved, sizeof(saved)) > 0;
  if (have_saved && strcmp(saved, s_ota_io->password) == 0) {
    setNote(card, "The password the Repeater admin app saved.", SET_TONE_INFO);
  } else if (!have_saved && s_ota_io->password[0] == 0) {
    setNote(card, "None saved: type it, or log in once from the Repeater admin app with Remember ticked.");
  }
}

void otaRenderBudget(lv_obj_t* card) {
  static char opts[160];
  opts[0] = 0;
  for (int i = 0; i < kOtaBudgetCount; i++) {
    char one[16];
    snprintf(one, sizeof(one), "%s%u", i == 0 ? "" : "\n", (unsigned)kOtaBudgets[i]);
    strncat(opts, one, sizeof(opts) - strlen(opts) - 1);
  }
  setDropdownRow(card, "Windows per hour", "The budget: requests go out in windows, no more often than this.",
                 opts, s_ota->budget_idx, otaBudgetCb);
}

void otaRenderSetup() {
  char buf[160];
  lv_obj_t* card = setCardIn(s_ota_page, TR("1. Firmware file"));
  if (s_ota->file_checked) {
    setInfoRow(card, TR("File"), s_ota->file_name);
    if (s_ota->check == pces_ota::MOTA_OK) {
      setNote(card, pces_ota::motaCheckText(s_ota->check), SET_TONE_OK);
      otaRenderFileInfo(card, s_ota->info);
    } else {
      snprintf(buf, sizeof(buf), "%s", pces_ota::motaCheckText(s_ota->check));
      if (s_ota->check == pces_ota::MOTA_LEAF_MISMATCH || s_ota->check == pces_ota::MOTA_LEAF_ALL_ONES) {
        snprintf(buf, sizeof(buf), TR("%s (block %u)"), pces_ota::motaCheckText(s_ota->check),
                 (unsigned)s_ota->bad_index);
      }
      setNote(card, buf, SET_TONE_DANGER);
    }
  }
  setButton(card, UI_ICON_FOLDER, s_ota->file_checked ? "Choose another file" : "Choose a .mota file", otaPickFileCb);

  card = setCardIn(s_ota_page, TR("2. Repeater"));
  ContactInfo* c = otaRepeaterContact();
  if (c) {
    setInfoRow(card, TR("Repeater"), pcesName(*c));
  }
  setButton(card, UI_ICON_RADIO_TOWER, c ? "Choose another repeater" : "Choose the repeater", otaPickRepeaterCb);
  if (c) {
    otaRenderRouteRows(card, c);
    otaRenderPassword(card);
  }

  card = setCardIn(s_ota_page, TR("3. Send"));
  otaRenderBudget(card);
  bool file_ok = s_ota->file_checked && s_ota->check == pces_ota::MOTA_OK;
  bool route_ok = c && the_mesh.uiOtaHasRoute(*c);
  if (file_ok) {
    // Windows: login, INFO, MANIFEST, the leaves (256 a window), STATUS, then one per block.
    uint32_t blocks = s_ota->info.block_count;
    uint32_t windows = 4 + (blocks + 255) / 256 + (blocks + 1023) / 1024 + blocks;
    uint32_t minutes = windows * 60 / kOtaBudgets[s_ota->budget_idx];
    snprintf(buf, sizeof(buf), TR("About %u windows: %u h %02u min without losses."), (unsigned)windows,
             (unsigned)(minutes / 60), (unsigned)(minutes % 60));
    setNote(card, buf, SET_TONE_INFO);
  }
  if (!otaClockSet()) {
    setNote(card, "The clock is not set: requests carry real timestamps. Set it (GPS, the app, or a mesh "
                  "time sync) first.", SET_TONE_DANGER);
  }
  if (s_ota->message[0]) {
    setNote(card, s_ota->message, SET_TONE_DANGER);
  }
  bool ready = file_ok && route_ok && otaClockSet();
  setButton(card, UI_ICON_ARROW_UP, "Start", otaStartCb, nullptr, ready ? SET_PRIMARY : SET_NORMAL);
  setNote(card, "Nothing goes on air before Start. Then: admin login direct along P, the route back seeded, "
                "INFO, and the transfer, one window at a time. Installing is a separate step you confirm.");
}

void otaRenderSession() {
  char buf[160];
  pces_ota::OtaSender* s = s_ota->sender;
  const pces_ota::OtaSenderState& st = s->state();
  ContactInfo* c = otaRepeaterContact();

  lv_obj_t* card = setCardIn(s_ota_page, TR("Firmware update"));
  setInfoRow(card, TR("Repeater"), c ? pcesName(*c) : TR("(not in contacts)"));
  setInfoRow(card, TR("File"), st.file_name);
  pces_ota::formatFwVersion(st.fw_version, buf, sizeof(buf));
  setInfoRow(card, TR("Version"), buf);

  uint32_t tone = COLOR_SUB;
  if (s->phase() == pces_ota::PH_STOPPED) {
    tone = COLOR_STATUS_DANGER;
  } else if (s->phase() == pces_ota::PH_COMPLETE || s->phase() == pces_ota::PH_INSTALLED) {
    tone = COLOR_STATUS_OK;
  }
  if (s->paused() && s->active() && s->phase() != pces_ota::PH_COMPLETE) {
    snprintf(buf, sizeof(buf), TR("Paused (%s)"), pces_ota::phaseText(s->phase()));
  } else {
    snprintf(buf, sizeof(buf), "%s", pces_ota::phaseText(s->phase()));
  }
  pcesText(card, buf, &g_font_semi_16, tone);
  if (s->phase() == pces_ota::PH_STOPPED) {
    pcesText(card, pces_ota::stopText(s->stopReason()), &g_font_12, COLOR_STATUS_DANGER);
  }
  if (s->phase() == pces_ota::PH_INSTALLED) {
    setInfoRow(card, TR("It reports"), st.installed_version);
    if (pces_ota::installedVersionDiffers(st)) {
      setNote(card, "That is not the file's version: the install failed or rolled back. Check `ota status` "
                    "on the repeater.", SET_TONE_DANGER);
    }
  }
  if (st.install_step != pces_ota::INS_NONE) {
    // "Installing" covers up to an hour: say which step it is on.
    setInfoRow(card, TR("Step"), otaInstallStepText((pces_ota::InstallStep)st.install_step, st.install_next));
  }
  otaRenderConfirm(card, st);

  snprintf(buf, sizeof(buf), "%u / %u", (unsigned)st.blocks_present, (unsigned)st.block_count);
  setInfoRow(card, TR("Blocks staged"), buf);
  lv_obj_t* bar = lv_bar_create(card);
  lv_obj_set_size(bar, s_settings_content_w, 8);
  lv_bar_set_range(bar, 0, st.block_count > 0 ? st.block_count : 1);
  lv_bar_set_value(bar, st.blocks_present, LV_ANIM_OFF);
  if (s->phase() == pces_ota::PH_LEAVES) {
    snprintf(buf, sizeof(buf), "%u / %u", (unsigned)s->leavesConfirmed(), (unsigned)st.block_count);
    setInfoRow(card, TR("Leaves"), buf);
  }
  snprintf(buf, sizeof(buf), TR("%u sent, %u answered"), (unsigned)st.windows_sent, (unsigned)st.answers);
  setInfoRow(card, TR("Windows"), buf);
  if (s->active() && !s->paused()) {
    s_ota_next_label = setInfoRow(card, TR("Next window"), "");
    s_ota->label_refresh_ms = 0;
  }
  pces_ota::OtaRoute r = st.route;
  otaFmtRoute(r, buf, sizeof(buf));
  setInfoRow(card, TR("Route P"), r.hops == 0 ? TR("Direct") : buf);

  const pces_ota::OtaRepeaterInfo& in = s->repeaterInfo();
  if (in.known) {
    char ver[40];
    char hex[20];
    pces_ota::formatFwVersion(in.fw_version, ver, sizeof(ver));
    pces_ota::formatHex(in.body_hash, 8, hex, sizeof(hex));
    snprintf(buf, sizeof(buf), "%s, body %s", ver, hex);
    // INFO is from before the install; after it, "It reports" above has the new version.
    if (s->phase() == pces_ota::PH_INSTALLED) {
      setInfoRow(card, TR("Ran before"), buf);
    } else {
      setInfoRow(card, TR("It runs"), buf);
    }
  }

  // Actions.
  lv_obj_t* act = setCardIn(s_ota_page, TR("Actions"));
  pces_ota::OtaPhase p = s->phase();
  bool ended = p == pces_ota::PH_STOPPED || p == pces_ota::PH_INSTALLED;
  if (s_ota->message[0]) {
    setNote(act, s_ota->message, SET_TONE_DANGER);
  }
  if (p == pces_ota::PH_COMPLETE) {
    char ver[40];
    pces_ota::formatFwVersion(st.fw_version, ver, sizeof(ver));
    snprintf(buf, sizeof(buf), TR("Install %s..."), ver);
    otaRenderPassword(act);
    setButton(act, UI_ICON_CHECK, buf, otaInstallCb, nullptr, SET_PRIMARY);
    setNote(act, "Staged and checked on the repeater. Installing restarts it; nothing is sent until you "
                 "confirm. After it restarts this device logs in to confirm it (an ESP32 repeater keeps a "
                 "new image only after an admin login within the hour), sets its clock and asks its "
                 "version.");
  } else if (!ended) {
    if (s->paused()) {
      otaRenderPassword(act);
      setButton(act, UI_ICON_ARROW_UP, "Resume", otaResumeCb, nullptr, SET_PRIMARY);
      setNote(act, "Resume logs in again along P, seeds the route back and asks INFO: the repeater says "
                   "where the transfer stands.");
    } else {
      setButton(act, UI_ICON_X, "Pause", otaPauseCb);
    }
    otaRenderBudget(act);
  }
  if (p != pces_ota::PH_INSTALL && p != pces_ota::PH_INSTALLED) {
    setButton(act, UI_ICON_TRASH_2, "Abort on the repeater", otaAbortCb, nullptr, SET_DANGER);
  }
  setButton(act, UI_ICON_X, "Close this session", otaForgetCb);
}

void otaRenderSavedUnusable() {
  char buf[160];
  lv_obj_t* card = setCardIn(s_ota_page, TR("Saved session"));
  setInfoRow(card, TR("File"), s_ota->saved.file_name);
  if (s_ota->file_checked && s_ota->check != pces_ota::MOTA_OK) {
    snprintf(buf, sizeof(buf), "%s", pces_ota::motaCheckText(s_ota->check));
  } else {
    snprintf(buf, sizeof(buf), "%s", TR("The file is not the session's any more."));
  }
  setNote(card, buf, SET_TONE_DANGER);
  setNote(card, "Put the same .mota back in /OTA to go on, or close the session.");
  setButton(card, UI_ICON_X, "Close this session", otaForgetCb);
}

void otaBackCb(lv_event_t* e) {
  if (lv_event_get_code(e) != LV_EVENT_CLICKED) {
    return;
  }
  otaBack();
}

void otaRender() {
  if (!s_ota || !s_ota_root) {
    return;
  }
  otaNewPage();
  if (s_ota->view == OV_MAIN) {
    // Tapping the title bar goes back too; this button is the one that can be seen.
    setButton(s_ota_page, UI_ICON_ARROW_LEFT, "Back to the menu", otaBackCb);
  }
  if (s_ota->view == OV_PICK_FILE) {
    otaRenderFilePicker();
  } else if (s_ota->view == OV_PICK_REPEATER) {
    otaRenderRepeaterPicker();
  } else if (s_ota->sender) {
    otaRenderSession();
  } else if (s_ota->saved_unusable) {
    otaRenderSavedUnusable();
  } else {
    otaRenderSetup();
  }
  s_ota->shown_signature = otaSignature();
  if (g_statusbar.root) {
    lv_obj_move_foreground(g_statusbar.root);
  }
}

void otaClose() {
  if (!s_ota_root) {
    return;
  }
  if (s_ota) {
    s_ota->open = false;
    s_ota->view = OV_MAIN;
  }
  s_ota_page = nullptr;
  s_ota_pw_ta = nullptr;
  s_ota_route_ta = nullptr;
  s_ota_next_label = nullptr;
  popupClose(&s_ota_root);
  appPageEnd(otaBack);
}

void otaBack() {
  if (s_ota && s_ota->view != OV_MAIN) {
    s_ota->view = OV_MAIN;
    otaRender();
    return;
  }
  otaClose();
}

}  // namespace

// The service: the session ticks here whether the page is open or not.
static void pcesOtaServiceEnsure() {
  if (s_ota_timer || !g_lv.task) {
    return;
  }
  if (!s_ota) {
    s_ota = (OtaApp*)psAlloc(sizeof(OtaApp));
    if (!s_ota) {
      return;
    }
    memset(s_ota, 0, sizeof(OtaApp));
    s_ota->budget_idx = kOtaDefaultBudgetIdx;
  }
  if (!s_ota_io) {
    s_ota_io = new OtaDeviceIo();
  }
  s_ota_timer = lv_timer_create(otaTimerCb, kOtaTickMs, nullptr);
}

static void openPcesOta() {
  pcesOtaServiceEnsure();
  if (!s_ota || !s_ota_io) {
    if (g_lv.task) {
      g_lv.task->showAlert(TR("Out of memory"), 1400);
    }
    return;
  }
  otaClose();
  otaLoadSaved();
  s_ota->open = true;
  s_ota->view = OV_MAIN;
  snprintf(s_ota_title, sizeof(s_ota_title), "%s", "Firmware update");
  s_ota_root = appPageCreateRoot(COLOR_BG);
  appPageBegin(s_ota_title, otaBack);
  otaRender();
}

// For UITask's callbacks and the PCES app.
static bool pcesOtaOnAnswer(const ContactInfo& c, uint32_t tag, const uint8_t* d, size_t n) {
  return otaOnAnswer(c, tag, d, n);
}
static bool pcesOtaOnLoginResult(const ContactInfo& c, bool ok, uint8_t perms) {
  return otaOnLoginResult(c, ok, perms);
}
static bool pcesOtaOnCliReply(const ContactInfo& c, const char* text) { return otaOnCliReply(c, text); }
static void pcesOtaOnTxDone(uint8_t payload_type, bool sent) { otaOnTxDone(payload_type, sent); }
static bool pcesOtaGuardsRepeater(const uint8_t* pub) {
  if (!otaSessionRunning()) {
    return false;
  }
  return memcmp(pub, s_ota->sender->state().repeater_pub, PUB_KEY_SIZE) == 0;
}

#else   // no SD card on this board: no firmware updates from it

static bool pcesOtaOnAnswer(const ContactInfo&, uint32_t, const uint8_t*, size_t) { return false; }
static bool pcesOtaOnLoginResult(const ContactInfo&, bool, uint8_t) { return false; }
static bool pcesOtaOnCliReply(const ContactInfo&, const char*) { return false; }
static void pcesOtaOnTxDone(uint8_t, bool) {}
static bool pcesOtaGuardsRepeater(const uint8_t*) { return false; }

#endif
