#include "PcesOtaSender.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>

namespace pces_ota {

namespace {

// Pacing (sender spec, section 6). A stock relay forwards a direct packet after up to
// TXDELAY_SLOTS x airtime x direct.txdelay (0.3, kept here in tenths).
const uint32_t TXDELAY_SLOTS = 5;
const uint32_t DIRECT_TXDELAY_TENTHS = 3;
const uint32_t SPACING_MAX_TRANSMITTERS = 3;
const uint32_t SPACING_FACTOR = 2;
const uint32_t ANSWER_TURNAROUND_MS = 300;
const uint32_t ANSWER_MARGIN_MS = 3000;
// The answer timer starts when the request leaves the radio. Should the radio not report that,
// the timer starts this long after the request was queued.
const uint32_t TX_DONE_WAIT_MS = 10000;

// Airtime estimate of an encrypted packet: payload plus the 4-byte timestamp rounded up to the
// cipher block, plus about 16 bytes of header, hashes and MAC, plus the path.
const uint32_t TIMESTAMP_LEN = 4;
const uint32_t CIPHER_BLOCK = 16;
const uint32_t PACKET_OVERHEAD = 16;

// A login: the timestamp and up to 15 characters of password.
const uint32_t LOGIN_REQUEST_LEN = 4 + 15;
// A first login's answer floods back once: give it longer.
const uint32_t FLOOD_ANSWER_EXTRA_MS = 20000;
// Commsol waits about this long after the login answer before its PATH packet.
const uint32_t SEED_DELAY_MS = 5000;
// A PATH packet carrying the reverse route: no request payload to speak of.
const uint32_t PATH_PACKET_LEN = 4;
// A CLI command, and the extra time the repeater may take to run it.
const uint32_t CLI_REQUEST_LEN = 20;
const uint32_t CLI_EXTRA_MS = 8000;
// `ota install` checks every staged block and, on ESP32, decodes and hashes the whole image before
// it answers: about 8 s on a Station G3 or Heltec V3 (24 s on a V3 before PCES v1.1.5, at 80 MHz).
const uint32_t INSTALL_RUN_MS = 30000;

// Answer lengths after the tag.
const uint32_t ANSWER_HEADER = 3;
const uint32_t INFO_ANSWER_LEN = 45;
const uint32_t MANIFEST_ANSWER_LEN = 3;
const uint32_t LEAVES_ANSWER_LEN = 5;
const uint32_t DATA_ANSWER_LEN = 9;
const uint32_t STATUS_ANSWER_FIXED = 13;
const uint32_t ABORT_ANSWER_LEN = 3;

// Stop rules (section 5).
const uint8_t QUIET_WINDOWS_LIMIT = 3;
const uint32_t QUIET_WAIT_S = 30 * 60;
const uint32_t NO_ANSWER_LIMIT_S = 24 * 60 * 60;
const uint8_t SEND_FAILURE_LIMIT = 10;
const uint8_t ABORT_TRIES = 3;

// Transmissions of our own wait from this long before a window.
const uint32_t HOLD_LEAD_MS = 2000;

// The clock: anything before 2025-01-01 is not a set clock. A clock this far behind the last
// timestamp sent to the repeater is wrong, not merely a burst running ahead.
const uint32_t CLOCK_SET_MIN_UNIX = 1735689600;
const uint32_t CLOCK_BEHIND_LIMIT_S = 3600;

// The install (section 7): the operator's steps, paced by these gaps instead of the budget.
const uint32_t INSTALL_GAP_MS = 30000;
// The operator's abort isn't held to the budget either: its login and ABORT tries are this far apart.
const uint32_t ABORT_GAP_MS = 30000;
const uint32_t INSTALL_REBOOT_WAIT_MS = 120000;
const uint8_t INSTALL_TRIES = 3;

// The confirming logins (see confirmTryOffsetS): the first this long after the OK, the next
// CONFIRM_FAST_TRIES - 1 a minute apart, the rest 5 minutes apart, and none after the hour.
const uint32_t CONFIRM_FIRST_DELAY_S = 90;
const uint8_t CONFIRM_FAST_TRIES = 5;
const uint32_t CONFIRM_FAST_GAP_S = 60;
const uint32_t CONFIRM_SLOW_GAP_S = 300;
const uint32_t CONFIRM_LIMIT_S = 3600;

// Setting the repeater's clock after the install: this many tries, a minute apart.
const uint8_t TIME_TRIES = 3;
const uint32_t TIME_RETRY_MS = 60000;

const uint32_t MS_PER_S = 1000;
const uint32_t S_PER_HOUR = 3600;

const uint8_t LS_SEED_FIRST = 0;
const uint8_t LS_LOGIN = 1;
const uint8_t LS_WAIT_ANSWER = 2;
const uint8_t LS_WAIT_SEED = 3;

uint16_t readU16(const uint8_t* p) {
  uint16_t v = p[0];
  v |= (uint16_t)(p[1] << 8);
  return v;
}

uint32_t readU32(const uint8_t* p) {
  uint32_t v = p[0];
  v |= (uint32_t)p[1] << 8;
  v |= (uint32_t)p[2] << 16;
  v |= (uint32_t)p[3] << 24;
  return v;
}

void writeU16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}

// True when a comes at or after b on the wrapping millisecond clock.
bool reached(uint32_t a, uint32_t b) {
  return (int32_t)(a - b) >= 0;
}

bool startsWith(const char* text, const char* prefix) {
  return strncmp(text, prefix, strlen(prefix)) == 0;
}

bool validBudget(uint8_t w) {
  if (w < 1 || w > 60) {
    return false;
  }
  return (60 % w) == 0;
}

}  // namespace

bool routeValid(const OtaRoute& r) {
  if (r.hash_size < 1 || r.hash_size > 3) {
    return false;
  }
  return (uint32_t)r.hops * r.hash_size <= MAX_ROUTE_BYTES;
}

bool routeEqual(const OtaRoute& a, const OtaRoute& b) {
  if (a.hops != b.hops) {
    return false;
  }
  if (a.hash_size != b.hash_size) {
    return false;
  }
  return memcmp(a.path, b.path, (size_t)a.hops * a.hash_size) == 0;
}

// A route as hex hops for the log, "direct" for none.
static void routeText(const OtaRoute& r, char* out, size_t cap) {
  if (r.hops == 0) {
    snprintf(out, cap, "direct");
    return;
  }
  size_t used = 0;
  out[0] = 0;
  for (uint8_t h = 0; h < r.hops && used + 2 * r.hash_size + 2 < cap; h++) {
    if (h > 0) {
      out[used] = ' ';
      used++;
    }
    for (uint8_t b = 0; b < r.hash_size; b++) {
      snprintf(&out[used], cap - used, "%02X", r.path[h * r.hash_size + b]);
      used += 2;
    }
  }
}

static const char* opName(uint8_t op) {
  switch (op) {
    case 0x00: return "INFO";
    case 0x01: return "MANIFEST";
    case 0x02: return "LEAVES";
    case 0x03: return "DATA";
    case 0x04: return "STATUS";
    case 0x05: return "ABORT";
  }
  return "?";
}

// The phase that sends windows of this op.
static OtaPhase phaseForOp(uint8_t op) {
  switch (op) {
    case 0x00: return PH_INFO;
    case 0x01: return PH_MANIFEST;
    case 0x02: return PH_LEAVES;
    case 0x03: return PH_DATA;
    case 0x04: return PH_STATUS;
    case 0x05: return PH_ABORT;
  }
  return PH_NONE;
}

uint32_t confirmTryOffsetS(uint8_t index) {
  if (index < CONFIRM_FAST_TRIES) {
    return CONFIRM_FIRST_DELAY_S + CONFIRM_FAST_GAP_S * index;
  }
  uint32_t fast_end = CONFIRM_FIRST_DELAY_S + CONFIRM_FAST_GAP_S * (CONFIRM_FAST_TRIES - 1);
  return fast_end + CONFIRM_SLOW_GAP_S * (index - (CONFIRM_FAST_TRIES - 1));
}

bool installedVersionDiffers(const OtaSenderState& st) {
  // Only PCES version numbers have a text to compare with (see formatFwVersion).
  bool pces_layout = (st.fw_version >> 28) != 0;
  if (!pces_layout || st.installed_version[0] == '\0') {
    return false;
  }
  char expected[40];
  formatFwVersion(st.fw_version, expected, sizeof(expected));
  size_t n = strlen(expected);
  if (strncmp(st.installed_version, expected, n) != 0) {
    return true;
  }
  // "v1.18.0-pces_v1.1.1" must not pass for "v1.18.0-pces_v1.1.10".
  char next = st.installed_version[n];
  bool longer_number = (next >= '0' && next <= '9') || next == '.';
  return longer_number;
}

const char* phaseText(OtaPhase p) {
  switch (p) {
    case PH_NONE: return "No session";
    case PH_LOGIN: return "Logging in";
    case PH_INFO: return "Asking INFO";
    case PH_MANIFEST: return "Sending the manifest";
    case PH_LEAVES: return "Sending the leaves";
    case PH_STATUS: return "Asking which blocks are there";
    case PH_DATA: return "Sending blocks";
    case PH_QUIET_WAIT: return "No answers: resting 30 min";
    case PH_ROUTE: return "Choosing a fresh route";
    case PH_COMPLETE: return "Staged and checked: ready to install";
    case PH_INSTALL: return "Installing";
    case PH_INSTALLED: return "Installed";
    case PH_ABORT: return "Aborting";
    case PH_STOPPED: return "Stopped";
  }
  return "?";
}

const char* stopText(StopReason r) {
  switch (r) {
    case STOP_NONE: return "";
    case STOP_FLOOD: return "A send went out as a flood. Stopped at once.";
    case STOP_NO_ROUTE: return "No route stored for the repeater: a send would flood.";
    case STOP_ROUTE_REPLACED: return "The route to the repeater changed and could not be set back.";
    case STOP_SEND_FAILING: return "Sends keep failing on this radio.";
    case STOP_LOGIN_REFUSED: return "The repeater refused the admin login (password?).";
    case STOP_NOT_ADMIN: return "Logged in as guest, not admin: no OTA answers.";
    case STOP_IMAGE_UNREADABLE: return "The repeater can't read its running image; a delta can't apply.";
    case STOP_WRONG_TARGET: return "The file is for another target.";
    case STOP_WRONG_BASE: return "The delta was made from another image than the one running.";
    case STOP_OTHER_STAGED: return "Another firmware is staged on the repeater: abort it first.";
    case STOP_REPEATER_FAILED: return "The repeater's staged data is bad: abort and start again.";
    case STOP_BAD_MANIFEST: return "The repeater refused the manifest (board, target, base or codec).";
    case STOP_NO_FIT: return "The file doesn't fit the repeater's staging space.";
    case STOP_REPEATER_IO: return "The repeater could not write to its staging store.";
    case STOP_PROTOCOL: return "The repeater answered something unexpected.";
    case STOP_NO_ANSWER_24H: return "No answer for 24 hours.";
    case STOP_CLOCK_NOT_SET: return "The clock is not set: requests need real timestamps.";
    case STOP_CLOCK_BEHIND: return "The clock is behind the last request sent to this repeater.";
    case STOP_TIMESTAMP: return "A request went out without a newer timestamp.";
    case STOP_FILE_READ: return "The .mota file could not be read.";
    case STOP_ABORTED: return "Aborted: the repeater dropped the staged firmware.";
    case STOP_ABORT_UNANSWERED: return "Abort sent, never confirmed: use `ota abort` at the repeater.";
    case STOP_INSTALL_REFUSED: return "The repeater refused the install.";
    case STOP_INSTALL_UNANSWERED: return "No answer after the install: check the repeater.";
    case STOP_CONFIRM_UNANSWERED:
      return "No admin login was answered in the hour after the install. An ESP32 repeater goes back "
             "to its old image then, unless it confirmed itself (PCES v1.1.8 and later): check "
             "`ota status` on it.";
  }
  return "?";
}

OtaSender::OtaSender(OtaSenderIo& io)
    : _io(io),
      _have_session(false),
      _paused(true),
      _logged_in(false),
      _after_login(PH_INFO),
      _abort_requested(false),
      _present(NULL),
      _present_count(0),
      _leaves_confirmed(0),
      _cur_block(0),
      _cur_held(0),
      _probe_next(false),
      _status_done(NULL),
      _status_ranges(0),
      _abort_tries(0),
      _send_failures(0),
      _next_window_ms(0),
      _install_wait_until_ms(0),
      _cli_seq(0),
      _cli_run_ms(CLI_EXTRA_MS),
      _install_tries(0),
      _confirm_login(false) {
  memset(&_st, 0, sizeof(_st));
  memset(&_file, 0, sizeof(_file));
  memset(&_info_seen, 0, sizeof(_info_seen));
  memset(&_win, 0, sizeof(_win));
  _cli_prefix[0] = 0;
  _cli_reply[0] = 0;
}

OtaSender::~OtaSender() {
  freeBitmaps();
}

void OtaSender::freeBitmaps() {
  free(_present);
  _present = NULL;
  free(_status_done);
  _status_done = NULL;
}

bool OtaSender::allocBitmaps() {
  freeBitmaps();
  uint32_t bytes = (_file.block_count + 7) / 8;
  _present = (uint8_t*)calloc(bytes, 1);
  _status_ranges = (_file.block_count + STATUS_BLOCKS_PER_REQUEST - 1) / STATUS_BLOCKS_PER_REQUEST;
  _status_done = (uint8_t*)calloc(_status_ranges, 1);
  if (_present == NULL || _status_done == NULL) {
    freeBitmaps();
    return false;
  }
  return true;
}

void OtaSender::resetRam() {
  _logged_in = false;
  _abort_requested = false;
  _present_count = 0;
  _leaves_confirmed = 0;
  _cur_block = 0;
  _cur_held = 0;
  _probe_next = false;
  _abort_tries = 0;
  _send_failures = 0;
  _next_window_ms = _io.nowMs();
  memset(&_win, 0, sizeof(_win));
  memset(&_info_seen, 0, sizeof(_info_seen));
}

bool OtaSender::startNew(const MotaInfo& info, const char* file_name, const uint8_t repeater_pub[32],
                         const OtaRoute& route, uint8_t windows_per_hour) {
  if (!routeValid(route)) {
    return false;
  }
  _file = info;
  if (!allocBitmaps()) {
    return false;
  }
  memset(&_st, 0, sizeof(_st));
  _st.version = STATE_VERSION;
  _st.phase = PH_LOGIN;
  _st.stop_reason = STOP_NONE;
  _st.windows_per_hour = DEFAULT_WINDOWS_PER_HOUR;
  if (validBudget(windows_per_hour)) {
    _st.windows_per_hour = windows_per_hour;
  }
  memcpy(_st.repeater_pub, repeater_pub, 32);
  snprintf(_st.file_name, FILE_NAME_LEN, "%s", file_name);
  memcpy(_st.mid, info.mid, MOTA_MID_LEN);
  _st.file_len = info.total;
  _st.fw_version = info.fw_version;
  _st.block_count = (uint16_t)info.block_count;
  _st.route = route;
  uint32_t now_unix = _io.unixNow();
  _st.session_start_unix = now_unix;
  _st.last_answer_unix = now_unix;
  _have_session = true;
  _paused = true;
  _after_login = PH_INFO;
  resetRam();
  char rt[48];
  routeText(route, rt, sizeof(rt));
  logEvent("start", "file %s; %u blocks; route %s; %u windows per hour", _st.file_name,
           (unsigned)_st.block_count, rt, (unsigned)_st.windows_per_hour);
  save();
  return true;
}

bool OtaSender::load(const OtaSenderState& saved, const MotaInfo& info) {
  if (saved.version != STATE_VERSION) {
    return false;
  }
  if (memcmp(saved.mid, info.mid, MOTA_MID_LEN) != 0) {
    return false;
  }
  if (saved.file_len != info.total) {
    return false;
  }
  if (!routeValid(saved.route)) {
    return false;
  }
  _file = info;
  if (!allocBitmaps()) {
    return false;
  }
  _st = saved;
  _have_session = true;
  _paused = true;
  resetRam();

  // The budget counts from the last window before the restart. Its time was kept in whole
  // seconds, so one more second covers the part the clock rounded away.
  uint32_t now_unix = _io.unixNow();
  uint32_t interval_s = windowIntervalMs() / MS_PER_S + 1;
  if (_st.last_window_unix != 0 && now_unix < _st.last_window_unix + interval_s) {
    uint32_t wait_s = _st.last_window_unix + interval_s - now_unix;
    _next_window_ms = _io.nowMs() + wait_s * MS_PER_S;
  }
  logEvent("loaded", "file %s; %s; last timestamp %lu", _st.file_name, phaseText((OtaPhase)_st.phase),
           (unsigned long)_st.last_ts);
  return true;
}

void OtaSender::logEvent(const char* event, const char* fmt, ...) {
  char detail[240];
  va_list args;
  va_start(args, fmt);
  vsnprintf(detail, sizeof(detail), fmt, args);
  va_end(args);
  _io.logLine(event, detail);
}

void OtaSender::save() {
  if (_have_session) {
    _io.saveState(_st);
  }
}

void OtaSender::setPhase(OtaPhase p) {
  if (_st.phase != p) {
    logEvent("phase", "%s", phaseText(p));
  }
  _st.phase = p;
  save();
}

void OtaSender::stop(StopReason r) {
  logEvent("stop", "%s", stopText(r));
  _st.stop_reason = r;
  _win.open = false;
  _abort_requested = false;
  setPhase(PH_STOPPED);
}

bool OtaSender::active() const {
  if (!_have_session) {
    return false;
  }
  OtaPhase p = (OtaPhase)_st.phase;
  if (p == PH_NONE || p == PH_STOPPED || p == PH_INSTALLED) {
    return false;
  }
  return true;
}

void OtaSender::resume() {
  if (!_have_session) {
    return;
  }
  OtaPhase p = (OtaPhase)_st.phase;
  if (p == PH_STOPPED || p == PH_INSTALLED || p == PH_NONE) {
    return;
  }
  _paused = false;
  logEvent("resume", "%s", phaseText(p));
  if (p == PH_COMPLETE) {
    return;   // nothing goes on air until the operator confirms the install
  }
  if (_st.install_step != INS_NONE) {
    resumeInstall();
    return;
  }
  if (p == PH_QUIET_WAIT) {
    return;
  }
  // Every other phase: log in again (seeding the route back), then INFO tells where it stands.
  if (p == PH_ABORT) {
    beginLogin(PH_ABORT);
  } else {
    beginLogin(PH_INFO);
  }
}

// The install had begun when the session was paused or the sender restarted. Before the install
// was confirmed: the confirming logins go on, counted from the OK as before. After it: log in
// again, then the clock and `ver` (or what was left of them). Before any OK: log in, then
// `ota install` again (an earlier install that ran answers "nothing complete staged").
void OtaSender::resumeInstall() {
  InstallStep step = (InstallStep)_st.install_step;
  bool confirming = step == INS_CONFIRM_WAIT || step == INS_CONFIRM_LOGIN;
  if (_st.install_ok_seen && !_st.confirmed) {
    if (confirming && _st.confirm_start_unix != 0) {
      _st.install_step = INS_CONFIRM_WAIT;
      setPhase(PH_INSTALL);
    } else {
      startConfirm(_io.unixNow());
    }
    return;
  }
  if (_st.confirmed) {
    bool clock_done = _st.clock_result != CLOCK_NOT_TRIED;
    if (clock_done) {
      startInstallLogin(INS_SEND_VER);
    } else {
      startInstallLogin(INS_SEND_TIME);
    }
    return;
  }
  startInstallLogin(INS_SEND);
}

void OtaSender::pause() {
  if (!_have_session) {
    return;
  }
  _paused = true;
  _win.open = false;
  _logged_in = false;
  logEvent("pause", "%s", phaseText((OtaPhase)_st.phase));
  save();
}

void OtaSender::abort() {
  if (!_have_session) {
    return;
  }
  if ((OtaPhase)_st.phase == PH_INSTALL || (OtaPhase)_st.phase == PH_INSTALLED) {
    return;
  }
  _paused = false;
  logEvent("abort", "asked in %s", phaseText((OtaPhase)_st.phase));
  _abort_requested = true;
  _abort_tries = 0;
  _st.stop_reason = STOP_NONE;
  // The operator's abort doesn't wait for the budget.
  _next_window_ms = _io.nowMs();
  if (!_win.open) {
    if (_logged_in) {
      setPhase(PH_ABORT);
    } else {
      beginLogin(PH_ABORT);
    }
  }
}

void OtaSender::confirmInstall() {
  if (!_have_session || (OtaPhase)_st.phase != PH_COMPLETE) {
    return;
  }
  _paused = false;
  _st.install_step = INS_SEND;
  _st.install_next = INS_NONE;
  _st.install_sends = 0;
  _st.install_ok_seen = 0;
  _st.confirm_start_unix = 0;
  _st.confirm_tries = 0;
  _st.confirmed = 0;
  _st.time_tries = 0;
  _st.clock_result = CLOCK_NOT_TRIED;
  _install_tries = 0;
  _next_window_ms = _io.nowMs();
  logEvent("install", "confirmed by the operator");
  setPhase(PH_INSTALL);
}

void OtaSender::setWindowsPerHour(uint8_t windows_per_hour) {
  if (!validBudget(windows_per_hour)) {
    return;
  }
  _st.windows_per_hour = windows_per_hour;
  logEvent("budget", "%u windows per hour", (unsigned)windows_per_hour);
  save();
}

void OtaSender::setRoute(const OtaRoute& route) {
  if (!routeValid(route)) {
    return;
  }
  _st.route = route;
  _logged_in = false;
  char rt[48];
  routeText(route, rt, sizeof(rt));
  logEvent("route", "set to %s", rt);
  save();
}

uint32_t OtaSender::windowIntervalMs() const {
  uint32_t w = _st.windows_per_hour;
  if (!validBudget((uint8_t)w)) {
    w = DEFAULT_WINDOWS_PER_HOUR;
  }
  return S_PER_HOUR / w * MS_PER_S;
}

uint32_t OtaSender::relays() const {
  return _st.route.hops;
}

uint32_t OtaSender::packetLen(uint32_t payload_len) const {
  uint32_t ciphered = TIMESTAMP_LEN + payload_len;
  ciphered = (ciphered + CIPHER_BLOCK - 1) / CIPHER_BLOCK * CIPHER_BLOCK;
  uint32_t path_bytes = (uint32_t)_st.route.hops * _st.route.hash_size;
  return ciphered + PACKET_OVERHEAD + path_bytes;
}

uint32_t OtaSender::hopMs(uint32_t payload_len) {
  uint32_t airtime = _io.airtimeMs(packetLen(payload_len));
  uint32_t relay_delay = airtime * TXDELAY_SLOTS * DIRECT_TXDELAY_TENTHS / 10;
  return airtime + relay_delay;
}

uint32_t OtaSender::requestSpacingMs(uint32_t request_len) {
  uint32_t transmitters = relays() + 1;
  if (transmitters > SPACING_MAX_TRANSMITTERS) {
    transmitters = SPACING_MAX_TRANSMITTERS;
  }
  return transmitters * hopMs(request_len) * SPACING_FACTOR;
}

uint32_t OtaSender::answerTimeoutMs(uint32_t request_len) {
  uint32_t legs = relays() + 1;
  uint32_t out = legs * hopMs(request_len);
  // The largest answer, whatever was asked: an answer's size isn't always the op's own.
  uint32_t back = legs * hopMs(MAX_ANSWER_LEN);
  return out + ANSWER_TURNAROUND_MS + back + ANSWER_MARGIN_MS;
}

// The login's timeout. A first login's answer floods back: it gets longer.
uint32_t OtaSender::loginTimeoutMs() {
  uint32_t timeout = answerTimeoutMs(LOGIN_REQUEST_LEN);
  if (!_st.logged_in_before) {
    timeout += FLOOD_ANSWER_EXTRA_MS;
  }
  return timeout;
}

// A CLI command's timeout: the repeater may take a while to run it.
uint32_t OtaSender::cliTimeoutMs() {
  return answerTimeoutMs(CLI_REQUEST_LEN) + _cli_run_ms;
}

uint32_t OtaSender::secondsToNextWindow() {
  if (_win.open) {
    return 0;
  }
  uint32_t now = _io.nowMs();
  if (reached(now, _next_window_ms)) {
    return 0;
  }
  return (_next_window_ms - now + MS_PER_S - 1) / MS_PER_S;
}

bool OtaSender::holdActive() {
  if (!_have_session || _paused || !active()) {
    return false;
  }
  if (_win.open) {
    return true;
  }
  OtaPhase p = (OtaPhase)_st.phase;
  if (p == PH_QUIET_WAIT || p == PH_COMPLETE || p == PH_ROUTE) {
    return false;
  }
  uint32_t now = _io.nowMs();
  return reached(now + HOLD_LEAD_MS, _next_window_ms);
}

// ---- timestamps, clock and route --------------------------------------------------------------

void OtaSender::recordTimestamp(uint32_t ts) {
  if (ts > _st.last_ts) {
    _st.last_ts = ts;
  }
}

bool OtaSender::checkClockAndRoute() {
  uint32_t now_unix = _io.unixNow();
  if (now_unix < CLOCK_SET_MIN_UNIX) {
    stop(STOP_CLOCK_NOT_SET);
    return false;
  }
  if (now_unix <= _st.last_ts) {
    // The stack stamps a request with the clock (or one more than its last stamp). After a restart
    // that is the clock alone, so it must be past the last timestamp the repeater saw.
    if (_st.last_ts - now_unix > CLOCK_BEHIND_LIMIT_S) {
      stop(STOP_CLOCK_BEHIND);
      return false;
    }
    _next_window_ms = _io.nowMs() + (_st.last_ts - now_unix + 1) * MS_PER_S;
    logEvent("clock_wait", "clock %lu not past the last timestamp %lu", (unsigned long)now_unix,
             (unsigned long)_st.last_ts);
    return false;
  }
  if (!_io.routeIs(_st.route)) {
    if (!_io.setRoute(_st.route) || !_io.routeIs(_st.route)) {
      stop(STOP_ROUTE_REPLACED);
      return false;
    }
    logEvent("route", "the stored route had changed: set back to P");
  }
  return true;
}

bool OtaSender::windowDue() {
  return reached(_io.nowMs(), _next_window_ms);
}

void OtaSender::scheduleNextWindow() {
  if (_abort_requested) {
    _next_window_ms = _io.nowMs() + ABORT_GAP_MS;
    return;
  }
  _next_window_ms = _io.nowMs() + windowIntervalMs();
}

// A send's outcome: false when the window can't go on.
bool OtaSender::handleSendResult(SendResult r) {
  if (r == SEND_DIRECT) {
    _send_failures = 0;
    return true;
  }
  if (r == SEND_FLOOD) {
    stop(STOP_FLOOD);
    return false;
  }
  if (r == SEND_NO_ROUTE) {
    stop(STOP_NO_ROUTE);
    return false;
  }
  _send_failures++;
  logEvent("send_failed", "local send failure %u in a row", (unsigned)_send_failures);
  if (_send_failures >= SEND_FAILURE_LIMIT) {
    stop(STOP_SEND_FAILING);
  }
  return false;
}

void OtaSender::noteAnswer() {
  _st.quiet_windows = 0;
  _st.last_answer_unix = _io.unixNow();
  // Counted once per window, so it compares with windows_sent: a window can hold several answered
  // requests (MANIFEST's two halves).
  if (!_win.any_answer) {
    _st.answers++;
  }
  _win.any_answer = true;
}

// An abort try (its login or the ABORT itself) went unanswered: no quiet rest, just the next try
// after the short gap, and a stop after the last one.
void OtaSender::noteAbortUnanswered() {
  _abort_tries++;
  logEvent("no_answer", "abort try %u of %u", (unsigned)_abort_tries, (unsigned)ABORT_TRIES);
  if (_abort_tries >= ABORT_TRIES) {
    stop(STOP_ABORT_UNANSWERED);
    return;
  }
  _next_window_ms = _io.nowMs() + ABORT_GAP_MS;
}

void OtaSender::noteQuietWindow() {
  _st.quiet_windows++;
  logEvent("no_answer", "%u windows in a row without an answer", (unsigned)_st.quiet_windows);
  if (_st.quiet_windows < QUIET_WINDOWS_LIMIT) {
    return;
  }
  // Three windows in a row without any answer: rest, then a fresh route and a new login.
  _st.quiet_windows = 0;
  _st.quiet_until_unix = _io.unixNow() + QUIET_WAIT_S;
  _logged_in = false;
  _probe_next = false;
  setPhase(PH_QUIET_WAIT);
}

// ---- windows ------------------------------------------------------------------------------------

void OtaSender::openWindow(WindowKind kind, uint8_t op) {
  memset(&_win, 0, sizeof(_win));
  _win.open = true;
  _win.kind = kind;
  _win.op = op;
  _win.next_send_ms = _io.nowMs();
  _st.last_window_unix = _io.unixNow();
  _st.windows_sent++;
  scheduleNextWindow();
}

void OtaSender::addRequestHeader(Request& r, uint8_t op, bool zero_mid) {
  r.data[0] = REQ_TYPE_OTA;
  r.data[1] = op;
  if (zero_mid) {
    memset(&r.data[2], 0, MOTA_MID_LEN);
  } else {
    memcpy(&r.data[2], _file.mid, MOTA_MID_LEN);
  }
  r.len = 2 + MOTA_MID_LEN;
  r.answer_len = 0;
  r.sent = false;
  r.answered = false;
  r.tag = 0;
}

void OtaSender::planInfo() {
  openWindow(WK_REQUESTS, OP_INFO);
  Request& r = _win.req[0];
  addRequestHeader(r, OP_INFO, true);
  r.answer_len = INFO_ANSWER_LEN;
  _win.count = 1;
}

void OtaSender::planManifest() {
  openWindow(WK_REQUESTS, OP_MANIFEST);
  for (uint32_t f = 0; f < MANIFEST_FRAGMENTS; f++) {
    Request& r = _win.req[f];
    addRequestHeader(r, OP_MANIFEST, false);
    uint32_t offset = f * FRAGMENT_LEN;
    uint32_t len = MOTA_MANIFEST_LEN - offset;
    if (len > FRAGMENT_LEN) {
      len = FRAGMENT_LEN;
    }
    r.data[r.len] = (uint8_t)f;
    r.data[r.len + 1] = (uint8_t)MANIFEST_FRAGMENTS;
    memcpy(&r.data[r.len + 2], &_file.manifest[offset], len);
    r.len = (uint8_t)(r.len + 2 + len);
    r.answer_len = MANIFEST_ANSWER_LEN;
  }
  _win.count = MANIFEST_FRAGMENTS;
}

void OtaSender::planLeaves() {
  openWindow(WK_REQUESTS, OP_LEAVES);
  uint32_t first = _leaves_confirmed;
  uint8_t count = 0;
  while (count < MAX_REQUESTS_PER_WINDOW && first < _file.block_count) {
    uint32_t n = _file.block_count - first;
    if (n > LEAVES_PER_REQUEST) {
      n = LEAVES_PER_REQUEST;
    }
    Request& r = _win.req[count];
    addRequestHeader(r, OP_LEAVES, false);
    writeU16(&r.data[r.len], (uint16_t)first);
    r.data[r.len + 2] = (uint8_t)n;
    uint32_t offset = _file.leaves_offset + first * MOTA_LEAF_LEN;
    if (!_io.readFile(offset, &r.data[r.len + 3], n * MOTA_LEAF_LEN)) {
      stop(STOP_FILE_READ);
      return;
    }
    r.len = (uint8_t)(r.len + 3 + n * MOTA_LEAF_LEN);
    first += n;
    count++;
  }
  // The last request asks for the answer.
  Request& last = _win.req[count - 1];
  last.data[2 + MOTA_MID_LEN + 2] |= ANSWER_WANTED;
  last.answer_len = LEAVES_ANSWER_LEN;
  _win.count = count;
}

void OtaSender::planStatus() {
  openWindow(WK_REQUESTS, OP_STATUS);
  uint8_t count = 0;
  for (uint32_t k = 0; k < _status_ranges && count < MAX_REQUESTS_PER_WINDOW; k++) {
    if (_status_done[k]) {
      continue;
    }
    Request& r = _win.req[count];
    addRequestHeader(r, OP_STATUS, false);
    uint32_t from = k * STATUS_BLOCKS_PER_REQUEST;
    writeU16(&r.data[r.len], (uint16_t)from);
    r.len = (uint8_t)(r.len + 2);
    uint32_t bits = _file.block_count - from;
    if (bits > STATUS_BLOCKS_PER_REQUEST) {
      bits = STATUS_BLOCKS_PER_REQUEST;
    }
    r.answer_len = (uint8_t)(STATUS_ANSWER_FIXED + (bits + 7) / 8);
    count++;
  }
  _win.count = count;
}

void OtaSender::planData() {
  if (_cur_block >= _file.block_count || (_present != NULL && (_present[_cur_block >> 3] >> (_cur_block & 7)) & 1)) {
    _cur_block = nextMissingBlock(0);
    _cur_held = 0;
    _probe_next = false;
  }
  if (_cur_block >= _file.block_count) {
    setPhase(PH_INFO);   // nothing missing as far as we know: the repeater says whether it's complete
    return;
  }
  openWindow(WK_REQUESTS, OP_DATA);
  uint32_t block = _cur_block;
  uint32_t frags = _file.fragCount(block);
  uint32_t block_len = _file.blockLen(block);
  uint32_t block_offset = _file.payload_offset + block * _file.block_size;

  // The fragments to send: one probe (the block's last) after a window without an answer, else
  // every fragment not yet held, starting at block mod fragments and wrapping.
  uint8_t order[MAX_REQUESTS_PER_WINDOW];
  uint8_t n = 0;
  if (_probe_next) {
    order[n] = (uint8_t)(frags - 1);
    n++;
  } else {
    uint32_t start = block % frags;
    for (uint32_t k = 0; k < frags; k++) {
      uint32_t f = (start + k) % frags;
      bool held = ((_cur_held >> f) & 1) != 0;
      if (!held) {
        order[n] = (uint8_t)f;
        n++;
      }
    }
    if (n == 0) {
      // Everything held but not yet written: ask with the last fragment.
      order[n] = (uint8_t)(frags - 1);
      n++;
    }
  }

  for (uint8_t i = 0; i < n; i++) {
    uint32_t f = order[i];
    Request& r = _win.req[i];
    addRequestHeader(r, OP_DATA, false);
    uint32_t offset = f * FRAGMENT_LEN;
    uint32_t len = block_len - offset;
    if (len > FRAGMENT_LEN) {
      len = FRAGMENT_LEN;
    }
    writeU16(&r.data[r.len], (uint16_t)block);
    r.data[r.len + 2] = (uint8_t)f;
    if (!_io.readFile(block_offset + offset, &r.data[r.len + 3], len)) {
      stop(STOP_FILE_READ);
      return;
    }
    r.len = (uint8_t)(r.len + 3 + len);
  }
  Request& last = _win.req[n - 1];
  last.data[2 + MOTA_MID_LEN + 2] |= ANSWER_WANTED;
  last.answer_len = DATA_ANSWER_LEN;
  _win.count = n;
}

void OtaSender::planAbort() {
  openWindow(WK_REQUESTS, OP_ABORT);
  Request& r = _win.req[0];
  addRequestHeader(r, OP_ABORT, false);
  r.answer_len = ABORT_ANSWER_LEN;
  _win.count = 1;
}

void OtaSender::planWindowForPhase() {
  OtaPhase p = (OtaPhase)_st.phase;
  if (_abort_requested && p != PH_LOGIN && p != PH_ABORT) {
    if (_logged_in) {
      setPhase(PH_ABORT);
    } else {
      beginLogin(PH_ABORT);
    }
    p = (OtaPhase)_st.phase;
  }
  switch (p) {
    case PH_LOGIN:
      openWindow(WK_LOGIN, 0);
      // A confirming login after the install is sent first, with reverse(P) after it (section 7).
      if (_st.logged_in_before && !_confirm_login) {
        _win.login_step = LS_SEED_FIRST;
      } else {
        _win.login_step = LS_LOGIN;
      }
      break;
    case PH_INFO:
      planInfo();
      break;
    case PH_MANIFEST:
      planManifest();
      break;
    case PH_LEAVES:
      planLeaves();
      break;
    case PH_STATUS:
      planStatus();
      break;
    case PH_DATA:
      planData();
      break;
    case PH_ABORT:
      planAbort();
      break;
    default:
      break;
  }
  logWindowPlan();
  save();
}

// One line per window of requests: what it carries.
void OtaSender::logWindowPlan() {
  if (!_win.open || _win.kind != WK_REQUESTS) {
    return;
  }
  if (_win.op == OP_DATA) {
    char frags[40];
    size_t used = 0;
    frags[0] = 0;
    for (uint8_t i = 0; i < _win.count && used + 4 < sizeof(frags); i++) {
      int n = snprintf(&frags[used], sizeof(frags) - used, "%s%u", i == 0 ? "" : " ",
                       (unsigned)(_win.req[i].data[2 + MOTA_MID_LEN + 2] & ~ANSWER_WANTED));
      used += (size_t)n;
    }
    logEvent("window", "#%lu DATA block %u; fragments %s%s", (unsigned long)_st.windows_sent,
             (unsigned)_cur_block, frags, _probe_next ? " (probe)" : "");
    return;
  }
  logEvent("window", "#%lu %s; %u request(s)", (unsigned long)_st.windows_sent, opName(_win.op),
           (unsigned)_win.count);
}

void OtaSender::beginLogin(OtaPhase after) {
  _after_login = after;
  _confirm_login = false;
  _logged_in = false;
  setPhase(PH_LOGIN);
}

// Sends the window's requests that are due, spaced so a relay can forward each before the next.
void OtaSender::sendDue() {
  uint32_t now = _io.nowMs();
  while (_win.open && _win.next < _win.count && reached(now, _win.next_send_ms)) {
    Request& r = _win.req[_win.next];
    uint32_t tag = 0;
    SendResult res = _io.sendRequest(r.data, r.len, tag);
    if (!handleSendResult(res)) {
      if (_win.open) {
        // A local failure: drop the window, try again at the next slot.
        _win.open = false;
        _next_window_ms = now + windowIntervalMs();
      }
      return;
    }
    if (tag <= _st.last_ts) {
      stop(STOP_TIMESTAMP);
      return;
    }
    recordTimestamp(tag);
    r.tag = tag;
    r.sent = true;
    r.queued_ms = now;
    r.tx_done = false;
    r.tx_done_ms = 0;
    logEvent("send", "%s %u/%u; %u bytes; ts %lu%s", opName(_win.op), (unsigned)(_win.next + 1),
             (unsigned)_win.count, (unsigned)r.len, (unsigned long)tag,
             r.answer_len > 0 ? "; answer wanted" : "");
    _win.next++;
    if (_win.next < _win.count) {
      _win.next_send_ms = now + requestSpacingMs(r.len);
    } else {
      // Every request is queued. The timeout counts from the last one's TX done (onTxDone);
      // until the radio reports it, this deadline allows for a slow start.
      _win.deadline_ms = now + TX_DONE_WAIT_MS + answerTimeoutMs(r.len);
    }
  }
}

void OtaSender::onTxDone(TxKind kind) {
  if (!_have_session) {
    return;
  }
  uint32_t now = _io.nowMs();
  if (kind == TX_REQUEST) {
    noteRequestTxDone(now);
    return;
  }
  if (kind == TX_LOGIN) {
    if (_win.kind != WK_LOGIN || _win.login_step != LS_WAIT_ANSWER || _win.tx_done) {
      return;
    }
    _win.tx_done = true;
    _win.tx_done_ms = now;
    logEvent("tx_done", "login; %lu ms after queueing", (unsigned long)(now - _win.queued_ms));
    if (_win.open && !_win.login_answered) {
      _win.deadline_ms = now + loginTimeoutMs();
    }
    return;
  }
  if (kind == TX_CLI) {
    if (_win.kind != WK_CLI || _win.tx_done) {
      return;
    }
    _win.tx_done = true;
    _win.tx_done_ms = now;
    logEvent("tx_done", "cli; %lu ms after queueing", (unsigned long)(now - _win.queued_ms));
    if (_win.open && !_win.cli_answered) {
      _win.deadline_ms = now + cliTimeoutMs();
    }
    return;
  }
  if (kind == TX_PATH) {
    logEvent("tx_done", "path seed");
  }
}

// The radio sends in order: the TX done is the oldest queued request's that hasn't had one. The
// last request's TX done starts the answer timer.
void OtaSender::noteRequestTxDone(uint32_t now) {
  if (_win.kind != WK_REQUESTS) {
    return;
  }
  for (uint8_t i = 0; i < _win.next; i++) {
    Request& r = _win.req[i];
    if (!r.sent || r.tx_done) {
      continue;
    }
    r.tx_done = true;
    r.tx_done_ms = now;
    logEvent("tx_done", "%s %u/%u; %lu ms after queueing", opName(_win.op), (unsigned)(i + 1),
             (unsigned)_win.count, (unsigned long)(now - r.queued_ms));
    bool last = i + 1 == _win.count;
    if (last && _win.open) {
      _win.deadline_ms = now + answerTimeoutMs(r.len);
    }
    return;
  }
}

bool OtaSender::onAnswer(uint32_t tag, const uint8_t* data, uint32_t len) {
  // The window's requests stay in _win after it closes, until the next window opens: an answer
  // that comes after the timeout still finds its request.
  if (!_have_session || _win.kind != WK_REQUESTS) {
    return false;
  }
  Request* match = NULL;
  for (uint8_t i = 0; i < _win.count; i++) {
    if (_win.req[i].sent && _win.req[i].tag == tag) {
      match = &_win.req[i];
    }
  }
  if (match == NULL) {
    return false;
  }
  if (match->answered) {
    logEvent("answer", "%s duplicate", opName(_win.op));
    return true;   // a duplicate
  }
  if (len < ANSWER_HEADER || data[0] != 1) {
    logEvent("answer", "%s not understood (%lu bytes)", opName(_win.op), (unsigned long)len);
    return true;   // ours, but not an answer this sender understands
  }
  match->answered = true;
  if (!_win.open) {
    useLateAnswer(match, data, len);
    save();
    return true;
  }
  logAnswer("answer", *match, data, len);
  noteAnswer();
  useAnswer(match, data, len);
  if (_win.open) {
    // Close early once every request that asked for an answer has one.
    bool all = _win.next >= _win.count;
    for (uint8_t i = 0; i < _win.count && all; i++) {
      if (_win.req[i].answer_len > 0 && !_win.req[i].answered) {
        all = false;
      }
    }
    if (all) {
      closeWindow();
    }
  }
  if (!_win.open) {
    save();
  }
  return true;
}

// What an answer tells: the next window is planned from it.
void OtaSender::useAnswer(Request* match, const uint8_t* data, uint32_t len) {
  // Each op's handler reads what it needs: the answer isn't kept.
  uint8_t status = data[1];
  uint8_t rstate = data[2];
  switch (_win.op) {
    case OP_INFO:
      afterInfo(data, len);
      _win.open = false;
      break;
    case OP_MANIFEST: {
      bool last = match == &_win.req[_win.count - 1];
      if (status != ST_OK) {
        // A refusal ends the window now.
        _win.deadline_ms = _io.nowMs();
        _win.next = _win.count;
        if (status == ST_BUSY) {
          setPhase(PH_INFO);
        } else if (status == ST_BAD_MANIFEST) {
          stop(STOP_BAD_MANIFEST);
        } else if (status == ST_NO_FIT) {
          stop(STOP_NO_FIT);
        } else if (status == ST_IO_ERROR) {
          stop(STOP_REPEATER_IO);
        } else {
          stop(STOP_PROTOCOL);
        }
        _win.open = false;
        break;
      }
      if (last) {
        if (rstate == RS_LEAVES) {
          _leaves_confirmed = 0;
          setPhase(PH_LEAVES);
        } else if (rstate == RS_RECEIVING) {
          setPhase(PH_STATUS);
        } else if (rstate == RS_COMPLETE) {
          setPhase(PH_INFO);
        }
        // The repeater has the whole manifest: the session has moved on, so the first half's
        // answer is no longer needed and the window ends now. State manifest after the last
        // fragment: the first was lost; the window again.
        if (rstate != RS_MANIFEST) {
          _win.open = false;
        }
      }
      break;
    }
    case OP_LEAVES: {
      if (len < LEAVES_ANSWER_LEN) {
        break;
      }
      uint32_t have = readU16(&data[3]);
      uint32_t first = _leaves_confirmed;
      uint32_t end = first;
      for (uint8_t i = 0; i < _win.count; i++) {
        end += _win.req[i].data[2 + MOTA_MID_LEN + 2] & 0x3F;
      }
      if (status == ST_BAD_LEAVES) {
        if (rstate == RS_FAILED) {
          stop(STOP_REPEATER_FAILED);
        } else {
          _leaves_confirmed = 0;
        }
      } else if (status == ST_BAD_STATE) {
        setPhase(PH_INFO);
      } else if (status == ST_NO_FIT) {
        stop(STOP_NO_FIT);
      } else if (status != ST_OK) {
        stop(STOP_PROTOCOL);
      } else if (rstate == RS_RECEIVING || rstate == RS_COMPLETE) {
        _leaves_confirmed = _file.block_count;
        memset(_status_done, 0, _status_ranges);
        setPhase(PH_STATUS);
      } else if (have < first) {
        _leaves_confirmed = 0;   // the repeater lost its leaves (a reboot): all again
      } else if (have >= end) {
        _leaves_confirmed = end;
      }
      // Short of the window: the window again from the first not confirmed.
      _win.open = false;
      break;
    }
    case OP_STATUS: {
      if (status == ST_BAD_STATE) {
        setPhase(PH_INFO);
        _win.open = false;
        break;
      }
      if (status != ST_OK || len < STATUS_ANSWER_FIXED) {
        stop(STOP_PROTOCOL);
        break;
      }
      uint32_t from = readU16(&data[7]);
      uint32_t bits = readU16(&data[9]);
      uint32_t range = from / STATUS_BLOCKS_PER_REQUEST;
      if (from % STATUS_BLOCKS_PER_REQUEST != 0 || range >= _status_ranges ||
          len < STATUS_ANSWER_FIXED + (bits + 7) / 8) {
        stop(STOP_PROTOCOL);
        break;
      }
      const uint8_t* bm = &data[STATUS_ANSWER_FIXED];
      for (uint32_t k = 0; k < bits && from + k < _file.block_count; k++) {
        uint32_t b = from + k;
        bool there = ((bm[k >> 3] >> (k & 7)) & 1) != 0;
        uint8_t mask = (uint8_t)(1u << (b & 7));
        if (there) {
          _present[b >> 3] |= mask;
        } else {
          _present[b >> 3] &= (uint8_t)~mask;
        }
      }
      _status_done[range] = 1;
      if (rstate == RS_COMPLETE) {
        _st.blocks_present = _st.block_count;
        setPhase(PH_COMPLETE);
        _win.open = false;
      }
      break;
    }
    case OP_DATA: {
      if (match != &_win.req[_win.count - 1]) {
        break;   // only the last fragment of a window asks for an answer
      }
      _probe_next = false;
      if (status == ST_BAD_REQUEST) {
        stop(STOP_PROTOCOL);
      } else if (status == ST_IO_ERROR) {
        stop(STOP_REPEATER_IO);
      } else if (status != ST_OK || len < DATA_ANSWER_LEN) {
        setPhase(PH_INFO);   // bad state (a reboot, an abort): INFO tells where it stands
      } else {
        handleDataAnswer(data, rstate);
      }
      _win.open = false;
      break;
    }
    case OP_ABORT:
      if (status == ST_OK) {
        stop(STOP_ABORTED);
      } else {
        stop(STOP_PROTOCOL);
      }
      _win.open = false;
      break;
    default:
      break;
  }
}

// An answer that came after its window timed out. It counts as an answer (the timeout wasn't a
// loss), and while the session is still where that window left it, the next window is planned
// from it.
void OtaSender::useLateAnswer(Request* match, const uint8_t* data, uint32_t len) {
  logAnswer("late_answer", *match, data, len);
  noteAnswer();
  OtaPhase p = (OtaPhase)_st.phase;
  OtaPhase window_phase = phaseForOp(_win.op);
  if (_paused || (p != window_phase && p != PH_QUIET_WAIT)) {
    logEvent("late_answer", "not used: the session has moved on (%s)", phaseText(p));
    return;
  }
  if (p == PH_QUIET_WAIT) {
    // The window counted as the last of the quiet ones: no rest after all, and the login holds.
    logEvent("late_answer", "the quiet rest is called off");
    _logged_in = true;
    setPhase(window_phase);
  }
  useAnswer(match, data, len);
  if (_win.op == OP_STATUS && (OtaPhase)_st.phase == PH_STATUS) {
    finishStatusRound();
  }
}

// "N ms after TX done, M ms after queueing": where an answer's time went. Without a TX done from
// the radio, only the time since queueing.
void OtaSender::delayText(uint32_t queued_ms, bool tx_done, uint32_t tx_done_ms, char* out, size_t size) {
  uint32_t now = _io.nowMs();
  unsigned long since_queued = (unsigned long)(now - queued_ms);
  if (tx_done) {
    unsigned long since_tx = (unsigned long)(now - tx_done_ms);
    snprintf(out, size, "%lu ms after TX done, %lu ms after queueing", since_tx, since_queued);
  } else {
    snprintf(out, size, "%lu ms after queueing (no TX done seen)", since_queued);
  }
}

// An answer's timing: its delays, and for a late one how far past the timeout it came.
void OtaSender::answerTiming(const Request& r, char* out, size_t size) {
  delayText(r.queued_ms, r.tx_done, r.tx_done_ms, out, size);
  if (_win.open) {
    return;
  }
  size_t used = strlen(out);
  unsigned long past = (unsigned long)(_io.nowMs() - _win.deadline_ms);
  snprintf(out + used, size - used, ", %lu ms past the timeout", past);
}

// One line per answer: the status, the repeater's state, its timing, and what the op reports.
void OtaSender::logAnswer(const char* event, const Request& r, const uint8_t* a, uint32_t len) {
  unsigned status = a[1];
  unsigned state = a[2];
  char timing[112];
  answerTiming(r, timing, sizeof(timing));
  if (_win.op == OP_INFO && len >= INFO_ANSWER_LEN) {
    logEvent(event, "INFO status %u state %u; %s; fw %08lx body %02x%02x%02x%02x%02x%02x%02x%02x; "
             "boot %u; staged %u/%u, leaves %u, drops %u",
             status, state, timing, (unsigned long)readU32(&a[8]), a[12], a[13], a[14], a[15], a[16],
             a[17], a[18], a[19], (unsigned)a[24], (unsigned)readU16(&a[30]), (unsigned)readU16(&a[32]),
             (unsigned)readU16(&a[34]), (unsigned)readU16(&a[36]));
    return;
  }
  if (_win.op == OP_DATA && len >= DATA_ANSWER_LEN) {
    logEvent(event, "DATA status %u state %u; %s; block %u held %02x written %u; %u present",
             status, state, timing, (unsigned)readU16(&a[3]), (unsigned)a[5], (unsigned)a[6],
             (unsigned)readU16(&a[7]));
    return;
  }
  if (_win.op == OP_LEAVES && len >= LEAVES_ANSWER_LEN) {
    logEvent(event, "LEAVES status %u state %u; %s; %u leaves received", status, state, timing,
             (unsigned)readU16(&a[3]));
    return;
  }
  if (_win.op == OP_STATUS && len >= STATUS_ANSWER_FIXED) {
    logEvent(event, "STATUS status %u state %u; %s; %u/%u present; bitmap from %u, %u bits; %u drops",
             status, state, timing, (unsigned)readU16(&a[3]), (unsigned)readU16(&a[5]),
             (unsigned)readU16(&a[7]), (unsigned)readU16(&a[9]), (unsigned)readU16(&a[11]));
    return;
  }
  logEvent(event, "%s status %u state %u; %s", opName(_win.op), status, state, timing);
}

void OtaSender::handleDataAnswer(const uint8_t* a, uint8_t rstate) {
  uint32_t block = readU16(&a[3]);
  uint8_t held = a[5];
  bool written = a[6] != 0 || held == 0xFF;
  uint32_t present = readU16(&a[7]);
  _st.blocks_present = (uint16_t)present;
  if (block != _cur_block) {
    memset(_status_done, 0, _status_ranges);
    setPhase(PH_STATUS);
    return;
  }
  if (written) {
    setPresent(block);
    _cur_held = 0;
    _cur_block = nextMissingBlock(block + 1);
  } else {
    _cur_held = held;
  }
  if (rstate == RS_COMPLETE) {
    setPhase(PH_COMPLETE);
  } else if (present != _present_count) {
    // The repeater counts differently: ask which blocks it has.
    memset(_status_done, 0, _status_ranges);
    setPhase(PH_STATUS);
  } else if (_present_count >= _file.block_count) {
    setPhase(PH_INFO);
  }
}

void OtaSender::setPresent(uint32_t block) {
  if (block >= _file.block_count) {
    return;
  }
  uint8_t mask = (uint8_t)(1u << (block & 7));
  if ((_present[block >> 3] & mask) == 0) {
    _present[block >> 3] |= mask;
    _present_count++;
  }
}

uint32_t OtaSender::nextMissingBlock(uint32_t from) const {
  for (uint32_t k = 0; k < _file.block_count; k++) {
    uint32_t b = (from + k) % _file.block_count;
    bool there = ((_present[b >> 3] >> (b & 7)) & 1) != 0;
    if (!there) {
      return b;
    }
  }
  return _file.block_count;
}

void OtaSender::afterInfo(const uint8_t* a, uint32_t len) {
  if (len < INFO_ANSWER_LEN || a[1] != ST_OK) {
    return;   // malformed: INFO again at the next window
  }
  OtaRepeaterInfo& in = _info_seen;
  in.known = true;
  in.state = a[2];
  in.valid = a[3] != 0;
  in.target_id = readU32(&a[4]);
  in.fw_version = readU32(&a[8]);
  memcpy(in.body_hash, &a[12], MOTA_BASE_HASH_LEN);
  in.body_len = readU32(&a[20]);
  in.boot_state = a[24];
  in.minutes_left = a[25];
  memcpy(in.mid, &a[26], MOTA_MID_LEN);
  in.present = readU16(&a[30]);
  in.count = readU16(&a[32]);
  in.leaves = readU16(&a[34]);
  in.drops = readU16(&a[36]);

  bool delta = !_file.isFull();
  if (!in.valid && delta) {
    stop(STOP_IMAGE_UNREADABLE);
    return;
  }
  bool targets_known = in.valid && in.target_id != 0 && _file.target_id != 0;
  if (targets_known && in.target_id != _file.target_id) {
    stop(STOP_WRONG_TARGET);
    return;
  }
  bool same_mid = memcmp(in.mid, _file.mid, MOTA_MID_LEN) == 0;
  bool ours_complete = same_mid && in.state == RS_COMPLETE;
  if (delta && !ours_complete && memcmp(in.body_hash, _file.base_hash, MOTA_BASE_HASH_LEN) != 0) {
    stop(STOP_WRONG_BASE);
    return;
  }
  switch (in.state) {
    case RS_IDLE:
    case RS_MANIFEST:
      setPhase(PH_MANIFEST);
      break;
    case RS_LEAVES:
      if (!same_mid) {
        stop(STOP_OTHER_STAGED);
        return;
      }
      _leaves_confirmed = 0;
      setPhase(PH_LEAVES);
      break;
    case RS_RECEIVING:
      if (!same_mid) {
        stop(STOP_OTHER_STAGED);
        return;
      }
      memset(_status_done, 0, _status_ranges);
      setPhase(PH_STATUS);
      break;
    case RS_COMPLETE:
      if (!same_mid) {
        stop(STOP_OTHER_STAGED);
        return;
      }
      _st.blocks_present = _st.block_count;
      setPhase(PH_COMPLETE);
      break;
    case RS_FAILED:
      stop(STOP_REPEATER_FAILED);
      break;
    default:
      stop(STOP_PROTOCOL);
      break;
  }
}

void OtaSender::closeWindow() {
  WindowKind kind = _win.kind;
  _win.open = false;
  if (kind == WK_REQUESTS) {
    concludeRequests();
  } else if (kind == WK_CLI) {
    concludeCli();
  }
  save();
}

void OtaSender::concludeRequests() {
  uint32_t wanted = 0;
  uint32_t got = 0;
  for (uint8_t i = 0; i < _win.count; i++) {
    if (_win.req[i].answer_len > 0) {
      wanted++;
      if (_win.req[i].answered) {
        got++;
      }
    }
  }
  if (got < wanted) {
    logEvent("window_end", "%s: %lu of %lu answers", opName(_win.op), (unsigned long)got, (unsigned long)wanted);
  }
  if (!_win.any_answer) {
    if (_win.op == OP_DATA) {
      _probe_next = true;   // the next window asks with one fragment, not the whole block
    }
    if (_win.op == OP_ABORT) {
      noteAbortUnanswered();
      return;
    }
    noteQuietWindow();
    return;
  }
  if (_win.op == OP_STATUS && (OtaPhase)_st.phase == PH_STATUS) {
    finishStatusRound();
  }
}

// Once every range of the STATUS round is answered: the blocks to send, or INFO if all are there.
void OtaSender::finishStatusRound() {
  bool all = true;
  for (uint32_t k = 0; k < _status_ranges; k++) {
    if (!_status_done[k]) {
      all = false;
    }
  }
  if (!all) {
    return;   // the missing ranges at the next window
  }
  _present_count = 0;
  for (uint32_t b = 0; b < _file.block_count; b++) {
    if ((_present[b >> 3] >> (b & 7)) & 1) {
      _present_count++;
    }
  }
  _st.blocks_present = (uint16_t)_present_count;
  _cur_block = nextMissingBlock(0);
  _cur_held = 0;
  _probe_next = false;
  if (_present_count >= _file.block_count) {
    setPhase(PH_INFO);
  } else {
    setPhase(PH_DATA);
  }
}

// ---- login --------------------------------------------------------------------------------------

bool OtaSender::onLoginResult(bool ok, bool admin) {
  // The login window stays in _win after it closes, until the next window opens: an answer that
  // comes after the timeout still finds it.
  if (!_have_session || _win.kind != WK_LOGIN) {
    return false;
  }
  if (_win.login_step != LS_WAIT_ANSWER || _win.login_answered) {
    return false;
  }
  _win.login_answered = true;
  _win.login_ok = ok;
  _win.login_admin = admin;
  if (!_win.open) {
    useLateLogin(ok, admin);
    save();
  }
  return true;
}

// A login answer after the login's timeout. A refusal is only logged: the next login shows it.
// An admin login counts as an answer, and while the session still waits to log in, it goes on
// as if the answer had come in time. Not after a first login (its answer flooded, so the route
// needs seeding) nor during the install, whose steps count their own tries.
void OtaSender::useLateLogin(bool ok, bool admin) {
  char timing[96];
  delayText(_win.queued_ms, _win.tx_done, _win.tx_done_ms, timing, sizeof(timing));
  size_t used = strlen(timing);
  unsigned long past = (unsigned long)(_io.nowMs() - _win.deadline_ms);
  snprintf(timing + used, sizeof(timing) - used, ", %lu ms past the timeout", past);
  logEvent("login", "late answer, %s: %s, %s", timing, ok ? "ok" : "refused", admin ? "admin" : "not admin");
  if (!ok || !admin) {
    return;
  }
  noteAnswer();
  OtaPhase p = (OtaPhase)_st.phase;
  bool confirm_waiting = p == PH_INSTALL && _st.install_step == INS_CONFIRM_WAIT;
  if (_confirm_login && confirm_waiting && !_paused) {
    // The repeater took the login, so it keeps the new image. reverse(P) wasn't seeded after it:
    // an ordinary login (which seeds it first) comes before the clock.
    logEvent("confirm", "the install is confirmed (a late answer to login try %u)", (unsigned)_st.confirm_tries);
    _st.confirmed = 1;
    startInstallLogin(INS_SEND_TIME);
    return;
  }
  bool waiting = p == PH_LOGIN || p == PH_QUIET_WAIT;
  bool seeded = _st.logged_in_before && _io.routeIs(_st.route);
  if (_paused || !waiting || !seeded || _after_login == PH_INSTALL) {
    logEvent("login", "late answer not used (%s)", phaseText(p));
    return;
  }
  _logged_in = true;
  setPhase(_after_login);
}

void OtaSender::tickLogin() {
  uint32_t now = _io.nowMs();
  if (_win.login_step == LS_SEED_FIRST) {
    if (!reached(now, _win.next_send_ms)) {
      return;
    }
    // The repeater knows us: seed reverse(P) first, so the login's answer comes back direct.
    if (!handleSendResult(_io.sendPathSeed())) {
      _win.open = false;
      return;
    }
    logEvent("path_seed", "before the login");
    _win.login_step = LS_LOGIN;
    _win.next_send_ms = now + requestSpacingMs(PATH_PACKET_LEN);
    return;
  }
  if (_win.login_step == LS_LOGIN) {
    if (!reached(now, _win.next_send_ms)) {
      return;
    }
    if (!_io.routeIs(_st.route)) {
      stop(STOP_ROUTE_REPLACED);
      return;
    }
    uint32_t ts = 0;
    if (!handleSendResult(_io.sendAdminLogin(ts))) {
      _win.open = false;
      return;
    }
    recordTimestamp(ts);
    _win.login_step = LS_WAIT_ANSWER;
    // The timeout counts from the TX done (onTxDone); until then, a deadline for a slow start.
    _win.deadline_ms = now + TX_DONE_WAIT_MS + loginTimeoutMs();
    _win.queued_ms = now;
    _win.tx_done = false;
    char rt[48];
    routeText(_st.route, rt, sizeof(rt));
    logEvent("login", "#%lu sent along %s; ts %lu; for %s", (unsigned long)_st.windows_sent, rt, (unsigned long)ts,
             phaseText(_after_login));
    return;
  }
  if (_win.login_step == LS_WAIT_ANSWER) {
    if (_win.login_answered) {
      char timing[96];
      delayText(_win.queued_ms, _win.tx_done, _win.tx_done_ms, timing, sizeof(timing));
      logEvent("login", "answered %s: %s, %s", timing, _win.login_ok ? "ok" : "refused",
               _win.login_admin ? "admin" : "not admin");
      if (!_win.login_ok) {
        stop(STOP_LOGIN_REFUSED);
        return;
      }
      if (!_win.login_admin) {
        stop(STOP_NOT_ADMIN);
        return;
      }
      noteAnswer();
      bool first = !_st.logged_in_before;
      bool replaced = !_io.routeIs(_st.route);
      _st.logged_in_before = 1;
      _logged_in = true;
      if (first || replaced || _confirm_login) {
        // The answer flooded back (or something replaced the route), or this is a confirming
        // login after the install: set P again and seed reverse(P), after the stack's own PATH
        // reply has gone.
        _win.login_step = LS_WAIT_SEED;
        _win.next_send_ms = now + SEED_DELAY_MS;
        return;
      }
      _win.open = false;
      setPhase(_after_login);
      return;
    }
    if (reached(now, _win.deadline_ms)) {
      _win.open = false;
      logEvent("login", "no answer");
      if (_after_login == PH_INSTALL && _confirm_login) {
        // The repeater may still be booting: the next confirming login is due later.
        _st.install_step = INS_CONFIRM_WAIT;
        setPhase(PH_INSTALL);
        return;
      }
      if (_after_login == PH_INSTALL) {
        _install_tries++;
        if (_install_tries >= INSTALL_TRIES) {
          stop(STOP_INSTALL_UNANSWERED);
          return;
        }
        _next_window_ms = now + INSTALL_GAP_MS;
        save();
        return;
      }
      if (_after_login == PH_ABORT) {
        noteAbortUnanswered();
        save();
        return;
      }
      noteQuietWindow();
      save();
    }
    return;
  }
  if (_win.login_step == LS_WAIT_SEED) {
    if (!reached(now, _win.next_send_ms)) {
      return;
    }
    if (!_io.routeIs(_st.route)) {
      if (!_io.setRoute(_st.route) || !_io.routeIs(_st.route)) {
        stop(STOP_ROUTE_REPLACED);
        return;
      }
    }
    if (!handleSendResult(_io.sendPathSeed())) {
      if ((OtaPhase)_st.phase != PH_STOPPED) {
        _win.open = false;
        _logged_in = false;
      }
      return;
    }
    logEvent("path_seed", "after the login");
    _win.open = false;
    setPhase(_after_login);
  }
}

// ---- install ------------------------------------------------------------------------------------

void OtaSender::sendCliCommand(const char* command, uint32_t run_ms) {
  openWindow(WK_CLI, 0);
  _cli_run_ms = run_ms;
  // A two-character prefix and '|': the repeater echoes it, so the reply can be told apart.
  _cli_seq = (uint8_t)((_cli_seq + 1) % 10);
  _cli_prefix[0] = 'o';
  _cli_prefix[1] = (char)('0' + _cli_seq);
  _cli_prefix[2] = '|';
  _cli_prefix[3] = '\0';
  char text[48];
  snprintf(text, sizeof(text), "%s%s", _cli_prefix, command);
  uint32_t ts = 0;
  SendResult r = _io.sendCli(text, ts);
  if (!handleSendResult(r)) {
    _win.open = false;
    _next_window_ms = _io.nowMs() + INSTALL_GAP_MS;
    return;
  }
  recordTimestamp(ts);
  uint32_t now = _io.nowMs();
  logEvent("cli", "sent '%s'; ts %lu", text, (unsigned long)ts);
  // The timeout counts from the TX done (onTxDone); until then, a deadline for a slow start.
  _win.deadline_ms = now + TX_DONE_WAIT_MS + cliTimeoutMs();
  _win.queued_ms = now;
  _win.tx_done = false;
  _next_window_ms = now + INSTALL_GAP_MS;
  _cli_reply[0] = 0;
}

bool OtaSender::onCliReply(const char* text) {
  // The CLI window stays in _win after it closes, until the next window opens: a reply that comes
  // after the timeout still finds it.
  if (!_have_session || _win.kind != WK_CLI || text == NULL) {
    return false;
  }
  size_t plen = strlen(_cli_prefix);
  if (plen == 0 || strncmp(text, _cli_prefix, plen) != 0) {
    return false;
  }
  if (_win.cli_answered) {
    return true;   // a duplicate
  }
  snprintf(_cli_reply, sizeof(_cli_reply), "%s", text + plen);
  _win.cli_answered = true;
  char timing[96];
  delayText(_win.queued_ms, _win.tx_done, _win.tx_done_ms, timing, sizeof(timing));
  if (!_win.open) {
    logEvent("cli", "late reply '%s', %s", _cli_reply, timing);
    useLateCliReply();
    save();
    return true;
  }
  logEvent("cli", "reply '%s', %s", _cli_reply, timing);
  noteAnswer();
  closeWindow();
  return true;
}

// A CLI reply after its timeout. The install step has already taken the timeout as no reply, so
// the reply is used where it changes the next step: an `ota install` that the repeater accepted
// (confirm it rather than send `ota install` again), or the `time` or `ver` the step still waits
// to send again.
void OtaSender::useLateCliReply() {
  noteAnswer();
  if ((OtaPhase)_st.phase != PH_INSTALL || _paused) {
    return;
  }
  InstallStep step = (InstallStep)_st.install_step;
  bool accepted = startsWith(_cli_reply, "OK") || startsWith(_cli_reply, "Err - already installing");
  if (step == INS_WAIT_REBOOT && _st.install_next == INS_SEND && accepted) {
    _st.install_ok_seen = 1;
    logEvent("cli", "late reply used: the install ran, so confirm it");
    startConfirm(_io.unixNow());
    return;
  }
  bool time_sent = step == INS_SEND_TIME && _st.time_tries > 0;
  if (time_sent && _st.clock_result == CLOCK_NOT_TRIED) {
    // A late reply to `time`: the same as one in time.
    _win.cli_answered = true;
    logEvent("cli", "late reply used: the clock");
    tickClockReply();
    return;
  }
  bool ver_sent = step == INS_SEND_VER && _install_tries > 0;
  if (ver_sent && startsWith(_cli_reply, "v")) {
    size_t keep = strlen(_cli_reply);
    if (keep > VERSION_TEXT_LEN - 1) {
      keep = VERSION_TEXT_LEN - 1;
    }
    memcpy(_st.installed_version, _cli_reply, keep);
    _st.installed_version[keep] = '\0';
    _st.install_step = INS_NONE;
    logEvent("cli", "late reply used: the version");
    logVersionCheck();
    setPhase(PH_INSTALLED);
  }
}

void OtaSender::concludeCli() {
  // The install step reads the outcome (_win.cli_answered and _cli_reply) on its next tick.
  if (!_win.cli_answered) {
    logEvent("cli", "no reply");
  }
}

// The install ran: confirm it with admin logins (section 7, "Confirm"). An ESP32 repeater boots
// the new image pending verify and keeps it only after an admin login over LoRa within the hour;
// CLI commands don't count. On nRF52 the login does no harm. start_unix is when the OK came.
void OtaSender::startConfirm(uint32_t start_unix) {
  _st.confirm_start_unix = start_unix;
  _st.confirm_tries = 0;
  _st.confirmed = 0;
  _st.install_step = INS_CONFIRM_WAIT;
  logEvent("confirm", "logins to confirm the install, the first %lu s after the OK",
           (unsigned long)CONFIRM_FIRST_DELAY_S);
  setPhase(PH_INSTALL);
}

void OtaSender::tickConfirmWait() {
  uint32_t now_unix = _io.unixNow();
  uint32_t elapsed = 0;
  if (now_unix > _st.confirm_start_unix) {
    elapsed = now_unix - _st.confirm_start_unix;
  }
  if (elapsed >= CONFIRM_LIMIT_S) {
    // The last try's answer could still have come late; the hour is up now.
    stop(STOP_CONFIRM_UNANSWERED);
    return;
  }
  if (_st.confirm_tries >= CONFIRM_TRIES) {
    return;
  }
  if (elapsed < confirmTryOffsetS(_st.confirm_tries)) {
    return;
  }
  if (!checkClockAndRoute()) {
    return;
  }
  _st.confirm_tries++;
  _st.install_step = INS_CONFIRM_LOGIN;
  logEvent("confirm", "login try %u of %u, %lu s after the OK", (unsigned)_st.confirm_tries,
           (unsigned)CONFIRM_TRIES, (unsigned long)elapsed);
  _next_window_ms = _io.nowMs();
  beginLogin(PH_INSTALL);
  _confirm_login = true;
}

// Compares `ver` with the session's version, as the spec asks, and logs what it found.
void OtaSender::logVersionCheck() {
  char expected[40];
  formatFwVersion(_st.fw_version, expected, sizeof(expected));
  if (installedVersionDiffers(_st)) {
    logEvent("install", "it runs another version than the file's %s: check `ota status`", expected);
  } else {
    logEvent("install", "the version matches the file's (%s)", expected);
  }
}

// The reply to `time <unix>`, or none.
void OtaSender::tickClockReply() {
  if (_win.cli_answered) {
    _win.cli_answered = false;
    if (startsWith(_cli_reply, "OK")) {
      _st.clock_result = CLOCK_SET;
    } else if (strstr(_cli_reply, "cannot go backwards") != NULL) {
      _st.clock_result = CLOCK_ALREADY_LATER;
    } else {
      _st.clock_result = CLOCK_REFUSED;
    }
    _st.install_step = INS_SEND_VER;
    _install_tries = 0;
    save();
    return;
  }
  if (_st.time_tries >= TIME_TRIES) {
    _st.clock_result = CLOCK_NO_ANSWER;
    logEvent("clock", "`time` never answered: the operator sends `clock sync`");
    _st.install_step = INS_SEND_VER;
    _install_tries = 0;
    save();
    return;
  }
  _st.install_step = INS_SEND_TIME;
  _next_window_ms = _io.nowMs() + TIME_RETRY_MS;
  save();
}

void OtaSender::startInstallLogin(InstallStep next) {
  // Log in again before the next step: the login seeds the route back after the repeater's
  // restart (and on ESP32 it also confirms a new image).
  _st.install_step = INS_LOGIN;
  _st.install_next = next;
  _install_tries = 0;
  _next_window_ms = _io.nowMs();
  beginLogin(PH_INSTALL);
}

void OtaSender::tickInstall() {
  uint32_t now = _io.nowMs();
  InstallStep step = (InstallStep)_st.install_step;
  if (step == INS_LOGIN) {
    // The login is done (the phase is PH_INSTALL again): the step after it.
    _st.install_step = _st.install_next;
    _install_tries = 0;
    save();
    return;
  }
  if (step == INS_CONFIRM_WAIT) {
    tickConfirmWait();
    return;
  }
  if (step == INS_CONFIRM_LOGIN) {
    // The confirming login was answered (the phase is PH_INSTALL again): the repeater keeps the
    // new image. Then its clock.
    _st.confirmed = 1;
    logEvent("confirm", "the install is confirmed (login try %u)", (unsigned)_st.confirm_tries);
    _st.install_step = INS_SEND_TIME;
    _st.time_tries = 0;
    _next_window_ms = now;
    save();
    return;
  }
  if (step == INS_SEND_TIME) {
    if (!windowDue() || !checkClockAndRoute()) {
      return;
    }
    char command[24];
    snprintf(command, sizeof(command), "time %lu", (unsigned long)_io.unixNow());
    sendCliCommand(command, CLI_EXTRA_MS);
    _st.time_tries++;
    _st.install_step = INS_WAIT_TIME;
    save();
    return;
  }
  if (step == INS_SEND || step == INS_SEND_VER) {
    if (!windowDue() || !checkClockAndRoute()) {
      return;
    }
    if (step == INS_SEND) {
      sendCliCommand("ota install", INSTALL_RUN_MS);
      _st.install_sends++;
      _st.install_step = INS_WAIT_REPLY;
    } else {
      sendCliCommand("ver", CLI_EXTRA_MS);
      _install_tries++;
      _st.install_step = INS_WAIT_VER;
    }
    save();
    return;
  }
  if (_win.open) {
    return;   // waiting for the reply
  }
  if (step == INS_WAIT_TIME) {
    tickClockReply();
    return;
  }
  if (step == INS_WAIT_REPLY) {
    if (_win.cli_answered) {
      _win.cli_answered = false;
      if (startsWith(_cli_reply, "OK") || startsWith(_cli_reply, "Err - already installing")) {
        _st.install_ok_seen = 1;
        startConfirm(_io.unixNow());
        return;
      }
      if (strstr(_cli_reply, "nothing complete staged") != NULL) {
        // An earlier install ran and its answer was lost: confirm it at once (the repeater has
        // had time to restart), then the clock and `ver`.
        _st.install_ok_seen = 1;
        uint32_t now_unix = _io.unixNow();
        startConfirm(now_unix - CONFIRM_FIRST_DELAY_S);
        return;
      }
      stop(STOP_INSTALL_REFUSED);
      return;
    }
    // No answer. The repeater restarts right after it answers, so a lost answer usually means it
    // installed: wait, log in again, and send `ota install` again; after the last try, `ver`.
    _st.install_step = INS_WAIT_REBOOT;
    if (_st.install_sends >= INSTALL_TRIES) {
      _st.install_next = INS_SEND_VER;
    } else {
      _st.install_next = INS_SEND;
    }
    _install_wait_until_ms = now + INSTALL_REBOOT_WAIT_MS;
    save();
    return;
  }
  if (step == INS_WAIT_REBOOT) {
    if (reached(now, _install_wait_until_ms)) {
      startInstallLogin((InstallStep)_st.install_next);
    }
    return;
  }
  if (step == INS_WAIT_VER) {
    if (_win.cli_answered) {
      _win.cli_answered = false;
      // Keep what fits: the version and build date come first in the reply.
      size_t keep = strlen(_cli_reply);
      if (keep > VERSION_TEXT_LEN - 1) {
        keep = VERSION_TEXT_LEN - 1;
      }
      memcpy(_st.installed_version, _cli_reply, keep);
      _st.installed_version[keep] = '\0';
      _st.install_step = INS_NONE;
      logVersionCheck();
      setPhase(PH_INSTALLED);
      return;
    }
    if (_install_tries >= INSTALL_TRIES) {
      stop(STOP_INSTALL_UNANSWERED);
      return;
    }
    _st.install_step = INS_SEND_VER;
    save();
  }
}

// ---- the loop -----------------------------------------------------------------------------------

void OtaSender::tick() {
  if (!_have_session || _paused) {
    return;
  }
  OtaPhase p = (OtaPhase)_st.phase;
  if (p == PH_NONE || p == PH_STOPPED || p == PH_COMPLETE || p == PH_INSTALLED) {
    return;
  }
  uint32_t now = _io.nowMs();

  if (_win.open) {
    if (_win.kind == WK_LOGIN) {
      tickLogin();
      return;
    }
    if (_win.kind == WK_REQUESTS) {
      sendDue();
      if (_win.open && _win.next >= _win.count && reached(now, _win.deadline_ms)) {
        closeWindow();
      }
      return;
    }
    if (_win.kind == WK_CLI) {
      if (reached(now, _win.deadline_ms)) {
        closeWindow();
      }
      return;
    }
    return;
  }

  // No answer at all for 24 hours.
  uint32_t now_unix = _io.unixNow();
  bool no_answer_day = now_unix > _st.last_answer_unix + NO_ANSWER_LIMIT_S;
  if (_st.last_answer_unix != 0 && now_unix >= CLOCK_SET_MIN_UNIX && no_answer_day) {
    stop(STOP_NO_ANSWER_24H);
    return;
  }

  if (p == PH_QUIET_WAIT) {
    if (now_unix >= _st.quiet_until_unix) {
      setPhase(PH_ROUTE);
    }
    return;
  }
  if (p == PH_ROUTE) {
    OtaRoute fresh;
    memset(&fresh, 0, sizeof(fresh));
    FreshRoute r = _io.freshRoute(fresh);
    if (r == ROUTE_PENDING) {
      return;
    }
    if (r == ROUTE_READY && routeValid(fresh)) {
      _st.route = fresh;
      char rt[48];
      routeText(fresh, rt, sizeof(rt));
      logEvent("route", "fresh route after the quiet spell: %s", rt);
    } else {
      logEvent("route", "no fresh route: P kept");
    }
    _next_window_ms = now;
    beginLogin(PH_INFO);
    return;
  }
  if (p == PH_INSTALL) {
    tickInstall();
    return;
  }
  if (p == PH_LOGIN && _after_login == PH_INSTALL) {
    // Logins of the install aren't held to the budget, only to the install gap.
    if (!windowDue() || !checkClockAndRoute()) {
      return;
    }
    planWindowForPhase();
    _next_window_ms = now + INSTALL_GAP_MS;
    return;
  }
  if (!windowDue()) {
    return;
  }
  if (!checkClockAndRoute()) {
    return;
  }
  planWindowForPhase();
}

}  // namespace pces_ota
