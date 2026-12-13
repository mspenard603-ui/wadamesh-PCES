#pragma once

// Sending a `.mota` firmware update to one PCES repeater over the mesh: the session state machine of
// the sender spec (PCES-Firmware docs/pces/ota-sender.md), with the repeater side in docs/pces/ota.md.
//
// The session is a sequence of windows. A window is a few requests sent back to back, spaced so a
// relay can forward each before the next, the last one asking for an answer. One window at a time;
// the next is planned from the answer, and windows start no more often than the budget allows. The
// repeater is the truth: whenever in doubt the sender asks INFO.
//
// Everything that touches the radio, the clock or storage goes through OtaSenderIo, so the whole
// session can run on a host against the real receiver (test/test_pces_ota_sender.cpp).
//
// Never: a flooded request, login or PATH (any send that would flood stops the session at once); a
// repeater or file the operator didn't choose; an install without the operator's confirmation;
// windows faster than the budget.

#include <stdint.h>
#include <stddef.h>
#include "PcesOtaMota.h"

namespace pces_ota {

// Request type and operations (docs/pces/ota.md, "The request").
static const uint8_t REQ_TYPE_OTA = 0x1E;
static const uint8_t OP_INFO = 0x00;
static const uint8_t OP_MANIFEST = 0x01;
static const uint8_t OP_LEAVES = 0x02;
static const uint8_t OP_DATA = 0x03;
static const uint8_t OP_STATUS = 0x04;
static const uint8_t OP_ABORT = 0x05;

// Answer status.
static const uint8_t ST_OK = 0;
static const uint8_t ST_BAD_STATE = 1;
static const uint8_t ST_BAD_MANIFEST = 2;
static const uint8_t ST_NO_FIT = 3;
static const uint8_t ST_BAD_LEAVES = 4;
static const uint8_t ST_IO_ERROR = 5;
static const uint8_t ST_BUSY = 6;
static const uint8_t ST_BAD_REQUEST = 7;

// Repeater session states.
static const uint8_t RS_IDLE = 0;
static const uint8_t RS_MANIFEST = 1;
static const uint8_t RS_LEAVES = 2;
static const uint8_t RS_RECEIVING = 3;
static const uint8_t RS_COMPLETE = 4;
static const uint8_t RS_FAILED = 5;

// Repeater boot states (INFO).
static const uint8_t BOOT_NORMAL = 0;
static const uint8_t BOOT_PENDING = 1;
static const uint8_t BOOT_ROLLED_BACK = 2;
static const uint8_t BOOT_INSTALL_FAILED = 3;

static const uint8_t ANSWER_WANTED = 0x80;
static const uint32_t FRAGMENT_LEN = 128;
static const uint32_t MANIFEST_FRAGMENTS = 2;
static const uint32_t LEAVES_PER_REQUEST = 32;
static const uint32_t STATUS_BLOCKS_PER_REQUEST = 1024;
static const uint32_t MAX_REQUESTS_PER_WINDOW = 8;
static const uint32_t MAX_REQUEST_LEN = 1 + 1 + MOTA_MID_LEN + 3 + FRAGMENT_LEN;   // DATA: 137
static const uint32_t MAX_ANSWER_LEN = 3 + 10 + STATUS_BLOCKS_PER_REQUEST / 8;      // STATUS: 141
static const uint32_t MAX_ROUTE_BYTES = 64;

// The budget: windows per hour, one of the divisors of 60 from 1 to 60.
static const uint8_t DEFAULT_WINDOWS_PER_HOUR = 6;

// How a send went. Anything but SEND_DIRECT for a request, login or PATH means nothing useful went
// out; SEND_FLOOD means something went out as a flood, which stops the session at once.
enum SendResult : uint8_t {
  SEND_DIRECT = 0,
  SEND_FLOOD,          // went out as a flood: must never happen
  SEND_NO_ROUTE,       // refused before sending: no stored route, it would have flooded
  SEND_FAILED,         // not sent (queue full, radio busy): try again at the next window
};

// Route P to the repeater: the relays' hashes, hash_size bytes each.
struct OtaRoute {
  uint8_t hops;
  uint8_t hash_size;
  uint8_t path[MAX_ROUTE_BYTES];
};

bool routeValid(const OtaRoute& r);
bool routeEqual(const OtaRoute& a, const OtaRoute& b);

enum FreshRoute : uint8_t {
  ROUTE_READY = 0,     // a route was chosen and written to the argument
  ROUTE_PENDING,       // still asking (the PCES service): ask again later
  ROUTE_KEEP,          // no better route: keep the current one
};

// Where the session is. Saved with the state; a saved session always comes back paused.
enum OtaPhase : uint8_t {
  PH_NONE = 0,
  PH_LOGIN,            // seeding the route back and logging in as admin
  PH_INFO,
  PH_MANIFEST,
  PH_LEAVES,
  PH_STATUS,
  PH_DATA,
  PH_QUIET_WAIT,       // three windows without an answer: 30 minutes' rest
  PH_ROUTE,            // choosing a fresh route before logging in again
  PH_COMPLETE,         // every block staged and checked: waiting for the operator to install
  PH_INSTALL,          // `ota install` and the checks after it
  PH_INSTALLED,        // the install ran; see the version the repeater reported
  PH_ABORT,            // sending ABORT
  PH_STOPPED,          // see the stop reason
};

enum StopReason : uint8_t {
  STOP_NONE = 0,
  STOP_FLOOD,              // a send went out as a flood
  STOP_NO_ROUTE,           // the stack has no route stored: it would have flooded
  STOP_ROUTE_REPLACED,     // the stored route changed and could not be set back
  STOP_SEND_FAILING,       // sends keep failing locally
  STOP_LOGIN_REFUSED,      // wrong admin password
  STOP_NOT_ADMIN,          // logged in as guest: no OTA answers
  STOP_IMAGE_UNREADABLE,   // the repeater can't read its running image, and the file is a delta
  STOP_WRONG_TARGET,
  STOP_WRONG_BASE,         // the delta was made from another image than the one running
  STOP_OTHER_STAGED,       // another firmware is staged: the operator aborts it first
  STOP_REPEATER_FAILED,    // the staged data disagrees with the leaves: abort and start again
  STOP_BAD_MANIFEST,       // refused: wrong board, target, base, or a codec it can't apply
  STOP_NO_FIT,             // the container doesn't fit the repeater's staging store
  STOP_REPEATER_IO,        // the repeater's staging store refused a write
  STOP_PROTOCOL,           // an answer that makes no sense (bad request)
  STOP_NO_ANSWER_24H,
  STOP_CLOCK_NOT_SET,
  STOP_CLOCK_BEHIND,       // the clock is behind the last timestamp sent to this repeater
  STOP_TIMESTAMP,          // a request went out without a newer timestamp
  STOP_FILE_READ,
  STOP_ABORTED,            // the operator aborted and the repeater confirmed it
  STOP_ABORT_UNANSWERED,   // the operator aborted; the repeater never confirmed it
  STOP_INSTALL_REFUSED,    // `ota install` answered an error
  STOP_INSTALL_UNANSWERED, // `ota install` and `ver` never answered
  STOP_CONFIRM_UNANSWERED, // no admin login answered in the hour after the install
};

const char* phaseText(OtaPhase p);
const char* stopText(StopReason r);

// The install, step by step (phase PH_INSTALL).
enum InstallStep : uint8_t {
  INS_NONE = 0,
  INS_SEND,            // send `ota install`
  INS_WAIT_REPLY,
  INS_WAIT_REBOOT,     // the repeater restarts into the installer: give it time
  INS_LOGIN,           // log in again (on ESP32 this keeps the new image)
  INS_SEND_VER,
  INS_WAIT_VER,
  INS_CONFIRM_WAIT,    // after the OK: waiting for the next confirming login
  INS_CONFIRM_LOGIN,   // a confirming login (an ESP32 repeater keeps the new image only after one)
  INS_SEND_TIME,       // send `time <unix>`: the restart may have reset the repeater's clock
  INS_WAIT_TIME,
};

// How setting the repeater's clock after the install went.
enum ClockResult : uint8_t {
  CLOCK_NOT_TRIED = 0,
  CLOCK_SET,           // `OK - clock set`
  CLOCK_ALREADY_LATER, // `clock cannot go backwards`: it was already set later, which is as good
  CLOCK_NO_ANSWER,     // the operator sends `clock sync`
  CLOCK_REFUSED,       // another answer: see the log
};

// The confirming logins after the install (section 7, "Confirm"): the first about 90 s after the
// OK, then a minute apart a few times, then 5 minutes apart, all within the hour.
static const uint8_t CONFIRM_TRIES = 13;
// When confirming login number `index` (from 0) is due, in seconds after the OK.
uint32_t confirmTryOffsetS(uint8_t index);

struct OtaSenderState;
// True when `ver` after the install named another version than the session's file: the install
// failed or rolled back (an ESP32 repeater drops the rolled-back `.mota`, so a later `ota install`
// also answers "nothing complete staged"). False when they match or can't be compared.
bool installedVersionDiffers(const OtaSenderState& st);

// What is kept across a restart of the sender (saved in NVS by the device). Plain old data.
static const uint8_t STATE_VERSION = 3;
// A release's delta names run to 70-90 characters, e.g.
// "SenseCap_Solar_repeater-v1.18.0-pces_v1.1.0-to-v1.18.0-pces_v1.1.1.mota".
static const uint32_t FILE_NAME_LEN = 128;
static const uint32_t VERSION_TEXT_LEN = 48;

struct OtaSenderState {
  uint8_t version;
  uint8_t phase;                  // OtaPhase
  uint8_t stop_reason;            // StopReason
  uint8_t windows_per_hour;
  uint8_t repeater_pub[32];
  char file_name[FILE_NAME_LEN];
  uint8_t mid[MOTA_MID_LEN];
  uint32_t file_len;
  uint32_t fw_version;
  uint16_t block_count;
  uint16_t blocks_present;        // as last confirmed by the repeater
  OtaRoute route;
  uint32_t last_ts;               // newest timestamp sent to this repeater (its replay check)
  uint32_t session_start_unix;
  uint32_t last_window_unix;
  uint32_t last_answer_unix;
  uint32_t quiet_until_unix;      // PH_QUIET_WAIT ends then
  uint8_t quiet_windows;          // windows in a row without any answer
  uint8_t logged_in_before;       // the repeater has taken our admin login during this session
  uint8_t install_step;           // InstallStep
  uint8_t install_next;           // the step after an install login
  uint8_t install_sends;          // `ota install` commands sent
  uint8_t install_ok_seen;        // `ota install` answered OK
  uint32_t windows_sent;
  uint32_t answers;               // windows with at least one answer
  char installed_version[VERSION_TEXT_LEN];   // the repeater's `ver` after the install
  uint32_t confirm_start_unix;    // the install's OK: the confirming logins count from it
  uint8_t confirm_tries;          // confirming logins sent
  uint8_t confirmed;              // a confirming login was answered
  uint8_t time_tries;             // `time` commands sent
  uint8_t clock_result;           // ClockResult
};

// What the last INFO said, for the screen.
struct OtaRepeaterInfo {
  bool known;
  bool valid;
  uint32_t target_id;
  uint32_t fw_version;
  uint8_t body_hash[MOTA_BASE_HASH_LEN];
  uint32_t body_len;
  uint8_t boot_state;
  uint8_t minutes_left;
  uint8_t state;
  uint8_t mid[MOTA_MID_LEN];
  uint16_t present;
  uint16_t count;
  uint16_t leaves;
  uint16_t drops;
};

// The radio stack, clock and storage, as the sender needs them.
class OtaSenderIo {
public:
  virtual ~OtaSenderIo() {}

  virtual uint32_t nowMs() = 0;
  virtual uint32_t unixNow() = 0;      // the real-time clock in seconds (0 or small: not set)

  // Reads part of the chosen .mota.
  virtual bool readFile(uint32_t offset, uint8_t* buf, uint32_t len) = 0;

  // The repeater contact's stored route: is it r, and set it to r.
  virtual bool routeIs(const OtaRoute& r) = 0;
  virtual bool setRoute(const OtaRoute& r) = 0;

  // A PATH packet carrying the reverse of the stored route, sent direct along the stored route.
  virtual SendResult sendPathSeed() = 0;

  // An admin login, direct along the stored route. ts receives a value at least as new as the
  // login's timestamp. The result arrives through OtaSender::onLoginResult.
  virtual SendResult sendAdminLogin(uint32_t& ts) = 0;

  // A binary request (data starts with the request type), direct along the stored route. tag
  // receives the request's timestamp, which the answer carries first.
  virtual SendResult sendRequest(const uint8_t* data, uint32_t len, uint32_t& tag) = 0;

  // A CLI command, direct along the stored route. ts as for the login. The reply arrives through
  // OtaSender::onCliReply.
  virtual SendResult sendCli(const char* text, uint32_t& ts) = 0;

  // LoRa time on air of a packet of this many bytes, in milliseconds.
  virtual uint32_t airtimeMs(uint32_t packet_len) = 0;

  // A fresh route for a new login after a quiet spell.
  virtual FreshRoute freshRoute(OtaRoute& r) = 0;

  // Keep the state (called after every change worth keeping).
  virtual void saveState(const OtaSenderState& s) = 0;

  // One line of the session log: a short event name and a free-text detail (no line breaks).
  // Optional: the default keeps no log.
  virtual void logLine(const char* event, const char* detail) {
    (void)event;
    (void)detail;
  }
};

// What the radio has just sent to the repeater, for OtaSender::onTxDone: told apart by the
// packet's payload type.
enum TxKind : uint8_t {
  TX_REQUEST = 0,   // a binary request (REQ)
  TX_LOGIN,         // the admin login (ANON_REQ)
  TX_CLI,           // a CLI command (TXT_MSG)
  TX_PATH,          // a path seed (PATH)
};

class OtaSender {
public:
  explicit OtaSender(OtaSenderIo& io);
  ~OtaSender();

  // A new session. info is the checked file. Starts paused: resume() starts it.
  bool startNew(const MotaInfo& info, const char* file_name, const uint8_t repeater_pub[32],
                const OtaRoute& route, uint8_t windows_per_hour);

  // A saved session, with its file checked again. False if the file is not the session's. Paused.
  bool load(const OtaSenderState& saved, const MotaInfo& info);

  // Start or go on (the operator's tap). After a pause, the sender logs in again and asks INFO.
  void resume();
  void pause();

  // The operator's abort: one ABORT request (after a login if needed).
  void abort();

  // The operator confirmed the install of the complete session.
  void confirmInstall();

  void setWindowsPerHour(uint8_t windows_per_hour);
  void setRoute(const OtaRoute& route);

  // Call often (every 50..250 ms).
  void tick();

  // A packet of ours to the repeater has left the radio (the radio's TX done). The answer
  // timeout counts from here.
  void onTxDone(TxKind kind);

  // An answer from the repeater: its tag and the bytes after it. False if it isn't ours. An
  // answer that comes after its window timed out still counts (a late answer).
  bool onAnswer(uint32_t tag, const uint8_t* data, uint32_t len);

  // The result of our admin login (perms: admin or not). False if no login of ours awaits it.
  bool onLoginResult(bool ok, bool admin);

  // A CLI reply from the repeater. False if it isn't an answer to ours.
  bool onCliReply(const char* text);

  // True from shortly before a window until its answer is in: other transmissions wait.
  bool holdActive();

  bool active() const;                   // a session exists and isn't stopped or installed
  bool paused() const { return _paused; }
  OtaPhase phase() const { return (OtaPhase)_st.phase; }
  StopReason stopReason() const { return (StopReason)_st.stop_reason; }
  const OtaSenderState& state() const { return _st; }
  const OtaRepeaterInfo& repeaterInfo() const { return _info_seen; }
  const MotaInfo& file() const { return _file; }
  uint32_t blocksPresent() const { return _present_count; }
  uint32_t leavesConfirmed() const { return _leaves_confirmed; }
  uint32_t currentBlock() const { return _cur_block; }
  bool windowOpen() const { return _win.open; }

  // Seconds until the next window may start (0: now or in a window).
  uint32_t secondsToNextWindow();

  // Pacing, public for the screen and the tests.
  uint32_t requestSpacingMs(uint32_t request_len);
  // The answer timeout of a request of this length, counted from its TX done. The answer leg is
  // the largest answer (a full STATUS), whatever the request asks.
  uint32_t answerTimeoutMs(uint32_t request_len);
  uint32_t windowIntervalMs() const;

  // The last CLI reply text, for the screen.
  const char* lastCliReply() const { return _cli_reply; }

private:
  enum WindowKind : uint8_t {
    WK_NONE = 0,
    WK_LOGIN,
    WK_REQUESTS,
    WK_CLI,
  };

  struct Request {
    uint8_t data[MAX_REQUEST_LEN];
    uint8_t len;
    uint8_t answer_len;      // expected answer length when one is asked for, else 0
    bool sent;
    bool answered;
    uint32_t tag;
    uint32_t queued_ms;      // when it was handed to the radio
    bool tx_done;            // the radio has reported it sent
    uint32_t tx_done_ms;     // when it left the radio
  };

  struct Window {
    bool open;
    WindowKind kind;
    uint8_t op;
    uint8_t count;
    uint8_t next;            // next request to send
    uint32_t next_send_ms;
    uint32_t deadline_ms;    // 0 while sending; kept after the close, to tell how late an answer is
    bool any_answer;
    Request req[MAX_REQUESTS_PER_WINDOW];

    // Login window steps.
    uint8_t login_step;
    bool login_answered;
    bool login_ok;
    bool login_admin;

    // The login or CLI command of the window: when it was queued and when it left the radio.
    uint32_t queued_ms;
    bool tx_done;
    uint32_t tx_done_ms;

    // CLI window.
    bool cli_answered;
  };

  OtaSenderIo& _io;

  // The session log (OtaSenderIo::logLine).
  void logEvent(const char* event, const char* fmt, ...)
#if defined(__GNUC__)
      __attribute__((format(printf, 3, 4)))
#endif
      ;
  void logWindowPlan();
  void logAnswer(const char* event, const Request& r, const uint8_t* data, uint32_t len);
  void answerTiming(const Request& r, char* out, size_t size);
  void delayText(uint32_t queued_ms, bool tx_done, uint32_t tx_done_ms, char* out, size_t size);
  OtaSenderState _st;
  MotaInfo _file;
  bool _have_session;
  bool _paused;
  bool _logged_in;           // admin login done since the last resume
  OtaPhase _after_login;     // where a login window leads
  bool _abort_requested;

  OtaRepeaterInfo _info_seen;

  // Blocks present on the repeater, as far as the sender knows (RAM; STATUS rebuilds it).
  uint8_t* _present;
  uint32_t _present_count;
  uint32_t _leaves_confirmed;

  // DATA progress for the current block.
  uint32_t _cur_block;
  uint8_t _cur_held;         // fragments the repeater holds of it
  bool _probe_next;          // the last DATA window got no answer: send one probe fragment

  // STATUS progress: which 1024-block ranges are answered in this round.
  uint8_t* _status_done;
  uint32_t _status_ranges;

  uint8_t _abort_tries;
  uint8_t _send_failures;
  uint32_t _next_window_ms;
  uint32_t _install_wait_until_ms;
  uint8_t _cli_seq;
  uint32_t _cli_run_ms;      // how long the repeater may take to run the current CLI command
  uint8_t _install_tries;    // logins or `ver` tried in the current install step
  bool _confirm_login;       // the login window is a confirming login after the install
  char _cli_prefix[4];
  char _cli_reply[96];

  Window _win;

  void resetRam();
  bool allocBitmaps();
  void freeBitmaps();
  void save();
  void stop(StopReason r);
  void setPhase(OtaPhase p);

  bool checkClockAndRoute();
  bool windowDue();
  void scheduleNextWindow();
  void openWindow(WindowKind kind, uint8_t op);
  void sendDue();
  void closeWindow();
  void concludeRequests();
  void finishStatusRound();
  void useAnswer(Request* match, const uint8_t* data, uint32_t len);
  void useLateAnswer(Request* match, const uint8_t* data, uint32_t len);
  void useLateLogin(bool ok, bool admin);
  void useLateCliReply();
  void noteRequestTxDone(uint32_t now);
  uint32_t loginTimeoutMs();
  uint32_t cliTimeoutMs();
  void concludeCli();
  void noteAnswer();
  void noteAbortUnanswered();
  void noteQuietWindow();
  bool handleSendResult(SendResult r);
  void recordTimestamp(uint32_t ts);

  void planInfo();
  void planManifest();
  void planLeaves();
  void planStatus();
  void planData();
  void planAbort();
  void planWindowForPhase();

  void addRequestHeader(Request& r, uint8_t op, bool zero_mid);
  void beginLogin(OtaPhase after);
  void tickLogin();
  void tickInstall();
  // run_ms: how long the repeater may take to run the command, added to its timeout.
  void sendCliCommand(const char* command, uint32_t run_ms);

  void afterInfo(const uint8_t* a, uint32_t len);
  void handleDataAnswer(const uint8_t* a, uint8_t rstate);
  void startInstallLogin(InstallStep next);
  void resumeInstall();
  void startConfirm(uint32_t start_unix);
  void tickConfirmWait();
  void tickClockReply();
  void logVersionCheck();

  uint32_t nextMissingBlock(uint32_t from) const;
  void setPresent(uint32_t block);
  uint32_t relays() const;
  uint32_t packetLen(uint32_t payload_len) const;
  uint32_t hopMs(uint32_t payload_len);
};

}  // namespace pces_ota
