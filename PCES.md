# PCES on wadamesh (proof of concept)

This fork adds client support for **PCES**, the Path Computation Element Service a
Commsol station offers on air. You ask "what is the best path from node A to node
B?". The station answers from the link-quality database it builds from TRACE
results, and you can install the answer as a contact's route. The protocol of
record is Commsol's `docs/pces.md`. Its reference encoder and decoder are in
`src/commsol/pces.py`.

PCES is **native firmware, not a Lua app**. wadamesh deliberately keeps
transmissions out of Lua: apps cannot log in to nodes or send them requests. The
Lua SDK is unchanged.

## Release pces_1 (T-Deck)

A build of this fork for the LilyGo T-Deck only, tagged `pces_1`. It is wadamesh beta_106 with
PCES route finding and the PCES firmware updater added. It is not an official wadamesh release.

- **Tag.** The tag doesn't start with `beta_`, so the device treats the build as a dev build:
  About doesn't offer to "update" to an official beta (which would remove PCES), and no build
  pings or reports go to wadamesh's servers. To go back to official wadamesh, flash an official
  build.
- **Flashing.** `firmware.bin` at 0x10000, for example
  `py -m esptool --chip esp32s3 --port COMx write_flash 0x10000 firmware.bin`.
- **New in it.**
  - **Firmware update** (PCES page, then **Firmware update**): sends a `.mota` from `/OTA` on
    the SD card to one PCES repeater over the mesh, paced and never flooded; resumes after a
    restart of either end; install only on confirmation; **Abort on the repeater**; a session
    log in `/OTA/ota_log.csv`. See "Firmware update" below.
    - After the install it confirms the new image itself with admin logins (an ESP32 repeater
      keeps it only after one within the hour), with a toast when that worked or when nothing
      answered; then it sets the repeater's clock and asks its version.
    - Codec 3 deltas (detools sequential with LZMA, ESP32 repeaters on PCES v1.1.3 and later)
      pass the file checks; a repeater that can't apply one refuses the manifest.
  - **Find best route** lists favourites only.
- **Tested on air** (2026-12-07, a SenseCAP Solar repeater, direct and over one relay): updates
  both ways, power cycles of both ends mid-transfer, the default 6 windows an hour, a delta for
  the wrong base image refused before staging, and an abort. Not tested on air: ESP32
  repeaters, two or more relays, an answer arriving after its timeout, the confirming logins and
  clock after the install, and codec 3 (host tests only).
- **Rebuilt 2026-12-08** with the confirm step, the clock and codec 3. The tag moved to that
  build; a session saved by the first build isn't resumed by it.
- **Rebuilt 2026-12-10** for ESP32 repeaters (Station G3, Heltec V3): `ota install` allows 30 s
  for the repeater's answer, and `ver` after the install is checked against the file's version
  (another one means it failed or rolled back). Sessions saved by the 2026-12-08 build resume.

## Where it is

| Where | What |
|---|---|
| App drawer: **PCES** tile | The PCES page. Choose a target, then tap **Find Best Route**. |
| Contact action sheet: **PCES route** | The same page, with that contact already the target. |
| Contacts: **PCES** badge | Repeaters and rooms advertising PCES (feature 1 `0xC5xx`, bit 1). |
| Contacts: **PCES 72** badge (filled; the accepted route's score) | Contacts whose stored route is the one PCES installed. It goes when MeshCore learns a different path, or on Restore / Reset path. |
| Contacts filter: **PCES servers** | Only those, plus your saved server even if its station sends no marker. |
| Contacts order | PCES servers (advertised, or your saved one) sit right after favourites, whatever the sort. They are never cut by the list's 128-row limit, and are kept in the distance sort even without a location. A station that adverts rarely, or whose clock is off, used to sink out of sight. |
| When a new server is found | A toast, "PCES server found: <name>", and its own chime (on the T-Deck, a five-note G6 C7 G6 C7 E7 "ping"; other boards play the mention trill). Played once per server, the first time its PCES marker is heard; it honours the Sound switch and Do Not Disturb. |
| In the background | Asks a PCES server for the best path to itself when its advert arrives (see below). |

## The best-path test

This mirrors the uConsole Console's PCES page (meshcore-uconsole, `meshcore/pces.py`).
Nothing is sent before **Find Best Route**. Each step is logged on the page.

1. **First hop R.** Candidates, up to 3:
   - the target's current first hop;
   - repeaters this radio hears directly: Discover hits, best SNR first;
   - 0-hop repeater contacts, most recently heard first.

   PCES must know R, so several are kept to try.

   Two rules keep a dead first hop from crowding out a working one:
   - When the target's stored route is the one PCES installed, its first hop is taken
     from the route *before* PCES. Otherwise a failed PCES route keeps feeding its own
     first hop back in.
   - Commsol nodes (a PCES station's own identity, marker `0xC5xx`) go after every
     ordinary repeater. A station in monitor or no_tx mode doesn't relay, and it is
     often the best-heard node, so it would otherwise take a slot ahead of a working
     repeater. When Commsol answers "A unknown" for one, the log says "<hash> (PCES
     station): not relaying, trying the next first hop".
2. **Server.** A guest login (blank password; a station admits it as a PCES-only guest), reused for 15 minutes. Then **INFO**: link count, data window, newest measurement age, SF and decode limit.
3. **Route.** PATH BOTH WAYS from R to the target: a path measured in both directions, each leg scored by its weaker one, so its reverse is safe to seed as the far end's way back (below). For a repeater or room the target is itself, and its own hash ends the path rather than being a hop. For a companion, which never relays, the target is its last relay, so a companion needs a known route first. When PCES doesn't know R, or has no path from it, the next R is tried.
   - No R has a path both ways: one plain **PATH** from the first R that PCES knows. That path is scored in our direction only, so it is installed but no return path is seeded.
   - A server from before PATH BOTH WAYS (status 9, older Commsol): plain PATH from each R, as before, and no return path is seeded.

   With 3 first hops that is at most 5 requests with INFO, the server's limit a minute (not counting retries of lost ones).
4. **Accept.** PCES's own data must back the route:
   - the weakest leg is at least **3 dB above the decode limit** INFO reported;
   - the route's **metric is at least 20**. The SNR check alone passes a leg measured once:
     a metric 1 route had a weakest leg 4 dB over the limit, and on Commsol's data routes
     under 20 came back 13-18% of the time;
   - INFO's newest measurement is at most **60 minutes** old.
   - no leg of the route is **stale**. From 2026-11-30 Commsol searches links measured in the
     last 48 h first, and sets PATH flags bit 2 (0x04) only when no path over fresh links
     exists. A long-measured link keeps most of its metric for days after nothing has
     crossed it, and it may have gone quiet because it broke. (PATH flags: bit 0 starts at
     the server, bit 1 ends there, bit 2 a stale leg; older servers never set bit 2.)

   A first hop that is the server's own repeater while the station isn't relaying (monitor
   mode) is answered "A unknown" by Commsol from 2026-11-29, so the next first hop is asked.

   If accepted, the route is installed as the target's out path and the previous one is kept. If not, the reason is shown, with **Use anyway**.

The uConsole also sends a test over the new route. Here it stays "unverified" until
use confirms it. MeshCore floods and relearns a route that stops delivering.

**Accepted PCES routes** lists what was installed, each with **Restore**. The list is
kept until reboot. **Server info** runs INFO on its own.

**Trace route** (on the page, for the target) sends a TRACE out along the target's
stored route and back, and logs the SNR at each hop and the round trip. A repeater or
room target turns the trace itself. A companion doesn't relay traces, so its trace
turns at its last relay. There is one trace every 15 s, and no reply within 20 s is
reported.

### The far end's way back (return-path seed)

Installing a route only fixes your direction. The far end still answers along its own
stored route to you, or floods; MeshCore ignores the path a direct request came in on.
So whenever PCES installs a route from a PATH BOTH WAYS answer (Find Best Route, Use
anyway, or an automatic ask), it then **seeds the far end's return path**. A route from a
plain PATH answer is scored in your direction only: its reverse was never checked, so it
isn't seeded, and the far end learns its own way back as usual.

1. A repeater or room keeps a route only for a client on its access list. So unless a
   guest session with it is fresh, a blank guest login goes first, along the new route,
   retried up to 3 times.
2. 2.5 s after LOGIN_OK (straight away for a companion), one standard MeshCore **PATH**
   packet goes **direct along the new route**. It is the packet
   `BaseChatMesh::handleReturnPathRetry` sends, and its content is the route reversed.
3. The far end stores that as its route back to you: a repeater or room in
   `onPeerPathRecv`, a companion for a known contact. This is stock firmware, nothing
   custom on the far end.

The page logs it, e.g. "Return path seeded: Diego will reply via 7F33 > F733 > BF78". The
far end keeps it until it learns another route; a route that stops working repairs
itself by flooding. A companion must have you as a contact to accept it. Restore puts
your route back but doesn't re-seed the far end.

### Kept across reboots

These survive a reboot, stored in NVS:
- the saved server (`pces_srv`);
- the accepted PCES routes (`pces_acc`), for Restore, the score badge and the benchmark;
- the PCES server markers heard (`pces_mk`), for the badge and filter before the next advert.

- the saved server's name and type (`pces_si`). If the saved server is missing from
  contacts after a reboot (auto-purge, or anything else), it's added back from these at
  boot, and its next advert refreshes it.

After a reboot, a route PCES installed is pinned again only if it is still the contact's
stored route. Badges redraw as soon as a marker or an accepted route changes; they don't
wait for the contact list's periodic refresh.

### Route benchmark (dev tool): default route vs PCES route

The **Route benchmark (dev)** card is always shown for a target. Until PCES has an
answer or an installed route for it, the card says to tap **Find Best Route** first. It measures both routes on air, the same way, over many
samples:

- **Default** is MeshCore's own fixed path to the target: the route it had before PCES
  replaced it, or the stored route when the answer isn't installed. **PCES** is the PCES
  route. A flood is never benchmarked:
  - When no fixed default is known, **Run** first finds one with a single flooded path
    discovery. That's what MeshCore's own path discovery sends: a flooded guest login for
    a repeater or room, otherwise a flooded base-telemetry request. The path the reply
    carries back becomes the default. The target's stored route, including an installed
    PCES route and its pin, is put back as it was.
  - No reply within 30 s means no default path to compare with. It is not retried.
  - If the default path is the PCES route, there is nothing to compare, and the card says so.
  - A companion whose default path is direct (no relays) can't be traced, so there's
    nothing to sample.
- **Samples per route** is 10, 25, 50 or 100. **Gap between traces** is 15, 30 or 60 s.
  Traces alternate, default first. The button shows the expected duration (2 × samples
  × gap).
- Each sample is a TRACE out along the route and back. It records delivered or not,
  the round trip, and the weakest hop's SNR (every hop's reading, out and back).
- Per route the card shows:
  - delivery rate with a **Wilson 95% interval**;
  - RTT mean, SD, median and p90;
  - weakest-hop SNR mean, SD and worst.
- Differences are reported as PCES minus default, each with a two-sided p:
  - delivery: two-proportion z-test;
  - weakest-hop SNR and RTT: **Welch's t-test**, Student t with Welch-Satterthwaite df.

  A plain-language line names only what is significant at p < 0.05.
- Every sample is appended to `/pces/bench-<epoch>.csv` on the UI data filesystem
  (internal flash on the T-Deck: **Files > Internal**, or USB Files). The CSV starts
  with a commented header (target, both routes, settings), then the columns
  `seq,ms,route,delivered,rtt_ms,weakest_snr_db,hop_snrs_db`.
- It runs with the page closed, and **Stop benchmark** ends it. Nothing is installed or
  changed.

The statistics are in `src/helpers/PcesStats.h`, with the host test
`test/test_pces_stats.cpp`, checked against R's outputs.

### PCES routes are pinned

A route PCES installs is **pinned** until you **Restore** it, or until **Reset path**
on the contact. A pin holds a fingerprint of the route it was given, so it lapses (and
the score badge goes) once MeshCore stores a different path:

- **Ping** sends along it. If no reply comes, it reports "No reply" instead of the
  usual fallback, which erases the stored route and floods a login to learn a new
  one.
- **Logins** (the admin app, room joins, PCES's own guest login) go along it instead
  of erasing it first. The PCES guest login never erases a route, pinned or not.
- MeshCore's own path learning is unchanged: if the route stops delivering, a flood
  still teaches a new one.

Pins are rebuilt from the saved accepted routes after a reboot.

### Server

**Server check** (on the page, under the server) shows what this device knows about it:
- its contact key and type;
- its advertised name (a contact with no name isn't kept at reboot);
- the PCES marker last heard (or none since boot);
- when it was last updated, and its advert clock against ours;
- whether it's a favourite, with **Keep it (favourite)** (favourites are never
  auto-purged or evicted);
- the auto-purge setting.

The Commsol station only sends the marker when `repeater.advert_feature1` is set to
0xC502 (openhop-advert-features.patch). With it unset, there is no marker, so no badge
and no filter match. The saved server still works.

A server you pick is saved in NVS (`pces_srv`) and kept across reboots, even while it
is out of contacts. **Clear saved server** forgets it. With nothing saved, the page
uses the first repeater or room that advertises PCES. The marker is optional, so with
none advertised it lists your repeaters and rooms to pick from.

### Automatic: best path to a PCES server when its advert arrives

When an advert with the PCES marker arrives through relays, the client asks that
server for the best path to itself. A is the relay that delivered the advert (the
last hash on its flood path), and B is the station itself (length 0). This is the
spec's worked example.

- An advert heard direct is ignored: there is nothing to improve.
- Each server is asked at most once per 6 hours from its adverts. Each ask retries as above.
- The ask never runs while the PCES page is open or another request is in flight.
- The answer is installed, with a toast, if the server has no route yet or its route is
  one PCES installed earlier. A route MeshCore learned itself is left alone.
- An answer with a metric under 20, or with a stale leg (the same rules as Find Best
  Route), is never installed automatically; the toast says so.

**When you move.** Every 30 s the T-Deck compares its GPS position with where it was
when the server's route was last asked. After **0.5 km** it asks again, at most once
every 2 minutes, and installs the answer by the same rule. The first hop comes from the
Find Best Route candidates (current first hop, then repeaters heard directly). PCES
servers are fixed stations, so only this device's movement counts. It needs a GPS fix.

### On-air etiquette (Commsol spec)

- Requests are sent only on Find Best Route, Server info, or a PCES server's advert. Never on a timer or in a loop over contacts.
- A request with no answer is retried, up to **3 tries per step** (login, INFO, PATH), in
  Find Best Route and the automatic asks alike. On LoRa that is almost always a lost
  packet, ours or the reply, because a found PCES server is all but always up. Each try
  waits 15 s for a login and 20 s for a request. A late reply to an earlier try is
  ignored. A run tries at most 3 first hops.
- At most one PCES request every **12 s**, so 5 a minute, matching the server's limit. The login doesn't count towards it.
- PCES requests share the UI's single-flight request slot with status, telemetry and admin requests and never clobber them.

## Code

| File | What |
|---|---|
| `src/helpers/PcesProto.h` | Pure codec: INFO/PATH/PATH BOTH WAYS/LINK, status texts, the feature-1 marker, answer-to-route conversion. |
| `src/ui-touch/PcesApp.h` | The page, the four-step run, the automatic ask, the service tick (started from `UITask::loop`). Included into `UITask.cpp` after `RepeaterAdminApp.h`. |
| `src/MyMesh.h` | `onAdvertRecv` override that keeps advert feature 1 in a RAM cache (`advertFeat1`, never read from storage) and records PCES server adverts heard through relays (`takePcesAdvert`). Also `uiSetContactPath()`. |
| `src/helpers/esp32/TouchPrefsStore.*` | `touchPrefsGet/SetPcesServer`: the saved server. |
| `src/ui-touch/UITask.cpp` | The drawer tile, the contact-sheet button, the badge and filter, the reply hooks, Back/Esc. |
| `web/mesh/*` | Stand-ins for the browser and host builds. `WADA_DEMO_PCES=1`: a canned PCES station on Hilltop Repeater, which is marked as a PCES server, and a 2-hop route to Diego. `WADA_DEMO_PCES_ADVERT=1`: a fake PCES server advert 8 s after boot. `WADA_DEMO_PCES_BOTH=none` / `old`: the canned station has no path both ways / predates PATH BOTH WAYS. |

## Testing

- **Codec and statistics:**

  ```
  c++ -std=c++17 -Wall -Wextra -I src test/test_pces_proto.cpp -o /tmp/t
  /tmp/t
  c++ -std=c++17 -Wall -Wextra -I src test/test_pces_stats.cpp -o /tmp/s
  /tmp/s
  ```

- **Simulator:** build with `web/build.sh host`. Each script needs a fresh `WADA_DATA_DIR`. Each script's header gives its exact command and what to expect.
  - `web/scripts/pces-route.wada`: the PCES tile, choose target, the full four-step run.
  - `web/scripts/pces-filter.wada`: the badge and the PCES servers filter.
  - `web/scripts/pces-auto.wada`: the automatic ask on a server's advert.
- **Device:** `pio run -e LilyGo_TDeck_companion_radio_touch`. Not yet tested against a real station.

## Firmware update: send a `.mota` to a PCES repeater

The **Firmware** tile (T-Deck and other boards with an SD card) sends a firmware update to one PCES
repeater over the mesh, with no server and no Internet. It implements PCES-Firmware's sender spec,
`docs/pces/ota-sender.md`; the repeater's side is `docs/pces/ota.md`.

- **The file.** Put `.mota` files in `/OTA` on the SD card: from a release's `deltas/` folder, or
  made with `tools/mota/make_delta.py`. Choosing one checks the whole file before anything else:
  - the sizes and trailer;
  - sha2-256;
  - every block against its leaf, and the leaves against the merkle root;
  - no `FFFFFFFF` leaf, and the approval field;
  - the codec against the flags: 0 is a full image (flags bit 0 set); 1, 2 and 3 are deltas
    (bit 0 clear), 3 being a detools sequential patch compressed with LZMA (ESP32 repeaters on
    PCES v1.1.3 and later). Any other codec is refused. The sender never decodes the payload; a
    repeater that can't apply the codec answers MANIFEST with "bad manifest", and the send stops.
  - a full image's hash, and the signature when there is one.

  The file is read from the card block by block, so it may be larger than RAM.
- **The repeater, route and password.** The list shows favourite (starred) repeaters only.
  - Route P is the repeater contact's stored route, however it was found. When it has none,
    choosing the repeater takes the route its last advert came over, reversed (zero hops when it
    was heard directly); **Use the advert's route** does the same later. **Ask PCES for a route**
    opens the PCES page for it; a route PCES installs is measured both ways. A route can also be
    typed in hex hops (`5F,A2`).
  - With no route stored, nothing can be sent.
  - The admin password is the one the Repeater admin app remembers, or typed in.
- **Start.** Nothing is sent before **Start**. Then:
  1. An admin login goes direct along P. On a first login the repeater's answer floods once; the
     PATH packet seeding reverse(P) follows 5 s later. When the repeater knows us, the PATH goes
     first.
  2. INFO.
  3. MANIFEST, LEAVES, STATUS, then one block per window. A window with no answer is followed by a
     single probe fragment, not the whole block again.
- **Never a flood.** Every request, login, PATH and CLI command checks for a stored route before
  anything is built. With none, nothing is sent and the session stops. A send the stack reports
  as a flood stops it at once. The stored route is checked before every window and set back to P
  if anything replaced it.
- **Pacing.**
  - Windows per hour: 6 by default, settable to any divisor of 60.
  - Requests in a window are spaced `min(relays + 1, 3) x (airtime + 5 x airtime x 0.3) x 2`.
  - Answer timeout: `(relays + 1) x hop(request) + 0.3 s + (relays + 1) x hop(answer) + 3 s`, with
    hop(answer) for the largest answer (a full STATUS, 141 bytes) whatever was asked, as the spec
    and Commsol do. It counts from the radio's TX done (MeshCore's `logTx`), not from the
    queueing; if the radio doesn't report one, from 10 s after the queueing.
  - A late answer still counts. The window's requests are kept after its timeout until the next
    window opens; an answer that comes in that time finds its request by the tag. It counts as an
    answer (no unanswered window, and a quiet rest it would have started is called off), and the
    next window is planned from it. A late admin login answer likewise lets the session go on
    logged in, and a late reply to `ota install` or `ver` is used by the install steps.
  - From 2 s before a window until its answer, this device's own adverts, signal probe, polls,
    room keep-alives and DM retries wait. ACKs, and messages and app commands the user sends, are
    not held.
- **Stop rules.**
  - Three windows in a row with no answer: rest 30 minutes, then log in again. A route PCES has
    installed since is used; otherwise the route of the repeater's latest advert, if it differs.
  - No answer for 24 hours: stop.
  - INFO stops the session on a wrong target, a wrong base image, another firmware staged, or a
    failed staging.
- **Timestamps.** Each request carries the clock (MeshCore's unique time), so the clock must be
  set; a clock before 2025 stops the session. The newest timestamp sent to the repeater is saved.
  After a restart, a window waits until the clock is past it, so the repeater's replay check never
  drops a request.
- **Across restarts.** The session is saved in NVS (`ota_s`): repeater, file name, mid, route,
  last timestamp, budget and phase. After a restart it comes back **paused**. **Resume** checks the
  file again, logs in, and asks INFO, which says where the transfer stands.
- **Install.** It is never automatic. When every block is staged, **Install vX.Y.Z...** shows the
  version and asks to confirm, then sends `ota install`. Its timeout allows 30 s for the repeater
  to run it: an ESP32 repeater checks and decodes the whole image before it answers (about 8 s on
  a Station G3 or Heltec V3; 24 s on a V3 before PCES v1.1.5).
  - On `OK`: it confirms the install itself, so nobody has to log in by hand. An ESP32 repeater
    boots a new image pending verify and keeps it only after an admin login over LoRa within the
    hour; CLI commands don't count. About 90 s after the `OK` it logs in as admin along P, with
    reverse(P) sent after the login. With no answer (the repeater may still be booting) it tries
    again a minute apart four times, then 5 minutes apart: 13 logins in all, the last 45½ minutes
    after the `OK`. A toast says when one was answered, or that none was within the hour (the
    session then stops). From PCES v1.1.8 the repeater may already have confirmed itself on its
    own advert relayed; the login does no harm then, nor on nRF52.
  - Then it sets the repeater's clock, `time <unix seconds>` (the restart can reset it): up to
    3 tries a minute apart. `clock cannot go backwards` is as good as set. With no answer the
    screen says to send `clock sync` on it. Then `ver`, compared with the file's version: another
    version means the install failed or rolled back, and the screen says to check `ota status`.
  - On no answer to `ota install`: it waits, logs in, and sends `ota install` again.
  - On `Err - nothing complete staged`: an earlier install ran; it confirms at once, then the clock
    and `ver`.
  - Resume or a restart during the confirming logins goes on with them, counted from the `OK`.
- **Log.** Each session event is appended to `/OTA/ota_log.csv` on the SD card (`utc, unix,
  uptime_ms, event, detail`): start, resume, pause and the repeater's name; every login (route,
  timestamp, answer delay), PATH packet and window (the op, or the block and its fragments, and
  whether it is a probe); every request (size, timestamp), its TX done (`tx_done`: how long it waited
  in the radio's queue; `tx_failed` if the radio gave up), and its answer (status, the repeater's
  state, the time since TX done and since queueing, and what INFO, LEAVES, STATUS or DATA report;
  `late_answer` with how far past the timeout); unanswered windows, quiet rests, route
  changes, phase changes, stops, and the install's CLI commands and replies. Past 512 KB it moves
  to `ota_log.old.csv`.
- **Abort.** **Abort on the repeater** sends ABORT after a confirmation. It isn't held to the
  budget: when not logged in, the login goes first, and every try (login or ABORT) is 30 s after
  the last. Three unanswered tries stop the session; then use `ota abort` at the repeater.
- **While a session runs, other logins to that repeater from this device are refused.** This
  covers the Repeater admin app, PCES, Ping and Telemetry: a guest login would take the session's
  admin rights, and a flooded one resets the repeater's route back to us.

Code: `src/helpers/PcesOtaMota.{h,cpp}` (file checks), `src/helpers/PcesOtaSender.{h,cpp}` (the
session, plain C++), `src/ui-touch/PcesOtaApp.h` (the screen and the device side), and the
`uiOta*` helpers in `src/MyMesh.h`.

Host test against the real receiver (`PcesOta` from a PCES-Firmware checkout; the command is in the
file's header): `test/test_pces_ota_sender.cpp`. It covers:
- the file checks and the streaming merkle root;
- the pacing formulas;
- a clean transfer, staged byte for byte;
- the probe;
- the stop rules, and the quiet spell and 24-hour stop;
- install with and without a lost answer; the confirming logins with a repeater that takes 7
  minutes to boot, one that never answers (13 logins, then the stop at the hour), and a pause
  in the middle; `time` unanswered;
- the transmission hold;
- lossy runs (5 to 50 % lost each way) with a repeater reboot and a sender restart in the middle.

`test/gen_pces_mota_files.py` makes `.mota` files with PCES-Firmware's own `motalib` and
`make_delta`: a real detools delta, full images (signed, an exact block multiple, one block, 256-byte
blocks) and tampered copies. Given that directory, the host test checks every file and sends each
valid one through the simulated repeater.

On air, 2026-12-06: T-Deck to a SenseCAP Solar (`SenseCap_Solar_repeater_pces_ota`) as a direct
neighbour (route P zero hops, not yet over a relay). The 6-block delta from the release image
v1.18.0-pces_v1.1.0 (body `2705310c2373b77b`) to a bench build v1.18.0-pces_v1.1.63 (body
`dbac199714fb1fb9`, the same source with another version): 16 windows, 15 answered; install
confirmed, then `ver` and `ota image` on the repeater gave the new version and body, `ota status`
idle, boot normal. The way back (v1.1.63 to v1.1.0) the same way: `ota image` gave body
`2705310c2373b77b` again. During that transfer both the repeater and the T-Deck were power-cycled
mid-transfer: the session came back paused on the T-Deck, Resume logged in again, and the transfer
went on to install. Over one relay, 2026-12-07: v1.1.0 to v1.1.63 again, route P the relay's
hash; installed, `ver` and `ota image` gave v1.1.63 and body `dbac199714fb1fb9`. The T-Deck was
flashed mid-run with the logging build and resumed; the session log covers the rest of that run.
Route P was `F7C3` (one relay, 2-byte hashes) throughout. Answer delays through the relay: login
1.6 to 3.0 s, STATUS 1.3 s, DATA 2.7 s, INFO 4.3 s; spacing between DATA fragments 4.0 s after a
68-byte fragment, 5.8 s after a full one. One INFO went unanswered within its 6.1 s timeout and the
next was answered after 4.3 s: INFO through a relay is the closest margin seen. The install took
3 min 6 s: `ota install` answered OK in 3 s, the 2-minute reboot wait, a login (1.6 s), a `ver`
without a reply, and a second `ver` answered in 1.9 s.

The spec then changed (PCES-Firmware `cae2987`): the timeout takes the largest answer (7.4 s over
one relay at SF7 / 62.5 kHz), counts from TX done, and a late answer still counts. Those changes
are in, and the log separates queueing from time on air. The runs with that build, all on
2026-12-07 over the same relay (`F7C3`) to NH-AUBURN:

- **v1.1.63 to v1.1.0, 60 windows an hour.** 6 blocks staged in 17 minutes; installed, `ver`
  gave v1.1.0 at the first try. Every request, login, PATH and CLI command logged its TX done.
  From queueing to TX done took 0.2 s for INFO and STATUS and 0.57 s for a full DATA fragment,
  which is mostly the packet's own time on air (TX done comes when the packet has gone out);
  twice 1.0 to 1.2 s, waiting for a clear channel. Answers came 1.1 to 2.4 s after TX done
  (INFO 1.8 s, STATUS 1.1 s, LEAVES 1.3 s, MANIFEST 1.8 to 2.2 s, DATA 1.4 to 2.4 s, login 1.5
  to 2.7 s); the DATA timeouts were 8.5 to 9.3 s. Two DATA windows in a row went unanswered and
  no late answer followed, so both were lost on air, not slow; the next probe was answered. 57
  fragments went out for the 6 blocks; at least 4 were lost.
- **Wrong base.** With the repeater on v1.1.0, the v1.1.63-to-v1.1.0 delta: the login was
  answered, INFO reported body `2705310c2373b77b` (v1.1.0) and state idle, and the session
  stopped at once with "The delta was made from another image than the one running." No
  MANIFEST or DATA went out, and nothing was staged.
- **v1.1.0 to v1.1.63 at the default 6 windows an hour.** 13 windows, each 10 minutes after the
  last, staged the 6 blocks in 2 h 10 min with one login. 12 were answered; the unanswered one
  (a two-fragment resend) was followed by an answered probe. Answers came 1.1 to 4.0 s after TX
  done (the 4.0 s one after a 1 s wait for a clear channel at our end). 47 fragments went out; at
  least 3 were lost. `ota install` was answered OK in 2.5 s. The T-Deck was restarted 3.5
  minutes later, before its own login and `ver` (the session came back paused, still
  installing); the repeater then reported `ver` v1.18.0-pces_v1.1.63, `ota image` body
  `dbac199714fb1fb9`, and `ota status` idle, boot normal.
- **Abort.** v1.1.63 to v1.1.0 at 60 windows an hour. With 3 of the 6 blocks staged, **Abort on
  the repeater** was tapped while a DATA window waited for its answer. The window ran to its
  timeout, the ABORT went out at once, and its answer came 1.4 s after TX done with status OK
  and state idle; the session stopped as aborted. This run lost more answers than the others
  (2 of the first 3 INFO, one STATUS, one answer in each of two MANIFEST windows), each followed
  by an answered window.

No answer came late in any of these runs, so the late-answer path has run only in the host tests.

## Not done in this proof of concept

- No automatic test-send over the new route (it stays "unverified"); **Trace route** is the manual test.
- LINK is encoded and decoded but has no screen.
- The target picker lists favourites only, as the firmware updater's repeater picker does. For any other contact, use **PCES route** on it.
