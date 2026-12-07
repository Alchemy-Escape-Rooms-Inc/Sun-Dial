// ============================================================
//  SunDial_Bridge.ino
//  ESP32-S3
//
//  Logic:
//    - Watch 6 input pins from the SunDial Arduino. HOUSE_1..5 are
//      each pulsed HIGH for ~2s when their symbol is correctly
//      chosen; HOUSE_6 is pulsed HIGH for ~3s on a WRONG guess
//      (the controller's red-bezel branch drives it).
//    - Pin events are captured in hardware ISRs (rising edge) so
//      MQTT/WiFi work in loop() can never block long enough to
//      miss a pulse.
//    - On each rising edge, publish "true" (NOT retained) to that
//      symbol's MQTT topic. M3 owns the round / SOLVED logic.
//      Retained was removed in 4.1.0: a retained "true" replays into
//      M3 on reconnect and re-fires the Correct/Solved events.
//    - On PUZZLE_RESET / RESET (and at boot), wipe any retained
//      residue off the broker, then publish "false" (not retained)
//      to all 5 symbol topics so M3 sees a clean slate.
//
//  Wiring:
//    Arduino HOUSE_1..6 -> level shifter -> ESP32 GPIO 4,5,6,7,15,16
//    Arduino GND        -> ESP32 GND
//
//  Symbol mapping (HOUSE_n -> ESP32 GPIO -> Symbol):
//    HOUSE_1 -> GPIO 4  -> Bottle
//    HOUSE_2 -> GPIO 5  -> Crab
//    HOUSE_3 -> GPIO 6  -> Turtle
//    HOUSE_4 -> GPIO 7  -> Coconut
//    HOUSE_5 -> GPIO 15 -> Trident
//    HOUSE_6 -> GPIO 16 -> Wrong   (wrong-guess pulse, 4.4.0)
//
//  MQTT topics (publish, not retained):
//    MermaidsTale/SunDial/Bottle    "true" | "false"
//    MermaidsTale/SunDial/Crab      "true" | "false"
//    MermaidsTale/SunDial/Turtle    "true" | "false"
//    MermaidsTale/SunDial/Coconut   "true" | "false"
//    MermaidsTale/SunDial/Trident   "true" | "false"
//    MermaidsTale/SunDial/Wrong     "true" | "false"
//
//  MQTT topics (publish, not retained):
//    MermaidsTale/SunDial/status    ONLINE, HEARTBEAT, STATUS, OK
//    MermaidsTale/SunDial/log       mirrored serial output
//
//  MQTT topics (subscribe; PONG is answered back on this topic):
//    MermaidsTale/SunDial/command   PING | STATUS | RESET |
//                                    PUZZLE_RESET | CLEAR_STATUS
//
//  4.3.0 — hang recovery (board hung silently ~2-5min after connect
//  3x on 2026-07-15/16; root cause unknown, puzzle logic unchanged):
//    - 30s task watchdog reboots the chip if loop() ever stalls.
//    - 2min offline self-reboot catches wedges where loop() still
//      runs but WiFi/MQTT never recovers.
//    - LWT: broker publishes retained OFFLINE to /status when the
//      connection dies, so WatchTower sees the death without a PING.
//    - Heartbeat 5min -> 5s (MANIFEST.h) to match the fleet.
//
//  4.4.0 — wrong-guess reporting: the controller Arduino has always
//  pulsed HOUSE_6 HIGH (~3s, the red-bezel branch) on an incorrect
//  choose-button press, but the bridge never watched it. A 6th input
//  (GPIO 16) now publishes MermaidsTale/SunDial/Wrong "true" per
//  wrong guess so the AI character can tell players the combination
//  was incorrect. Same ISR + confirm-window path as the symbols;
//  reset/boot publish "false" on it like the rest. Requires wiring
//  Arduino HOUSE_6 (D7) through the level shifter to GPIO 16.
//
//  4.5.0 — guided-mode support (controller Nano v2, 2026-09-11):
//    - TRIGGER OUT: GPIO 17 -> Nano A6 (10k pulldown on the Nano side).
//      A 500 ms HIGH pulse tells the Nano "start over at step 1". Fired on
//      MermaidsTale/GameStart (any payload) and on PUZZLE_RESET. GameStart
//      arriving within 3 s of (re)subscribing is ignored: that is a retained
//      replay, not a real start, and must not reset a live puzzle.
//    - NANO SERIAL IN: Nano D1 (TX, 5V) -> divider (2k2 top / 3k3 bottom)
//      -> GPIO 18 (Serial1 RX, 115200). The Nano's own prints are parsed:
//        "outer counter = N" -> MermaidsTale/SunDial/Outer  N
//        "inner counter = N" -> MermaidsTale/SunDial/Inner  N
//      every other line is mirrored to MermaidsTale/SunDial/nano (deduped,
//      max ~20/s) so the dial can be watched without a USB cable.
// ============================================================

#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_task_wdt.h>
#include <ArduinoOTA.h>   // 4.6.0: MANDATORY per mqtt-protocol.md (2026-09-22): wireless re-flash
#include "MANIFEST.h"  // single source of truth for device identity/broker/heartbeat

#define FW_VERSION FIRMWARE_VERSION

const char* WIFI_SSID = "AlchemyGuest";
const char* WIFI_PASS = "VoodooVacation5601";
static const char* OTA_PASSWORD = WIFI_PASS;   // protocol: OTA password = Wi-Fi password
bool otaReady = false;

const char*    MQTT_HOST   = BROKER_IP;
const uint16_t MQTT_PORT   = BROKER_PORT;
const char*    TOPIC_CMD   = "MermaidsTale/SunDial/command";
const char*    TOPIC_STAT  = "MermaidsTale/SunDial/status";
const char*    TOPIC_LOG   = "MermaidsTale/SunDial/log";
const char*    TOPIC_GAMESTART = "MermaidsTale/GameStart";     // 4.5.0: pulse the Nano
const char*    TOPIC_OUTER = "MermaidsTale/SunDial/Outer";     // 4.5.0: outer ring position
const char*    TOPIC_INNER = "MermaidsTale/SunDial/Inner";     // 4.5.0: inner ring position
const char*    TOPIC_NANO  = "MermaidsTale/SunDial/nano";      // 4.5.0: mirrored Nano serial
const char*    TOPIC_CLUE  = "MermaidsTale/SunDial/Clue";      // 4.6.0: current clue 1..5 / 0 idle / solved (retained) for the sky video board

// 4.5.0 Nano link
const int      TRIGGER_OUT_PIN   = 17;    // -> Nano A6
const int      NANO_RX_PIN       = 13;    // <- Nano D1 via divider (4.6.2: moved off GPIO 18, which sinks to 0 V when powered = damaged)
const unsigned long TRIGGER_PULSE_MS     = 500;
// 4.8.0: RESTART KNOCK. The controller's carrier board has no A6 pad, so the
// GPIO 17 wire can never be connected. The five symbol wires (HOUSE_PINS 0..4)
// are unused since 4.7.0, so the restart now also goes back down them: driven
// HIGH/LOW every KNOCK_STEP_MS, three times, then released to inputs again.
// SpinStop v3.6.0 restarts on four edges in that rhythm. Which wire is which no
// longer matters (the bridge-side wiring is shifted): all five carry the knock.
const unsigned long KNOCK_STEP_MS        = 100;
const int           KNOCK_LEVELS         = 6;     // HIGH,LOW,HIGH,LOW,HIGH,LOW then release
const int           KNOCK_PINS           = 5;     // HOUSE_PINS[0..4]; [5] (GPIO 16) was never wired
const unsigned long KNOCK_QUIET_MS       = 300;   // ignore our own edges this long after releasing
const unsigned long GAMESTART_GUARD_MS   = 3000;  // ignore GameStart this soon after subscribing (retained replay)
const unsigned long NANO_MIRROR_MIN_GAP_MS = 50;  // ~20 lines/s max on /nano

const int NUM_PINS = 6;
const int HOUSE_PINS[NUM_PINS] = { 4, 5, 6, 7, 15, 16 };
const char* const SYMBOL_TOPICS[NUM_PINS] = {
  "MermaidsTale/SunDial/Bottle",
  "MermaidsTale/SunDial/Crab",
  "MermaidsTale/SunDial/Turtle",
  "MermaidsTale/SunDial/Coconut",
  "MermaidsTale/SunDial/Trident",
  "MermaidsTale/SunDial/Wrong"   // HOUSE_6: wrong-guess pulse (4.4.0)
};

// 4.7.0: SOLVES FROM THE SERIAL LINE. The five HOUSE wires on the bridge side
// no longer match HOUSE_PINS (10-16: the bottle answer arrived on GPIO 5 =
// Crab) and the owner will not rewire, so the symbol topic now comes from the
// controller's own text: "step=N ..." says which question is open and
// "choose ... -> CORRECT" says it was solved. The HOUSE pins are still read
// and logged ("[PIN n HIGH] (not published)") but publish nothing.
// 0 = old behaviour (HOUSE wires publish).
#define SOLVE_FROM_SERIAL 1
const char* const STEP_TOPICS[5] = {      // SpinStop v3.3+ step order
  "MermaidsTale/SunDial/Bottle",          // 1 bottle
  "MermaidsTale/SunDial/Turtle",          // 2 turtle
  "MermaidsTale/SunDial/Coconut",         // 3 coconut
  "MermaidsTale/SunDial/Crab",            // 4 skull (topic keeps its old name)
  "MermaidsTale/SunDial/Trident"          // 5 trident
};
int currentStep = 0;                      // 1..5 while a question is open, 0 = none

const unsigned long HEARTBEAT_INTERVAL_MS = HEARTBEAT_MS;  // 5 seconds, from MANIFEST.h

// Hang recovery (4.3.0). The watchdog timeout must exceed the worst
// blocking path in loop(): ensureWiFi's 10s wait (fed inside) plus a
// blocking mqtt.connect() attempt.
const uint32_t      WDT_TIMEOUT_S     = 30;
const unsigned long MQTT_RETRY_MS     = 3000;    // min gap between connect attempts
const unsigned long OFFLINE_REBOOT_MS = 120000;  // no broker for 2min -> restart

// Glitch rejection (added 4.2.0). Wire logs on 2026-07-09 show phantom
// edges on several pins at once right at power-on (18:03:10: three
// symbols "true" 60ms after boot) — electrical noise while the Arduino
// side powers up, not guest input.
//   - Edges within BOOT_EDGE_MASK_MS of boot are discarded outright.
//   - Any other edge must still read HIGH after EDGE_CONFIRM_MS before
//     it is published. Real pulses hold ~2s; noise doesn't survive 30ms.
const unsigned long BOOT_EDGE_MASK_MS = 3000;
const unsigned long EDGE_CONFIRM_MS   = 30;

// Set HIGH by the ISR on a rising edge. Cleared by loop() once consumed.
volatile bool pendingEdge[NUM_PINS] = { false, false, false, false, false, false };

// millis() when a drained edge started its confirm window; 0 = none.
unsigned long edgeSeenMs[NUM_PINS] = { 0, 0, 0, 0, 0, 0 };

unsigned long bootMs = 0;
unsigned long lastHeartbeatMs = 0;
unsigned long lastMqttOkMs = 0;      // last time the broker connection was up
unsigned long lastMqttAttemptMs = 0; // last connect attempt (retry backoff)
unsigned long triggerHighMs = 0;      // 0 = trigger line idle
int           knockStep     = 0;      // 4.8.0: 0 = idle, 1..KNOCK_LEVELS = level being held
unsigned long knockStepMs   = 0;
unsigned long knockEndMs    = 0;      // 0 = no knock just finished
unsigned long subscribedMs = 0;       // when we last (re)subscribed; GameStart guard
char  nanoLine[96];
int   nanoLineLen = 0;
char  nanoLastMirror[96] = {0};
unsigned long nanoLastMirrorMs = 0;
int   lastOuter = -1;
int   lastInner = -1;

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

// One ISR per pin. Kept tiny — no Serial, no MQTT, no delay.
void IRAM_ATTR isrPin0() { pendingEdge[0] = true; }
void IRAM_ATTR isrPin1() { pendingEdge[1] = true; }
void IRAM_ATTR isrPin2() { pendingEdge[2] = true; }
void IRAM_ATTR isrPin3() { pendingEdge[3] = true; }
void IRAM_ATTR isrPin4() { pendingEdge[4] = true; }
void IRAM_ATTR isrPin5() { pendingEdge[5] = true; }
void (*const ISRS[NUM_PINS])() = { isrPin0, isrPin1, isrPin2, isrPin3, isrPin4, isrPin5 };

void logLine(const char* msg) {
  Serial.println(msg);
  if (mqtt.connected()) mqtt.publish(TOPIC_LOG, msg);
}

void publishAllSymbols(const char* value) {
  for (int i = 0; i < NUM_PINS; i++) {
    mqtt.publish(SYMBOL_TOPICS[i], value, false);
  }
}

// Publish a retained empty payload to each symbol topic. This deletes
// any retained message still stored on the broker (including leftovers
// from firmware <= 4.0.0, which published retained values).
void wipeRetainedSymbols() {
  for (int i = 0; i < NUM_PINS; i++) {
    mqtt.publish(SYMBOL_TOPICS[i], "", true);
  }
}

void publishHeartbeat() {
  char buf[80];
  unsigned long uptime = (millis() - bootMs) / 1000UL;
  snprintf(buf, sizeof(buf), "HEARTBEAT:RUNNING:UP%lus:RSSI%d",
           uptime, WiFi.RSSI());
  mqtt.publish(TOPIC_STAT, buf);
}

void publishStatus() {
  char buf[160];
  unsigned long uptime = (millis() - bootMs) / 1000UL;
  snprintf(buf, sizeof(buf),
           "STATUS:RUNNING:UP%lus:RSSI%d:VER%s:OUTER%d:INNER%d:IP:%s:OTA:%d",
           uptime, WiFi.RSSI(), FW_VERSION, lastOuter, lastInner,
           WiFi.localIP().toString().c_str(), OTA_PORT);
  mqtt.publish(TOPIC_STAT, buf);
}

void resetSymbols() {
  noInterrupts();
  for (int i = 0; i < NUM_PINS; i++) pendingEdge[i] = false;
  interrupts();
  for (int i = 0; i < NUM_PINS; i++) edgeSeenMs[i] = 0;
  wipeRetainedSymbols();
  publishAllSymbols("false");
  logLine("[RESET] all symbols set to false");
}

// 4.5.0: raise the trigger line; loop() drops it after TRIGGER_PULSE_MS.
void pulseNano(const char* why) {
  digitalWrite(TRIGGER_OUT_PIN, HIGH);
  triggerHighMs = millis();
  if (triggerHighMs == 0) triggerHighMs = 1;
  char buf[64];
  snprintf(buf, sizeof(buf), "[NANO] trigger pulse + knock (%s)", why);
  logLine(buf);
  for (int i = 0; i < KNOCK_PINS; i++) {          // 4.8.0: start the knock
    detachInterrupt(digitalPinToInterrupt(HOUSE_PINS[i]));
    pinMode(HOUSE_PINS[i], OUTPUT);
    digitalWrite(HOUSE_PINS[i], HIGH);
  }
  knockStep = 1;
  knockStepMs = millis();
}

void releaseKnockPins() {
  for (int i = 0; i < KNOCK_PINS; i++) {
    pinMode(HOUSE_PINS[i], INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(HOUSE_PINS[i]), ISRS[i], RISING);
  }
  knockStep = 0;
  knockEndMs = millis();
  if (knockEndMs == 0) knockEndMs = 1;
}

void serviceKnock() {
  if (knockStep != 0 && millis() - knockStepMs >= KNOCK_STEP_MS) {
    knockStepMs += KNOCK_STEP_MS;
    if (knockStep >= KNOCK_LEVELS) { releaseKnockPins(); return; }
    knockStep++;
    for (int i = 0; i < KNOCK_PINS; i++) digitalWrite(HOUSE_PINS[i], (knockStep & 1) ? HIGH : LOW);
  }
  if (knockEndMs != 0 && millis() - knockEndMs >= KNOCK_QUIET_MS) knockEndMs = 0;
}

void serviceTriggerPulse() {
  if (triggerHighMs != 0 && millis() - triggerHighMs >= TRIGGER_PULSE_MS) {
    digitalWrite(TRIGGER_OUT_PIN, LOW);
    triggerHighMs = 0;
  }
}

// 4.6.0: current clue for the sky-writing video (retained; 0 = idle boat).
void publishClueStr(const char* v) {
  if (mqtt.connected()) mqtt.publish(TOPIC_CLUE, v, true);
  char buf[48]; snprintf(buf, sizeof(buf), "[CLUE] %s", v); logLine(buf);
}
void publishClue(int n) { char v[8]; snprintf(v, sizeof(v), "%d", n); publishClueStr(v); }

// 4.5.0: one complete line from the Nano.
void handleNanoLine(char* line) {
  // trim leading spaces (the Nano prints " reset wheels")
  while (*line == ' ') line++;
  if (*line == 0) return;
  int n;
  if (sscanf(line, "outer counter = %d", &n) == 1) {
    lastOuter = n;
    char v[8]; snprintf(v, sizeof(v), "%d", n);
    if (mqtt.connected()) mqtt.publish(TOPIC_OUTER, v, false);
    return;
  }
  if (sscanf(line, "inner counter = %d", &n) == 1) {
    lastInner = n;
    char v[8]; snprintf(v, sizeof(v), "%d", n);
    if (mqtt.connected()) mqtt.publish(TOPIC_INNER, v, false);
    return;
  }
  // 4.6.0: SpinStop controller v3.1 prints "step=N clues=... answer=..." when a
  // new question starts, "SOLVED - all symbols" at the end and "attract ..." when
  // idle. Publish the clue number RETAINED so the sky video board (SunDialSky)
  // can pick the right clouds even after a reboot.
  if (sscanf(line, "step=%d", &n) == 1) { publishClue(n); currentStep = (n >= 1 && n <= 5) ? n : 0; }
  else if (strncmp(line, "SOLVED", 6) == 0) { publishClueStr("solved"); currentStep = 0; }
  else if (strncmp(line, "attract", 7) == 0) { publishClue(0); currentStep = 0; }
  else if (strncmp(line, "game start", 10) == 0) { currentStep = 0; }
#if SOLVE_FROM_SERIAL
  if (strncmp(line, "choose ", 7) == 0 && strstr(line, "-> CORRECT")) {
    char buf[96];
    if (currentStep >= 1 && currentStep <= 5) {
      if (mqtt.connected()) mqtt.publish(STEP_TOPICS[currentStep - 1], "true", false);
      snprintf(buf, sizeof(buf), "[SOLVE] step %d -> %s = true", currentStep, STEP_TOPICS[currentStep - 1]);
    } else {
      snprintf(buf, sizeof(buf), "[SOLVE] CORRECT but step unknown (bridge rebooted mid-game?) - nothing sent");
    }
    logLine(buf);
  }
#endif
  // The Nano prints a bare number + " off" per LED at boot; skip that chatter.
  if (strcmp(line, "off") == 0 || (line[0] >= '0' && line[0] <= '9' && line[1] == 0)) return;
  unsigned long now = millis();
  // 4.7.1: the controller prints "choose pin: PRESSED" and, in the same instant,
  // the verdict "choose outer=N inner=M -> wrong|CORRECT" (and "step=N ..." right
  // after the lap time). The 50 ms rate cap threw the second line away every
  // time, so on 11-26 the wire showed 61 presses and not one verdict - nobody
  // watching could tell what the dial thought the players had chosen. These
  // lines now always go out; the cap still applies to everything else.
  bool important = (strncmp(line, "choose ", 7) == 0 && strstr(line, "->") != NULL) ||
                   strncmp(line, "step=", 5) == 0 || strncmp(line, "SOLVED", 6) == 0;
  if (!important) {
    if (strcmp(line, nanoLastMirror) == 0 && now - nanoLastMirrorMs < 2000) return;  // dedupe repeats
    if (now - nanoLastMirrorMs < NANO_MIRROR_MIN_GAP_MS) return;                      // rate cap
  }
  strncpy(nanoLastMirror, line, sizeof(nanoLastMirror) - 1);
  nanoLastMirrorMs = now;
  if (mqtt.connected()) mqtt.publish(TOPIC_NANO, line, false);
}

void pollNanoSerial() {
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == '\r') continue;
    if (c == '\n') {
      nanoLine[nanoLineLen] = 0;
      handleNanoLine(nanoLine);
      nanoLineLen = 0;
    } else if (nanoLineLen < (int)sizeof(nanoLine) - 1) {
      nanoLine[nanoLineLen++] = c;
    } else {
      nanoLineLen = 0;  // overlong garbage: drop the line
    }
  }
}

// 4.6.1: bench tools for the Nano serial wire (GPIO 18).
// SCOPE = watch the pin for 200 ms and report what is on it: number of edges,
// how long it sits HIGH, the shortest pulse, and how many pulses fall in each
// width band. 115200 baud text = pulses in multiples of ~8.7 us with long HIGH
// rests; an I2C bus = ~5 us pulses non-stop; a floating wire = mains-rate junk.
void scopeNanoPin() {
  const unsigned long WINDOW_US = 200000UL;
  unsigned long bands[6] = { 0, 0, 0, 0, 0, 0 };   // <6, 6-12, 12-30, 30-150, 150-2000, >2000 us
  unsigned long edges = 0, highUs = 0, minPulse = 0xFFFFFFFFUL, maxLow = 0;
  int last = digitalRead(NANO_RX_PIN);
  unsigned long start = micros(), lastEdge = start, now = start;
  while ((now = micros()) - start < WINDOW_US) {
    int v = digitalRead(NANO_RX_PIN);
    if (v == last) continue;
    unsigned long w = now - lastEdge;
    edges++;
    if (last == HIGH) highUs += w; else if (w > maxLow) maxLow = w;
    if (w < minPulse) minPulse = w;
    int b = (w < 6) ? 0 : (w < 12) ? 1 : (w < 30) ? 2 : (w < 150) ? 3 : (w < 2000) ? 4 : 5;
    bands[b]++;
    last = v; lastEdge = now;
  }
  if (last == HIGH) highUs += now - lastEdge;
  char buf[200];
  snprintf(buf, sizeof(buf),
           "[SCOPE] pin%d 200ms: edges=%lu high=%lu%% minPulse=%luus maxLow=%luus bands<6:%lu 6-12:%lu 12-30:%lu 30-150:%lu 150-2000:%lu >2000:%lu now=%s",
           NANO_RX_PIN, edges, highUs / (WINDOW_US / 100), edges ? minPulse : 0, maxLow,
           bands[0], bands[1], bands[2], bands[3], bands[4], bands[5], last == HIGH ? "HIGH" : "LOW");
  logLine(buf);
}

void setNanoBaud(long baud) {                      // BAUD n = listen at another speed (until reboot)
  Serial1.end();
  Serial1.begin(baud, SERIAL_8N1, NANO_RX_PIN, -1);
  nanoLineLen = 0;
  char buf[64]; snprintf(buf, sizeof(buf), "[NANO] listening at %ld baud", baud); logLine(buf);
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[32] = {0};
  memcpy(msg, payload, min((unsigned int)31, length));

  // 4.7.0: after a bridge reboot mid-game, take the open step back from our
  // own retained Clue so the next CORRECT still names the right symbol.
  if (strcmp(topic, TOPIC_CLUE) == 0) {
    int n = atoi(msg);
    if (currentStep == 0 && n >= 1 && n <= 5) {
      currentStep = n;
      char buf[48]; snprintf(buf, sizeof(buf), "[SOLVE] step %d restored from retained Clue", n); logLine(buf);
    }
    return;
  }

  if (strcmp(topic, TOPIC_GAMESTART) == 0) {
    // 4.5.0: any GameStart payload restarts the dial - unless it is the
    // retained replay we get right after subscribing.
    if (length == 0) return;                                   // retained-wipe (empty) payload
    if (millis() - subscribedMs < GAMESTART_GUARD_MS) {
      logLine("[NANO] GameStart ignored (arrived right after subscribe = retained replay)");
      return;
    }
    pulseNano("GameStart");
    return;
  }

  if (strcmp(msg, "PING") == 0) {
    // WatchTower protocol: PONG goes back on /command, the same topic
    // the PING arrived on. Our own subscription echoes it back to us;
    // it matches no command so the callback ignores it.
    mqtt.publish(TOPIC_CMD, "PONG");
    Serial.println("[MQTT] PONG");
  } else if (strcmp(msg, "STATUS") == 0) {
    publishStatus();
    Serial.println("[MQTT] STATUS published");
  } else if (strcmp(msg, "RESET") == 0) {
    mqtt.publish(TOPIC_STAT, "OK");
    logLine("[CMD] RESET — rebooting");
    wipeRetainedSymbols();
    publishAllSymbols("false");
    delay(200);
    ESP.restart();
  } else if (strcmp(msg, "PUZZLE_RESET") == 0) {
    mqtt.publish(TOPIC_STAT, "OK");
    logLine("[CMD] PUZZLE_RESET — clearing symbols");
    resetSymbols();
    publishClue(0);                                            // 4.6.0: sky back to the idle boat
    pulseNano("PUZZLE_RESET");
  } else if (strcmp(msg, "SCOPE") == 0) {                      // 4.6.1
    scopeNanoPin();
  } else if (strncmp(msg, "BAUD ", 5) == 0) {                  // 4.6.1
    long b = atol(msg + 5);
    if (b >= 1200 && b <= 1000000) setNanoBaud(b);
  } else if (strcmp(msg, "CLEAR_STATUS") == 0) {
    mqtt.publish(TOPIC_STAT, "OK");
    mqtt.publish(TOPIC_STAT, "", true);  // wipe retained
    logLine("[CMD] CLEAR_STATUS — wiped retained status");
  }
}

// 4.6.0: over-the-air updates (hostname SunDial, port 3232, Wi-Fi password).
void setupOTA() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { digitalWrite(TRIGGER_OUT_PIN, LOW); if (knockStep != 0) releaseKnockPins(); logLine("OTA update starting - back in ~30 s"); });
  ArduinoOTA.onProgress([](unsigned int, unsigned int) { esp_task_wdt_reset(); });   // a slow upload must not trip the 30 s watchdog
  ArduinoOTA.onEnd([]()   { Serial.println("OTA done, rebooting"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", (unsigned)e); });
  ArduinoOTA.begin();
  otaReady = true;
  char buf[64]; snprintf(buf, sizeof(buf), "OTA ready %s:%d", WiFi.localIP().toString().c_str(), OTA_PORT); logLine(buf);
}

void ensureWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    esp_task_wdt_reset();
    delay(200);
  }
}

void ensureMqtt() {
  if (mqtt.connected()) return;
  if (millis() - lastMqttAttemptMs < MQTT_RETRY_MS) return;
  lastMqttAttemptMs = millis();
  String clientId = String(DEVICE_NAME) + "-" + String(random(0xffff), HEX);
  // LWT: broker publishes retained OFFLINE to /status if this
  // connection dies (keepalive timeout ~22s after a silent hang).
  if (mqtt.connect(clientId.c_str(), TOPIC_STAT, 0, true, "OFFLINE")) {
    mqtt.subscribe(TOPIC_CMD);
    mqtt.subscribe(TOPIC_GAMESTART);           // 4.5.0
    mqtt.subscribe(TOPIC_CLUE);                // 4.7.0: retained, restores currentStep after a reboot
    subscribedMs = millis();
    mqtt.publish(TOPIC_STAT, "ONLINE", true);  // retained: overwrite stale OFFLINE
    Serial.println("[MQTT] ONLINE published");
  }
}

void setup() {
  Serial.begin(115200);
  bootMs = millis();

  // Task watchdog on the loop task: if loop() ever stalls (blocked
  // call, interrupt storm), the chip panics and reboots itself.
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtCfg = {};
  wdtCfg.timeout_ms = WDT_TIMEOUT_S * 1000;
  wdtCfg.idle_core_mask = 0;
  wdtCfg.trigger_panic = true;
  esp_task_wdt_reconfigure(&wdtCfg);  // core 3.x inits the WDT itself
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
  pinMode(TRIGGER_OUT_PIN, OUTPUT);
  digitalWrite(TRIGGER_OUT_PIN, LOW);
  pinMode(NANO_RX_PIN, INPUT_PULLUP);                  // idle-high so an unwired RX reads silence, not noise
  Serial1.begin(115200, SERIAL_8N1, NANO_RX_PIN, -1);  // 4.5.0: RX only from the Nano
  for (int i = 0; i < NUM_PINS; i++) {
    pinMode(HOUSE_PINS[i], INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(HOUSE_PINS[i]), ISRS[i], RISING);
  }
  ensureWiFi();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  ensureMqtt();
  // Clean slate on boot so M3 sees a known state. The retained wipe
  // also clears anything left on the broker by older firmware.
  wipeRetainedSymbols();
  publishAllSymbols("false");
  lastMqttOkMs = millis();
  Serial.printf("SunDial Bridge ready (FW %s)\n", FW_VERSION);
}

void loop() {
  esp_task_wdt_reset();
  ensureWiFi();
  if (!otaReady && WiFi.status() == WL_CONNECTED) setupOTA();   // 4.6.0
  if (otaReady) ArduinoOTA.handle();
  ensureMqtt();
  mqtt.loop();
  serviceTriggerPulse();   // 4.5.0
  serviceKnock();          // 4.8.0
  pollNanoSerial();        // 4.5.0

  // Offline self-reboot: loop() can be alive while the WiFi/MQTT
  // stack is wedged (the watchdog can't see that). If the broker has
  // been unreachable for OFFLINE_REBOOT_MS, restart and start clean.
  if (mqtt.connected()) {
    lastMqttOkMs = millis();
  } else if (millis() - lastMqttOkMs >= OFFLINE_REBOOT_MS) {
    Serial.println("[WDT] no broker for 2min — restarting");
    ESP.restart();
  }

  // Drain pending edges captured by ISRs. Each edge opens a confirm
  // window; the pin must still be HIGH when it closes or the edge is
  // dropped as noise. No dedupe and no counting — M3 owns that.
  unsigned long nowMs = millis();
  for (int i = 0; i < NUM_PINS; i++) {
    if (i < KNOCK_PINS && (knockStep != 0 || knockEndMs != 0)) {   // 4.8.0: our own knock, not the controller talking
      pendingEdge[i] = false;
      edgeSeenMs[i] = 0;
      continue;
    }
    if (pendingEdge[i]) {
      noInterrupts();
      pendingEdge[i] = false;
      interrupts();

      if (nowMs - bootMs < BOOT_EDGE_MASK_MS) {
        Serial.printf("[PIN %d] edge ignored (boot mask)\n", HOUSE_PINS[i]);
      } else if (edgeSeenMs[i] == 0) {
        edgeSeenMs[i] = nowMs;
      }
    }

    if (edgeSeenMs[i] != 0 && nowMs - edgeSeenMs[i] >= EDGE_CONFIRM_MS) {
      edgeSeenMs[i] = 0;
      if (digitalRead(HOUSE_PINS[i]) == HIGH && SOLVE_FROM_SERIAL) {
        Serial.printf("[PIN %d HIGH] (not published - SOLVE_FROM_SERIAL)\n", HOUSE_PINS[i]);
      } else if (digitalRead(HOUSE_PINS[i]) == HIGH) {
        mqtt.publish(SYMBOL_TOPICS[i], "true", false);
        Serial.printf("[PIN %d HIGH] %s = true\n",
                      HOUSE_PINS[i], SYMBOL_TOPICS[i]);
      } else {
        Serial.printf("[PIN %d] edge dropped (glitch, low at confirm)\n",
                      HOUSE_PINS[i]);
      }
    }
  }

  unsigned long now = millis();
  if (now - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = now;
    if (mqtt.connected()) publishHeartbeat();
  }
}
