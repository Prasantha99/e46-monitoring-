/*
  bridge_standalone.ino  -  LilyGO T-CAN485 in the E46 330ci, TEMPORARY standalone firmware (9 Dec 2026)

  1. Shift beeper (Modifry style): buzzer IO32 (active LOW), beeps 1800/1850/1900 Hz + tone 1950 Hz (buzzer's loud band), 55 ms beeps at 5700 / 5900 / 6100 rpm,
     continuous tone from 6350 until rpm < 6300. Faster climb = faster beeps (nothing else programmed).
     Cold engine (oil temp, CAN 0x545): redline 3500 (<40 C) / 4000 (<46) / 4500 (<54) / 5000 (<64) / 5500 (<78) / 6000 (<95) /
     6500 (>= 95 C); the whole beep pattern moves down with it (beeps at redline - 800/600/400, tone at redline - 150).
     Warm-up chime (3 rising notes) once when the oil first reaches 95 C.
     Early warnings = ding-dong x2: oil 115 C (2000/1800 Hz), coolant 105 C (4200/2100 Hz).
     Critical = 3 x 1 s: oil 125 C warble 1800-2000 Hz, coolant 110 C siren 1900<->4300 Hz (repeats every 60 s).
  2. Exhaust valve (STX882 315 MHz, DATA IO25): self-test at power-up CLOSE -> OPEN -> CLOSE (2 s apart),
     then automatic: OPEN once rpm has stayed > 3700 for 3 s, CLOSE once rpm has stayed < 2500 for 3 s
     (also closes 3 s after CAN is lost).
     Only the two exhaust codes can ever be sent (hard whitelist). Repeats from NVS "exhaust"/"repeats" (default 10).
  3. Engine data to the Android head unit over BLUETOOTH CLASSIC, posing as an ELM327 OBD adapter named
     "E46 OBDII". Use any OBD app (Car Scanner, Torque, RealDash: connection type ELM327 Bluetooth).
     Answers mode 01 PIDs from the CAN data it hears: 05 coolant, 0C rpm, 0D speed, 11 throttle, 5C oil temp.
     WiFi is NOT used (wireless CarPlay needs it).
  4. Same data over Bluetooth LOW ENERGY (read-only GATT notify, 10 Hz) for the offline dashboard webpage
     `..\e46_dash_web` (Chrome Web Bluetooth on the head unit). Packet layout: see blePoll().

  CAN: PT-CAN 500 kbps, LISTEN-ONLY (never transmits, never ACKs). CAN_SE IO23 LOW, RX IO26, TX IO27.
  Decoding (from E46 CAN docs, VERIFY with the 'd' dump in the car):
    0x316 DME1: rpm = (b3<<8 | b2) / 6.4
    0x329 DME2: coolant C = b1 * 0.75 - 48.373, throttle (pedal) % = b5 * 0.390625 (ms4x.net, 10 Dec)
    0x545 DME4: oil C = b4 - 48.373
    0x153 ASC1: speed km/h = ((b2<<8 | b1) >> 3) * 0.0625
  BEFORE CONNECTING TO THE CAR: the LilyGO may have a 120 R CAN terminator fitted. Measure CAN H-L on the
  unpowered LilyGO: ~120 R = terminator fitted -> remove it (the car bus is already terminated).

  Serial (115200): o / c = manual OPEN / CLOSE, a = auto exhaust on/off, r<n> = repeats 1..20 (saved),
  s = status, v = live values every 1 s on/off, d = dump raw frames 0x153/0x316/0x329/0x545 for 2 s,
  g = bench simulation (1st -> 2nd -> 3rd pull, lift at 6200, idle), q = stop simulation,
  w = play the warm-up chime, t<C> = fake oil temp for the bench (t999 = back to CAN; t106 / t116 = oil alerts),
  p = TPMS + peak values, x = reset all-time peaks, iPF <hexID> = set a wheel's RF sensor ID (PF DF PR DR).
  5. Peak oil / coolant / rpm / speed: this drive (reset at power-up) + all-time (NVS "peaks", saved <= 1x/min).
  6. RF TPMS (owner 10 Dec: RF only, BLE sensors dropped): CC1101 433.92 MHz receive-only, BMW Gen5 decoder from
     cc1101_test\stage4d_oversample, in its own task. Works once a CC1101 is soldered on (none fitted 10 Dec).
  Board: ESP32 Dev Module, Huge APP, core 3.3.x. Libraries: rc-switch.
*/

#include <RCSwitch.h>
#include <Preferences.h>
#include <BluetoothSerial.h>
#include <Update.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include "driver/twai.h"

static const int PIN_BUZ = 32, PIN_TX = 25, PIN_5V_EN = 16, PIN_LED = 4, PIN_CC1101_CSN = 5;
static const int PIN_CAN_RX = 26, PIN_CAN_TX = 27, PIN_CAN_SE = 23;

// ---------------- live engine data ----------------
struct Live {
  float rpm = 0, coolant = 0, oil = 0, thr = 0, speed = 0;
  uint32_t tRpm = 0, tDme2 = 0, tDme4 = 0, tSpd = 0;   // millis() of last update, 0 = never
  uint32_t n316 = 0, n329 = 0, n545 = 0, n153 = 0, nAll = 0;
} live;
bool fresh(uint32_t t, uint32_t maxAge) { return t && millis() - t < maxAge; }
bool rpmValid() { return fresh(live.tRpm, 500); }

// ---------------- buzzer / shift beeper ----------------
void buzzOff() { ledcDetach(PIN_BUZ); pinMode(PIN_BUZ, OUTPUT); digitalWrite(PIN_BUZ, HIGH); }
void buzzOn(int hz) { ledcAttach(PIN_BUZ, hz, 8); ledcWriteTone(PIN_BUZ, hz); }

// Owner 11 Dec: continuous tone moved +50 rpm (redline - 150, hot 6350); warning beeps unchanged (redline - 800/600/400).
static const int TONE_BELOW_REDLINE = 150, BEEPS_BELOW_REDLINE = 200;
static const int SHIFT_RPM = 6500 - TONE_BELOW_REDLINE, STEP_RPM = 200, N_WARN = 3, REARM_RPM = 150, TONE_OFF_HYST = 50;
static const int SHIFT_HZ = 1950, BEEP_MS = 55, MIN_GAP_MS = 30;          // continuous tone (owner 11 Dec; loud band 1800-2000)
static const int WARN_HZ[3] = {1800, 1850, 1900};                       // warning beeps 1/2/3: pitch rises toward redline
bool warnArmed[N_WARN] = {true, true, true};
bool shiftTone = false, beeping = false;
uint32_t beepEndMs = 0;
int shiftRpm = SHIFT_RPM;                                               // lowered while the oil is cold
int warnPoint(int i) { return shiftRpm + TONE_BELOW_REDLINE - BEEPS_BELOW_REDLINE - (N_WARN - i) * STEP_RPM; }  // hot: 5700, 5900, 6100

// Cold-engine redline (owner, 10 Dec): redline 4000 / 4500 / 5000 / 5500 / 6000 / 6500 as the oil warms.
// The beeper keeps its hot spacing below each redline: continuous tone = redline - 150 (hot 6500 -> 6350),
// warning beeps at redline - 800 / 600 / 400; tone stops below redline - 200. Oil temp from CAN 0x545. Unknown oil temp = hot table (no false alarms).
static const int OIL_WARM_C = 95;                                       // warm-up chime + full redline (owner 11 Dec: 95, was 90)
static const struct { int oilC; int redline; } COLD_TABLE[] = {
  // below oilC -> redline. Owner 11 Dec: cold start 3500 under 40 C (~54 % of redline, guides say ~50 %), then
  // intervals growing ~1.3x per step up to full redline at 95:
  // <40 3500 | 40-45 4000 (6) | 46-53 4500 (8) | 54-63 5000 (10) | 64-77 5500 (14) | 78-94 6000 (17) | >=95 6500
  {40, 3500}, {46, 4000}, {54, 4500}, {64, 5000}, {78, 5500}, {OIL_WARM_C, 6000}
};
static const int HOT_REDLINE = 6500, OIL_HYST_C = 3;
int oilOverride = -999;                                                 // bench: 't<C>' forces an oil temp
int redline = HOT_REDLINE;
bool oilKnown() { return oilOverride > -999 || fresh(live.tDme4, 3000); }
float oilC() { return oilOverride > -999 ? oilOverride : live.oil; }

void redlineUpdate() {
  int target = HOT_REDLINE;
  if (oilKnown()) {
    float t = oilC();
    for (auto& e : COLD_TABLE) {
      // hysteresis: once a band is passed, only go back to it if the oil drops OIL_HYST_C below its edge
      int edge = (redline > e.redline) ? e.oilC - OIL_HYST_C : e.oilC;
      if (t < edge) { target = e.redline; break; }
    }
  }
  if (target != redline) {
    Serial.printf("%8lu ms  REDLINE %d -> %d (oil %.0f C), shift tone at %d\n", millis(), redline, target, oilC(), target - TONE_BELOW_REDLINE);
    redline = target;
    shiftRpm = redline - TONE_BELOW_REDLINE;
  }
}

// Warm-up chime (owner, 10 Dec): the owner's ORIGINAL chime from the old Arduino dash
// (finalcodeoptimizednewllm playStartupChime): 1047 Hz 100 ms, 1319 Hz 100 ms, 1568 Hz 400 ms.
// Plays once per drive when the oil first reaches OIL_WARM_C = full redline (only if it started colder).
static const struct { int hz; uint16_t ms; } WARM_CHIME[] = { {1047, 100}, {1319, 100}, {1568, 400} };
static const uint8_t DECAY_DUTY[] = {128};                               // full-volume segment marker
struct Seg2 { int hz; uint8_t duty; uint16_t ms; };
Seg2 warmSeg[160]; int N_WARM_NOTES = 0;     // segment player shared by the warm chime and the oil alerts
int warmIdx = -1; uint32_t warmNoteEnd = 0;
bool sawColdOil = false, warmDone = false;

// Oil temperature alerts (owner, 11 Dec: moved from 105/115 to 115/125): each fires once when the oil reaches it and
// re-arms OIL_HYST_C below. 115 = ding-dong x2, 125 = 3000/3500/4000 Hz scream, 3 x 1 s.
// Shift beeper wins; an alert it cuts off plays again once the shift tone ends.
static const int OIL_ALERT_C[2] = {115, 125};
bool oilAlertArmed[2] = {true, true};
// Alert ids = priority (higher wins): 0 oil 115 ding-dong, 1 coolant 105 ding-dong, 2 oil 125 scream, 3 coolant 110 scream.
static const int OIL_ALERT_ID[2] = {0, 2};
int alertPending = -1, playingAlert = -1;                                // alert id, -1 = none

// Coolant CRITICAL (owner, 11 Dec): at 110 C play the scream (3 x 1 s bursts, highest priority), and repeat it every
// 60 s while the coolant stays >= 110. Re-arms 3 C below. Coolant from CAN 0x329. Bench: k<C> fakes it (k999 = CAN).
// Coolant WARNING (owner, 11 Dec): at 105 C the ding-dong x2, once per crossing, re-arms at 102 (skipped if it jumps
// straight past 110).
static const int COOL_WARN_C = 105, COOL_CRIT_C = 110;
bool coolWarnArmed = true;
static const uint32_t COOL_REPEAT_MS = 60000;
bool coolArmed = true; uint32_t coolLastMs = 0;
int coolOverride = -999;
bool coolKnown() { return coolOverride > -999 || fresh(live.tDme2, 3000); }
float coolC() { return coolOverride > -999 ? coolOverride : live.coolant; }

// Owner, 11 Dec: same STYLE for oil and coolant, told apart by PITCH. LOUDNESS (in-car sweep 11 Dec): this buzzer is
// loudest at 1800-2000 Hz (peak ~1900), second loud spot 4200-4500 Hz; 2400-3900 is soft. So every alert sits there:
//   Early warning = ding-dong x2: oil 2000 -> 1800 Hz, coolant 4200 -> 2100 Hz (octave drop between the two loud spots).
//   Critical = scream, 3 x 1 s bursts: oil 1800/1900/2000 warble (50 ms steps), coolant 1900 <-> 4300 siren (100 ms).
void alertBuild(int lvl) {
  int n = 0;
  bool cool = (lvl == 1 || lvl == 3);
  if (lvl <= 1) {                                  // ding-dong 400 ms + 380 ms, every 2.9 s -> played twice
    int hi = cool ? 4200 : 2000, lo = cool ? 2100 : 1800;
    for (int i = 0; i < 2; i++) {
      warmSeg[n++] = {hi, 128, 400}; warmSeg[n++] = {lo, 128, 380};
      if (i == 0) warmSeg[n++] = {0, 0, 2133};
    }
  } else {                                         // scream: 50 ms steps, 1 s bursts x3
    static const int SCREAM_OIL[4] = {1800, 1900, 2000, 1900}, SCREAM_COOL[4] = {1900, 1900, 4300, 4300};
    const int* sc = cool ? SCREAM_COOL : SCREAM_OIL;
    for (int b = 0; b < 3; b++) {
      for (int i = 0; i < 20; i++) warmSeg[n++] = {sc[i % 4], 128, 50};
      warmSeg[n++] = {0, 0, 250};
    }
  }
  N_WARM_NOTES = n;
}

void warmBuild() {
  int n = 0;
  for (auto& c : WARM_CHIME) warmSeg[n++] = {c.hz, 128, c.ms};
  N_WARM_NOTES = n;
}
void warmPlay() { warmBuild(); playingAlert = -1; warmIdx = 0; warmNoteEnd = 0; }
void alertPlay(int lvl) { alertBuild(lvl); playingAlert = lvl; alertPending = -1; warmIdx = 0; warmNoteEnd = 0; }
void warmUpdate() {
  if (oilKnown() && oilC() > -40 && oilC() < 160) {
    float t = oilC();
    if (t < OIL_WARM_C - OIL_HYST_C) sawColdOil = true;
    if (sawColdOil && !warmDone && t >= OIL_WARM_C) {
      warmDone = true; warmPlay();
      Serial.printf("%8lu ms  ENGINE WARM (oil %.0f C): chime\n", millis(), t);
    }
    for (int i = 1; i >= 0; i--) {                                       // highest level first
      if (oilAlertArmed[i] && t >= OIL_ALERT_C[i]) {
        oilAlertArmed[i] = false;
        if (i == 1) oilAlertArmed[0] = false;                            // jumped straight past 115: one alert
        int id = OIL_ALERT_ID[i];
        if (alertPending < id && playingAlert < id) alertPending = id;
        Serial.printf("%8lu ms  OIL HOT %.0f C (>= %d C): alert\n", millis(), t, OIL_ALERT_C[i]);
      } else if (!oilAlertArmed[i] && t < OIL_ALERT_C[i] - OIL_HYST_C) oilAlertArmed[i] = true;
    }
  }
  if (coolKnown() && coolC() > -40 && coolC() < 160) {
    float c = coolC(); uint32_t now = millis();
    if (c >= COOL_CRIT_C && (coolArmed || now - coolLastMs >= COOL_REPEAT_MS)) {
      coolArmed = false; coolLastMs = now;
      coolWarnArmed = false;                                             // jumped straight past 105: one alert
      if (alertPending < 3 && playingAlert < 3) alertPending = 3;
      Serial.printf("%8lu ms  COOLANT CRITICAL %.0f C (>= %d C): alert\n", millis(), c, COOL_CRIT_C);
    } else if (!coolArmed && c < COOL_CRIT_C - OIL_HYST_C) coolArmed = true;
    if (coolWarnArmed && c >= COOL_WARN_C) {
      coolWarnArmed = false;
      if (alertPending < 1 && playingAlert < 1) alertPending = 1;
      Serial.printf("%8lu ms  COOLANT HOT %.0f C (>= %d C): alert\n", millis(), c, COOL_WARN_C);
    } else if (!coolWarnArmed && c < COOL_WARN_C - OIL_HYST_C) coolWarnArmed = true;
  }
  if (alertPending >= 0 && !shiftTone && !beeping) alertPlay(alertPending);
  if (warmIdx < 0) return;
  if (shiftTone || beeping) {                                            // shift beeper always wins
    if (playingAlert >= 0 && alertPending < playingAlert) alertPending = playingAlert;   // replay after
    warmIdx = -1; playingAlert = -1; return;
  }
  uint32_t now = millis();
  if (warmNoteEnd && (int32_t)(now - warmNoteEnd) < 0) return;
  if (warmIdx >= N_WARM_NOTES) { buzzOff(); warmIdx = -1; playingAlert = -1; return; }
  const Seg2& s = warmSeg[warmIdx];
  static int curHz = 0;
  if (!s.hz) { buzzOff(); curHz = 0; }
  else {
    if (s.hz != curHz || warmIdx == 0 || warmSeg[warmIdx - 1].hz == 0 || s.duty == DECAY_DUTY[0]) { buzzOn(s.hz); curHz = s.hz; }
    ledcWrite(PIN_BUZ, s.duty);
  }
  warmNoteEnd = now + s.ms;
  warmIdx++;
}

void shiftUpdate(int rpm) {
  uint32_t now = millis();
  if (beeping && !shiftTone && (int32_t)(now - beepEndMs) >= 0) { buzzOff(); beeping = false; }
  for (int i = 0; i < N_WARN; i++) {
    int pt = warnPoint(i);
    if (warnArmed[i] && rpm >= pt) {
      warnArmed[i] = false;
      bool busy = beeping || shiftTone || (int32_t)(now - beepEndMs) < MIN_GAP_MS;
      if (!busy) { buzzOn(WARN_HZ[i]); beeping = true; beepEndMs = now + BEEP_MS; }
    } else if (!warnArmed[i] && rpm < pt - REARM_RPM) warnArmed[i] = true;
  }
  if (!shiftTone && rpm >= shiftRpm) { shiftTone = true; beeping = false; buzzOn(SHIFT_HZ); }
  else if (shiftTone && rpm < shiftRpm - TONE_OFF_HYST) { shiftTone = false; buzzOff(); beepEndMs = now; }
}

// ---------------- exhaust ----------------
static const unsigned long EXHAUST_OPEN = 0 /* YOUR remote's OPEN code */, EXHAUST_CLOSE = 0 /* YOUR remote's CLOSE code */;   // capture with an rc-switch receive sketch
// Owner, 11 Dec: OPEN once rpm has stayed > 3700 for 3 s, CLOSE once rpm has stayed < 2500 for 3 s.
static const int PULSE_US = 357, OPEN_RPM = 3700, CLOSE_RPM = 2500, OPEN_HOLD_MS = 3000, CLOSE_HOLD_MS = 3000;
RCSwitch tx;
Preferences prefs;
int repeats = 10;
enum { EX_UNKNOWN, EX_OPEN, EX_CLOSED } exState = EX_UNKNOWN;
bool autoExhaust = true;
uint32_t belowSince = 0, aboveSince = 0;

void sendExhaust(unsigned long code, const char* why) {
  if (code != EXHAUST_OPEN && code != EXHAUST_CLOSE) {   // hard whitelist
    Serial.printf("!! REFUSED to transmit %lu: not an exhaust code\n", code);
    return;
  }
  if (beeping || shiftTone) buzzOff();                    // TX blocks ~0.45 s; don't leave a tone stuck on
  beeping = false;
  uint32_t t0 = millis();
  tx.send(code, 24);
  exState = (code == EXHAUST_OPEN) ? EX_OPEN : EX_CLOSED;
  belowSince = 0; aboveSince = 0;
  Serial.printf("%8lu ms  EXHAUST %s (%s), %d repeats, %lu ms on air, rpm %s%.0f\n", (unsigned long)t0,
                code == EXHAUST_OPEN ? "OPEN" : "CLOSE", why, repeats, (unsigned long)(millis() - t0),
                rpmValid() ? "" : "(stale) ", live.rpm);
  if (shiftTone) buzzOn(SHIFT_HZ);
}

void exhaustUpdate() {
  if (!autoExhaust) return;
  uint32_t now = millis();
  bool valid = rpmValid();
  if (exState != EX_OPEN && valid && live.rpm > OPEN_RPM) {
    if (!aboveSince) aboveSince = now;
    if (now - aboveSince >= OPEN_HOLD_MS) { sendExhaust(EXHAUST_OPEN, "auto > 3700 for 3 s"); return; }
  } else aboveSince = 0;
  if (exState == EX_OPEN && (!valid || live.rpm < CLOSE_RPM)) {
    if (!belowSince) belowSince = now;
    if (now - belowSince >= CLOSE_HOLD_MS) sendExhaust(EXHAUST_CLOSE, valid ? "auto < 2500 for 3 s" : "auto, CAN lost");
  } else belowSince = 0;
}

// ---------------- CAN (listen-only) ----------------
bool canOk = false;
bool dumpOn = false; uint32_t dumpUntil = 0;

void canStart() {
  pinMode(PIN_CAN_SE, OUTPUT); digitalWrite(PIN_CAN_SE, LOW);   // transceiver on
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 128;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  canOk = twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
  Serial.printf("CAN: %s (500 kbps, LISTEN-ONLY, never transmits)\n", canOk ? "started" : "FAILED to start");
}

bool simActive = false;

void canPoll() {
  if (!canOk) return;
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    live.nAll++;
    if (m.extd || m.rtr) continue;
    const uint8_t* b = m.data;
    uint32_t now = millis();
    bool ours = false;
    if (m.identifier == 0x316 && m.data_length_code >= 4) {
      if (!simActive) { live.rpm = ((b[3] << 8) | b[2]) / 6.4f; live.tRpm = now; }
      live.n316++; ours = true;
    } else if (m.identifier == 0x329 && m.data_length_code >= 6) {
      if (!simActive) { live.coolant = b[1] * 0.75f - 48.373f; live.thr = b[5] == 0xFF ? 0 : b[5] * 0.390625f; live.tDme2 = now; }  // ms4x TPS_CAN, 0xFF = pedal error
      live.n329++; ours = true;
    } else if (m.identifier == 0x545 && m.data_length_code >= 5) {
      if (!simActive) { live.oil = b[4] - 48.373f; live.tDme4 = now; }
      live.n545++; ours = true;
    } else if (m.identifier == 0x153 && m.data_length_code >= 3) {
      if (!simActive) { live.speed = (((b[2] << 8) | b[1]) >> 3) * 0.0625f; live.tSpd = now; }
      live.n153++; ours = true;
    }
    if (dumpOn && ours) {
      Serial.printf("%8lu  %03lX [%d]", (unsigned long)now, (unsigned long)m.identifier, m.data_length_code);
      for (int i = 0; i < m.data_length_code; i++) Serial.printf(" %02X", b[i]);
      Serial.println();
    }
  }
  if (dumpOn && millis() > dumpUntil) { dumpOn = false; Serial.println(">> dump done"); }
}

// ---------------- bench simulation ----------------
struct Seg { uint16_t ms; float r0, r1; uint8_t gear, thr; };
// Estimated E46 330ci WOT: 1st ~1800 rpm/s, 2nd ~700, 3rd ~290 (ZF 5-speed 4.21/2.49/1.66, FD 3.07, 225/45R17)
static const Seg SIM[] = {
  {1500, 800, 800, 0, 0},      // idle
  { 800, 800, 3500, 1, 60},    // launch
  {1705, 3500, 6570, 1, 100},  // 1st, driver shifts ~150 ms after the tone
  { 350, 6570, 3730, 0, 0},    // shift 1-2
  {3814, 3730, 6400, 2, 100},  // 2nd
  { 350, 6400, 4200, 0, 0},    // shift 2-3
  {6900, 4200, 6200, 3, 100},  // 3rd, lift at 6200 (3 beeps, no tone)
  {1500, 6200, 800, 0, 0},     // lift / clutch in
  {5000, 800, 800, 0, 0},      // idle: exhaust closes after 3 s below 2500
};
static const float GEAR_RATIO[] = {0, 4.21f, 2.49f, 1.66f};
uint32_t simT0 = 0;

void simUpdate() {
  if (!simActive) return;
  uint32_t t = millis() - simT0, acc = 0;
  for (const Seg& s : SIM) {
    if (t < acc + s.ms) {
      float f = (t - acc) / (float)s.ms;
      uint32_t now = millis();
      live.rpm = s.r0 + (s.r1 - s.r0) * f; live.tRpm = now;
      live.thr = s.thr; live.coolant = 90; live.oil = 95; live.tDme2 = live.tDme4 = now;
      if (s.gear) live.speed = live.rpm / (GEAR_RATIO[s.gear] * 3.07f) * 0.1191f;   // km/h, r = 0.316 m
      live.tSpd = now;
      return;
    }
    acc += s.ms;
  }
  simActive = false;
  live.tRpm = live.tDme2 = live.tDme4 = live.tSpd = 0;
  Serial.println(">> simulation done");
}

// ---------------- ELM327 emulation over Bluetooth Classic ----------------
BluetoothSerial bt;
bool elmEcho = true, elmSpaces = true, elmHeaders = false, elmLf = false;
String elmBuf;

void elmSend(const String& s) {          // one response line, then the prompt
  bt.print(s); bt.print(elmLf ? "\r\n" : "\r"); bt.print(elmLf ? "\r\n>" : "\r>");
}

bool pidSupported(int p) {
  switch (p) { case 0x01: case 0x05: case 0x0C: case 0x0D: case 0x11: case 0x20: case 0x40: case 0x5C: return true; }
  return false;
}

// returns number of data bytes written to out, or -1 = no data
int pidValue(int pid, uint8_t* out) {
  if (pid == 0x00 || pid == 0x20 || pid == 0x40) {
    uint32_t bits = 0;
    for (int i = 1; i <= 32; i++) if (pidSupported(pid + i)) bits |= 1UL << (32 - i);
    out[0] = bits >> 24; out[1] = bits >> 16; out[2] = bits >> 8; out[3] = bits;
    return 4;
  }
  switch (pid) {
    case 0x01: out[0] = out[1] = out[2] = out[3] = 0; return 4;     // no MIL, no DTC info
    case 0x05: if (!fresh(live.tDme2, 2000)) return -1; out[0] = constrain((int)lroundf(live.coolant) + 40, 0, 255); return 1;
    case 0x0C: { if (!rpmValid()) return -1; uint16_t v = constrain((long)lroundf(live.rpm * 4), 0L, 65535L);
                 out[0] = v >> 8; out[1] = v; return 2; }
    case 0x0D: if (!fresh(live.tSpd, 2000)) return -1; out[0] = constrain((int)lroundf(live.speed), 0, 255); return 1;
    case 0x11: if (!fresh(live.tDme2, 2000)) return -1; out[0] = constrain((int)lroundf(live.thr * 2.55f), 0, 255); return 1;
    case 0x5C: if (!fresh(live.tDme4, 2000)) return -1; out[0] = constrain((int)lroundf(live.oil) + 40, 0, 255); return 1;
  }
  return -1;
}

void elmHandle(String cmd) {
  cmd.trim(); cmd.toUpperCase();
  String c; for (char ch : cmd) if (ch != ' ') c += ch;
  if (elmEcho) { bt.print(cmd); bt.print("\r"); }
  if (c.length() == 0) { bt.print(">"); return; }
  if (c.startsWith("AT")) {
    String a = c.substring(2);
    if (a == "Z" || a == "WS") { bt.print("\r\rELM327 v1.5\r\r>"); elmEcho = true; elmSpaces = true; elmHeaders = false; elmLf = false; return; }
    if (a == "I") { elmSend("ELM327 v1.5"); return; }
    if (a == "@1") { elmSend("E46 BRIDGE"); return; }
    if (a == "DP") { elmSend("ISO 15765-4 (CAN 11/500)"); return; }
    if (a == "DPN") { elmSend("A6"); return; }
    if (a == "RV") { elmSend("?"); return; }                       // no battery voltage sensing on this board
    if (a == "E0") elmEcho = false; else if (a == "E1") elmEcho = true;
    else if (a == "S0") elmSpaces = false; else if (a == "S1") elmSpaces = true;
    else if (a == "H0") elmHeaders = false; else if (a == "H1") elmHeaders = true;
    else if (a == "L0") elmLf = false; else if (a == "L1") elmLf = true;
    elmSend("OK");                                                 // everything else: accept
    return;
  }
  if (c.length() < 4 || c.substring(0, 2) != "01") { elmSend("NO DATA"); return; }
  // mode 01, one or more PIDs ("010C", "010C0D11"); an odd trailing digit is the ELM response-count hint
  uint8_t resp[40]; int n = 0;
  resp[n++] = 0x41;
  for (unsigned i = 2; i + 1 < c.length() && n < 30; i += 2) {
    int pid = strtol(c.substring(i, i + 2).c_str(), nullptr, 16);
    uint8_t v[4]; int k = pidValue(pid, v);
    if (k < 0) continue;
    resp[n++] = pid; for (int j = 0; j < k; j++) resp[n++] = v[j];
  }
  if (n == 1) { elmSend("NO DATA"); return; }
  String s;
  char h[4];
  if (elmHeaders) { snprintf(h, sizeof h, "%02X", n); s = elmSpaces ? "7E8 " + String(h) + " " : "7E8" + String(h); }
  for (int i = 0; i < n; i++) { snprintf(h, sizeof h, "%02X", resp[i]); s += h; if (elmSpaces && i < n - 1) s += ' '; }
  elmSend(s);
}

// ---------------- wireless firmware update over the same Bluetooth Classic link (owner, 11 Dec) ----------------
// Laptop (paired with "E46 OBDII", outgoing COM port) runs ota_flash.ps1, which sends
//   "#OTA <key> <size> <md5>\r"  then the .bin in OTA_CHUNK-byte chunks, waiting for "K\n" after each one
// (the BluetoothSerial RX queue is only 512 bytes and drops on overflow, so one chunk in flight at a time).
// Refused while the engine runs. MD5 checked before the new image is marked bootable; any error = old firmware stays.
// Needs an OTA partition table: build with PartitionScheme=min_spiffs (2 x 1.9 MB app slots, same NVS offset).
static const char* OTA_KEY = "CHANGE_ME_RANDOM_16";   // pick your own random key (also put it in ota_flash.ps1)
static const size_t OTA_CHUNK = 504;

void otaRun(const String& line) {
  char key[40] = {0}, md5[40] = {0}; unsigned long size = 0;
  if (sscanf(line.c_str(), "#OTA %39s %lu %39s", key, &size, md5) != 3 || strcmp(key, OTA_KEY) != 0 || strlen(md5) != 32) {
    bt.print("OTA ERR bad request\n"); return;
  }
  if (rpmValid() && live.rpm > 300) { bt.print("OTA ERR engine running\n"); return; }
  if (!Update.begin(size, U_FLASH)) { bt.printf("OTA ERR begin: %s\n", Update.errorString()); return; }
  Update.setMD5(md5);
  buzzOff(); beeping = false; shiftTone = false; warmIdx = -1;
  Serial.printf("%8lu ms  OTA start, %lu bytes\n", millis(), size);
  while (bt.available()) bt.read();
  bt.print("OTA READY\n");
  static uint8_t buf[OTA_CHUNK];
  size_t got = 0; uint32_t last = millis();
  while (got < size) {
    size_t want = min(OTA_CHUNK, (size_t)(size - got)), n = 0;
    while (n < want) {
      int c = bt.read();
      if (c >= 0) { buf[n++] = (uint8_t)c; last = millis(); continue; }
      if (millis() - last > 15000) { Update.abort(); bt.print("OTA ERR timeout\n"); Serial.println("OTA timeout, old firmware kept"); return; }
      delay(1);
    }
    if (Update.write(buf, n) != n) {
      bt.printf("OTA ERR write: %s\n", Update.errorString()); Update.abort(); Serial.println("OTA write error"); return;
    }
    got += n;
    bt.print("K\n");
    if ((got / OTA_CHUNK) % 200 == 0) Serial.printf("OTA %u / %lu\n", (unsigned)got, size);
  }
  if (!Update.end()) { bt.printf("OTA ERR verify: %s\n", Update.errorString()); Serial.println("OTA verify failed, old firmware kept"); return; }
  bt.print("OTA OK rebooting\n");
  Serial.println("OTA OK, rebooting into the new firmware");
  delay(1500);
  ESP.restart();
}

// Buzzer test over Bluetooth (owner, 11 Dec): "#BUZ <key> <x>", engine off only.
// x: s = shift beeper (3 warning beeps + 1 s tone), w = warm-up chime, o = oil 115, O = oil 125, h = coolant 105,
//    c = coolant 110, t<hz> = 1 s test tone.
void buzTest(const String& line) {
  char key[40] = {0}, x = 0; int hz = 0;
  if (sscanf(line.c_str(), "#BUZ %39s %c%d", key, &x, &hz) < 2 || strcmp(key, OTA_KEY) != 0) { bt.print("BUZ ERR bad request\n"); return; }
  if (rpmValid() && live.rpm > 300) { bt.print("BUZ ERR engine running\n"); return; }
  Serial.printf("%8lu ms  BT buzzer test '%c'\n", millis(), x);
  switch (x) {
    case 's':
      for (int i = 0; i < 3; i++) { buzzOn(WARN_HZ[i]); delay(BEEP_MS); buzzOff(); delay(250); }
      buzzOn(SHIFT_HZ); delay(1000); buzzOff(); break;
    case 'w': warmPlay(); break;
    case 'o': alertPending = 0; break;
    case 'O': alertPending = 2; break;
    case 'h': alertPending = 1; break;
    case 'c': alertPending = 3; break;
    case 't':                                              // t<hz>: 1 s test tone (loudness sweep, owner 11 Dec)
      if (hz < 200 || hz > 8000) { bt.print("BUZ ERR hz 200..8000\n"); return; }
      buzzOn(hz); delay(1000); buzzOff(); break;
    default: bt.print("BUZ ERR unknown test\n"); return;
  }
  bt.print("BUZ OK\n");
}

void elmPoll() {
  while (bt.available()) {
    char ch = bt.read();
    if (ch == '\r' || ch == '\n') {
      if (elmBuf.startsWith("#OTA ")) otaRun(elmBuf);
      else if (elmBuf.startsWith("#BUZ ")) buzTest(elmBuf);
      else if (elmBuf.length()) elmHandle(elmBuf);
      elmBuf = "";
    }
    else if (elmBuf.length() < 100) elmBuf += ch;
  }
}

// ---------------- BLE data for the dashboard webpage (Web Bluetooth) ----------------
// Read-only. Service E46E0001-..., characteristic E46E0002-... (READ + NOTIFY, 10 Hz), 14 bytes little-endian:
//   0 u16 rpm | 2 i16 coolant C x10 | 4 i16 oil C x10 | 6 u8 throttle % | 7 u16 speed km/h x10 | 9 u16 redline |
//   11 u16 shift tone rpm | 13 u8 flags: b0 rpm ok, b1 coolant/throttle ok, b2 oil ok, b3 speed ok,
//   b4 exhaust OPEN, b5 exhaust CLOSED, b6 shift tone on, b7 simulation
static const char* BLE_SVC = "e46e0001-7c1a-4b8e-9f3a-5d2c8b1a0e46";
static const char* BLE_CHR = "e46e0002-7c1a-4b8e-9f3a-5d2c8b1a0e46";
BLECharacteristic* bleChr = nullptr;
volatile int bleClients = 0;
// 1 Hz extras (each <= 20 bytes so they fit a default-MTU notify):
//  E46E0003 TPMS, 4 x 5 bytes in order FL(PF) FR(DF) RL(PR) RR(DR):
//     u16 psi x100 | i8 temp C | u8 b7 = alarm (sensor "low/no pressure"), b0-6 battery % | u8 age s (254 = older, 255 = never)
//  E46E0004 PEAKS 16 bytes: this drive then all-time, each: i16 oil C x10 | i16 coolant C x10 | u16 rpm | u16 km/h x10
//     (i16 -32768 = none yet). Drive peaks reset at every power-up (ignition).
//  E46E0005 COMMAND (write): "RESET PEAKS" clears the all-time peaks. Nothing else is accepted.
static const char* BLE_TPMS = "e46e0003-7c1a-4b8e-9f3a-5d2c8b1a0e46";
static const char* BLE_PEAK = "e46e0004-7c1a-4b8e-9f3a-5d2c8b1a0e46";
static const char* BLE_CMD  = "e46e0005-7c1a-4b8e-9f3a-5d2c8b1a0e46";
BLECharacteristic *bleTpms = nullptr, *blePeak = nullptr;

// ---- RF TPMS (owner, 10 Dec: RF ONLY). CC1101 433.92 MHz 2-FSK, receive only, never transmits. ----
// Decoder = cc1101_test\stage4d_oversample (proven 27 Nov on Schrader AG5SP4 / BMW Gen5, ID 5005B28D):
// 100 kBaud oversampling on carrier sense -> 25 us chips -> sync AA59 -> Manchester -> 11 bytes
// MM | ID(4) | PP (x2.45 kPa gauge) | TT (-52 C) | F1 F2 F3 | CRC-8 poly 0x2F init 0xAA.
// Runs in its own task on core 0 so captures (up to 30 ms) never stall the beeper / exhaust loop.
// Wheel IDs in NVS "rftpms" (PF/DF/PR/DR, 0 = unassigned); set with serial  iPF 5005B28D  (iPF 0 = clear).
// CC1101 pins: SCK 18, MISO 34, MOSI 33, CSN 5 (GDO0/GDO2 unused). No CC1101 fitted = retries every 30 s, nothing else affected.
#include <SPI.h>
struct Tyre { const char* label; const char* key; uint32_t id; float psi; int8_t tempC; uint8_t batt; bool alarm; uint32_t seen; int rssi; uint32_t n; };
Tyre tyres[4] = {{"PF FL", "PF"}, {"DF FR", "DF"}, {"PR RL", "PR"}, {"DR RR", "DR"}};   // page order FL FR RL RR
portMUX_TYPE tyreMux = portMUX_INITIALIZER_UNLOCKED;
static const int RF_SCK = 18, RF_MISO = 34, RF_MOSI = 33;
volatile bool rfOk = false;
volatile uint32_t rfFrames = 0, rfBad = 0;
uint32_t unknownIds[8]; uint32_t unknownSeen[8]; float unknownPsi[8];   // heard but not assigned (for 'p')

SPISettings rfSpi(1000000, MSBFIRST, SPI_MODE0);
bool rfWaitMiso(uint32_t us = 5000) { uint32_t t0 = micros(); while (digitalRead(RF_MISO)) if (micros() - t0 > us) return false; return true; }
uint8_t rfXfer(uint8_t h, uint8_t d = 0) {
  SPI.beginTransaction(rfSpi); digitalWrite(PIN_CC1101_CSN, LOW); rfWaitMiso();
  SPI.transfer(h); uint8_t v = SPI.transfer(d);
  digitalWrite(PIN_CC1101_CSN, HIGH); SPI.endTransaction(); return v;
}
void rfStrobe(uint8_t s) { SPI.beginTransaction(rfSpi); digitalWrite(PIN_CC1101_CSN, LOW); rfWaitMiso(); SPI.transfer(s); digitalWrite(PIN_CC1101_CSN, HIGH); SPI.endTransaction(); }
void rfW(uint8_t a, uint8_t v) { rfXfer(a, v); }
uint8_t rfR(uint8_t a) { return rfXfer(a | 0x80); }
uint8_t rfS(uint8_t a) { return rfXfer(a | 0xC0); }
void rfReadFifo(uint8_t* buf, int n) {
  SPI.beginTransaction(rfSpi); digitalWrite(PIN_CC1101_CSN, LOW); rfWaitMiso();
  SPI.transfer(0xFF); for (int i = 0; i < n; i++) buf[i] = SPI.transfer(0);
  digitalWrite(PIN_CC1101_CSN, HIGH); SPI.endTransaction();
}
float rfDbm(uint8_t r) { return (r >= 128) ? ((int)r - 256) / 2.0f - 74 : r / 2.0f - 74; }
void rfRestart() { rfStrobe(0x36); rfStrobe(0x3A); rfStrobe(0x34); }

bool rfInit() {
  digitalWrite(PIN_CC1101_CSN, HIGH); delayMicroseconds(30); digitalWrite(PIN_CC1101_CSN, LOW); delayMicroseconds(30);
  digitalWrite(PIN_CC1101_CSN, HIGH); delayMicroseconds(45);
  SPI.beginTransaction(rfSpi); digitalWrite(PIN_CC1101_CSN, LOW);
  if (!rfWaitMiso()) { digitalWrite(PIN_CC1101_CSN, HIGH); SPI.endTransaction(); return false; }   // nothing answering
  SPI.transfer(0x30); rfWaitMiso(20000); digitalWrite(PIN_CC1101_CSN, HIGH); SPI.endTransaction();
  delay(5);
  uint8_t p = rfS(0x30), v = rfS(0x31);
  if (p != 0 || (v != 0x14 && v != 0x04)) return false;
  rfStrobe(0x36);
  rfW(0x00, 0x2E); rfW(0x02, 0x2E); rfW(0x03, 0x47); rfW(0x07, 0x00); rfW(0x08, 0x02); rfW(0x0B, 0x06);
  rfW(0x0D, 0x10); rfW(0x0E, 0xB0); rfW(0x0F, 0x71);            // 433.92 MHz
  rfW(0x10, 0x5B); rfW(0x11, 0xF8); rfW(0x12, 0x04);            // RX BW 325 kHz, ~100 kBaud, 2-FSK, carrier sense, no sync
  rfW(0x15, 0x47);                                              // deviation 47.6 kHz
  rfW(0x17, 0x3C); rfW(0x18, 0x18); rfW(0x19, 0x16); rfW(0x1A, 0x6C); rfW(0x1B, 0x43); rfW(0x1C, 0x68); rfW(0x1D, 0x91);
  rfW(0x21, 0x56); rfW(0x22, 0x10); rfW(0x23, 0xE9); rfW(0x24, 0x2A); rfW(0x25, 0x00); rfW(0x26, 0x1F);
  rfW(0x2C, 0x81); rfW(0x2D, 0x35); rfW(0x2E, 0x09);
  rfStrobe(0x33); delay(2); rfRestart(); delay(5);
  return rfR(0x10) == 0x5B && rfR(0x11) == 0xF8 && rfR(0x12) == 0x04 && rfR(0x08) == 0x02 && rfR(0x1C) == 0x68;
}

uint8_t rfCrc8(const uint8_t* d, int n) {
  uint8_t c = 0xAA;
  for (int i = 0; i < n; i++) { c ^= d[i]; for (int b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x2F) : (uint8_t)(c << 1); }
  return c;
}

void rfFrame(const uint8_t* f, float rssi) {
  uint32_t id = ((uint32_t)f[1] << 24) | ((uint32_t)f[2] << 16) | (f[3] << 8) | f[4];
  float psi = f[5] * 2.45f * 0.1450377f;
  int temp = (int)f[6] - 52;
  rfFrames++;
  portENTER_CRITICAL(&tyreMux);
  int w = -1;
  for (int i = 0; i < 4; i++) if (tyres[i].id && tyres[i].id == id) w = i;
  if (w >= 0) {
    Tyre& t = tyres[w];
    t.psi = psi; t.tempC = constrain(temp, -40, 125); t.batt = 127; t.alarm = false;   // 127 = battery not reported
    t.seen = millis(); t.rssi = (int)rssi; t.n++;
  } else {                                                      // remember unassigned IDs so the owner can map them
    int slot = 0;
    for (int i = 0; i < 8; i++) { if (unknownIds[i] == id) { slot = i; break; } if (unknownSeen[i] < unknownSeen[slot]) slot = i; }
    unknownIds[slot] = id; unknownSeen[slot] = millis(); unknownPsi[slot] = psi;
  }
  portEXIT_CRITICAL(&tyreMux);
}

static uint8_t rfCap[4096];
static char rfChips[6000];

void rfDecode(int n, float peak) {
  int nc = 0, run = 1;
  uint8_t prev = rfCap[0] >> 7;
  for (int b = 1; b <= n * 8 && nc < (int)sizeof(rfChips) - 10; b++) {
    uint8_t bit = (b < n * 8) ? ((rfCap[b / 8] >> (7 - b % 8)) & 1) : !prev;
    if (bit == prev) { run++; continue; }
    int k = (run * 2 + 2) / 5; if (k < 1) k = 1;
    if (k > 8) rfChips[nc++] = '|';
    else while (k-- && nc < (int)sizeof(rfChips) - 10) rfChips[nc++] = prev ? '1' : '0';
    run = 1; prev = bit;
  }
  rfChips[nc] = 0;
  for (char* p = strstr(rfChips, "1010101001011001"); p; p = strstr(p + 1, "1010101001011001")) {
    char* d = p + 16; uint8_t out[11] = {0}; int bits = 0;
    for (; bits < 88; bits++) {
      char a = d[2 * bits], c = d[2 * bits + 1];
      if (!a || !c || a == c || a == '|' || c == '|') break;
      if (a == '1') out[bits / 8] |= 0x80 >> (bits % 8);
    }
    if (bits < 88) continue;
    if (rfCrc8(out, 10) != out[10]) { rfBad++; continue; }
    rfFrame(out, peak);
  }
}

void rfTask(void*) {
  for (;;) {
    if (!rfOk) {
      SPI.begin(RF_SCK, RF_MISO, RF_MOSI, PIN_CC1101_CSN);
      rfOk = rfInit();
      Serial.printf("RF TPMS: CC1101 %s\n", rfOk ? "OK, listening on 433.92 MHz (receive only)" : "NOT FOUND (retry in 30 s)");
      if (!rfOk) { vTaskDelay(pdMS_TO_TICKS(30000)); continue; }
    }
    uint8_t rb = rfS(0x3B);
    if (rb & 0x80) { rfRestart(); continue; }
    if ((rb & 0x7F) > 0) {
      int n = 0; float peak = rfDbm(rfS(0x34)); uint32_t t0 = millis();
      while (millis() - t0 < 30 && n < (int)sizeof(rfCap) - 64) {
        uint8_t avail = rfS(0x3B);
        if (avail & 0x80) break;
        avail &= 0x7F;
        if (avail > 1) { rfReadFifo(rfCap + n, avail - 1); n += avail - 1; }
        float rr = rfDbm(rfS(0x34)); if (rr > peak) peak = rr;
      }
      rfRestart();
      if (n >= 16 && peak > -85) rfDecode(n, peak);
    }
    static uint32_t chk = 0;                                    // chip still there? (vibration / loose joint)
    if (millis() - chk > 10000) { chk = millis(); if (rfS(0x30) != 0 || (rfS(0x31) != 0x14 && rfS(0x31) != 0x04)) { rfOk = false; Serial.println("RF TPMS: CC1101 lost"); } }
    vTaskDelay(1);
  }
}

void tyresLoad() {
  prefs.begin("rftpms", true);
  for (auto& t : tyres) t.id = prefs.getUInt(t.key, 0);
  prefs.end();
}
void tyreAssign(const String& key, uint32_t id) {
  for (auto& t : tyres) if (key.equalsIgnoreCase(t.key)) {
    portENTER_CRITICAL(&tyreMux); t.id = id; t.seen = 0; t.n = 0; portEXIT_CRITICAL(&tyreMux);
    prefs.begin("rftpms", false); prefs.putUInt(t.key, id); prefs.end();
    Serial.printf(">> %s = %08lX (saved)\n", t.key, (unsigned long)id);
    return;
  }
  Serial.println(">> usage: iPF 5005B28D   (wheels PF DF PR DR; 0 = clear)");
}

// ---- peak values ----
struct Peaks { int16_t oil, cool; uint16_t rpm, spd; };
static const int16_t NONE16 = -32768;
Peaks pkDrive = {NONE16, NONE16, 0, 0}, pkAll = {NONE16, NONE16, 0, 0};
bool pkDirty = false; uint32_t pkSavedMs = 0;
volatile bool pkResetReq = false;

void peaksLoad() {
  prefs.begin("peaks", true);
  if (prefs.getBytesLength("all") == sizeof pkAll) prefs.getBytes("all", &pkAll, sizeof pkAll);
  prefs.end();
}
void peaksSave() { prefs.begin("peaks", false); prefs.putBytes("all", &pkAll, sizeof pkAll); prefs.end(); pkSavedMs = millis(); pkDirty = false; }

void peakMax(int16_t& d, int16_t& a, float v) {
  int16_t x = (int16_t)lroundf(v * 10);
  if (d == NONE16 || x > d) d = x;
  if (a == NONE16 || x > a) { a = x; pkDirty = true; }
}
void peakMaxU(uint16_t& d, uint16_t& a, uint16_t x) { if (x > d) d = x; if (x > a) { a = x; pkDirty = true; } }

void peaksUpdate() {
  if (pkResetReq) { pkResetReq = false; pkAll = {NONE16, NONE16, 0, 0}; peaksSave(); Serial.println(">> all-time peaks RESET"); }
  if (simActive) return;                                               // bench simulation never counts
  if (oilOverride == -999 && fresh(live.tDme4, 2000) && live.oil > -40 && live.oil < 180) peakMax(pkDrive.oil, pkAll.oil, live.oil);
  if (fresh(live.tDme2, 2000) && live.coolant > -40 && live.coolant < 140) peakMax(pkDrive.cool, pkAll.cool, live.coolant);
  if (rpmValid() && live.rpm < 8500) peakMaxU(pkDrive.rpm, pkAll.rpm, (uint16_t)lroundf(live.rpm));
  if (fresh(live.tSpd, 2000) && live.speed < 300) peakMaxU(pkDrive.spd, pkAll.spd, (uint16_t)lroundf(live.speed * 10));
  if (pkDirty && millis() - pkSavedMs > 60000) peaksSave();            // flash wear: at most one write a minute
}

class CmdCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override { if (c->getValue() == "RESET PEAKS") pkResetReq = true; }
};

class BleSrvCb : public BLEServerCallbacks {
  // keep advertising while connected so the head unit AND a phone can both watch
  void onConnect(BLEServer*) override { bleClients++; BLEDevice::startAdvertising(); }
  void onDisconnect(BLEServer*) override { if (bleClients > 0) bleClients--; BLEDevice::startAdvertising(); }
};

void bleStart() {
  BLEDevice::init("E46 OBDII");                       // same name as the Classic side (they share one name)
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new BleSrvCb());
  BLEService* svc = srv->createService(BLE_SVC);
  bleChr = svc->createCharacteristic(BLE_CHR, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  bleChr->addDescriptor(new BLE2902());
  bleTpms = svc->createCharacteristic(BLE_TPMS, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  bleTpms->addDescriptor(new BLE2902());
  blePeak = svc->createCharacteristic(BLE_PEAK, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  blePeak->addDescriptor(new BLE2902());
  svc->createCharacteristic(BLE_CMD, BLECharacteristic::PROPERTY_WRITE)->setCallbacks(new CmdCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_SVC);
  adv->setScanResponse(true);                         // name goes in the scan response (no room next to the 128-bit UUID)
  BLEDevice::startAdvertising();
  Serial.printf("BLE: dashboard service %s advertising\n", BLE_SVC);
}

void tyrePack(uint8_t* p) {
  uint32_t now = millis();
  portENTER_CRITICAL(&tyreMux);
  for (int i = 0; i < 4; i++) {
    const Tyre& t = tyres[i];
    uint16_t psi = t.seen ? (uint16_t)constrain(lroundf(t.psi * 100), 0L, 65535L) : 0;
    uint32_t age = t.seen ? (now - t.seen) / 1000 : 0;
    memcpy(p + i * 5, &psi, 2);
    p[i * 5 + 2] = (uint8_t)t.tempC;
    p[i * 5 + 3] = (t.alarm ? 0x80 : 0) | (t.batt & 0x7F);
    p[i * 5 + 4] = !t.seen ? 255 : age > 253 ? 254 : age;
  }
  portEXIT_CRITICAL(&tyreMux);
}

void blePollSlow() {
  static uint32_t t = 0;
  if (!bleTpms || millis() - t < 1000) return;
  t = millis();
  uint8_t tp[20]; tyrePack(tp);
  bleTpms->setValue(tp, sizeof tp);
  uint8_t pk[16]; memcpy(pk, &pkDrive, 8); memcpy(pk + 8, &pkAll, 8);
  blePeak->setValue(pk, sizeof pk);
  if (bleClients > 0) { bleTpms->notify(); blePeak->notify(); }}

void printTyresPeaks() {
  uint32_t now = millis();
  Serial.printf("  RF TPMS: CC1101 %s, frames OK %lu, CRC bad %lu\n", rfOk ? "OK" : "NOT FOUND", (unsigned long)rfFrames, (unsigned long)rfBad);
  for (auto& t : tyres) {
    if (!t.id) Serial.printf("  %s  (no sensor ID set: i%s <ID>)\n", t.label, t.key);
    else if (!t.seen) Serial.printf("  %s %08lX  not heard yet\n", t.label, (unsigned long)t.id);
    else Serial.printf("  %s %08lX  %5.1f psi  %3d C  rssi %d dBm  %lu s ago  (%lu frames)\n", t.label, (unsigned long)t.id,
                       t.psi, t.tempC, t.rssi, (unsigned long)((now - t.seen) / 1000), (unsigned long)t.n);
  }
  for (int i = 0; i < 8; i++) if (unknownIds[i])
    Serial.printf("  heard UNASSIGNED sensor %08lX  %.1f psi  %lu s ago\n", (unsigned long)unknownIds[i], unknownPsi[i], (unsigned long)((now - unknownSeen[i]) / 1000));
  auto pr = [](const char* w, const Peaks& p) {
    Serial.printf("  peaks %-9s oil %s C | coolant %s C | rpm %u | speed %.0f km/h\n", w,
                  p.oil == NONE16 ? "--" : String(p.oil / 10.0f, 1).c_str(), p.cool == NONE16 ? "--" : String(p.cool / 10.0f, 1).c_str(),
                  p.rpm, p.spd / 10.0f);
  };
  pr("drive", pkDrive); pr("all-time", pkAll);
}

void blePoll() {
  static uint32_t t = 0;
  if (!bleChr || millis() - t < 100) return;
  t = millis();
  auto i16 = [](float v) { return (int16_t)constrain(lroundf(v * 10), -32768L, 32767L); };
  uint8_t p[14];
  uint16_t rpm = rpmValid() ? (uint16_t)constrain(lroundf(live.rpm), 0L, 65535L) : 0;
  int16_t cool = i16(live.coolant), oil = i16(oilC());
  uint16_t spd = (uint16_t)constrain(lroundf(live.speed * 10), 0L, 65535L);
  uint16_t rl = redline, tone = shiftRpm;
  memcpy(p + 0, &rpm, 2); memcpy(p + 2, &cool, 2); memcpy(p + 4, &oil, 2);
  p[6] = (uint8_t)constrain(lroundf(live.thr), 0L, 100L);
  memcpy(p + 7, &spd, 2); memcpy(p + 9, &rl, 2); memcpy(p + 11, &tone, 2);
  p[13] = (rpmValid() ? 1 : 0) | (fresh(live.tDme2, 2000) ? 2 : 0) | (oilKnown() ? 4 : 0) | (fresh(live.tSpd, 2000) ? 8 : 0) |
          (exState == EX_OPEN ? 16 : 0) | (exState == EX_CLOSED ? 32 : 0) | (shiftTone ? 64 : 0) | (simActive ? 128 : 0);
  bleChr->setValue(p, sizeof p);
  if (bleClients > 0) bleChr->notify();
}

// ---------------- status / serial ----------------
bool liveOn = false;

void printStatus() {
  Serial.printf("rpm %s%.0f | coolant %s%.0f C | oil %s%.0f C | throttle %s%.0f %% | speed %s%.0f km/h | "
                "redline %d (tone %d) | exhaust %s (auto %s, %d rep) | BT %s | CAN frames %lu (316:%lu 329:%lu 545:%lu 153:%lu)%s\n",
                rpmValid() ? "" : "-", live.rpm, fresh(live.tDme2, 2000) ? "" : "-", live.coolant,
                fresh(live.tDme4, 2000) ? "" : "-", live.oil, fresh(live.tDme2, 2000) ? "" : "-", live.thr,
                fresh(live.tSpd, 2000) ? "" : "-", live.speed, redline, shiftRpm,
                exState == EX_OPEN ? "OPEN" : exState == EX_CLOSED ? "CLOSED" : "?", autoExhaust ? "on" : "OFF", repeats,
                bt.hasClient() ? "connected" : "waiting", (unsigned long)live.nAll, (unsigned long)live.n316,
                (unsigned long)live.n329, (unsigned long)live.n545, (unsigned long)live.n153, simActive ? "  [SIM]" : "");
}

void serialPoll() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'o') sendExhaust(EXHAUST_OPEN, "manual");
  else if (c == 'c') sendExhaust(EXHAUST_CLOSE, "manual");
  else if (c == 'a') { autoExhaust = !autoExhaust; Serial.printf(">> auto exhaust %s\n", autoExhaust ? "ON" : "OFF"); }
  else if (c == 's') printStatus();
  else if (c == 'v') { liveOn = !liveOn; Serial.printf(">> live print %s\n", liveOn ? "on" : "off"); }
  else if (c == 'd') { dumpOn = true; dumpUntil = millis() + 2000; Serial.println(">> raw dump 0x153/0x316/0x329/0x545 for 2 s"); }
  else if (c == 'g') { simActive = true; simT0 = millis(); liveOn = true; Serial.println(">> SIM: idle, 1st -> 2nd -> 3rd (lift 6200), idle"); }
  else if (c == 'p') printTyresPeaks();
  else if (c == 'i') {                                                   // iPF 5005B28D
    String ln = Serial.readStringUntil('\n'); ln.trim();
    int sp = ln.indexOf(' ');
    if (sp < 2) Serial.println(">> usage: iPF 5005B28D   (wheels PF DF PR DR; 0 = clear)");
    else tyreAssign(ln.substring(0, sp), strtoul(ln.substring(sp + 1).c_str(), nullptr, 16));
  }
  else if (c == 'x') { pkResetReq = true; }
  else if (c == 'w') { Serial.println(">> warm-up chime"); warmPlay(); }
  else if (c == 't') {                                                   // t<C> = fake oil temp, t-1000 / tx = off
    uint32_t t0 = millis();
    while (!Serial.available() && millis() - t0 < 300) {}
    int n = Serial.parseInt();
    if (n >= -40 && n <= 160) { oilOverride = n; Serial.printf(">> oil temp forced to %d C\n", n); }
    else { oilOverride = -999; Serial.println(">> oil temp from CAN again"); }
  }
  else if (c == 'k') {                                                   // k<C> = fake coolant temp, k999 = CAN
    uint32_t t0 = millis();
    while (!Serial.available() && millis() - t0 < 300) {}
    int n = Serial.parseInt();
    if (n >= -40 && n <= 160) { coolOverride = n; Serial.printf(">> coolant temp forced to %d C\n", n); }
    else { coolOverride = -999; Serial.println(">> coolant temp from CAN again"); }
  }
  else if (c == 'q') { simActive = false; live.tRpm = live.tDme2 = live.tDme4 = live.tSpd = 0; Serial.println(">> sim stopped"); }
  else if (c == 'r') {
    uint32_t t0 = millis();
    while (!Serial.available() && millis() - t0 < 300) {}
    int n = Serial.parseInt();
    if (n >= 1 && n <= 20) {
      repeats = n; tx.setRepeatTransmit(n);
      prefs.begin("exhaust", false); prefs.putInt("repeats", n); prefs.end();
      Serial.printf(">> repeats = %d (saved)\n", n);
    } else Serial.println(">> usage: r<1..20>");
  }
}

void setup() {
  pinMode(PIN_BUZ, OUTPUT); digitalWrite(PIN_BUZ, HIGH);               // silent
  pinMode(PIN_5V_EN, OUTPUT); digitalWrite(PIN_5V_EN, HIGH);
  pinMode(PIN_CC1101_CSN, OUTPUT); digitalWrite(PIN_CC1101_CSN, HIGH);
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== E46 bridge STANDALONE: shift beeper + auto exhaust + ELM327 Bluetooth ===");

  tx.enableTransmit(PIN_TX); tx.setProtocol(1); tx.setPulseLength(PULSE_US);
  digitalWrite(PIN_TX, LOW);
  prefs.begin("exhaust", true); repeats = prefs.getInt("repeats", 10); prefs.end();
  if (repeats < 1 || repeats > 20) repeats = 10;
  tx.setRepeatTransmit(repeats);

  // power-up exhaust self-test (owner, 9 Dec): CLOSE -> OPEN -> CLOSE, 2 s apart
  Serial.println("Exhaust self-test: CLOSE, OPEN, CLOSE");
  rgbLedWrite(PIN_LED, 40, 20, 0);
  sendExhaust(EXHAUST_CLOSE, "self-test 1/3"); delay(2000);
  sendExhaust(EXHAUST_OPEN, "self-test 2/3");  delay(2000);
  sendExhaust(EXHAUST_CLOSE, "self-test 3/3");
  rgbLedWrite(PIN_LED, 0, 0, 0);

  canStart();
  bt.begin("E46 OBDII");
  Serial.println("Bluetooth: 'E46 OBDII' (pair on the head unit, then pick it as an ELM327 adapter in the OBD app)");
  peaksLoad();
  bleStart();
  tyresLoad();
  xTaskCreatePinnedToCore(rfTask, "rftpms", 6144, nullptr, 1, nullptr, 0);
  Serial.println("Serial: o c a r<n> s v d g q w t<C> p x i<wheel> <id>  (see top of sketch)");
}

void loop() {
  canPoll();
  simUpdate();
  redlineUpdate();
  shiftUpdate(rpmValid() ? (int)live.rpm : 0);
  warmUpdate();
  exhaustUpdate();
  elmPoll();
  peaksUpdate();
  blePoll();
  blePollSlow();
  serialPoll();

  static uint32_t tLed = 0, tLive = 0;
  uint32_t now = millis();
  if (now - tLed >= 500) {
    tLed = now;
    if (bt.hasClient() || bleClients > 0) rgbLedWrite(PIN_LED, 0, 0, 20);          // blue: app connected
    else if (rpmValid()) rgbLedWrite(PIN_LED, 0, 20, 0);         // green: engine data
    else rgbLedWrite(PIN_LED, 20, 0, 0);                         // red: no CAN data
  }
  if (liveOn && now - tLive >= 1000) { tLive = now; printStatus(); }
}
