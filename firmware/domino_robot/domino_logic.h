// RC Domino Laying Robot - hardware-free logic (Hawkridge firmware, MIT licence).
//
// Written by Hawkridge from docs/firmware-spec.md. Everything that decides what the robot does lives here, so the
// same code runs on the Uno (domino_robot.ino feeds it the pin readings and applies its outputs) and in the host unit
// tests (host-tests/). No Arduino calls in this file.
#pragma once
#include <stdint.h>
#include <string.h>
#include "config.h"

#ifdef ARDUINO
#include <avr/pgmspace.h>
#define DL_P(s) PSTR(s)
#define DL_RD(p) ((char)pgm_read_byte(p))
#else
#define DL_P(s) (s)
#define DL_RD(p) (*(p))
#endif

static_assert(CFG_STEER_MAX <= 60 && CFG_STEER_PROG <= 60, "steering above 60 degrees strains the servo");
static_assert(CFG_MOTOR_PWM >= CFG_MOTOR_PWM_MIN && CFG_MOTOR_PWM <= CFG_MOTOR_PWM_MAX, "motor PWM out of range");
static_assert(CFG_CAROUSEL_NEUTRAL >= 80 && CFG_CAROUSEL_NEUTRAL <= 100, "carousel neutral must be 80..100");
static_assert(CFG_STEER_CENTRE >= 80 && CFG_STEER_CENTRE <= 100, "steering centre must be 80..100");

namespace dl {

// Wrap-safe "has interval passed since start" for the 32-bit millis() counter.
inline bool elapsed(uint32_t now, uint32_t start, uint32_t interval) {
  return (uint32_t)(now - start) >= interval;
}

inline char upper(char c) { return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c; }

// ---------------------------------------------------------------- keypad
enum Key : uint8_t { KEY_NONE = 0, KEY_RIGHT, KEY_UP, KEY_DOWN, KEY_LEFT, KEY_SELECT };

// set 0 = shield V1.0 thresholds, 1 = shield V1.1 thresholds (spec "Timing and limits").
inline Key decodeKey(uint16_t raw, uint8_t set) {
  static const uint16_t kV10[5] = {50, 195, 380, 555, 790};
  static const uint16_t kV11[5] = {50, 250, 450, 650, 850};
  const uint16_t* t = set ? kV11 : kV10;
  for (uint8_t i = 0; i < 5; i++)
    if (raw < t[i]) return (Key)(KEY_RIGHT + i);
  return KEY_NONE;
}

// Reports a key once, when it has been stable for CFG_KEY_DEBOUNCE_MS after all keys were released.
class KeyDebouncer {
 public:
  KeyDebouncer() : cand_(KEY_NONE), stable_(KEY_NONE), since_(0) {}
  Key update(Key k, uint32_t now) {
    if (k != cand_) {
      cand_ = k;
      since_ = now;
      return KEY_NONE;
    }
    if (cand_ != stable_ && elapsed(now, since_, CFG_KEY_DEBOUNCE_MS)) {
      Key before = stable_;
      stable_ = cand_;
      if (before == KEY_NONE) return stable_;
    }
    return KEY_NONE;
  }

 private:
  Key cand_, stable_;
  uint32_t since_;
};

// 5 ms filter for the two lever switches.
class SwitchFilter {
 public:
  SwitchFilter() : stable_(false), cand_(false), init_(false), since_(0) {}
  bool update(bool raw, uint32_t now) {
    if (!init_) {
      init_ = true;
      stable_ = cand_ = raw;
      since_ = now;
    } else if (raw != cand_) {
      cand_ = raw;
      since_ = now;
    } else if (cand_ != stable_ && elapsed(now, since_, 5)) {
      stable_ = cand_;
    }
    return stable_;
  }

 private:
  bool stable_, cand_, init_;
  uint32_t since_;
};

// ---------------------------------------------------------------- routes
const uint8_t kMaxMoves = 16;
const uint8_t kRoutes = 4;
enum Steer : uint8_t { STEER_S = 0, STEER_L = 1, STEER_R = 2 };

struct Move {
  uint8_t code;   // bit 2 = backward, bits 0-1 = Steer
  uint8_t count;  // 1..99
};
struct Route {
  uint8_t n;
  Move m[kMaxMoves];
};

inline bool moveBack(const Move& m) { return (m.code & 4) != 0; }
inline uint8_t moveSteer(const Move& m) { return m.code & 3; }
inline bool moveValid(const Move& m) {
  return (m.code & ~7) == 0 && (m.code & 3) <= 2 && m.count >= 1 && m.count <= 99;
}

const int8_t ROUTE_OK = 0;
const int8_t ROUTE_EMPTY = -1;
const int8_t ROUTE_TOO_MANY = -2;

// Parses "FS4,FR4,FL4,BS4". Returns ROUTE_OK, ROUTE_EMPTY, ROUTE_TOO_MANY or the 1-based number of the bad move.
// `out` is only written on success.
inline int8_t parseRoute(const char* s, Route& out) {
  Route r;
  r.n = 0;
  if (*s == 0) return ROUTE_EMPTY;
  for (;;) {
    if (r.n >= kMaxMoves) return ROUTE_TOO_MANY;
    int8_t idx = (int8_t)(r.n + 1);
    char d = upper(s[0]);
    if (d != 'F' && d != 'B') return idx;
    char st = upper(s[1]);
    uint8_t sc = st == 'S' ? STEER_S : st == 'L' ? STEER_L : st == 'R' ? STEER_R : 3;
    if (sc == 3) return idx;
    s += 2;
    uint8_t digits = 0;
    uint8_t v = 0;
    while (*s >= '0' && *s <= '9') {
      if (++digits > 2) return idx;
      v = (uint8_t)(v * 10 + (*s - '0'));
      s++;
    }
    if (digits == 0 || v < 1 || v > 99) return idx;
    r.m[r.n].code = (uint8_t)((d == 'B' ? 4 : 0) | sc);
    r.m[r.n].count = v;
    r.n++;
    if (*s == 0) break;
    if (*s != ',') return idx;
    s++;
  }
  out = r;
  return ROUTE_OK;
}

// ---------------------------------------------------------------- serial line framing
// A command ends at CR, LF or ';' (CR+LF counts once) or after 150 ms without a further byte.
class LineFramer {
 public:
  static const uint8_t kMax = 84;  // a 16-move W line with two-digit counts is 82 characters
  enum Result : uint8_t { NONE = 0, LINE = 1, TOO_LONG = 2 };
  LineFramer() : len_(0), over_(false), lastCR_(false), last_(0) { buf_[0] = 0; }
  Result feed(char c, uint32_t now) {
    if (c == '\r' || c == '\n' || c == ';') {
      bool skip = (c == '\n' && lastCR_);
      lastCR_ = (c == '\r');
      if (skip) return NONE;
      return finish();
    }
    lastCR_ = false;
    last_ = now;
    if (len_ < kMax)
      buf_[len_++] = c;
    else
      over_ = true;
    return NONE;
  }
  Result poll(uint32_t now) {
    if ((len_ || over_) && elapsed(now, last_, 150)) {
      lastCR_ = false;
      return finish();
    }
    return NONE;
  }
  char* line() { return buf_; }

 private:
  Result finish() {
    if (over_) {
      over_ = false;
      len_ = 0;
      buf_[0] = 0;
      return TOO_LONG;
    }
    if (!len_) return NONE;
    buf_[len_] = 0;
    len_ = 0;
    return LINE;
  }
  char buf_[kMax + 1];
  uint8_t len_;
  bool over_, lastCR_;
  uint32_t last_;
};

// ---------------------------------------------------------------- settings + EEPROM block
struct Settings {
  uint8_t pwm, neutral, trim, keyset;
};
inline Settings defaultSettings() {
  Settings s;
  s.pwm = CFG_MOTOR_PWM;
  s.neutral = CFG_CAROUSEL_NEUTRAL;
  s.trim = CFG_STEER_CENTRE;
  s.keyset = CFG_KEY_SET;
  return s;
}
inline bool settingsValid(const Settings& s) {
  return s.pwm >= CFG_MOTOR_PWM_MIN && s.pwm <= CFG_MOTOR_PWM_MAX && s.neutral >= 80 && s.neutral <= 100 &&
         s.trim >= 80 && s.trim <= 100 && s.keyset <= 1;
}

// Block: 'D' 'R' version pwm neutral trim keyset, 4 x (n + 16 x (code,count)), Fletcher-16 (sum1, sum2).
const uint8_t kBlockVersion = 1;
const uint16_t kRouteBytes = 1 + 2 * kMaxMoves;
const uint16_t kBlockData = 7 + kRoutes * kRouteBytes;  // 139
const uint16_t kBlockSize = kBlockData + 2;              // 141

class Out {
 public:
  virtual void put(char c) = 0;
};
class ByteSource {
 public:
  virtual uint8_t at(uint16_t i) = 0;
};

// ---------------------------------------------------------------- the robot
struct Inputs {
  uint16_t keyRaw;  // analogRead(A0)
  bool ejector;     // true = ejector switch pressed
  bool carousel;    // true = carousel switch pressed
  bool state;       // true = HM-10 STATE pin HIGH
};
struct Outputs {
  int8_t motor;         // +1 forward, -1 backward, 0 off
  uint8_t pwm;          // ENA duty, 0 when off
  uint8_t carouselDeg;  // continuous servo; neutral = stand still
  uint8_t steerDeg;     // steering servo
  bool led;             // lid LED
};

class Robot {
 public:
  enum Mode : uint8_t { M_BOOT, M_HOMING, M_MENU, M_PROG, M_PHONE, M_SETUP };
  enum Fault : uint8_t { FAULT_NONE, FAULT_EJECTOR, FAULT_CAROUSEL };
  enum Act : uint8_t { ACT_IDLE, ACT_CYCLE, ACT_STEP, ACT_PARK, ACT_BUMP };
  enum Op : uint8_t { OP_STEP = 1, OP_UNPARK, OP_PARK, OP_BUMP };
  static const uint8_t kQueue = 6;
  static const uint8_t kSetupPages = 5;
  static const uint16_t kCarouselLaid = (uint16_t)CFG_STACK_HEIGHT * CFG_STACK_COUNT;  // 154

  Robot() : out_(0) { reset(0); }

  // Call once in setup(), before the servos are attached; outputs() is then the safe boot pose.
  void begin(uint32_t now, Out* out, ByteSource* eeprom) {
    out_ = out;
    reset(now);
    loaded_ = eeprom ? loadBlock(*eeprom) : false;
    if (!loaded_) loadDefaults();
    pwm_ = stored_.pwm;
    compose();
    computeOutputs();
  }

  void serialByte(char c, uint32_t now) {
    now_ = now;
    if (discarding_) {
      if (!elapsed(now, discardStart_, CFG_AT_DISCARD_MS)) return;
      discarding_ = false;
    }
    handleFramed(framer_.feed(c, now));
  }

  void tick(uint32_t now, const Inputs& in) {
    now_ = now;
    ej_ = ejF_.update(in.ejector, now);
    car_ = carF_.update(in.carousel, now);
    keyRaw_ = in.keyRaw;
    Key k = keys_.update(decodeKey(in.keyRaw, mode_ == M_SETUP ? edit_.keyset : stored_.keyset), now);
    if (mode_ == M_PHONE) linkMonitor(in.state);
    if (discarding_ && elapsed(now, discardStart_, CFG_AT_DISCARD_MS)) discarding_ = false;
    handleFramed(framer_.poll(now));
    if (k != KEY_NONE) handleKey(k);
    runAct();
    if (act_ == ACT_IDLE) schedule();
    compose();
    computeOutputs();
  }

  const Outputs& outputs() const { return outp_; }
  const char* lcdLine(uint8_t row) const { return lcd_[row & 1]; }
  bool lcdDirty(uint8_t row) const { return dirty_[row & 1]; }
  void lcdClean(uint8_t row) { dirty_[row & 1] = false; }
  bool takeSaveRequest() {
    bool r = save_;
    save_ = false;
    return r;
  }

  uint8_t blockByte(uint16_t i) const {
    if (i >= kBlockData) {
      uint16_t s1 = 0, s2 = 0;
      for (uint16_t j = 0; j < kBlockData; j++) {
        s1 = (uint16_t)((s1 + blockByte(j)) % 255);
        s2 = (uint16_t)((s2 + s1) % 255);
      }
      return (uint8_t)(i == kBlockData ? s1 : s2);
    }
    switch (i) {
      case 0: return 'D';
      case 1: return 'R';
      case 2: return kBlockVersion;
      case 3: return stored_.pwm;
      case 4: return stored_.neutral;
      case 5: return stored_.trim;
      case 6: return stored_.keyset;
      default: break;
    }
    uint16_t k = (uint16_t)(i - 7);
    const Route& r = routes_[k / kRouteBytes];
    uint16_t j = (uint16_t)(k % kRouteBytes);
    if (j == 0) return r.n;
    uint8_t mi = (uint8_t)((j - 1) / 2);
    if (mi >= r.n) return 0;
    return ((j - 1) % 2) ? r.m[mi].count : r.m[mi].code;
  }

  // Reads and checks a block; on any fault (magic, version, checksum, ranges) nothing is changed and false returned.
  bool loadBlock(ByteSource& src) {
    if (src.at(0) != 'D' || src.at(1) != 'R' || src.at(2) != kBlockVersion) return false;
    uint16_t s1 = 0, s2 = 0;
    for (uint16_t j = 0; j < kBlockData; j++) {
      s1 = (uint16_t)((s1 + src.at(j)) % 255);
      s2 = (uint16_t)((s2 + s1) % 255);
    }
    if (src.at(kBlockData) != s1 || src.at(kBlockData + 1) != s2) return false;
    Settings s;
    s.pwm = src.at(3);
    s.neutral = src.at(4);
    s.trim = src.at(5);
    s.keyset = src.at(6);
    if (!settingsValid(s)) return false;
    Route rs[kRoutes];
    for (uint8_t r = 0; r < kRoutes; r++) {
      uint16_t b = (uint16_t)(7 + r * kRouteBytes);
      rs[r].n = src.at(b);
      if (rs[r].n > kMaxMoves) return false;
      for (uint8_t m = 0; m < rs[r].n; m++) {
        rs[r].m[m].code = src.at((uint16_t)(b + 1 + 2 * m));
        rs[r].m[m].count = src.at((uint16_t)(b + 2 + 2 * m));
        if (!moveValid(rs[r].m[m])) return false;
      }
    }
    stored_ = s;
    for (uint8_t r = 0; r < kRoutes; r++) routes_[r] = rs[r];
    return true;
  }

  // ---- read-only state (host tests, status)
  Mode mode() const { return mode_; }
  Fault fault() const { return fault_; }
  char drive() const { return drive_; }
  int8_t steer() const { return steer_; }
  bool layOn() const { return layOn_; }
  uint16_t laid() const { return laid_; }
  bool refill() const { return refill_; }
  bool linkUp() const { return linkUp_; }
  bool running() const { return running_; }
  Act act() const { return act_; }
  uint8_t queued() const { return qn_; }
  const Settings& stored() const { return stored_; }
  uint8_t pwm() const { return pwm_; }
  const Route& route(uint8_t i) const { return routes_[i % kRoutes]; }
  bool loadedFromEeprom() const { return loaded_; }
  uint8_t setupPage() const { return page_; }
  uint8_t stack() const {
    uint16_t s = (uint16_t)(laid_ / CFG_STACK_HEIGHT + 1);
    return (uint8_t)(s > CFG_STACK_COUNT ? CFG_STACK_COUNT : s);
  }
  uint16_t left() const { return (uint16_t)(kCarouselLaid - laid_); }

 private:
  enum Msg : uint8_t { MSG_NONE, MSG_DONE, MSG_STOPPED };
  static const uint8_t kRunStart = 255;

  void reset(uint32_t now) {
    now_ = now;
    mode_ = M_BOOT;
    fault_ = FAULT_NONE;
    act_ = ACT_IDLE;
    phase_ = 0;
    t0_ = now;
    cycleDir_ = 0;
    stepsLeft_ = 0;
    qn_ = 0;
    drive_ = 'X';
    steer_ = 0;
    layOn_ = true;
    laid_ = 0;
    refill_ = false;
    linkUp_ = false;
    stLevel_ = false;
    stSince_ = now;
    lost_ = false;
    noState_ = false;
    discarding_ = false;
    discardStart_ = now;
    running_ = false;
    runAbort_ = false;
    runProg_ = 0;
    runMove_ = 0;
    runLeft_ = 0;
    msg_ = MSG_NONE;
    page_ = 0;
    saved_ = false;
    save_ = false;
    loaded_ = false;
    ej_ = car_ = false;
    keyRaw_ = 1023;
    stored_ = defaultSettings();
    edit_ = stored_;
    pwm_ = stored_.pwm;
    for (uint8_t r = 0; r < 2; r++) {
      memset(lcd_[r], ' ', 16);
      lcd_[r][16] = 0;
      dirty_[r] = true;
    }
    computeOutputs();
  }

  void loadDefaults() {
    stored_ = defaultSettings();
    const char* d[kRoutes] = {DEFAULT_ROUTE_1, DEFAULT_ROUTE_2, DEFAULT_ROUTE_3, DEFAULT_ROUTE_4};
    for (uint8_t r = 0; r < kRoutes; r++) {
      routes_[r].n = 0;
      parseRoute(d[r], routes_[r]);  // an invalid default leaves the route empty (P answers ERR empty)
    }
  }

  // ---- output text
  void p(const char* s) {
    if (!out_) return;
    char c;
    while ((c = DL_RD(s++)) != 0) out_->put(c);
  }
  void ch(char c) {
    if (out_) out_->put(c);
  }
  void num(int16_t v) {
    char t[7];
    uint8_t n = 0;
    bool neg = v < 0;
    uint16_t u = (uint16_t)(neg ? -v : v);
    do {
      t[n++] = (char)('0' + u % 10);
      u /= 10;
    } while (u);
    if (neg) ch('-');
    while (n) ch(t[--n]);
  }
  void eol() {
    ch('\r');
    ch('\n');
  }
  void err(const char* reasonP) {
    p(DL_P("ERR "));
    p(reasonP);
    eol();
  }
  void ok(const char* whatP) {
    p(DL_P("OK "));
    p(whatP);
    eol();
  }
  void event(const char* whatP) {
    p(DL_P("EV "));
    p(whatP);
    eol();
  }
  void routeText(uint8_t r) {
    for (uint8_t i = 0; i < routes_[r].n; i++) {
      const Move& m = routes_[r].m[i];
      if (i) ch(',');
      ch(moveBack(m) ? 'B' : 'F');
      ch("SLR"[moveSteer(m)]);
      num(m.count);
    }
  }

  // ---- commands
  void handleFramed(uint8_t r) {
    if (r == LineFramer::TOO_LONG)
      err(DL_P("long"));
    else if (r == LineFramer::LINE)
      handleLine(framer_.line());
  }

  static bool numArg(const char* s, int16_t& v, bool sign) {
    bool neg = false;
    if (sign && (*s == '-' || *s == '+')) neg = (*s++ == '-');
    uint8_t digits = 0;
    int16_t x = 0;
    while (*s >= '0' && *s <= '9') {
      if (++digits > 3) return false;
      x = (int16_t)(x * 10 + (*s++ - '0'));
    }
    if (!digits || *s) return false;
    v = neg ? (int16_t)-x : x;
    return true;
  }

  bool phoneOrProg() const { return mode_ == M_PROG || mode_ == M_PHONE; }

  // Common gate for drive-type commands; returns false after replying with the reason.
  bool phoneGate() {
    if (mode_ != M_PHONE) return err(DL_P("mode")), false;
    if (running_) return err(DL_P("busy")), false;
    if (fault_) return err(DL_P("jam")), false;
    return true;
  }

  void handleLine(char* l) {
    for (char* q = l; *q; q++) *q = upper(*q);
    while (*l == ' ') l++;
    uint8_t n = (uint8_t)strlen(l);
    while (n && l[n - 1] == ' ') l[--n] = 0;
    if (!n) return;
    if (mode_ == M_PHONE && !linkUp_) noState_ = true;  // bytes arrive although STATE says "no phone"

    const char* a = l + 1;
    int16_t v = 0;
    if (!strcmp(l, "?")) return status();
    if (!strcmp(l, "H")) {
      if (act_ != ACT_IDLE || running_ || drive_ != 'X') return err(DL_P("busy"));
      return help();
    }
    if (!strcmp(l, "X") || !strcmp(l, "0")) {
      if (!phoneOrProg()) return err(DL_P("mode"));
      stopNow();
      return ok(DL_P("X"));
    }
    if (!strcmp(l, "F") || !strcmp(l, "B")) {
      if (!phoneGate()) return;
      if (refill_) return err(DL_P("refill"));
      if (!linkUp_) return err(DL_P("no STATE"));
      if (l[0] == 'B' && layOn_) return err(DL_P("lay on"));
      drive_ = l[0];
      msg_ = MSG_NONE;
      return ok(l[0] == 'F' ? DL_P("F") : DL_P("B"));
    }
    if (!strcmp(l, "LAY0") || !strcmp(l, "LAY1")) {
      if (!phoneGate()) return;
      bool want = l[3] == '1';
      drive_ = 'X';
      if (want != layOn_) {
        if (!push(want ? OP_UNPARK : OP_PARK)) return err(DL_P("busy"));
        layOn_ = want;
      }
      return ok(want ? DL_P("LAY1") : DL_P("LAY0"));
    }
    if (!strcmp(l, "C")) {
      if (!phoneGate()) return;
      drive_ = 'X';
      if (!layOn_) return err(DL_P("lay off"));
      if (!push(OP_STEP)) return err(DL_P("busy"));
      return ok(DL_P("C"));
    }
    if (!strcmp(l, "R")) {
      if (!phoneOrProg()) return err(DL_P("mode"));
      if (refill_)
        continueAfterRefill();
      else
        laid_ = 0;
      return ok(DL_P("R"));
    }
    if (l[0] == 'S') {
      int16_t s;
      if (!strcmp(l, "SL"))
        s = -CFG_STEER_PROG;
      else if (!strcmp(l, "SR"))
        s = CFG_STEER_PROG;
      else if (!strcmp(l, "SC"))
        s = 0;
      else if (numArg(a, v, true))
        s = v;
      else
        return err(DL_P("arg"));
      if (!phoneGate()) return;
      if (s > CFG_STEER_MAX) s = CFG_STEER_MAX;
      if (s < -CFG_STEER_MAX) s = -CFG_STEER_MAX;
      steer_ = (int8_t)s;
      push(OP_BUMP);  // settle the carousel against its switch, as the original did after a steering change
      p(DL_P("OK S"));
      num(steer_);
      return eol();
    }
    if (l[0] == 'V') {
      if (!numArg(a, v, false)) return err(DL_P("arg"));
      if (!phoneGate()) return;
      if (v < CFG_MOTOR_PWM_MIN || v > CFG_MOTOR_PWM_MAX) return err(DL_P("range"));
      pwm_ = (uint8_t)v;
      p(DL_P("OK V"));
      num(v);
      return eol();
    }
    if (l[0] == 'P') {
      if (!numArg(a, v, false) || v < 1 || v > kRoutes) return err(DL_P("arg"));
      if (!phoneOrProg()) return err(DL_P("mode"));
      if (running_) return err(DL_P("busy"));
      if (fault_) return err(DL_P("jam"));
      if (refill_) return err(DL_P("refill"));
      if (mode_ == M_PHONE && !linkUp_) return err(DL_P("no STATE"));
      if (!routes_[v - 1].n) return err(DL_P("empty"));
      startRun((uint8_t)(v - 1));
      p(DL_P("OK P"));
      num(v);
      return eol();
    }
    if (l[0] == 'L') {
      if (!numArg(a, v, false) || v < 1 || v > kRoutes) return err(DL_P("arg"));
      ch('P');
      num(v);
      ch('=');
      routeText((uint8_t)(v - 1));
      return eol();
    }
    if (l[0] == 'W') {
      if (l[1] < '1' || l[1] > '0' + kRoutes || l[2] != '=') return err(DL_P("arg"));
      if (!phoneOrProg()) return err(DL_P("mode"));
      if (running_ || act_ != ACT_IDLE || drive_ != 'X') return err(DL_P("busy"));
      uint8_t r = (uint8_t)(l[1] - '1');
      Route nr;
      int8_t res = parseRoute(l + 3, nr);
      if (res == ROUTE_EMPTY) return err(DL_P("empty"));
      if (res == ROUTE_TOO_MANY) return err(DL_P("too many"));
      if (res > 0) {
        p(DL_P("ERR move "));
        num(res);
        return eol();
      }
      routes_[r] = nr;
      save_ = true;
      p(DL_P("OK W"));
      num(r + 1);
      ch(' ');
      num(nr.n);
      p(DL_P(" moves"));
      return eol();
    }
    err(DL_P("cmd"));
  }

  void status() {
    p(DL_P("ST drive="));
    ch(drive_);
    p(DL_P(" lay="));
    ch(layOn_ ? '1' : '0');
    p(DL_P(" steer="));
    num(steer_);
    p(DL_P(" pwm="));
    num(pwm_);
    p(DL_P(" stack="));
    num(stack());
    p(DL_P(" left="));
    num((int16_t)left());
    if (running_) {
      p(DL_P(" run=P"));
      num(runProg_ + 1);
    }
    if (mode_ == M_PHONE) {
      p(DL_P(" link="));
      ch(linkUp_ ? '1' : '0');
    }
    if (refill_) p(DL_P(" refill=1"));
    if (fault_) p(fault_ == FAULT_EJECTOR ? DL_P(" jam=ejector") : DL_P(" jam=carousel"));
    eol();
  }

  void help() {
    p(DL_P("F forward (lays when LAY1)\r\nB backward (needs LAY0)\r\nX stop now\r\n"
           "S<n> steer -40..40, - = left\r\nSL SC SR full left/centre/right\r\n"
           "LAY1 LAY0 laying on/off\r\nC next stack\r\nR carousel refilled\r\nV<n> motor speed 60-200\r\n"
           "P<n> run route 1-4\r\nW<n>=FS4,FR4,.. store route\r\nL<n> list route\r\n? status\r\n"));
  }

  void stopNow() {
    cutMotor();
    drive_ = 'X';
    if (running_) endRun(false);
    if (fault_) clearFault();
  }

  // ---- keys
  void handleKey(Key k) {
    switch (mode_) {
      case M_BOOT:
        if (fault_) return clearFault();
        mode_ = M_HOMING;
        startCycle(1);
        return;
      case M_HOMING:
        if (fault_) clearFault();
        return;
      case M_MENU:
        if (k == KEY_LEFT) {
          mode_ = M_PROG;
          msg_ = MSG_NONE;
        } else if (k == KEY_RIGHT) {
          enterPhone();
        } else if (k == KEY_UP || k == KEY_DOWN) {
          mode_ = M_SETUP;
          edit_ = stored_;
          page_ = 0;
          saved_ = false;
        }
        return;
      case M_SETUP:
        return setupKey(k);
      case M_PROG:
      case M_PHONE:
        if (fault_) return clearFault();
        if (refill_) return continueAfterRefill();
        if (running_) {
          runAbort_ = true;  // stops when the current crank turn is finished
          return;
        }
        if (mode_ == M_PHONE) {
          drive_ = 'X';  // local stop at the end of the current crank turn
          return;
        }
        if (k == KEY_SELECT) {
          if (!layOn_) {
            if (push(OP_UNPARK)) layOn_ = true;
          } else {
            push(OP_STEP);
          }
          msg_ = MSG_NONE;
          return;
        }
        {
          uint8_t r = k == KEY_LEFT ? 0 : k == KEY_RIGHT ? 1 : k == KEY_UP ? 2 : 3;
          if (routes_[r].n) startRun(r);
        }
        return;
    }
  }

  void setupKey(Key k) {
    if (k == KEY_LEFT) page_ = (uint8_t)((page_ + kSetupPages - 1) % kSetupPages);
    if (k == KEY_RIGHT) page_ = (uint8_t)((page_ + 1) % kSetupPages);
    if (k == KEY_UP || k == KEY_DOWN) {
      int8_t d = k == KEY_UP ? 1 : -1;
      saved_ = false;
      switch (page_) {
        case 0: edit_.pwm = clampU8(edit_.pwm + 5 * d, CFG_MOTOR_PWM_MIN, CFG_MOTOR_PWM_MAX); break;
        case 1: edit_.neutral = clampU8(edit_.neutral + d, 80, 100); break;
        case 2: edit_.trim = clampU8(edit_.trim + d, 80, 100); break;
        case 4: edit_.keyset = edit_.keyset ? 0 : 1; break;
        default: break;
      }
    }
    if (k == KEY_SELECT) {
      stored_ = edit_;
      pwm_ = stored_.pwm;
      save_ = true;
      saved_ = true;
    }
  }
  static uint8_t clampU8(int16_t v, int16_t lo, int16_t hi) { return (uint8_t)(v < lo ? lo : v > hi ? hi : v); }

  // ---- modes
  void enterPhone() {
    mode_ = M_PHONE;
    drive_ = 'X';
    steer_ = 0;
    linkUp_ = false;
    lost_ = false;
    noState_ = false;
    stLevel_ = false;
    stSince_ = now_;
    // Genuine HM-10 firmware blinks its LED/STATE pin while not connected; AT+PIO11 makes it steady.
    // Sent once with no line ending while no phone is connected; the reply is discarded.
    p(DL_P("AT+PIO11"));
    discarding_ = true;
    discardStart_ = now_;
  }

  void linkMonitor(bool st) {
    if (st != stLevel_) {
      stLevel_ = st;
      stSince_ = now_;
    }
    if (!linkUp_) {
      if (stLevel_ && elapsed(now_, stSince_, CFG_LINK_UP_MS)) {
        linkUp_ = true;
        lost_ = false;
        noState_ = false;
        steer_ = 0;
        drive_ = 'X';
        event(DL_P("LINK"));
      }
    } else if (!stLevel_ && elapsed(now_, stSince_, CFG_LINK_LOSS_MS)) {
      linkUp_ = false;
      lost_ = true;
      cutMotor();
      drive_ = 'X';
      if (running_) endRun(false);
    }
  }

  void startRun(uint8_t r) {
    running_ = true;
    runProg_ = r;
    runMove_ = kRunStart;
    runLeft_ = 0;
    runAbort_ = false;
    drive_ = 'X';
    msg_ = MSG_NONE;
  }

  void endRun(bool done) {
    running_ = false;
    runAbort_ = false;
    drive_ = 'X';
    msg_ = done ? MSG_DONE : MSG_STOPPED;
    if (done) event(DL_P("DONE"));
  }

  void runNext() {
    if (runAbort_) return endRun(false);
    const Route& rt = routes_[runProg_];
    if (runMove_ == kRunStart) {
      runMove_ = 0;
      runLeft_ = rt.m[0].count;
      if (!layOn_) {
        layOn_ = true;
        push(OP_UNPARK);
      }
      push(OP_STEP);  // align the carousel on a stack before the first move
      return;
    }
    if (runMove_ >= rt.n) {
      if (!layOn_) {
        layOn_ = true;
        push(OP_UNPARK);
      }
      return endRun(true);
    }
    const Move& m = rt.m[runMove_];
    bool wantLay = !moveBack(m);
    if (wantLay != layOn_) {
      layOn_ = wantLay;
      push(wantLay ? OP_UNPARK : OP_PARK);
      return;
    }
    uint8_t s = moveSteer(m);
    steer_ = (int8_t)(s == STEER_L ? -CFG_STEER_PROG : s == STEER_R ? CFG_STEER_PROG : 0);
    startCycle(moveBack(m) ? -1 : 1);
  }

  // ---- actuator sequences
  bool push(uint8_t op) {
    if (qn_ >= kQueue) return false;
    q_[qn_++] = op;
    return true;
  }
  uint8_t pop() {
    uint8_t op = q_[0];
    for (uint8_t i = 1; i < qn_; i++) q_[i - 1] = q_[i];
    qn_--;
    return op;
  }

  void startCycle(int8_t dir) {
    act_ = ACT_CYCLE;
    phase_ = 0;
    t0_ = now_;
    cycleDir_ = dir;
  }

  void startOp(uint8_t op) {
    phase_ = 0;
    t0_ = now_;
    if (op == OP_STEP || op == OP_UNPARK) {
      act_ = ACT_STEP;
      stepsLeft_ = op == OP_STEP ? 1 : CFG_UNPARK_STEPS;
    } else if (op == OP_PARK) {
      act_ = ACT_PARK;
    } else {
      act_ = ACT_BUMP;
    }
  }

  void cutMotor() {
    if (act_ == ACT_CYCLE) act_ = ACT_IDLE;  // a cut crank turn is finished by the next start
  }

  void raise(Fault f) {
    fault_ = f;
    act_ = ACT_IDLE;
    qn_ = 0;
    drive_ = 'X';
    if (running_) {
      running_ = false;
      runAbort_ = false;
      msg_ = MSG_STOPPED;
    }
    event(f == FAULT_EJECTOR ? DL_P("JAM EJECTOR") : DL_P("JAM CAROUSEL"));
  }

  void clearFault() {
    fault_ = FAULT_NONE;
    if (mode_ == M_HOMING) mode_ = M_BOOT;
  }

  void continueAfterRefill() {
    refill_ = false;
    laid_ = 0;
    push(OP_STEP);
  }

  void runAct() {
    switch (act_) {
      case ACT_IDLE:
        return;
      case ACT_CYCLE:
        if (phase_ == 0) {
          if (ej_) {
            phase_ = 1;
            t0_ = now_;
          } else if (elapsed(now_, t0_, CFG_CYCLE_TIMEOUT_MS)) {
            raise(FAULT_EJECTOR);
          }
        } else if (elapsed(now_, t0_, CFG_CYCLE_RUN_ON_MS)) {
          act_ = ACT_IDLE;
          cycleDone();
        }
        return;
      case ACT_STEP:
        if (phase_ == 0) {
          if (car_) next();
          else if (elapsed(now_, t0_, CFG_CAROUSEL_TIMEOUT_MS)) raise(FAULT_CAROUSEL);
        } else if (phase_ == 1) {
          if (!car_) {
            if (stepsLeft_ > 1) {
              stepsLeft_--;
              phase_ = 0;
              t0_ = now_;
            } else {
              next();
            }
          } else if (elapsed(now_, t0_, CFG_CAROUSEL_TIMEOUT_MS)) {
            raise(FAULT_CAROUSEL);
          }
        } else if (phase_ == 2) {
          if (elapsed(now_, t0_, CFG_BUMP_PAUSE_MS)) next();
        } else if (elapsed(now_, t0_, CFG_STEP_BUMP_MS)) {
          act_ = ACT_IDLE;
        }
        return;
      case ACT_PARK:
        if (phase_ == 0) {
          if (car_) next();
          else if (elapsed(now_, t0_, CFG_CAROUSEL_TIMEOUT_MS)) raise(FAULT_CAROUSEL);
        } else if (elapsed(now_, t0_, CFG_PARK_SETTLE_MS)) {
          act_ = ACT_IDLE;
        }
        return;
      case ACT_BUMP:
        if (phase_ == 0) {
          if (elapsed(now_, t0_, CFG_BUMP_PAUSE_MS)) next();
        } else if (elapsed(now_, t0_, CFG_SMALL_BUMP_MS)) {
          act_ = ACT_IDLE;
        }
        return;
    }
  }
  void next() {
    phase_++;
    t0_ = now_;
  }

  void cycleDone() {
    if (mode_ == M_HOMING) {
      mode_ = M_MENU;
      return;
    }
    bool fwd = cycleDir_ > 0;
    bool stepQueued = false;
    if (fwd && layOn_) {
      laid_++;
      if (laid_ >= kCarouselLaid) {
        refill_ = true;
        drive_ = 'X';
        event(DL_P("REFILL"));
      } else if (laid_ % CFG_STACK_HEIGHT == 0) {
        stepQueued = push(OP_STEP);
      }
    }
    if (running_) {
      if (runLeft_) runLeft_--;
      if (!runLeft_) {
        runMove_++;
        if (runMove_ < routes_[runProg_].n) runLeft_ = routes_[runProg_].m[runMove_].count;
      }
    } else if (mode_ == M_PHONE && fwd && !refill_ && !stepQueued) {
      push(OP_BUMP);
    }
  }

  void schedule() {
    if (fault_ || (mode_ != M_PROG && mode_ != M_PHONE)) return;
    if (qn_) return startOp(pop());
    if (refill_) return;
    if (running_) return runNext();
    if (drive_ == 'B' && layOn_) drive_ = 'X';  // never reverse into a loaded stack
    if (mode_ == M_PHONE && linkUp_ && drive_ != 'X') startCycle(drive_ == 'F' ? 1 : -1);
  }

  // ---- LCD
  struct Txt {
    char b[17];
    uint8_t n;
    Txt() : n(0) { b[0] = 0; }
    void c(char x) {
      if (n < 16) {
        b[n++] = x;
        b[n] = 0;
      }
    }
    void p(const char* s) {
      char x;
      while ((x = DL_RD(s++)) != 0) c(x);
    }
    void num(int16_t v, uint8_t width = 0) {
      char t[7];
      uint8_t k = 0;
      bool neg = v < 0;
      uint16_t u = (uint16_t)(neg ? -v : v);
      do {
        t[k++] = (char)('0' + u % 10);
        u /= 10;
      } while (u);
      if (neg) t[k++] = '-';
      while (width > k) {
        c(' ');
        width--;
      }
      while (k) c(t[--k]);
    }
    void padTo(uint8_t col) {
      while (n < col) c(' ');
    }
  };

  void setLine(uint8_t row, const Txt& t) {
    char full[17];
    memset(full, ' ', 16);
    memcpy(full, t.b, t.n);
    full[16] = 0;
    if (memcmp(full, lcd_[row], 16) != 0) {
      memcpy(lcd_[row], full, 17);
      dirty_[row] = true;
    }
  }

  void compose() {
    Txt a, b;
    if (fault_) {
      a.p(fault_ == FAULT_EJECTOR ? DL_P("JAM ejector") : DL_P("JAM carousel"));
      b.p(DL_P("key or X clears"));
    } else {
      switch (mode_) {
        case M_BOOT:
          a.p(DL_P("Remove carousel"));
          b.p(DL_P("then press a key"));
          break;
        case M_HOMING:
          a.p(DL_P("Homing crank..."));
          b.p(DL_P("please wait"));
          break;
        case M_MENU:
          a.p(DL_P("1=Prog 2=Phone"));
          b.p(DL_P("Up/Dn = Setup"));
          break;
        case M_SETUP:
          composeSetup(a, b);
          break;
        case M_PROG:
        case M_PHONE:
          if (refill_) {
            a.p(DL_P("Carousel empty"));
            b.p(DL_P("refill,press key"));
          } else if (running_) {
            composeRun(a, b);
          } else if (mode_ == M_PROG) {
            if (msg_ == MSG_NONE) {
              a.p(DL_P("Ready: 1 2 Up Dn"));
              b.p(DL_P("Tick = carousel"));
            } else {
              a.p(msg_ == MSG_DONE ? DL_P("Programme done") : DL_P("Stopped"));
              b.p(DL_P("Ready: 1 2 Up Dn"));
            }
          } else {
            a.p(linkUp_ ? DL_P("Phone connected") : lost_ ? DL_P("Link lost") : DL_P("Phone mode"));
            if (linkUp_) {
              b.c(drive_);
              b.p(DL_P(" lay"));
              b.c(layOn_ ? '1' : '0');
              b.p(DL_P(" left "));
              b.num((int16_t)left());
            } else {
              b.p(noState_ ? DL_P("Wire STATE->D12") : DL_P("waiting..."));
            }
          }
          break;
      }
    }
    setLine(0, a);
    setLine(1, b);
  }

  void composeRun(Txt& a, Txt& b) {
    const Route& rt = routes_[runProg_];
    a.c('P');
    a.num(runProg_ + 1);
    if (runMove_ == kRunStart) {
      a.p(DL_P(" start"));
    } else {
      a.p(DL_P(" step "));
      a.num(runMove_ < rt.n ? runMove_ + 1 : rt.n);
      a.c('/');
      a.num(rt.n);
    }
    if (runAbort_) {
      b.p(DL_P("Stopping..."));
    } else if (runMove_ != kRunStart && runMove_ < rt.n) {
      const Move& m = rt.m[runMove_];
      b.p(moveBack(m) ? DL_P("Back ") : DL_P("Fwd "));
      uint8_t s = moveSteer(m);
      b.p(s == STEER_L ? DL_P("left") : s == STEER_R ? DL_P("right") : DL_P("straight"));
      b.padTo(13);
      b.num(runLeft_, 3);
    }
  }

  void composeSetup(Txt& a, Txt& b) {
    static const char* const kTitle[kSetupPages] = {"1 Motor PWM", "2 Carousel stop", "3 Steer centre", "4 Key test",
                                                    "5 Key set"};
    const char* t = kTitle[page_];
    while (*t) a.c(*t++);
    switch (page_) {
      case 0: b.num(edit_.pwm); break;
      case 1: b.num(edit_.neutral); break;
      case 2: b.num(edit_.trim); break;
      case 3: {
        b.p(DL_P("A0="));
        b.num((int16_t)keyRaw_);
        b.c(' ');
        static const char* const kKey[6] = {"none", "right", "up", "down", "left", "select"};
        const char* kn = kKey[decodeKey(keyRaw_, edit_.keyset)];
        while (*kn) b.c(*kn++);
        break;
      }
      default: b.p(edit_.keyset ? DL_P("V1.1 thresholds") : DL_P("V1.0 thresholds")); break;
    }
    if (page_ <= 2) b.p(saved_ ? DL_P("  saved") : DL_P("  Tick=save"));
  }

  // ---- outputs
  void computeOutputs() {
    const uint8_t neutral = stored_.neutral;
    outp_.motor = act_ == ACT_CYCLE ? cycleDir_ : 0;
    outp_.pwm = outp_.motor ? pwm_ : 0;
    uint8_t c = neutral;
    if (mode_ == M_SETUP) {
      c = edit_.neutral;  // live: the servo turns while the value is off its stop point
    } else if (act_ == ACT_STEP) {
      if (phase_ <= 1) c = (uint8_t)(neutral + CFG_CAROUSEL_RUN_OFS);
      else if (phase_ == 3) c = (uint8_t)(neutral - CFG_CAROUSEL_BUMP_OFS);
    } else if (act_ == ACT_PARK) {
      c = phase_ == 0 ? (uint8_t)(neutral + CFG_PARK_RUN_OFS) : (uint8_t)(neutral - CFG_PARK_SETTLE_OFS);
    } else if (act_ == ACT_BUMP && phase_ == 1) {
      c = (uint8_t)(neutral - CFG_CAROUSEL_BUMP_OFS);
    }
    outp_.carouselDeg = c;
    int16_t centre = mode_ == M_SETUP ? edit_.trim : stored_.trim;
    int16_t sd = (int16_t)(centre - steer_);  // negative steer = left = larger angle (original sign)
    outp_.steerDeg = (uint8_t)(sd < 0 ? 0 : sd > 180 ? 180 : sd);
    bool led = false;
    if (fault_ || refill_)
      led = (now_ / 125) & 1;
    else if (mode_ == M_PHONE)
      led = linkUp_ ? true : ((now_ / 500) & 1);
    outp_.led = led;
  }

  Out* out_;
  uint32_t now_;
  Mode mode_;
  Fault fault_;
  Act act_;
  uint8_t phase_;
  uint32_t t0_;
  int8_t cycleDir_;
  uint8_t stepsLeft_;
  uint8_t q_[kQueue];
  uint8_t qn_;
  char drive_;
  int8_t steer_;
  bool layOn_;
  uint16_t laid_;
  bool refill_;
  bool linkUp_, stLevel_, lost_, noState_;
  uint32_t stSince_;
  bool discarding_;
  uint32_t discardStart_;
  bool running_, runAbort_;
  uint8_t runProg_, runMove_, runLeft_;
  Msg msg_;
  uint8_t page_;
  bool saved_, save_, loaded_;
  bool ej_, car_;
  uint16_t keyRaw_;
  Settings stored_, edit_;
  uint8_t pwm_;
  Route routes_[kRoutes];
  char lcd_[2][17];
  bool dirty_[2];
  Outputs outp_;
  KeyDebouncer keys_;
  SwitchFilter ejF_, carF_;
  LineFramer framer_;
};

}  // namespace dl
