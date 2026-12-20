// Host unit tests for the RC Domino Laying Robot firmware logic (Hawkridge, MIT licence). No hardware needed.
// Run from the repository root: make -C firmware/host-tests
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "domino_logic.h"

using namespace dl;

static int g_checks = 0, g_fail = 0;
#define CHECK(cond)                                                          \
  do {                                                                       \
    g_checks++;                                                              \
    if (!(cond)) {                                                           \
      g_fail++;                                                              \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);            \
    }                                                                        \
  } while (0)
#define CHECK_EQ_STR(a, b)                                                                 \
  do {                                                                                     \
    g_checks++;                                                                            \
    std::string _a = (a), _b = (b);                                                        \
    if (_a != _b) {                                                                        \
      g_fail++;                                                                            \
      std::printf("FAIL %s:%d: \"%s\" != \"%s\"\n", __FILE__, __LINE__, _a.c_str(), _b.c_str()); \
    }                                                                                      \
  } while (0)

struct StrOut : Out {
  std::string s;
  void put(char c) override { s += c; }
};
struct MemSource : ByteSource {
  std::vector<uint8_t> b;
  uint8_t at(uint16_t i) override { return i < b.size() ? b[i] : 0xFF; }
};

static std::string trimLine(const char* l) {
  std::string s(l);
  while (!s.empty() && s.back() == ' ') s.pop_back();
  return s;
}

// Robot plus a crude model of the machine: a crank that closes the ejector switch once per 1000 ms of motor time and
// a carousel whose switch lobe is pressed for 2000 of every 20000 position units (servo speed = degrees off neutral).
struct Sim {
  Robot r;
  StrOut out;
  uint32_t now;
  Inputs in;
  int32_t crank = 0;
  int64_t carPos = 10001;  // just past a lobe, as after a stack step
  bool crankJam = false, carJam = false;
  int cycles = 0, carReleases = 0, maxMotorWithCarousel = 0;
  bool lastEj = false, lastCar = false;
  uint16_t keyRaw = 1023;
  bool state = false;

  explicit Sim(uint32_t t0 = 1000, ByteSource* ee = nullptr) : now(t0) {
    in.keyRaw = 1023;
    in.ejector = in.carousel = in.state = false;
    r.begin(now, &out, ee);
  }
  bool ejPressed() const {
    int32_t p = ((crank % 1000) + 1000) % 1000;
    return p >= 700 && p < 800;
  }
  bool carPressed() const {
    int64_t p = carPos % 20000;
    return p >= 8000 && p < 10000;
  }
  void step(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      const Outputs& o = r.outputs();
      if (o.motor && !crankJam) crank += o.motor;
      int d = (int)o.carouselDeg - (int)r.stored().neutral;
      if (o.motor && d != 0 && r.mode() != Robot::M_SETUP) maxMotorWithCarousel++;
      if (d > 2 && !carJam) carPos += d;
      in.ejector = ejPressed();
      in.carousel = carPressed();
      if (lastEj && !in.ejector) cycles++;
      if (lastCar && !in.carousel) carReleases++;
      lastEj = in.ejector;
      lastCar = in.carousel;
      in.keyRaw = keyRaw;
      in.state = state;
      r.tick(now, in);
      now++;
    }
  }
  void key(uint16_t raw) {
    keyRaw = raw;
    step(60);
    keyRaw = 1023;
    step(60);
  }
  void send(const char* s) {
    for (const char* p = s; *p; p++) r.serialByte(*p, now);
    step(2);
  }
  std::string take() {
    std::string s = out.s;
    out.s.clear();
    return s;
  }
  std::string cmd(const char* s) {
    take();
    send(s);
    return take();
  }
  std::string l0() const { return trimLine(r.lcdLine(0)); }
  std::string l1() const { return trimLine(r.lcdLine(1)); }
  // Boot -> homing -> menu
  void toMenu() {
    key(640);  // any key on the carousel screen
    step(1500);
  }
  void toProg() {
    toMenu();
    key(400);  // key 1 (left)
  }
  void toPhone(bool connect = true) {
    toMenu();
    key(0);  // key 2 (right)
    step(1100);
    take();
    if (connect) {
      state = true;
      step(900);
    }
  }
  bool waitFor(bool (*pred)(Sim&), uint32_t maxMs) {
    for (uint32_t i = 0; i < maxMs; i++) {
      if (pred(*this)) return true;
      step(1);
    }
    return pred(*this);
  }
};

const uint16_t K_RIGHT = 0, K_UP = 100, K_DOWN = 250, K_LEFT = 400, K_SELECT = 640;

// ------------------------------------------------------------------------------------------ tests
static void testElapsedWrap() {
  CHECK(elapsed(10, 0, 10));
  CHECK(!elapsed(9, 0, 10));
  CHECK(elapsed(5, 0xFFFFFFFBu, 10));   // 0xFFFFFFFB + 10 wraps to 5
  CHECK(!elapsed(4, 0xFFFFFFFBu, 10));
  CHECK(elapsed(0x00000100u, 0xFFFFFF00u, 0x200));
}

static void testKeyDecode() {
  // shield V1.0
  CHECK(decodeKey(0, 0) == KEY_RIGHT);
  CHECK(decodeKey(49, 0) == KEY_RIGHT);
  CHECK(decodeKey(50, 0) == KEY_UP);
  CHECK(decodeKey(194, 0) == KEY_UP);
  CHECK(decodeKey(195, 0) == KEY_DOWN);
  CHECK(decodeKey(379, 0) == KEY_DOWN);
  CHECK(decodeKey(380, 0) == KEY_LEFT);
  CHECK(decodeKey(554, 0) == KEY_LEFT);
  CHECK(decodeKey(555, 0) == KEY_SELECT);
  CHECK(decodeKey(789, 0) == KEY_SELECT);
  CHECK(decodeKey(790, 0) == KEY_NONE);
  CHECK(decodeKey(1023, 0) == KEY_NONE);
  // shield V1.1
  CHECK(decodeKey(49, 1) == KEY_RIGHT);
  CHECK(decodeKey(249, 1) == KEY_UP);
  CHECK(decodeKey(250, 1) == KEY_DOWN);
  CHECK(decodeKey(449, 1) == KEY_DOWN);
  CHECK(decodeKey(450, 1) == KEY_LEFT);
  CHECK(decodeKey(649, 1) == KEY_LEFT);
  CHECK(decodeKey(650, 1) == KEY_SELECT);
  CHECK(decodeKey(849, 1) == KEY_SELECT);
  CHECK(decodeKey(850, 1) == KEY_NONE);
  // typical values from a V1.0 shield read as different keys on the V1.1 set
  CHECK(decodeKey(400, 0) == KEY_LEFT && decodeKey(400, 1) == KEY_DOWN);

  KeyDebouncer d;
  CHECK(d.update(KEY_UP, 0) == KEY_NONE);
  CHECK(d.update(KEY_UP, 29) == KEY_NONE);
  CHECK(d.update(KEY_UP, 30) == KEY_UP);   // once, after 30 ms stable
  CHECK(d.update(KEY_UP, 500) == KEY_NONE);  // held: no repeat
  CHECK(d.update(KEY_NONE, 501) == KEY_NONE);
  CHECK(d.update(KEY_NONE, 540) == KEY_NONE);
  CHECK(d.update(KEY_LEFT, 541) == KEY_NONE);
  CHECK(d.update(KEY_NONE, 550) == KEY_NONE);  // 9 ms bounce ignored
  CHECK(d.update(KEY_LEFT, 560) == KEY_NONE);
  CHECK(d.update(KEY_LEFT, 590) == KEY_LEFT);
  // wrap-safe debounce
  KeyDebouncer w;
  CHECK(w.update(KEY_DOWN, 0xFFFFFFF0u) == KEY_NONE);
  CHECK(w.update(KEY_DOWN, 0x0000000Eu) == KEY_DOWN);
}

static void testFraming() {
  LineFramer f;
  const char* a = "F\r\n";
  int lines = 0;
  for (const char* p = a; *p; p++)
    if (f.feed(*p, 0) == LineFramer::LINE) lines++;
  CHECK(lines == 1);  // CR+LF counts once
  CHECK(!strcmp(f.line(), "F"));
  lines = 0;
  for (const char* p = "X\n"; *p; p++)
    if (f.feed(*p, 0) == LineFramer::LINE) lines++;
  CHECK(lines == 1 && !strcmp(f.line(), "X"));
  lines = 0;
  for (const char* p = "SL;SR;"; *p; p++)
    if (f.feed(*p, 0) == LineFramer::LINE) lines++;
  CHECK(lines == 2 && !strcmp(f.line(), "SR"));
  lines = 0;
  for (const char* p = "C\r"; *p; p++)
    if (f.feed(*p, 0) == LineFramer::LINE) lines++;
  CHECK(lines == 1);
  CHECK(f.feed('\r', 0) == LineFramer::NONE);  // empty line
  // idle end after 150 ms
  f.feed('?', 1000);
  CHECK(f.poll(1149) == LineFramer::NONE);
  CHECK(f.poll(1150) == LineFramer::LINE && !strcmp(f.line(), "?"));
  CHECK(f.poll(5000) == LineFramer::NONE);
  // idle end across the millis() rollover
  f.feed('B', 0xFFFFFFC0u);
  CHECK(f.poll(0x0000003Fu) == LineFramer::NONE);
  CHECK(f.poll(0x00000056u) == LineFramer::LINE && !strcmp(f.line(), "B"));
  // 84 characters fit, 85 are dropped with ERR long, next line is fine again
  std::string s48(84, 'A');
  for (char c : s48) f.feed(c, 0);
  CHECK(f.feed('\n', 0) == LineFramer::LINE && strlen(f.line()) == 84);
  std::string s49(85, 'A');
  for (char c : s49) f.feed(c, 0);
  CHECK(f.feed('\n', 0) == LineFramer::TOO_LONG);
  f.feed('F', 0);
  CHECK(f.feed('\n', 0) == LineFramer::LINE && !strcmp(f.line(), "F"));
  for (char c : s49) f.feed(c, 10);
  CHECK(f.poll(200) == LineFramer::TOO_LONG);
}

static void testRouteParse() {
  Route r;
  CHECK(parseRoute("FS4,FR4,FL4,BS4", r) == ROUTE_OK);
  CHECK(r.n == 4);
  CHECK(!moveBack(r.m[0]) && moveSteer(r.m[0]) == STEER_S && r.m[0].count == 4);
  CHECK(moveSteer(r.m[1]) == STEER_R && moveSteer(r.m[2]) == STEER_L);
  CHECK(moveBack(r.m[3]) && r.m[3].count == 4);
  CHECK(parseRoute("fs1", r) == ROUTE_OK && r.n == 1);  // case-insensitive
  CHECK(parseRoute("FS99", r) == ROUTE_OK && r.m[0].count == 99);
  Route keep;
  parseRoute("FS7", keep);
  CHECK(parseRoute("", keep) == ROUTE_EMPTY);
  CHECK(parseRoute("FS0", keep) == 1);
  CHECK(parseRoute("FS100", keep) == 1);
  CHECK(parseRoute("FX3", keep) == 1);
  CHECK(parseRoute("XS3", keep) == 1);
  CHECK(parseRoute("FS", keep) == 1);
  CHECK(parseRoute("FS3,", keep) == 2);
  CHECK(parseRoute("FS3,BL", keep) == 2);
  CHECK(parseRoute("FS3 FS4", keep) == 1);
  CHECK(parseRoute("FS3,,FS4", keep) == 2);
  CHECK(keep.n == 1 && keep.m[0].count == 7);  // untouched on error
  std::string s16, s17;
  for (int i = 0; i < 16; i++) s16 += (i ? ",FL" : "FL") + std::to_string(i + 1);
  s17 = s16 + ",BR9";
  CHECK(parseRoute(s16.c_str(), r) == ROUTE_OK && r.n == 16 && r.m[15].count == 16);
  CHECK(parseRoute(s17.c_str(), keep) == ROUTE_TOO_MANY);
}

static void testBootSafe() {
  Sim s;
  const Outputs& o = s.r.outputs();
  CHECK(o.motor == 0 && o.pwm == 0);
  CHECK(o.carouselDeg == CFG_CAROUSEL_NEUTRAL);
  CHECK(o.steerDeg == CFG_STEER_CENTRE);
  CHECK(!o.led);
  CHECK_EQ_STR(s.l0(), "Remove carousel");
  CHECK_EQ_STR(s.l1(), "then press a key");
  CHECK(!s.r.loadedFromEeprom());
  // no motion without a key, even with serial commands
  s.send("F\n");
  CHECK(s.take().find("ERR mode") != std::string::npos);
  s.step(10000);
  CHECK(s.crank == 0 && s.carPos == 10001);
  // a key runs exactly one homing cycle, then the mode menu
  s.key(K_SELECT);
  CHECK(s.r.mode() == Robot::M_HOMING && s.r.outputs().motor == 1);
  s.step(1500);
  CHECK(s.r.mode() == Robot::M_MENU);
  CHECK(s.cycles == 1 && s.r.outputs().motor == 0);
  CHECK_EQ_STR(s.l0(), "1=Prog 2=Phone");
  CHECK(s.r.laid() == 0);  // homing does not count
  CHECK_EQ_STR(s.cmd("X\n"), "ERR mode\r\n");
  CHECK_EQ_STR(s.cmd("W1=FS2\n"), "ERR mode\r\n");
  CHECK_EQ_STR(s.cmd("P1\n"), "ERR mode\r\n");
  CHECK_EQ_STR(s.cmd("R\n"), "ERR mode\r\n");
  CHECK_EQ_STR(s.cmd("L1\n"), "P1=FS1\r\n");
  s.step(5000);
  CHECK(s.cycles == 1);
}

static void testHomingJam() {
  Sim s;
  s.crankJam = true;
  s.key(K_SELECT);
  s.step(3800);
  CHECK(s.r.outputs().motor == 1 && s.r.fault() == Robot::FAULT_NONE);
  s.step(300);
  CHECK(s.r.fault() == Robot::FAULT_EJECTOR);
  CHECK(s.r.outputs().motor == 0);
  CHECK(s.take().find("EV JAM EJECTOR\r\n") != std::string::npos);
  CHECK_EQ_STR(s.l0(), "JAM ejector");
  s.step(5000);
  CHECK(s.r.outputs().motor == 0);
  s.crankJam = false;
  s.key(K_LEFT);  // clears, back to the carousel screen; no motion
  CHECK(s.r.fault() == Robot::FAULT_NONE && s.r.mode() == Robot::M_BOOT && s.r.outputs().motor == 0);
}

static bool motorOn(Sim& s) { return s.r.outputs().motor != 0; }
static bool motorOff(Sim& s) { return s.r.outputs().motor == 0; }
static bool actIdle(Sim& s) { return s.r.act() == Robot::ACT_IDLE && s.r.queued() == 0; }

static void testPhoneLinkAndCommands() {
  Sim s;
  s.toMenu();
  const int32_t homed = s.crank;  // crank position after the homing turn
  s.take();
  s.key(K_RIGHT);
  CHECK(s.r.mode() == Robot::M_PHONE);
  CHECK(s.take() == "AT+PIO11");  // sent once, no line ending
  CHECK_EQ_STR(s.l0(), "Phone mode");
  // the module's reply is discarded
  s.send("OK+Set:1");
  s.step(300);
  CHECK(s.take().empty());
  s.step(1000);
  // a 500 ms blinking STATE (genuine HM-10 while not connected) never counts as a link
  for (int i = 0; i < 6; i++) {
    s.state = true;
    s.step(500);
    s.state = false;
    s.step(500);
  }
  CHECK(!s.r.linkUp());
  // bytes arrive but STATE stays LOW: F, B and P refused, LCD hint, other commands work
  CHECK_EQ_STR(s.cmd("F\n"), "ERR no STATE\r\n");
  CHECK_EQ_STR(s.cmd("B\n"), "ERR no STATE\r\n");
  CHECK_EQ_STR(s.cmd("P1\n"), "ERR no STATE\r\n");
  CHECK_EQ_STR(s.l1(), "Wire STATE->D12");
  CHECK_EQ_STR(s.cmd("SL\n"), "OK S-40\r\n");
  CHECK(s.r.outputs().motor == 0);
  s.step(500);
  CHECK(s.crank == homed);
  // STATE HIGH for 800 ms -> link up
  s.take();
  s.state = true;
  s.step(790);
  CHECK(!s.r.linkUp());
  s.step(20);
  CHECK(s.r.linkUp());
  CHECK(s.take() == "EV LINK\r\n");
  CHECK_EQ_STR(s.l0(), "Phone connected");
  CHECK(s.r.steer() == 0 && s.r.drive() == 'X');
  CHECK(s.r.outputs().led);
  CHECK_EQ_STR(s.l1(), "X lay1 left 154");

  // reverse refused while laying is on
  CHECK_EQ_STR(s.cmd("B\n"), "ERR lay on\r\n");
  CHECK(s.r.drive() == 'X');
  s.step(2000);
  CHECK(s.crank == homed);
  // steering, clamp and sign
  CHECK_EQ_STR(s.cmd("S20\n"), "OK S20\r\n");
  CHECK(s.r.outputs().steerDeg == 70);
  CHECK_EQ_STR(s.cmd("S-25\n"), "OK S-25\r\n");
  CHECK(s.r.outputs().steerDeg == 115);  // left = larger angle
  CHECK_EQ_STR(s.cmd("S99\n"), "OK S40\r\n");
  CHECK_EQ_STR(s.cmd("s-999\n"), "OK S-40\r\n");
  CHECK(s.r.outputs().steerDeg == 130);
  CHECK_EQ_STR(s.cmd("S+7\n"), "OK S7\r\n");
  CHECK_EQ_STR(s.cmd("SR\n"), "OK S40\r\n");
  CHECK_EQ_STR(s.cmd("SC\n"), "OK S0\r\n");
  CHECK_EQ_STR(s.cmd("S\n"), "ERR arg\r\n");
  CHECK_EQ_STR(s.cmd("S1000\n"), "ERR arg\r\n");
  CHECK_EQ_STR(s.cmd("S1x\n"), "ERR arg\r\n");
  s.waitFor(actIdle, 2000);
  // motor PWM
  CHECK_EQ_STR(s.cmd("V150\n"), "OK V150\r\n");
  CHECK(s.r.pwm() == 150);
  CHECK_EQ_STR(s.cmd("V59\n"), "ERR range\r\n");
  CHECK_EQ_STR(s.cmd("V201\n"), "ERR range\r\n");
  CHECK_EQ_STR(s.cmd("V-5\n"), "ERR arg\r\n");
  CHECK(s.r.pwm() == 150);
  CHECK_EQ_STR(s.cmd("V120\n"), "OK V120\r\n");
  // unknown and malformed
  CHECK_EQ_STR(s.cmd("Q\n"), "ERR cmd\r\n");
  CHECK_EQ_STR(s.cmd("FF\n"), "ERR cmd\r\n");
  CHECK_EQ_STR(s.cmd("P5\n"), "ERR arg\r\n");
  CHECK_EQ_STR(s.cmd("L0\n"), "ERR arg\r\n");
  CHECK_EQ_STR(s.cmd("W5=FS1\n"), "ERR arg\r\n");
  CHECK_EQ_STR(s.cmd("LAY2\n"), "ERR arg\r\n");
  std::string longLine(90, 'S');
  longLine += "\n";
  CHECK_EQ_STR(s.cmd(longLine.c_str()), "ERR long\r\n");
  CHECK_EQ_STR(s.cmd("  ?  \r\n").substr(0, 3), "ST ");
  // status line
  CHECK_EQ_STR(s.cmd("?\n"), "ST drive=X lay=1 steer=0 pwm=120 stack=1 left=154 link=1\r\n");
  // help (idle only)
  std::string h = s.cmd("H\n");
  CHECK(h.find("W<n>=") != std::string::npos && h.find("? status") != std::string::npos);
  // routes over the phone
  CHECK_EQ_STR(s.cmd("L3\n"), "P3=FS4,FR4,FL4,BS4\r\n");
  CHECK_EQ_STR(s.cmd("W2=fs5,bl12\n"), "OK W2 2 moves\r\n");
  CHECK_EQ_STR(s.cmd("L2\n"), "P2=FS5,BL12\r\n");
  CHECK(s.r.takeSaveRequest());
  CHECK_EQ_STR(s.cmd("W2=FS5,BQ1\n"), "ERR move 2\r\n");
  CHECK_EQ_STR(s.cmd("W2=\n"), "ERR empty\r\n");
  std::string w17 = "W1=";
  for (int i = 0; i < 17; i++) w17 += (i ? ",FS1" : "FS1");
  CHECK_EQ_STR(s.cmd((w17 + "\n").c_str()), "ERR too many\r\n");
  std::string w16 = "W1=";
  for (int i = 0; i < 16; i++) w16 += (i ? ",BL99" : "FR99");
  CHECK(w16.size() == 82);  // the longest possible W line fits
  CHECK_EQ_STR(s.cmd((w16 + "\n").c_str()), "OK W1 16 moves\r\n");
  CHECK(s.r.takeSaveRequest());
  CHECK_EQ_STR(s.cmd("L1\n"), "P1=" + w16.substr(3) + "\r\n");
  CHECK_EQ_STR(s.cmd("L2\n"), "P2=FS5,BL12\r\n");
  CHECK(!s.r.takeSaveRequest());
  // laying toggle and reverse
  CHECK_EQ_STR(s.cmd("LAY0\n"), "OK LAY0\r\n");
  CHECK(!s.r.layOn());
  CHECK_EQ_STR(s.cmd("C\n"), "ERR lay off\r\n");
  CHECK(s.waitFor(actIdle, 6000));
  CHECK(s.r.fault() == Robot::FAULT_NONE);
  CHECK(s.carPressed());  // parked on the firebreak lobe
  CHECK_EQ_STR(s.cmd("B\n"), "OK B\r\n");
  s.step(3100);
  CHECK(s.cycles == 1 + 3);  // homing + 3 reverse turns
  CHECK(s.r.laid() == 0);    // laying off: nothing counted
  CHECK_EQ_STR(s.cmd("X\n"), "OK X\r\n");
  CHECK(s.r.outputs().motor == 0);  // X cuts at once
  CHECK_EQ_STR(s.cmd("F\n"), "OK F\r\n");  // forward with laying off: drives, lays nothing
  s.step(2500);
  CHECK(s.r.laid() == 0);
  int relBefore = s.carReleases;
  CHECK_EQ_STR(s.cmd("LAY1\n"), "OK LAY1\r\n");
  CHECK(s.r.drive() == 'X');
  CHECK(s.waitFor(actIdle, 20000));
  CHECK(s.carReleases - relBefore == CFG_UNPARK_STEPS);  // back from the firebreak: 7 stack steps
  CHECK(s.r.layOn());
  CHECK(s.maxMotorWithCarousel == 0);
  // C steps one stack
  relBefore = s.carReleases;
  CHECK_EQ_STR(s.cmd("C\n"), "OK C\r\n");
  CHECK(s.waitFor(actIdle, 5000));
  CHECK(s.carReleases - relBefore == 1);
  CHECK(s.maxMotorWithCarousel == 0);
}

static void testLinkLossStop() {
  Sim s;
  s.toPhone();
  CHECK(s.r.linkUp());
  CHECK_EQ_STR(s.cmd("F\n"), "OK F\r\n");
  CHECK_EQ_STR(s.cmd("H\n"), "ERR busy\r\n");  // long help text only while standing still
  CHECK_EQ_STR(s.cmd("W1=FS2\n"), "ERR busy\r\n");  // no EEPROM write while driving
  s.step(1500);
  CHECK(s.r.outputs().motor == 1 || s.r.act() == Robot::ACT_BUMP);
  CHECK(s.waitFor(motorOn, 500));
  s.step(200);
  CHECK(s.r.outputs().motor == 1);
  s.state = false;
  s.step(299);
  CHECK(s.r.outputs().motor == 1);  // 299 ms: still up
  s.step(2);
  CHECK(s.r.outputs().motor == 0);  // 300 ms LOW: motor off at once, mid-cycle
  CHECK(!s.r.linkUp() && s.r.drive() == 'X');
  CHECK_EQ_STR(s.l0(), "Link lost");
  int32_t crankAt = s.crank;
  s.step(3000);
  CHECK(s.crank == crankAt);
  // reconnect: no restart without a new F
  s.take();
  s.state = true;
  s.step(900);
  CHECK(s.r.linkUp());
  CHECK(s.take().find("EV LINK") != std::string::npos);
  s.step(3000);
  CHECK(s.crank == crankAt);
  CHECK_EQ_STR(s.cmd("F\n"), "OK F\r\n");
  CHECK(s.waitFor(motorOn, 300));
  // short STATE dips under 300 ms do not stop it
  s.state = false;
  s.step(200);
  s.state = true;
  s.step(50);
  CHECK(s.r.linkUp() && s.r.drive() == 'F');
  // key on the robot = local stop at the end of the current crank turn
  s.waitFor(motorOn, 2000);
  s.key(K_SELECT);
  CHECK(s.r.drive() == 'X');
  CHECK(s.waitFor(motorOff, 1500));
  int c = s.cycles;
  s.step(3000);
  CHECK(s.cycles == c);
}

static void testCountingAndRefill() {
  Sim s;
  s.toPhone();
  int relStart = s.carReleases;
  s.take();
  CHECK_EQ_STR(s.cmd("F\n"), "OK F\r\n");
  // 21 laid turns: no stack step yet
  for (int guard = 0; guard < 40000 && s.r.laid() < 21; guard++) s.step(1);
  CHECK(s.r.laid() == 21);
  s.waitFor(actIdle, 1);
  CHECK(s.carReleases == relStart);
  for (int guard = 0; guard < 3000 && s.r.laid() < 22; guard++) s.step(1);
  CHECK(s.r.laid() == 22);
  CHECK(s.r.queued() >= 1 || s.r.act() == Robot::ACT_STEP);  // stack step started right after the 22nd turn
  CHECK(s.r.stack() == 2);
  for (int guard = 0; guard < 4000 && s.carReleases == relStart; guard++) s.step(1);
  CHECK(s.carReleases == relStart + 1);
  CHECK(s.maxMotorWithCarousel == 0);
  // on to 154
  for (int guard = 0; guard < 400000 && !s.r.refill(); guard++) s.step(1);
  CHECK(s.r.refill());
  CHECK(s.r.laid() == 154);
  CHECK(s.carReleases == relStart + 6);  // steps after 22, 44, ..., 132
  CHECK(s.out.s.find("EV REFILL\r\n") != std::string::npos);
  CHECK_EQ_STR(s.l0(), "Carousel empty");
  CHECK(s.r.outputs().motor == 0 && s.r.drive() == 'X');
  int c = s.cycles;
  s.step(5000);
  CHECK(s.cycles == c);
  CHECK_EQ_STR(s.cmd("F\n"), "ERR refill\r\n");
  CHECK_EQ_STR(s.cmd("?\n"), "ST drive=X lay=1 steer=0 pwm=120 stack=7 left=0 link=1 refill=1\r\n");
  // the LED blinks fast
  int toggles = 0;
  bool last = s.r.outputs().led;
  for (int i = 0; i < 1000; i++) {
    s.step(1);
    if (s.r.outputs().led != last) toggles++;
    last = s.r.outputs().led;
  }
  CHECK(toggles >= 7);
  CHECK_EQ_STR(s.cmd("R\n"), "OK R\r\n");
  CHECK(!s.r.refill() && s.r.laid() == 0);
  CHECK(s.waitFor(actIdle, 5000));
  CHECK(s.carReleases == relStart + 7);  // next stack after the refill
  CHECK(s.r.drive() == 'X');
  s.step(2000);
  CHECK(s.cycles == c);
  CHECK(s.maxMotorWithCarousel == 0);
}

static void testJams() {
  Sim s;
  s.toPhone();
  s.crankJam = true;
  s.take();
  s.send("F\n");
  s.step(3990);
  CHECK(s.r.outputs().motor == 1);
  s.step(20);
  CHECK(s.r.fault() == Robot::FAULT_EJECTOR && s.r.outputs().motor == 0);
  CHECK(s.out.s.find("EV JAM EJECTOR\r\n") != std::string::npos);
  CHECK_EQ_STR(s.cmd("F\n"), "ERR jam\r\n");
  CHECK_EQ_STR(s.cmd("?\n"), "ST drive=X lay=1 steer=0 pwm=120 stack=1 left=154 link=1 jam=ejector\r\n");
  s.step(5000);
  CHECK(s.r.outputs().motor == 0);
  CHECK_EQ_STR(s.cmd("X\n"), "OK X\r\n");
  CHECK(s.r.fault() == Robot::FAULT_NONE);
  s.crankJam = false;
  // carousel jam
  s.carJam = true;
  CHECK_EQ_STR(s.cmd("C\n"), "OK C\r\n");
  s.step(4990);
  CHECK(s.r.outputs().carouselDeg == CFG_CAROUSEL_NEUTRAL + CFG_CAROUSEL_RUN_OFS);
  s.step(20);
  CHECK(s.r.fault() == Robot::FAULT_CAROUSEL);
  CHECK(s.r.outputs().carouselDeg == CFG_CAROUSEL_NEUTRAL);
  CHECK(s.out.s.find("EV JAM CAROUSEL\r\n") != std::string::npos);
  CHECK_EQ_STR(s.l0(), "JAM carousel");
  s.key(K_LEFT);  // a key clears it too
  CHECK(s.r.fault() == Robot::FAULT_NONE);
  // carousel jam on the release edge (switch stuck pressed)
  s.carJam = false;
  s.carPos = 8500;  // on a lobe
  s.carJam = true;
  s.step(10);
  s.take();
  s.send("C\n");
  s.step(5100);
  CHECK(s.r.fault() == Robot::FAULT_CAROUSEL);
}

static bool runningDone(Sim& s) { return !s.r.running() && actIdle(s); }

static void testProgrammes() {
  Sim s;
  s.toProg();
  CHECK(s.r.mode() == Robot::M_PROG);
  CHECK_EQ_STR(s.l0(), "Ready: 1 2 Up Dn");
  CHECK_EQ_STR(s.l1(), "Tick = carousel");
  // serial in programme mode: X ? L W P work, drive commands do not
  CHECK_EQ_STR(s.cmd("F\n"), "ERR mode\r\n");
  CHECK_EQ_STR(s.cmd("S10\n"), "ERR mode\r\n");
  CHECK_EQ_STR(s.cmd("L4\n"), "P4=FS19,FR19,FS19,FL19\r\n");
  CHECK_EQ_STR(s.cmd("X\n"), "OK X\r\n");
  // programme 3 by key (up arrow): align step, FS4, FR4, FL4, park, BS4, unpark
  int c0 = s.cycles, r0 = s.carReleases;
  s.take();
  s.key(K_UP);
  CHECK(s.r.running());
  std::vector<int> steers;
  int lastCycles = s.cycles;
  bool sawRunLine = false;
  for (int i = 0; i < 60000 && !runningDone(s); i++) {
    s.step(1);
    if (s.l0() == "P3 step 2/4") sawRunLine = true;
    if (s.cycles != lastCycles) {
      steers.push_back(s.r.steer());
      lastCycles = s.cycles;
    }
  }
  CHECK(runningDone(s));
  CHECK(sawRunLine);
  CHECK(s.cycles - c0 == 16);
  CHECK(s.r.laid() == 12);  // the 4 reverse turns lay nothing
  CHECK(s.r.layOn());
  CHECK(s.carReleases - r0 == 1 + CFG_UNPARK_STEPS);  // align + return from the firebreak
  CHECK(steers.size() == 16);
  if (steers.size() == 16) {
    CHECK(steers[0] == 0 && steers[4] == CFG_STEER_PROG && steers[8] == -CFG_STEER_PROG && steers[12] == 0);
  }
  CHECK(s.out.s.find("EV DONE\r\n") != std::string::npos);
  CHECK_EQ_STR(s.l0(), "Programme done");
  CHECK(s.maxMotorWithCarousel == 0);
  CHECK_EQ_STR(s.cmd("R\n"), "OK R\r\n");  // early refill: counters reset
  CHECK(s.r.laid() == 0 && s.r.left() == 154);
  CHECK_EQ_STR(s.cmd("LAY0\n"), "ERR mode\r\n");
  CHECK(s.crank < 16 * 1000 + 1200);  // net crank travel: forward 13 turns (incl. homing), back 4

  // programme 2 (FS24) crosses a stack boundary: a stack step after the 22nd laid turn
  Sim t;
  t.toProg();
  int tr = t.carReleases;
  t.key(K_RIGHT);
  for (int i = 0; i < 60000 && !runningDone(t); i++) t.step(1);
  CHECK(t.r.laid() == 24);
  CHECK(t.carReleases - tr == 2);  // align + one stack step

  // any key during a run stops at the end of the current crank turn
  Sim u;
  u.toProg();
  u.key(K_DOWN);  // programme 4
  u.waitFor(motorOn, 5000);
  u.step(300);
  int cu = u.cycles;
  u.key(K_SELECT);
  CHECK(u.r.running());
  CHECK_EQ_STR(u.l1(), "Stopping...");
  CHECK(u.waitFor(runningDone, 2000));
  CHECK(u.cycles == cu + 1);
  CHECK(u.r.outputs().motor == 0);
  CHECK_EQ_STR(u.l0(), "Stopped");
  u.step(3000);
  CHECK(u.cycles == cu + 1);

  // X over serial aborts at once
  Sim v;
  v.toProg();
  CHECK_EQ_STR(v.cmd("P2\n"), "OK P2\r\n");
  v.waitFor(motorOn, 5000);
  v.step(100);
  CHECK_EQ_STR(v.cmd("X\n"), "OK X\r\n");
  CHECK(!v.r.running() && v.r.outputs().motor == 0);
  CHECK_EQ_STR(v.cmd("P9\n"), "ERR arg\r\n");
  CHECK_EQ_STR(v.cmd("W1=FS2\n"), "OK W1 1 moves\r\n");
  CHECK_EQ_STR(v.cmd("P1\n"), "OK P1\r\n");
  CHECK_EQ_STR(v.cmd("W1=FS3\n"), "ERR busy\r\n");
  CHECK_EQ_STR(v.cmd("P2\n"), "ERR busy\r\n");
  CHECK(v.waitFor(runningDone, 10000));
}

static void testPhoneProgrammeLinkLoss() {
  Sim s;
  s.toPhone();
  CHECK_EQ_STR(s.cmd("P4\n"), "OK P4\r\n");
  CHECK_EQ_STR(s.cmd("F\n"), "ERR busy\r\n");
  s.waitFor(motorOn, 5000);
  s.step(100);
  s.state = false;
  s.step(310);
  CHECK(!s.r.running() && s.r.outputs().motor == 0);
  s.step(3000);
  CHECK(s.r.outputs().motor == 0);
}

struct VecSource : ByteSource {
  std::vector<uint8_t> b;
  uint8_t at(uint16_t i) override { return i < b.size() ? b[i] : 0xFF; }
};

static VecSource dump(const Robot& r) {
  VecSource v;
  for (uint16_t i = 0; i < kBlockSize; i++) v.b.push_back(r.blockByte(i));
  return v;
}

static void testEeprom() {
  CHECK(kBlockSize == 141);
  // blank EEPROM -> defaults
  VecSource blank;
  blank.b.assign(1024, 0xFF);
  Sim a(1000, &blank);
  CHECK(!a.r.loadedFromEeprom());
  CHECK(a.r.route(0).n == 1 && a.r.route(1).n == 1 && a.r.route(2).n == 4 && a.r.route(3).n == 4);
  CHECK(a.r.stored().pwm == 120 && a.r.stored().neutral == 91 && a.r.stored().trim == 90 && a.r.stored().keyset == 0);
  // change settings in Setup and a route over serial, then reload
  a.toMenu();
  a.key(K_UP);
  CHECK(a.r.mode() == Robot::M_SETUP);
  CHECK_EQ_STR(a.l0(), "1 Motor PWM");
  a.key(K_UP);
  a.key(K_UP);  // 130
  CHECK_EQ_STR(a.l1(), "130  Tick=save");
  a.key(K_RIGHT);
  a.key(K_DOWN);
  a.key(K_DOWN);  // neutral 89, live on the servo
  CHECK(a.r.outputs().carouselDeg == 89);
  a.key(K_RIGHT);
  a.key(K_UP);  // trim 91, live on the steering servo
  CHECK(a.r.outputs().steerDeg == 91);
  a.key(K_RIGHT);
  CHECK_EQ_STR(a.l0(), "4 Key test");
  a.keyRaw = 400;
  a.step(5);
  CHECK_EQ_STR(a.l1(), "A0=400 left");
  a.keyRaw = 1023;
  a.step(100);
  a.key(K_RIGHT);
  CHECK_EQ_STR(a.l0(), "5 Key set");
  a.key(K_UP);  // V1.1
  CHECK_EQ_STR(a.l1(), "V1.1 thresholds");
  CHECK(!a.r.takeSaveRequest());
  a.key(700);  // select on both sets
  CHECK(a.r.takeSaveRequest());
  CHECK(a.r.stored().pwm == 130 && a.r.stored().neutral == 89 && a.r.stored().trim == 91 && a.r.stored().keyset == 1);
  CHECK(a.r.pwm() == 130);
  VecSource saved = dump(a.r);
  CHECK(saved.b[0] == 'D' && saved.b[1] == 'R' && saved.b[2] == 1);
  Sim b(5000, &saved);
  CHECK(b.r.loadedFromEeprom());
  CHECK(b.r.stored().pwm == 130 && b.r.stored().neutral == 89 && b.r.stored().trim == 91 && b.r.stored().keyset == 1);
  CHECK(b.r.outputs().carouselDeg == 89 && b.r.outputs().steerDeg == 91);  // boot pose uses the stored values
  // routes round-trip
  b.toMenu();
  b.keyRaw = 450;  // left on the V1.1 set
  b.step(60);
  b.keyRaw = 1023;
  b.step(60);
  CHECK(b.r.mode() == Robot::M_PROG);
  CHECK_EQ_STR(b.cmd("W4=BR3,FL99,FS1\n"), "OK W4 3 moves\r\n");
  CHECK(b.r.takeSaveRequest());
  VecSource saved2 = dump(b.r);
  Sim c(0, &saved2);
  CHECK(c.r.loadedFromEeprom());
  c.toMenu();
  c.keyRaw = 450;
  c.step(60);
  c.keyRaw = 1023;
  c.step(60);
  CHECK_EQ_STR(c.cmd("L4\n"), "P4=BR3,FL99,FS1\r\n");
  CHECK_EQ_STR(c.cmd("L3\n"), "P3=FS4,FR4,FL4,BS4\r\n");
  // any corruption falls back to the defaults
  for (uint16_t i : {0, 1, 2, 3, 10, 50, 138, 139, 140}) {
    VecSource bad = saved2;
    bad.b[i] ^= 0x01;
    Sim d(0, &bad);
    CHECK(!d.r.loadedFromEeprom());
    CHECK(d.r.stored().pwm == 120 && d.r.route(3).n == 4);
  }
  // a valid checksum around out-of-range content is still refused
  Robot ref;
  StrOut o;
  ref.begin(0, &o, &saved2);
  VecSource range = saved2;
  range.b[3] = 250;  // pwm out of range
  uint16_t s1 = 0, s2 = 0;
  for (uint16_t j = 0; j < kBlockData; j++) {
    s1 = (uint16_t)((s1 + range.b[j]) % 255);
    s2 = (uint16_t)((s2 + s1) % 255);
  }
  range.b[kBlockData] = (uint8_t)s1;
  range.b[kBlockData + 1] = (uint8_t)s2;
  Sim e(0, &range);
  CHECK(!e.r.loadedFromEeprom());
  VecSource mv = saved2;
  mv.b[7 + 3 * kRouteBytes + 2] = 0;  // route 4, move 1 count 0
  s1 = s2 = 0;
  for (uint16_t j = 0; j < kBlockData; j++) {
    s1 = (uint16_t)((s1 + mv.b[j]) % 255);
    s2 = (uint16_t)((s2 + s1) % 255);
  }
  mv.b[kBlockData] = (uint8_t)s1;
  mv.b[kBlockData + 1] = (uint8_t)s2;
  Sim f(0, &mv);
  CHECK(!f.r.loadedFromEeprom());
}

static void testRollover() {
  // the whole robot across the 32-bit millis() rollover
  Sim s(0xFFFFFFFFu - 2500);
  s.toPhone();  // link comes up across the rollover
  CHECK(s.r.linkUp());
  CHECK_EQ_STR(s.cmd("F\n"), "OK F\r\n");
  s.step(5000);
  CHECK(s.cycles >= 1 + 3);
  CHECK(s.r.fault() == Robot::FAULT_NONE);
  // a cycle that starts just before the rollover still times out after 4000 ms, not at once and not never
  Sim j(0xFFFFFFFFu - 5000);
  j.toPhone();
  j.crankJam = true;
  j.send("F\n");
  for (int i = 0; i < 3500; i++) j.step(1);
  CHECK(j.r.fault() == Robot::FAULT_NONE && j.r.outputs().motor == 1);
  j.step(600);
  CHECK(j.r.fault() == Robot::FAULT_EJECTOR);
  CHECK(j.now < 0x10000000u);  // the rollover happened during the test
}

static void testDefaultsParse() {
  Route r;
  CHECK(parseRoute(DEFAULT_ROUTE_1, r) == ROUTE_OK);
  CHECK(parseRoute(DEFAULT_ROUTE_2, r) == ROUTE_OK);
  CHECK(parseRoute(DEFAULT_ROUTE_3, r) == ROUTE_OK);
  CHECK(parseRoute(DEFAULT_ROUTE_4, r) == ROUTE_OK);
  Sim s;
  s.toProg();
  CHECK_EQ_STR(s.cmd("L1\n"), "P1=FS1\r\n");
  CHECK_EQ_STR(s.cmd("L2\n"), "P2=FS24\r\n");
}

int main() {
  testElapsedWrap();
  testKeyDecode();
  testFraming();
  testRouteParse();
  testDefaultsParse();
  testBootSafe();
  testHomingJam();
  testPhoneLinkAndCommands();
  testLinkLossStop();
  testCountingAndRefill();
  testJams();
  testProgrammes();
  testPhoneProgrammeLinkLoss();
  testEeprom();
  testRollover();
  std::printf("%d checks, %d failures\n", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
