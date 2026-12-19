// Step 4: type "<channel> <angle>" to move a servo, e.g.  1 90
// Uses limits saved by servo_calibrate (EEPROM). Moves smoothly.
// Serial 9600 baud, line ending "Newline".
//   <ch> <deg>   move channel to angle 0..180
//   off <ch>     release servo (limp)
//   speed <n>    step size 1..8 (default 4 = smooth)
//   limit <ch> <min> <max>   set + save limits in us (e.g. limit 1 400 2600)
//   pulse <ch> <us>   move to a raw pulse (used by calibrate.py)
//   show         list saved limits and positions
//   m <ch> <deg> [<ch> <deg> ...]   move several servos TOGETHER, smoothly:
//                they speed up gently, all arrive at the same moment, slow down
//                gently. Replies "moved". Used by arm.py / sort.py.
//   !            pause: an "m" move slows to a stop (about 0.2 s) and holds there
//   ~            go on with the paused move (both single characters, no Enter needed)
// After a reset (every time a program opens the port) the servos are NOT
// released and their last positions are read back from the PCA9685, so the
// next move starts from where the arm really is instead of snapping.
#include <Wire.h>
#include <EEPROM.h>

const uint8_t ADDR = 0x40;
const uint8_t PRESCALE = 121;   // ~50 Hz
const int ABS_MIN = 400, ABS_MAX = 2600;
const uint8_t MAXJ = 8;         // servos in one "m" command
const unsigned long TICK_MS = 10, MIN_MOVE_MS = 250;
struct Cal { uint16_t mn, mx; };
Cal cal[16];
int cur[16];            // current pulse, 0 = unknown
int stepUs = 4;
bool paused = false;    // set by '!', cleared by '~'
const float PAUSE_MS = 200;     // slow down / speed up again over this time

void writeReg(uint8_t r, uint8_t v) { Wire.beginTransmission(ADDR); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
uint8_t readReg(uint8_t r) {
  Wire.beginTransmission(ADDR); Wire.write(r); Wire.endTransmission();
  Wire.requestFrom(ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}
// the pulse a channel is putting out right now, 0 if it is off / unknown
int readPulse(uint8_t c) {
  Wire.beginTransmission(ADDR); Wire.write(0x06 + 4 * c); Wire.endTransmission();
  if (Wire.requestFrom(ADDR, (uint8_t)4) != 4) return 0;
  uint8_t onL = Wire.read(), onH = Wire.read(), offL = Wire.read(), offH = Wire.read();
  if ((onH & 0x10) || (offH & 0x10)) return 0;              // full on / full off
  int on = ((onH & 0x0F) << 8) | onL, off = ((offH & 0x0F) << 8) | offL;
  if (off <= on) return 0;
  int us = (int)(((uint32_t)(off - on) * 20000UL + 2048UL) / 4096UL);
  return (us >= ABS_MIN && us <= ABS_MAX) ? us : 0;
}

void rawPulse(uint8_t c, int us) {
  uint16_t t = ((uint32_t)us * 4096UL + 10000UL) / 20000UL;
  Wire.beginTransmission(ADDR);
  Wire.write(0x06 + 4 * c); Wire.write(0); Wire.write(0);
  Wire.write(t & 0xFF); Wire.write(t >> 8);
  Wire.endTransmission();
}
void chOff(uint8_t c) {
  Wire.beginTransmission(ADDR);
  Wire.write(0x06 + 4 * c); Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10);
  Wire.endTransmission();
  cur[c] = 0;
}
void moveTo(uint8_t c, int us) {
  us = constrain(us, ABS_MIN, ABS_MAX);
  if (cur[c] == 0) { rawPulse(c, us); cur[c] = us; return; }
  while (cur[c] != us) {
    int d = us - cur[c];
    cur[c] += (abs(d) > stepUs) ? (d > 0 ? stepUs : -stepUs) : d;
    rawPulse(c, cur[c]);
    delay(8);
  }
}

// Look for '!' / '~' without touching any other command that is waiting.
bool checkPause() {
  while (Serial.available()) {
    int c = Serial.peek();
    if (c == '!') paused = true;
    else if (c == '~') paused = false;
    else if (c != '\n' && c != '\r') break;
    Serial.read();
  }
  return paused;
}

// Move n servos together along a smooth (cosine) speed curve; all finish together.
// Time is set by the biggest move: speed 4 (default) = 2.5 ms per microsecond.
void moveMany(uint8_t n, const uint8_t *ch, int *to) {
  int from[MAXJ]; int maxD = 0;
  for (uint8_t i = 0; i < n; i++) {
    to[i] = constrain(to[i], ABS_MIN, ABS_MAX);
    if (cur[ch[i]] == 0) { rawPulse(ch[i], to[i]); cur[ch[i]] = to[i]; }  // unknown: go straight there
    from[i] = cur[ch[i]];
    maxD = max(maxD, abs(to[i] - from[i]));
  }
  if (maxD == 0) return;
  unsigned long T = (unsigned long)maxD * 10UL / stepUs;
  if (T < MIN_MOVE_MS) T = MIN_MOVE_MS;
  // e = time along the curve. While paused its clock (rate) runs down to 0, so the arm
  // slows to a stop anywhere on the path and later speeds up again on the same path.
  float e = 0, rate = checkPause() ? 0 : 1;
  unsigned long last = millis();
  while (e < T) {
    float p = 0.5f - 0.5f * cos(PI * e / (float)T);              // 0 -> 1, gentle at both ends
    for (uint8_t i = 0; i < n; i++) {
      long d = (long)to[i] - from[i];
      int us = from[i] + (int)(d * p + (d >= 0 ? 0.5f : -0.5f));
      if (us != cur[ch[i]]) { rawPulse(ch[i], us); cur[ch[i]] = us; }
    }
    delay(TICK_MS);
    unsigned long now = millis();
    float dt = now - last; last = now;
    rate = constrain(rate + (checkPause() ? -dt : dt) / PAUSE_MS, 0.0f, 1.0f);
    e += dt * rate;
  }
  for (uint8_t i = 0; i < n; i++) { rawPulse(ch[i], to[i]); cur[ch[i]] = to[i]; }
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  if (readReg(0xFE) == PRESCALE && (readReg(0x00) & 0x30) == 0x20) {
    // PCA9685 kept running through the Uno reset: keep holding, read positions back
    for (int i = 0; i < 16; i++) cur[i] = readPulse(i);
  } else {
    writeReg(0x00, 0x10); writeReg(0xFE, PRESCALE); writeReg(0x00, 0x20);
  }
  delay(5);
  if (EEPROM.read(0) == 0xA5) EEPROM.get(1, cal);
  else for (int i = 0; i < 16; i++) { cal[i].mn = 1000; cal[i].mx = 2000; }  // safe default
  Serial.println(F("ready. type: <ch> <deg>   e.g. 1 90   (help: show)  ! pause ~ go"));
}

void loop() {
  if (!Serial.available()) return;
  if (Serial.peek() == '!' || Serial.peek() == '~') { checkPause(); return; }
  String line = Serial.readStringUntil('\n'); line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String a = sp > 0 ? line.substring(0, sp) : line;
  String b = sp > 0 ? line.substring(sp + 1) : "";
  if (a == "show") {
    for (int i = 0; i < 16; i++) {
      Serial.print(F("ch ")); Serial.print(i); Serial.print(F(": ")); Serial.print(cal[i].mn);
      Serial.print(F("..")); Serial.print(cal[i].mx); Serial.print(F("us now ")); Serial.println(cur[i]);
    }
  } else if (a == "off") {
    chOff(constrain(b.toInt(), 0, 15)); Serial.println(F("ok off"));
  } else if (a == "limit") {
    int c = b.toInt(); int s1 = b.indexOf(' '); int s2 = b.indexOf(' ', s1 + 1);
    int mn = b.substring(s1 + 1, s2).toInt(), mx = b.substring(s2 + 1).toInt();
    if (s1 < 0 || s2 < 0 || c < 0 || c > 15 || mn < ABS_MIN || mx > ABS_MAX || mn >= mx) {
      Serial.println(F("usage: limit <ch 0-15> <min> <max>  (400..2600)")); return;
    }
    cal[c].mn = mn; cal[c].mx = mx;
    EEPROM.write(0, 0xA5); EEPROM.put(1, cal);
    Serial.println(F("limits saved"));
  } else if (a == "pulse") {
    int c = b.toInt(); int s1 = b.indexOf(' ');
    int us = b.substring(s1 + 1).toInt();
    if (s1 < 0 || c < 0 || c > 15 || us < ABS_MIN || us > ABS_MAX) {
      Serial.println(F("usage: pulse <ch 0-15> <400..2600>")); return;
    }
    moveTo(c, us);
    Serial.print(F("ch ")); Serial.print(c); Serial.print(F(" pulse ")); Serial.println(us);
  } else if (a == "m") {
    uint8_t ch[MAXJ]; int to[MAXJ]; uint8_t n = 0;
    char buf[64]; b.toCharArray(buf, sizeof(buf));
    char *t1 = strtok(buf, " ");
    while (t1 && n < MAXJ) {
      char *t2 = strtok(NULL, " ");
      if (!t2) break;
      int c = atoi(t1), d = atoi(t2);
      if (c < 0 || c > 15 || d < 0 || d > 180) { Serial.println(F("usage: m <ch> <deg> [<ch> <deg> ...]")); return; }
      ch[n] = c; to[n] = map(d, 0, 180, cal[c].mn, cal[c].mx); n++;
      t1 = strtok(NULL, " ");
    }
    if (!n) { Serial.println(F("usage: m <ch> <deg> [<ch> <deg> ...]")); return; }
    moveMany(n, ch, to);
    Serial.println(F("moved"));
  } else if (a == "speed") {
    stepUs = constrain(b.toInt(), 1, 8); Serial.print(F("speed ")); Serial.println(stepUs);
  } else if (b.length() && (a == "0" || a.toInt() > 0)) {
    int c = a.toInt(), d = b.toInt();
    if (c < 0 || c > 15 || d < 0 || d > 180) { Serial.println(F("ch 0-15, angle 0-180")); return; }
    moveTo(c, map(d, 0, 180, cal[c].mn, cal[c].mx));
    Serial.print(F("ch ")); Serial.print(c); Serial.print(F(" -> ")); Serial.print(d); Serial.println(F(" deg"));
  } else Serial.println(F("? e.g. 1 90"));
}
