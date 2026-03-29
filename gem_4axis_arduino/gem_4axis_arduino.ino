/*
 * Gem Faceting Machine — 4-Axis with A-Axis Tilt
 * ================================================
 * X/Y  → position gem over lap zone
 * Z    → press gem down onto spinning lap (cutting pressure)
 * A    → TILT the gem to the facet angle (0°=flat table, 42°=pavilion, 90°=girdle)
 * C    → ROTATE gem around its own center axis (indexes between facets in a ring)
 * Lap  → DC motor spins the grinding plate
 *
 * CUSHION CUT SEQUENCE EXAMPLE:
 *   G0 A0          → flat (table facet)
 *   G0 A25         → tilt 25° (crown star facets)
 *   G0 A35         → tilt 35° (crown main facets)
 *   G0 A90         → side-on (girdle)
 *   G0 A40         → [flip gem] pavilion break facets
 *   G0 A42         → pavilion main facets
 *   G0 A90         → culet tip
 *
 * PIN ASSIGNMENTS:
 *   X stepper : STEP=D2  DIR=D3
 *   Y stepper : STEP=D4  DIR=D5
 *   Z stepper : STEP=D6  DIR=D7   (press gem onto lap)
 *   A stepper : STEP=D22 DIR=D23  (tilt angle — use MEGA or shift register on UNO)
 *   C stepper : STEP=D24 DIR=D25  (rotate gem around its own axis)
 *   Enable ALL: D8                (active LOW)
 *   Lap motor : D9  (PWM → MOSFET → DC motor)
 *   Limits    : D10=X  D11=Y  D12=Z  D30=A_home
 *   Pressure  : A0 (optional force sensor)
 *
 * NOTE FOR ARDUINO UNO:
 *   Uno only has 14 digital pins. For 5 axes you need one of:
 *   Option A — Arduino MEGA 2560 (recommended, has 54 pins) ← easiest
 *   Option B — Use shift registers (74HC595) to expand Uno pins
 *   Option C — Use an I2C stepper expander board (e.g. PCA9685)
 *   Option D — Use a CNC shield (fits Uno, 4 driver slots: X/Y/Z/A)
 *   → CNC Shield V3 maps: X=D2/D5, Y=D3/D6, Z=D4/D7, A=D12/D13
 *
 * A-AXIS PHYSICAL DESIGN:
 *   The A axis uses a WORM GEAR to hold the angle precisely.
 *   A worm gear cannot be back-driven, so the gem stays at its
 *   angle even with the lap pushing against it.
 *   Ratio: 40:1 worm gear + NEMA 17 (200 steps × 16 microsteps) = 128000 steps/360°
 *   → STEPS_PER_DEG_A = 128000 / 360 = 355.6 steps per degree
 *
 * C-AXIS (GEM ROTATION) PHYSICAL DESIGN:
 *   A rotary chuck that spins the gem around its vertical center axis.
 *   This indexes the gem between the facets in each ring (e.g., 8 facets = 45° each).
 *   Use a 4:1 belt or gear reduction + NEMA 17.
 *   STEPS_PER_DEG_C = (200 × 16 × 4) / 360 = 35.6 steps per degree
 */

// ─── Pin Definitions ─────────────────────────────────────────────────────────
// Optimized for Arduino Uno with CNC Shield V3 layout
// X: D2/D5, Y: D3/D6, Z: D4/D7, Enable: D8
// Spindle (Lap): D11 (PWM)
// Endstops: X:D9, Y:D10, Z:D12
// Extra Axes (A/C) mapped to remaining digital/analog pins

#define X_STEP  2
#define X_DIR   5
#define Y_STEP  3
#define Y_DIR   6
#define Z_STEP  4
#define Z_DIR   7
#define EN_PIN  8

#define LAP_PIN 11   // PWM → MOSFET → lap motor (D11 is used for Spindle on CNC Shield)

#define X_LIMIT 9
#define Y_LIMIT 10
#define Z_LIMIT 12

// Extra axes (A, C) use Arduino Uno pins 13, A0, A1, A2
#define A_STEP  13
#define A_DIR   A0   // Analog A0 used as digital
#define C_STEP  A1   // Analog A1 used as digital
#define C_DIR   A2   // Analog A2 used as digital
#define A_LIMIT A3   // Analog A3 used as digital for A-axis homing

// Status Indication LEDs
#define LED_STATUS A5  // LED on A5 shows machine status (Busy/Ready)

#define PRESSURE_PIN A4 // Analog A4 for force sensor

// ─── Machine Constants ────────────────────────────────────────────────────────

// Linear axes (mm)
#define SPM_X  400.0    // steps per mm X (1/16 microstepping, 2mm lead)
#define SPM_Y  400.0    // steps per mm Y
#define SPM_Z  1600.0   // steps per mm Z (fine lead screw, 8mm lead = 400 steps, but 2mm lead = 1600)

// Rotary axes (degrees)
// A axis: NEMA 17 (200 steps) × 16 microsteps × 40:1 worm = 128000 steps / 360°
#define SPD_A  355.5556   // steps per degree, A (tilt)
// C axis: NEMA 17 × 16 microsteps × 4:1 belt = 12800 steps / 360°
#define SPD_C  35.5556    // steps per degree, C (gem rotation)

// Travel limits
#define X_MAX  100.0
#define Y_MAX  100.0
#define Z_MAX   25.0
#define A_MAX   92.0   // max tilt (slightly past 90°)
#define C_MAX  360.0   // full rotation

// Feed rates (mm/min or deg/min)
#define FEED_RAPID      1200.0
#define FEED_DEFAULT     400.0
#define FEED_Z_APPROACH   60.0
#define FEED_HOMING      300.0
#define FEED_A_DEG       120.0   // degrees/min for A
#define FEED_C_DEG       360.0   // degrees/min for C indexing

#define STEP_US  2      // Shorter pulse for faster stepping
#define PRESSURE_THRESH  600

// ─── State ────────────────────────────────────────────────────────────────────

float posX=0, posY=0, posZ=0, posA=0, posC=0;
float feedRate = FEED_DEFAULT;
bool  absMode = true;
bool  motorsOn = false;
int   lapSpeed = 0;
String buf = "";

// ─── Setup ────────────────────────────────────────────────────────────────────

void setup() {
  uint8_t stepPins[] = {X_STEP,Y_STEP,Z_STEP,A_STEP,C_STEP};
  uint8_t dirPins[]  = {X_DIR, Y_DIR, Z_DIR, A_DIR, C_DIR};
  for (int i=0;i<5;i++) { pinMode(stepPins[i],OUTPUT); pinMode(dirPins[i],OUTPUT); }
  pinMode(EN_PIN, OUTPUT);
  pinMode(LAP_PIN, OUTPUT); analogWrite(LAP_PIN, 0);
  pinMode(LED_STATUS, OUTPUT); digitalWrite(LED_STATUS, HIGH); // Steady on when ready
  uint8_t limits[] = {X_LIMIT,Y_LIMIT,Z_LIMIT,A_LIMIT};
  for (int i=0;i<4;i++) pinMode(limits[i], INPUT_PULLUP);
  disableMotors();

  Serial.begin(115200);
  Serial.println("Gem Faceting 4-Axis v3.0");
  Serial.println("Axes: X Y Z (linear) + A (tilt angle) + C (gem rotation)");
  Serial.println("Send G28 to home all axes.");
  ok();
}

// ─── Loop ─────────────────────────────────────────────────────────────────────

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c=='\n'||c=='\r') {
      buf.trim();
      if (buf.length()) { parseGCode(buf); buf=""; }
    } else buf += c;
  }
}

// ─── Parser ───────────────────────────────────────────────────────────────────

void parseGCode(String line) {
  line.toUpperCase();
  int si = line.indexOf(';');
  if (si>=0) line=line.substring(0,si);
  line.trim();
  if (!line.length()) { ok(); return; }

  char cmd = line.charAt(0);
  int  num = getInt(line, cmd);

  float tx = getFloat(line,'X', absMode?posX:0);
  float ty = getFloat(line,'Y', absMode?posY:0);
  float tz = getFloat(line,'Z', absMode?posZ:0);
  float ta = getFloat(line,'A', absMode?posA:0);  // tilt angle
  float tc = getFloat(line,'C', absMode?posC:0);  // rotation angle
  float f  = getFloat(line,'F', feedRate);
  float s  = getFloat(line,'S', lapSpeed);
  float p  = getFloat(line,'P', 0);

  if (!absMode && cmd=='G' && (num==0||num==1)) {
    tx+=posX; ty+=posY; tz+=posZ; ta+=posA; tc+=posC;
  }
  if (f>0) feedRate=f;

  if (cmd=='G') {
    switch(num) {
      case 0:  doRapid(tx,ty,tz,ta,tc);          break;
      case 1:  doLinear(tx,ty,tz,ta,tc,feedRate); break;
      case 4:  doDwell((long)p);                  break;
      case 28: homeAll();                         break;
      case 90: absMode=true;  ok();               break;
      case 91: absMode=false; ok();               break;
      default: Serial.print("? G"); Serial.println(num); break;
    }
  } else if (cmd=='M') {
    switch(num) {
      case 3:  lapOn((int)s);  break;
      case 5:  lapOff();       break;
      case 17: enableMotors(); break;
      case 18: disableMotors();break;
      case 114:reportPos();    break;
      default: Serial.print("? M"); Serial.println(num); break;
    }
  }
}

// ─── Motion Commands ──────────────────────────────────────────────────────────

/*
 * G0 — Rapid move.
 * Order: Z up → A tilt → C rotate → X/Y position → Z down (if needed).
 * Always lift Z first so gem doesn't drag.
 */
void doRapid(float tx, float ty, float tz, float ta, float tc) {
  enableMotors();

  // 1. Raise Z for safety before any X/Y/A/C move
  if (posZ > 0.5 && (tx != posX || ty != posY || ta != posA || tc != posC)) {
    moveLinearAxis(Z_STEP, Z_DIR, 0, posZ, SPM_Z, FEED_RAPID);
  }

  // 2. Move A (tilt) to target angle
  if (abs(ta - posA) > 0.01) {
    moveRotaryAxis(A_STEP, A_DIR, ta, posA, SPD_A, FEED_A_DEG);
    Serial.print("A tilt: "); Serial.print(ta, 1); Serial.println(" deg");
  }

  // 3. Move C (gem rotation) to index position
  if (abs(tc - posC) > 0.01) {
    moveRotaryAxis(C_STEP, C_DIR, tc, posC, SPD_C, FEED_C_DEG);
    Serial.print("C index: "); Serial.print(tc, 1); Serial.println(" deg");
  }

  // 4. Move X/Y to zone on lap
  moveXY(tx, ty, FEED_RAPID);

  // 5. Move Z if target is not at current position
  if (abs(tz - posZ) > 0.01) {
    moveLinearAxis(Z_STEP, Z_DIR, tz, posZ, SPM_Z, FEED_RAPID);
  }
  ok();
}

/*
 * G1 — Controlled linear move.
 * For Z-down moves: use slow Z approach feed and check pressure.
 */
void doLinear(float tx, float ty, float tz, float ta, float tc, float fr) {
  enableMotors();

  // Move A if needed (ensure safe Z height first)
  if (abs(ta - posA) > 0.01) {
    if (posZ > 0.3) moveLinearAxis(Z_STEP, Z_DIR, 0, posZ, SPM_Z, FEED_RAPID);
    moveRotaryAxis(A_STEP, A_DIR, ta, posA, SPD_A, FEED_A_DEG);
  }

  // Move C (rotation index)
  if (abs(tc - posC) > 0.01) {
    if (posZ > 0.3) moveLinearAxis(Z_STEP, Z_DIR, 0, posZ, SPM_Z, FEED_RAPID);
    moveRotaryAxis(C_STEP, C_DIR, tc, posC, SPD_C, FEED_C_DEG);
  }

  // Move X/Y
  if (abs(tx - posX) > 0.01 || abs(ty - posY) > 0.01) moveXY(tx, ty, fr);

  // Move Z (with pressure sensing if going down)
  if (abs(tz - posZ) > 0.01) {
    if (tz > posZ) {
      moveZPressure(tz, fr > 0 ? fr : FEED_Z_APPROACH);
    } else {
      moveLinearAxis(Z_STEP, Z_DIR, tz, posZ, SPM_Z, fr > 0 ? fr : FEED_RAPID);
    }
  }
  ok();
}

// G4 — Dwell (gem rests on spinning lap, actual grinding happens here)
// Added X-axis oscillation to prevent stone overheating and even lap wear.
void doDwell(long ms) {
  if (ms <= 0) { ok(); return; }
  Serial.print("Grinding & Oscillating "); Serial.print(ms); Serial.println(" ms...");
  
  unsigned long t0 = millis();
  float startX = posX;
  float amp = 2.0; // 2mm oscillation amplitude
  
  while (millis() - t0 < (unsigned long)ms) {
    // Oscillate X back and forth by 'amp'
    float ox = startX + amp * sin((millis() - t0) * 0.005); // ~1.2Hz oscillation
    moveXY(constrain(ox, 0, X_MAX), posY, 400.0);
    delay(10);
  }
  
  // Return to exact start position
  moveXY(startX, posY, 400.0);
  ok();
}

// ─── Axis Movers ─────────────────────────────────────────────────────────────

void moveXY(float tx, float ty, float fr) {
  float dx=tx-posX, dy=ty-posY;
  long sx=abs(dx)*SPM_X, sy=abs(dy)*SPM_Y;
  digitalWrite(X_DIR, dx>=0?HIGH:LOW);
  digitalWrite(Y_DIR, dy>=0?HIGH:LOW);
  float dist=sqrt(dx*dx+dy*dy); if(dist<0.001){posX=tx;posY=ty;return;}
  long mx=max(sx,sy); if(!mx){posX=tx;posY=ty;return;}
  long del=constrain((long)(1000000.0/((mx/dist)*(fr/60.0))),100,500000);
  long ex=mx/2, ey=mx/2;
  for(long i=0;i<mx;i++){
    if(digitalRead(X_LIMIT)==LOW||digitalRead(Y_LIMIT)==LOW){Serial.println("XY LIMIT");break;}
    ex-=sx; if(ex<0){pulse(X_STEP);ex+=mx;}
    ey-=sy; if(ey<0){pulse(Y_STEP);ey+=mx;}
    delayMicroseconds(del);
  }
  posX=constrain(tx,0,X_MAX); posY=constrain(ty,0,Y_MAX);
}

/*
 * moveLinearAxis — move a single linear axis (Z).
 * fr is in mm/min.
 */
/*
 * moveLinearAxis — move a single linear axis.
 * fr is in mm/min.
 */
void moveLinearAxis(uint8_t sp, uint8_t dp, float target, float &current,
                    float spm, float fr) {
  float d = target - current;
  long steps = abs(d) * spm;
  if (steps <= 0) return;
  digitalWrite(dp, d >= 0 ? HIGH : LOW);
  long del = constrain((long)(1000000.0 / (spm * (fr / 60.0))), 80, 500000);
  for (long i = 0; i < steps; i++) {
    pulse(sp);
    delayMicroseconds(del);
  }
  current = target;
}

/*
 * moveRotaryAxis — move a rotary axis (A or C).
 * fr is in degrees/min.
 */
void moveRotaryAxis(uint8_t sp, uint8_t dp, float target, float &current,
                    float spd, float fr) {
  float d = target - current;
  long steps = abs(d) * spd;
  if (steps <= 0) return;
  digitalWrite(dp, d >= 0 ? HIGH : LOW);
  long del = constrain((long)(1000000.0 / (spd * (fr / 60.0))), 80, 800000);
  for (long i = 0; i < steps; i++) {
    pulse(sp);
    delayMicroseconds(del);
  }
  current = target;
}

/*
 * moveZPressure — lower gem onto lap with pressure sensing.
 * Stops when force sensor threshold is reached (gem touching lap).
 */
void moveZPressure(float target, float fr) {
  float d=target-posZ;
  long steps=abs(d)*SPM_Z;
  if(!steps) return;
  bool down=(d>0);
  digitalWrite(Z_DIR, down?HIGH:LOW);
  long del=constrain((long)(1000000.0/(SPM_Z*(fr/60.0))),200,500000);
  for(long i=0;i<steps;i++){
    if(!down && digitalRead(Z_LIMIT)==LOW) { posZ=0; return; }
    if(down && analogRead(PRESSURE_PIN)>PRESSURE_THRESH) {
      Serial.print("Contact at Z="); Serial.println(posZ,3);
      return;
    }
    pulse(Z_STEP);
    posZ += down?(1.0/SPM_Z):-(1.0/SPM_Z);
    delayMicroseconds(del);
  }
  posZ=constrain(target,0,Z_MAX);
}

void pulse(uint8_t pin) {
  digitalWrite(pin,HIGH); delayMicroseconds(STEP_US); digitalWrite(pin,LOW);
}

// ─── Homing ───────────────────────────────────────────────────────────────────

void homeAll() {
  Serial.println("Homing Z (raise)...");
  homeAxis(Z_STEP,Z_DIR,Z_LIMIT,false,SPM_Z,2.0,false); posZ=0;
  Serial.println("Homing A (upright 0°)...");
  homeAxis(A_STEP,A_DIR,A_LIMIT,false,SPD_A,5.0,true);  posA=0;
  Serial.println("Homing X...");
  homeAxis(X_STEP,X_DIR,X_LIMIT,false,SPM_X,3.0,false); posX=0;
  Serial.println("Homing Y...");
  homeAxis(Y_STEP,Y_DIR,Y_LIMIT,false,SPM_Y,3.0,false); posY=0;
  posC=0;  // C has no limit switch — just zero it
  Serial.println("All homed. X0 Y0 Z0 A0 C0"); ok();
}

void homeAxis(uint8_t sp, uint8_t dp, uint8_t lp,
              bool dir, float spm, float backMm, bool isRotary) {
  enableMotors();
  long del = 1500; // Slower for homing reliability

  // Fixed axis limits detection
  float travelLimit = 100.0;
  if      (sp == X_STEP) travelLimit = X_MAX;
  else if (sp == Y_STEP) travelLimit = Y_MAX;
  else if (sp == Z_STEP) travelLimit = Z_MAX;
  else if (sp == A_STEP) travelLimit = A_MAX;

  long maxS = (long)((travelLimit * 1.5) * spm); // 50% extra margin
  if (maxS < 2000) maxS = 10000;

  digitalWrite(dp, dir ? HIGH : LOW);
  while (digitalRead(lp) == HIGH && maxS-- > 0) {
    pulse(sp);
    delayMicroseconds(del);
    if (maxS % 1000 == 0) Serial.print(".");
  }

  // Back off from the switch
  digitalWrite(dp, dir ? LOW : HIGH);
  long bk = (long)(backMm * spm);
  for (long i = 0; i < bk; i++) {
    pulse(sp);
    delayMicroseconds(del);
  }
}

// ─── Lap Motor ────────────────────────────────────────────────────────────────

void lapOn(int s) {
  s=constrain(s,0,255); lapSpeed=s;
  analogWrite(LAP_PIN,s);
  Serial.print("Lap ON S="); Serial.println(s); ok();
}
void lapOff() {
  lapSpeed=0; analogWrite(LAP_PIN,0);
  Serial.println("Lap OFF"); ok();
}

// ─── Motors ───────────────────────────────────────────────────────────────────

void enableMotors()  { if(!motorsOn){digitalWrite(EN_PIN,LOW);motorsOn=true;} }
void disableMotors() { digitalWrite(EN_PIN,HIGH);motorsOn=false; ok(); }

// ─── Diagnostics ─────────────────────────────────────────────────────────────

void reportPos() {
  Serial.print("X:"); Serial.print(posX,3);
  Serial.print(" Y:"); Serial.print(posY,3);
  Serial.print(" Z:"); Serial.print(posZ,3);
  Serial.print(" A:"); Serial.print(posA,2);  // tilt angle degrees
  Serial.print(" C:"); Serial.print(posC,2);  // rotation degrees
  Serial.print(" Lap:"); Serial.print(lapSpeed);
  Serial.print(" P:"); Serial.println(analogRead(PRESSURE_PIN));
  ok();
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

float getFloat(String line, char letter, float def) {
  int i=line.indexOf(letter); if(i<0) return def;
  return line.substring(i+1).toFloat();
}
int getInt(String line, char cmd) {
  int i=line.indexOf(cmd); if(i<0) return 0;
  String r=line.substring(i+1), n="";
  for(int j=0;j<r.length();j++){if(isDigit(r[j]))n+=r[j];else break;}
  return n.toInt();
}
void ok() { Serial.println("ok"); }
