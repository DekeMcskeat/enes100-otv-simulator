// staged.ino  -  the mission built one step at a time.
// Set LAST_STAGE to run only the first N stages. The OTV stops and prints "STAGE n DONE".
//
//   1  drive down to the mission site, stop with the FRONT 2 cm from the site
//   2  back up (room to turn without hitting the site)
//   3  turn around 180 degrees (now the back faces the site)
//   4  back in until the BACK (photoresistors) is 2 cm from the site, do the mission
//   5  drive forward, away from the site
//   6  move to the obstacle section: face +x, drive to the scan lane, face +y
//   7  find the gap in column 1 and drive through it
//   8  find the gap in column 2 and drive through it
//   9  drive under the limbo into the goal zone (never over the log)
//
// Only the ENES100 vision system tells the OTV where it is, so after every move
// the sketch re-reads x, y, theta and corrects what the weak wheel did.

#include <Enes100.h>

const int LAST_STAGE = 9;       // 9 = the whole mission. Set a smaller number to stop early (prints "STAGE n DONE")

// PINS FOR H BRIDGE LEFT
const int EN_LEFT_F = 5;
const int IN_LEFT_F_1 = 22;
const int IN_LEFT_F_2 = 24;
const int IN_LEFT_B_1 = 26;
const int IN_LEFT_B_2 = 28;
const int EN_LEFT_B = 6;

// PINS FOR H BRIDGE RIGHT
const int EN_RIGHT_F = 3;
const int IN_RIGHT_F_1 = 29;
const int IN_RIGHT_F_2 = 27;
const int IN_RIGHT_B_1 = 25;
const int IN_RIGHT_B_2 = 23;
const int EN_RIGHT_B = 4;

// PINS FOR SONIC SENSOR SIDE (right side of the OTV)
const int TRIG_S = A8;
const int ECHO_S_1 = A9;

const int SPEED = 255;          // straight driving PWM
const int TURNING_SPEED = 55;   // spinning PWM

// ---- places and sizes, all in meters ----
const float SITE_X = 0.5;       // center of the mission site (square B)
const float SITE_Y = 0.5;
const float SITE_HALF = 0.10;   // the fuel cell apparatus is 200 x 200 mm (mission details)
const float OTV_HALF_LEN = 0.175;  // OTV is 35 cm long
const float GAP_TO_SITE = 0.02;    // stop 2 cm from the site
// OTV center y when its front (stage 1) or its back (stage 4) is 2 cm above the site's top edge
const float STOP_Y = SITE_Y + SITE_HALF + GAP_TO_SITE + OTV_HALF_LEN;
const float BACKUP_Y = 0.84;    // stage 2: back up to here. Turning needs 0.215 m around the center: site top 0.60 + 0.215 = 0.815, plus margin.
                                // Keep it small: the less the OTV backs in afterwards, the less it slides sideways.
const float SIDE_TOL = 0.005;   // stage 4: accept the back-in if within 0.5 cm sideways. LEDs are 2 cm apart, so the real limit
                                // is 1 cm; the other 0.5 cm is room for vision noise (about 0.25 cm even when averaged)
const float ALIGN_TOL = 0.006;  // stage 3: line up within 0.6 cm before backing in
const float FINE_TURN_TOL = 0.015;  // stage 3: heading within 0.015 rad: the back edge then swings < 0.3 cm
const float AWAY_Y = 0.95;      // stage 5: drive forward to here (must be > 0.815 to turn toward the obstacles)
const float LANE1_X = 0.90;     // scan lane in front of column 1 (obstacles at x = 1.4 .. 1.6)
const float LANE2_X = 1.90;     // scan lane between column 1 (ends x=1.6) and column 2 (starts x=2.2): the middle
const float EXIT_X = 2.95;      // stage 8 ends here, past column 2
const float LIMBO_Y = 1.50;     // middle of the limbo opening (y 1.22 .. 1.78)
const float LIMBO_LINE_X = 3.05;  // stage 9: line up here, in the open zone, before the limbo at x = 3.4
const float GOAL_X = 3.75;      // whole OTV past x = 3.4 (back edge at 3.575), front edge 3.925 < 4.0
const float SCAN_START_Y = 0.28;  // low enough to see the bottom gap; turning here still clears the wall (0.28 - 0.215 > 0)
const float SCAN_END_Y = 1.75;
const float LEG = 0.20;         // drive in 20 cm legs, re-aiming each time (a rumble can twist the OTV)
const float MIN_GAP = 0.25;     // the sensor must see open space at least this long (OTV is 0.25 wide)
const float COL1_LIMIT_CM = 60.0;   // farther than this = no obstacle in column 1 next to us
const float COL2_LIMIT_CM = 40.0;   // same for column 2 (we are closer to it)
const float TURN_TOL = 0.05;    // radians

float x, y, th;                 // last pose read from the vision system

void readPose();
void driveForward();
void driveBackward();
void spinLeft();
void spinRight();
void brake();
float wrapAngle(float a);
float angleError(float target);
void turnTo(float target);
void turnToTol(float target, float tol);
void goTo(float tx, float ty, float tol);
void moveToY(float ty);
float readSideCm();
float findGap(float limitCm, float laneX);
void driveLeg(float tx, float ty);
void done(int n);
void printGap(const char* which);
float backX();
void shiftX(float dx);
void alignAbove(float targetX);
void backIn();

void setup() {
  Enes100.begin("Hydrogen Heroes", HYDROGEN, 68, 1120, 11, 10);
  Enes100.println("Connected...");

  pinMode(EN_LEFT_F, OUTPUT);   pinMode(IN_LEFT_F_1, OUTPUT);   pinMode(IN_LEFT_F_2, OUTPUT);
  pinMode(EN_LEFT_B, OUTPUT);   pinMode(IN_LEFT_B_1, OUTPUT);   pinMode(IN_LEFT_B_2, OUTPUT);
  pinMode(EN_RIGHT_F, OUTPUT);  pinMode(IN_RIGHT_F_1, OUTPUT);  pinMode(IN_RIGHT_F_2, OUTPUT);
  pinMode(EN_RIGHT_B, OUTPUT);  pinMode(IN_RIGHT_B_1, OUTPUT);  pinMode(IN_RIGHT_B_2, OUTPUT);
  pinMode(TRIG_S, OUTPUT);
  pinMode(ECHO_S_1, INPUT);
  brake();
}

void loop() {
  delay(1000);          // let the vision system lock on

  // ---------- STAGE 1: front 2 cm from the site ----------
  goTo(SITE_X, STOP_Y + 0.10, 0.01);  // line up 10 cm above the stop point
  turnTo(-HALF_PI);                    // face the site
  readPose();
  while (y > STOP_Y) {                 // creep in until the front is 2 cm away
    driveForward();
    delay(20);
    readPose();
  }
  brake();
  delay(300);
  printGap("front");
  if (LAST_STAGE == 1) done(1);

  // ---------- STAGE 2: back up ----------
  readPose();
  while (y < BACKUP_Y) {
    driveBackward();
    delay(20);
    readPose();
  }
  brake();
  delay(300);
  if (LAST_STAGE == 2) done(2);

  // ---------- STAGE 3: turn around and line up above the site ----------
  alignAbove(SITE_X);
  if (LAST_STAGE == 3) done(3);

  // ---------- STAGE 4: back in, back edge 2 cm from the site, within 0.8 cm sideways ----------
  // The LEDs are 2 cm apart, so more than 1 cm sideways puts a photoresistor closer to the
  // neighbouring LED. We line up the BACK EDGE (where the photoresistors are), not the center.
  // If the OTV slid while backing in, drive out, aim off by the slide we just saw, try again.
  float aim = SITE_X;
  for (int attempt = 1; attempt <= 4; attempt++) {
    float before = backX();
    backIn();
    float after = backX();
    Enes100.print("Back-in attempt ");
    Enes100.print(attempt);
    Enes100.print(": back edge sideways ");
    Enes100.print((after - SITE_X) * 100);
    Enes100.print(" cm, slid ");
    Enes100.print((after - before) * 100);
    Enes100.println(" cm");
    if (fabs(after - SITE_X) < SIDE_TOL || attempt == 4) break;
    aim = aim - (after - SITE_X);      // cancel the error next time
    readPose();
    while (y < BACKUP_Y) {             // drive back out (forward, away from the site)
      driveForward();
      delay(20);
      readPose();
    }
    brake();
    delay(300);
    alignAbove(aim);
  }
  printGap("back");
  Enes100.println("Doing the mission!");
  delay(2000);
  if (LAST_STAGE == 4) done(4);

  // ---------- STAGE 5: forward, away from the site ----------
  readPose();
  while (y < AWAY_Y) {
    driveForward();
    delay(20);
    readPose();
  }
  brake();
  delay(300);
  if (LAST_STAGE == 5) done(5);

  // ---------- STAGE 6: to the obstacle section ----------
  turnTo(0);
  readPose();
  while (x < LANE1_X) {
    driveForward();
    delay(20);
    readPose();
  }
  brake();
  delay(300);
  goTo(LANE1_X, SCAN_START_Y, 0.03);
  turnTo(HALF_PI);                  // now the right-side ultrasonic points at +x
  if (LAST_STAGE == 6) done(6);

  // ---------- STAGE 7: through column 1 ----------
  float gap1 = findGap(COL1_LIMIT_CM, LANE1_X);
  if (gap1 < 0) {
    Enes100.println("No gap found in column 1");
    done(7);
  }
  Enes100.print("Column 1 gap center y=");
  Enes100.println(gap1);
  moveToY(gap1);
  turnTo(0);
  float wx = x;
  while (wx < LANE2_X - 0.02) {     // short legs, so sideways slide gets corrected
    wx = wx + LEG;
    if (wx > LANE2_X) wx = LANE2_X;
    driveLeg(wx, gap1);
  }
  if (LAST_STAGE == 7) done(7);

  // ---------- STAGE 8: through column 2 ----------
  turnTo(HALF_PI);
  float gap2 = findGap(COL2_LIMIT_CM, LANE2_X);
  if (gap2 < 0) {
    Enes100.println("No gap found in column 2");
    done(8);
  }
  Enes100.print("Column 2 gap center y=");
  Enes100.println(gap2);
  moveToY(gap2);
  turnTo(0);
  wx = x;
  while (wx < EXIT_X - 0.02) {
    wx = wx + LEG;
    if (wx > EXIT_X) wx = EXIT_X;
    driveLeg(wx, gap2);
  }
  if (LAST_STAGE == 8) done(8);

  // ---------- STAGE 9: under the limbo into the goal zone ----------
  // The limbo opening is y = 1.22 .. 1.78 at x = 3.4 (56 cm wide, OTV is 25 cm wide).
  goTo(LIMBO_LINE_X, LIMBO_Y, 0.03);  // line up in front of the opening
  turnTo(0);
  wx = x;
  while (wx < GOAL_X - 0.02) {
    wx = wx + LEG;
    if (wx > GOAL_X) wx = GOAL_X;
    driveLeg(wx, LIMBO_Y);
  }
  done(9);
}

// x of the middle of the BACK edge (where the photoresistors are), averaged over 5 vision
// frames. One reading has about 0.5 cm of noise, too much when we need to be within 1 cm.
float backX() {
  float sum = 0;
  for (int i = 0; i < 5; i++) {
    readPose();
    sum = sum + x - OTV_HALF_LEN * cos(th);
    delay(110);
  }
  return sum / 5;
}

// Slide the OTV sideways by dx (meters) using only spins and straight driving:
// face +x or -x, drive dx, face +y again.
void shiftX(float dx) {
  readPose();
  float target = x + dx;
  if (dx > 0) turnTo(0); else turnTo(PI);
  readPose();
  if (dx > 0) {
    while (x < target) { driveForward(); delay(20); readPose(); }
  } else {
    while (x > target) { driveForward(); delay(20); readPose(); }
  }
  brake();
  delay(300);
}

// Stand at y = BACKUP_Y facing +y (back toward the site), with the back edge at x = targetX.
// Every turn slides the OTV a little (weak wheel), so check again after each one.
void alignAbove(float targetX) {
  goTo(targetX, BACKUP_Y, 0.01);
  turnToTol(HALF_PI, FINE_TURN_TOL);
  for (int k = 0; k < 4; k++) {
    float bx = backX();
    if (fabs(bx - targetX) < ALIGN_TOL) break;
    shiftX(targetX - bx);
    turnToTol(HALF_PI, FINE_TURN_TOL);
  }
}

// Heading +y: drive backward (toward the site) until the back edge is 2 cm from it.
void backIn() {
  readPose();
  while (y > STOP_Y) {
    driveBackward();
    delay(20);
    readPose();
  }
  brake();
  delay(300);
}

// Print how far the front or back edge is from the site's top edge (from the vision pose).
void printGap(const char* which) {
  readPose();
  float edge = y - OTV_HALF_LEN - (SITE_Y + SITE_HALF);
  Enes100.print(which);
  Enes100.print(" edge to site: ");
  Enes100.print(edge * 100);
  Enes100.print(" cm, sideways off: ");
  Enes100.print((x - SITE_X) * 100);
  Enes100.println(" cm");
}

// ---------------------------------------------------------------- helpers

// Ask the vision system where we are. getX() is -1 when the marker is not seen.
void readPose() {
  x = Enes100.getX();
  while (x < 0) {
    brake();
    delay(100);
    x = Enes100.getX();
  }
  y = Enes100.getY();
  th = Enes100.getTheta();
}

float wrapAngle(float a) {
  while (a > PI) a = a - TWO_PI;
  while (a < -PI) a = a + TWO_PI;
  return a;
}

float angleError(float target) {
  readPose();
  return wrapAngle(target - th);    // + means: turn left (counter-clockwise)
}

// Spin until we face 'target' (within TURN_TOL). Vision data is about 0.1 s old, so we spin
// until close, stop, wait for fresh data, then check again.
void turnTo(float target) {
  turnToTol(target, TURN_TOL);
}

void turnToTol(float target, float tol) {
  while (fabs(angleError(target)) >= tol) {
    float err = angleError(target);
    if (err > 0) spinLeft(); else spinRight();
    if (fabs(err) > 0.3) {
      while (fabs(angleError(target)) > 0.15) delay(10);
    } else if (fabs(err) > 0.06) {
      delay(100);                   // small error: short nudge
    } else {
      delay(40);                    // tiny error: tiny nudge (about 0.01 rad)
    }
    brake();
    delay(400);
  }
  brake();
}

// Drive to (tx, ty): turn toward it, drive until we have covered the distance, then check
// again. The weak wheel slides the OTV sideways, so one pass is rarely exact.
void goTo(float tx, float ty, float tol) {
  for (int tries = 0; tries < 8; tries++) {
    readPose();
    float dx = tx - x;
    float dy = ty - y;
    if (sqrt(dx * dx + dy * dy) < tol) {
      brake();
      return;
    }
    float b = atan2(dy, dx);
    turnTo(b);
    float along = tol + 1;
    while (along >= tol) {
      driveForward();
      delay(20);
      readPose();
      along = (tx - x) * cos(b) + (ty - y) * sin(b);
    }
    brake();
    delay(300);
  }
  brake();
}

// Heading must be +y. Drive backward or forward until y is close to ty.
void moveToY(float ty) {
  readPose();
  while (y > ty + 0.01) {
    driveBackward();
    delay(20);
    readPose();
  }
  while (y < ty - 0.01) {
    driveForward();
    delay(20);
    readPose();
  }
  brake();
  delay(300);
}

// Right-side ultrasonic distance in cm. Returns 999 when no echo came back (nothing in range).
float readSideCm() {
  digitalWrite(TRIG_S, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_S, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_S, LOW);
  float duration = pulseIn(ECHO_S_1, HIGH, 30000);
  if (duration == 0) return 999.0;
  return duration * 0.0343 / 2;
}

// One straight leg toward (tx, ty): turn to face it (a small turn inside a gap), drive, stop.
// No corrective sideways turns afterwards: turning in a narrow gap swings the corners into the obstacles.
void driveLeg(float tx, float ty) {
  readPose();
  float b = atan2(ty - y, tx - x);
  turnTo(b);
  float along = (tx - x) * cos(b) + (ty - y) * sin(b);
  while (along > 0.03) {
    driveForward();
    delay(20);
    readPose();
    along = (tx - x) * cos(b) + (ty - y) * sin(b);
  }
  brake();
  delay(300);
}

// Go to the start of the lane (x = laneX), face +y so the right-side sensor looks at +x, then
// drive up along y and watch the sensor. Returns the y where the OTV should cross, or -1:
// the middle of the first open stretch that is at least MIN_GAP long. The middle leaves the most
// room on both sides, which matters because a rumble (the sensor can't see it) may push the OTV.
float findGap(float limitCm, float laneX) {
  readPose();
  if (y > SCAN_START_Y + 0.05) {
    goTo(laneX, SCAN_START_Y, 0.06);
    turnTo(HALF_PI);
  }

  float scanStart = y;
  float gapStart = -1;
  float result = -1;
  while (y < SCAN_END_Y && result < 0) {
    driveForward();
    float d = readSideCm();
    readPose();
    if (d >= limitCm) {
      if (gapStart < 0) gapStart = y;
    } else if (gapStart >= 0) {
      if (y - gapStart >= MIN_GAP) result = (gapStart + y) / 2;   // middle: most room on both sides
      gapStart = -1;
    }
  }
  if (result < 0 && gapStart >= 0 && y - gapStart >= MIN_GAP) {
    result = (gapStart + y) / 2;     // open to the end of the scan: take the middle, as far as possible from the obstacle below
  }
  brake();
  delay(300);
  return result;
}

void done(int n) {
  brake();
  readPose();
  Enes100.print("STAGE ");
  Enes100.print(n);
  Enes100.print(" DONE at x=");
  Enes100.print(x);
  Enes100.print(" y=");
  Enes100.print(y);
  Enes100.print(" theta=");
  Enes100.println(th);
  while (true) {
    delay(1000);
  }
}

// ---------------------------------------------------------------- motors
// Same wiring as navigation.ino. Right-back is wired the other way round, so its pins are swapped.
void setSpeed(int s) {
  analogWrite(EN_LEFT_F, s);
  analogWrite(EN_LEFT_B, s);
  analogWrite(EN_RIGHT_F, s);
  analogWrite(EN_RIGHT_B, s);
}

void driveForward() {
  setSpeed(SPEED);
  digitalWrite(IN_LEFT_F_1, HIGH);   digitalWrite(IN_LEFT_F_2, LOW);
  digitalWrite(IN_LEFT_B_1, HIGH);   digitalWrite(IN_LEFT_B_2, LOW);
  digitalWrite(IN_RIGHT_F_1, HIGH);  digitalWrite(IN_RIGHT_F_2, LOW);
  digitalWrite(IN_RIGHT_B_1, LOW);   digitalWrite(IN_RIGHT_B_2, HIGH);
}

void driveBackward() {
  setSpeed(SPEED);
  digitalWrite(IN_LEFT_F_1, LOW);    digitalWrite(IN_LEFT_F_2, HIGH);
  digitalWrite(IN_LEFT_B_1, LOW);    digitalWrite(IN_LEFT_B_2, HIGH);
  digitalWrite(IN_RIGHT_F_1, LOW);   digitalWrite(IN_RIGHT_F_2, HIGH);
  digitalWrite(IN_RIGHT_B_1, HIGH);  digitalWrite(IN_RIGHT_B_2, LOW);
}

void spinLeft() {                    // counter-clockwise: left side backward, right side forward
  setSpeed(TURNING_SPEED);
  digitalWrite(IN_LEFT_F_1, LOW);    digitalWrite(IN_LEFT_F_2, HIGH);
  digitalWrite(IN_LEFT_B_1, LOW);    digitalWrite(IN_LEFT_B_2, HIGH);
  digitalWrite(IN_RIGHT_F_1, HIGH);  digitalWrite(IN_RIGHT_F_2, LOW);
  digitalWrite(IN_RIGHT_B_1, LOW);   digitalWrite(IN_RIGHT_B_2, HIGH);
}

void spinRight() {                   // clockwise
  setSpeed(TURNING_SPEED);
  digitalWrite(IN_LEFT_F_1, HIGH);   digitalWrite(IN_LEFT_F_2, LOW);
  digitalWrite(IN_LEFT_B_1, HIGH);   digitalWrite(IN_LEFT_B_2, LOW);
  digitalWrite(IN_RIGHT_F_1, LOW);   digitalWrite(IN_RIGHT_F_2, HIGH);
  digitalWrite(IN_RIGHT_B_1, HIGH);  digitalWrite(IN_RIGHT_B_2, LOW);
}

void brake() {
  setSpeed(0);
  digitalWrite(IN_LEFT_F_1, LOW);   digitalWrite(IN_LEFT_F_2, LOW);
  digitalWrite(IN_LEFT_B_1, LOW);   digitalWrite(IN_LEFT_B_2, LOW);
  digitalWrite(IN_RIGHT_F_1, LOW);  digitalWrite(IN_RIGHT_F_2, LOW);
  digitalWrite(IN_RIGHT_B_1, LOW);  digitalWrite(IN_RIGHT_B_2, LOW);
}
