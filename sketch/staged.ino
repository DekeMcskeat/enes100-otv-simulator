// staged.ino  -  the whole mission, one stage after another.
//
//   1  drive down to the mission site, stop with the FRONT 2 cm from it
//   2  back up a little (room to turn)
//   3  turn around and line the BACK edge up with the site
//   4  back in until the back is 2 cm from the LEDs, do the mission
//   5  drive forward, away from the site
//   6  go to the start of the first scan lane
//   7  find the gap in column 1 and drive through it
//   8  find the gap in column 2 and drive through it
//   9  drive under the limbo into the goal zone
//
// Set LAST_STAGE smaller to stop early (it prints "STAGE n DONE").

#include <Enes100.h>

const int LAST_STAGE = 9;

// ---- motor pins (same as navigation.ino) ----
const int EN_LEFT_F = 5;
const int IN_LEFT_F_1 = 22;
const int IN_LEFT_F_2 = 24;
const int IN_LEFT_B_1 = 26;
const int IN_LEFT_B_2 = 28;
const int EN_LEFT_B = 6;
const int EN_RIGHT_F = 3;
const int IN_RIGHT_F_1 = 29;
const int IN_RIGHT_F_2 = 27;
const int IN_RIGHT_B_1 = 25;
const int IN_RIGHT_B_2 = 23;
const int EN_RIGHT_B = 4;

// ---- ultrasonic on the right side ----
const int TRIG_S = A8;
const int ECHO_S_1 = A9;

const int SPEED = 255;          // driving PWM
const int TURNING_SPEED = 55;   // spinning PWM

// ---- places, in meters ----
const float SITE_X = 0.5;       // center of the mission site
const float STOP_Y = 0.795;     // OTV center here = front (or back) edge 2 cm from the site
                                // (site center 0.5 + half the 20 cm site + 2 cm + half the 35 cm OTV)
const float BACKUP_Y = 0.84;    // far enough from the site to turn around
const float AWAY_Y = 0.95;      // stage 5 ends here
const float LANE1_X = 0.90;     // drive up and down here to scan column 1
const float LANE2_X = 1.90;     // the middle between column 1 and column 2
const float SCAN_START_Y = 0.28;
const float SCAN_END_Y = 1.75;
const float EXIT_X = 2.95;      // past column 2
const float LIMBO_Y = 1.50;     // middle of the limbo opening
const float LIMBO_LINE_X = 3.05;
const float GOAL_X = 3.75;      // whole OTV past the limbo

// ---- limits ----
const float TURN_TOL = 0.05;        // radians, normal turns
const float FINE_TURN_TOL = 0.015;  // radians, before backing into the site
const float ALIGN_TOL = 0.006;      // meters: line up this close before backing in
const float SIDE_TOL = 0.005;       // meters: accept the back-in if this close sideways
const float MIN_GAP = 0.25;         // meters of open space needed (OTV is 25 cm wide)
const float COL1_OPEN_CM = 60.0;    // from lane 1, farther than this = column 1 is open here
const float COL2_OPEN_CM = 40.0;    // from lane 2, farther than this = column 2 is open here

float x, y, th;                 // where the vision system says we are

void readPose();
void turnTo(float target, float tol);
void driveTo(float tx, float ty);
void lineUpBehindSite(float aimX);
float backEdgeX();
float sideDistanceCm();
float findGap(float openCm);
void done(int n);
void driveForward();
void driveBackward();
void spinLeft();
void spinRight();
void brake();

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
  delay(1000);   // let the vision system find us

  // ----- STAGE 1: front 2 cm from the site -----
  driveTo(SITE_X, STOP_Y + 0.10);   // get close, 10 cm above the stop point
  turnTo(-HALF_PI, TURN_TOL);       // face the site
  readPose();
  while (y > STOP_Y) {              // creep in
    driveForward();
    delay(20);
    readPose();
  }
  brake();
  if (LAST_STAGE == 1) done(1);

  // ----- STAGE 2: back up -----
  while (y < BACKUP_Y) {
    driveBackward();
    delay(20);
    readPose();
  }
  brake();
  if (LAST_STAGE == 2) done(2);

  // ----- STAGE 3: turn around, line the back edge up with the site -----
  lineUpBehindSite(SITE_X);
  if (LAST_STAGE == 3) done(3);

  // ----- STAGE 4: back in -----
  // The LEDs are 2 cm apart, so the photoresistors must end up less than 1 cm sideways.
  // If we slid too far while backing in, drive out, line up again, and try again.
  for (int attempt = 1; attempt <= 4; attempt++) {
    readPose();
    while (y > STOP_Y) {
      driveBackward();
      delay(20);
      readPose();
    }
    brake();
    delay(300);
    float error = backEdgeX() - SITE_X;
    Enes100.print("Back-in try ");
    Enes100.print(attempt);
    Enes100.print(": sideways cm = ");
    Enes100.println(error * 100);
    if (fabs(error) < SIDE_TOL) break;
    if (attempt == 4) break;
    while (y < BACKUP_Y) {          // drive back out
      driveForward();
      delay(20);
      readPose();
    }
    brake();
    lineUpBehindSite(SITE_X);
  }
  Enes100.println("Doing the mission!");
  delay(2000);
  if (LAST_STAGE == 4) done(4);

  // ----- STAGE 5: drive away from the site -----
  readPose();
  while (y < AWAY_Y) {
    driveForward();
    delay(20);
    readPose();
  }
  brake();
  if (LAST_STAGE == 5) done(5);

  // ----- STAGE 6: to the start of lane 1, facing up (sensor looks at column 1) -----
  driveTo(LANE1_X, AWAY_Y);
  driveTo(LANE1_X, SCAN_START_Y);
  turnTo(HALF_PI, TURN_TOL);
  if (LAST_STAGE == 6) done(6);

  // ----- STAGE 7: through column 1 -----
  float gap1 = findGap(COL1_OPEN_CM);
  Enes100.print("Column 1 gap at y = ");
  Enes100.println(gap1);
  if (gap1 < 0) done(7);            // no gap found: stop here
  readPose();
  while (y > gap1) {                // back up to the middle of the gap (no spinning in the lane)
    driveBackward();
    delay(20);
    readPose();
  }
  brake();
  driveTo(LANE2_X, gap1);
  if (LAST_STAGE == 7) done(7);

  // ----- STAGE 8: through column 2 -----
  driveTo(LANE2_X, SCAN_START_Y);
  turnTo(HALF_PI, TURN_TOL);
  float gap2 = findGap(COL2_OPEN_CM);
  Enes100.print("Column 2 gap at y = ");
  Enes100.println(gap2);
  if (gap2 < 0) done(8);
  readPose();
  while (y > gap2) {                // back up to the middle of the gap
    driveBackward();
    delay(20);
    readPose();
  }
  brake();
  driveTo(EXIT_X, gap2);
  if (LAST_STAGE == 8) done(8);

  // ----- STAGE 9: under the limbo -----
  driveTo(LIMBO_LINE_X, LIMBO_Y);
  driveTo(GOAL_X, LIMBO_Y);
  done(9);
}

// ================================================================ helpers

// Ask the vision system where we are. x is -1 if it can't see our marker: wait and ask again.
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

// Spin until we face 'target' (radians) within 'tol'.
// Spin in short bursts and stop each time, because the vision data is a little old.
void turnTo(float target, float tol) {
  readPose();
  float error = target - th;
  if (error > PI) error = error - TWO_PI;     // turn the short way round
  if (error < -PI) error = error + TWO_PI;
  while (fabs(error) >= tol) {
    if (error > 0) spinLeft(); else spinRight();
    if (fabs(error) > 0.5) delay(1000);       // far off: spin about 0.3 rad
    else if (fabs(error) > 0.15) delay(300);
    else if (fabs(error) > 0.06) delay(100);
    else delay(40);                           // almost there: a tiny nudge
    brake();
    delay(300);
    readPose();
    error = target - th;
    if (error > PI) error = error - TWO_PI;
    if (error < -PI) error = error + TWO_PI;
  }
}

// Drive to the point (tx, ty): face it, drive a short burst, look again, repeat.
// Re-aiming every burst fixes the sideways slide from the weak wheel and the rumble.
void driveTo(float tx, float ty) {
  readPose();
  while (sqrt(sq(tx - x) + sq(ty - y)) > 0.03) {
    turnTo(atan2(ty - y, tx - x), 0.08);
    driveForward();
    delay(300);
    brake();
    readPose();
  }
}

// Stand at y = BACKUP_Y, back toward the site, with the back edge at x = aimX (within ALIGN_TOL).
void lineUpBehindSite(float aimX) {
  driveTo(aimX, BACKUP_Y);
  turnTo(HALF_PI, FINE_TURN_TOL);
  for (int i = 0; i < 4; i++) {
    float error = aimX - backEdgeX();
    if (fabs(error) < ALIGN_TOL) return;
    // too far sideways: face right (+x) or left (-x), inch over, face up again
    if (error > 0) turnTo(0, TURN_TOL); else turnTo(PI, TURN_TOL);
    readPose();
    float goalX = x + error;
    while ((goalX - x) * error > 0) {         // "not there yet" (works for both directions)
      driveForward();
      delay(20);
      readPose();
    }
    brake();
    turnTo(HALF_PI, FINE_TURN_TOL);
  }
}

// x of the middle of the back edge (where the photoresistors are), averaged over 5 readings.
float backEdgeX() {
  float sum = 0;
  for (int i = 0; i < 5; i++) {
    readPose();
    sum = sum + x - 0.175 * cos(th);   // 0.175 m = half the OTV length
    delay(110);                        // a new vision reading comes every 0.1 s
  }
  return sum / 5;
}

// Right-side ultrasonic distance in cm. 999 = no echo (nothing in range).
float sideDistanceCm() {
  digitalWrite(TRIG_S, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_S, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_S, LOW);
  float duration = pulseIn(ECHO_S_1, HIGH, 30000);
  if (duration == 0) return 999.0;
  return duration * 0.0343 / 2;
}

// Facing up (+y), drive up the lane while watching the right side.
// Returns the y in the middle of the first open stretch at least MIN_GAP long, or -1.
float findGap(float openCm) {
  float openFrom = -1;        // y where the current open stretch started (-1 = none)
  readPose();
  while (y < SCAN_END_Y) {
    driveForward();
    float d = sideDistanceCm();
    readPose();
    if (d >= openCm) {
      if (openFrom < 0) openFrom = y;
    } else {
      if (openFrom >= 0 && y - openFrom >= MIN_GAP) {
        brake();
        return (openFrom + y) / 2;
      }
      openFrom = -1;
    }
  }
  brake();
  if (openFrom >= 0 && y - openFrom >= MIN_GAP) return (openFrom + y) / 2;
  return -1;
}

void done(int n) {
  brake();
  readPose();
  Enes100.print("STAGE ");
  Enes100.print(n);
  Enes100.print(" DONE at x=");
  Enes100.print(x);
  Enes100.print(" y=");
  Enes100.println(y);
  while (true) {
    delay(1000);
  }
}

// ================================================================ motors
// Right-back is wired the other way round, so its two pins are swapped.

void driveForward() {
  analogWrite(EN_LEFT_F, SPEED);   analogWrite(EN_LEFT_B, SPEED);
  analogWrite(EN_RIGHT_F, SPEED);  analogWrite(EN_RIGHT_B, SPEED);
  digitalWrite(IN_LEFT_F_1, HIGH);   digitalWrite(IN_LEFT_F_2, LOW);
  digitalWrite(IN_LEFT_B_1, HIGH);   digitalWrite(IN_LEFT_B_2, LOW);
  digitalWrite(IN_RIGHT_F_1, HIGH);  digitalWrite(IN_RIGHT_F_2, LOW);
  digitalWrite(IN_RIGHT_B_1, LOW);   digitalWrite(IN_RIGHT_B_2, HIGH);
}

void driveBackward() {
  analogWrite(EN_LEFT_F, SPEED);   analogWrite(EN_LEFT_B, SPEED);
  analogWrite(EN_RIGHT_F, SPEED);  analogWrite(EN_RIGHT_B, SPEED);
  digitalWrite(IN_LEFT_F_1, LOW);    digitalWrite(IN_LEFT_F_2, HIGH);
  digitalWrite(IN_LEFT_B_1, LOW);    digitalWrite(IN_LEFT_B_2, HIGH);
  digitalWrite(IN_RIGHT_F_1, LOW);   digitalWrite(IN_RIGHT_F_2, HIGH);
  digitalWrite(IN_RIGHT_B_1, HIGH);  digitalWrite(IN_RIGHT_B_2, LOW);
}

void spinLeft() {     // counter-clockwise
  analogWrite(EN_LEFT_F, TURNING_SPEED);   analogWrite(EN_LEFT_B, TURNING_SPEED);
  analogWrite(EN_RIGHT_F, TURNING_SPEED);  analogWrite(EN_RIGHT_B, TURNING_SPEED);
  digitalWrite(IN_LEFT_F_1, LOW);    digitalWrite(IN_LEFT_F_2, HIGH);
  digitalWrite(IN_LEFT_B_1, LOW);    digitalWrite(IN_LEFT_B_2, HIGH);
  digitalWrite(IN_RIGHT_F_1, HIGH);  digitalWrite(IN_RIGHT_F_2, LOW);
  digitalWrite(IN_RIGHT_B_1, LOW);   digitalWrite(IN_RIGHT_B_2, HIGH);
}

void spinRight() {    // clockwise
  analogWrite(EN_LEFT_F, TURNING_SPEED);   analogWrite(EN_LEFT_B, TURNING_SPEED);
  analogWrite(EN_RIGHT_F, TURNING_SPEED);  analogWrite(EN_RIGHT_B, TURNING_SPEED);
  digitalWrite(IN_LEFT_F_1, HIGH);   digitalWrite(IN_LEFT_F_2, LOW);
  digitalWrite(IN_LEFT_B_1, HIGH);   digitalWrite(IN_LEFT_B_2, LOW);
  digitalWrite(IN_RIGHT_F_1, LOW);   digitalWrite(IN_RIGHT_F_2, HIGH);
  digitalWrite(IN_RIGHT_B_1, HIGH);  digitalWrite(IN_RIGHT_B_2, LOW);
}

void brake() {
  analogWrite(EN_LEFT_F, 0);   analogWrite(EN_LEFT_B, 0);
  analogWrite(EN_RIGHT_F, 0);  analogWrite(EN_RIGHT_B, 0);
  digitalWrite(IN_LEFT_F_1, LOW);   digitalWrite(IN_LEFT_F_2, LOW);
  digitalWrite(IN_LEFT_B_1, LOW);   digitalWrite(IN_LEFT_B_2, LOW);
  digitalWrite(IN_RIGHT_F_1, LOW);  digitalWrite(IN_RIGHT_F_2, LOW);
  digitalWrite(IN_RIGHT_B_1, LOW);  digitalWrite(IN_RIGHT_B_2, LOW);
}
