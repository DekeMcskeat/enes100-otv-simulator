#include <ArduinoHttpClient.h>
#include <Enes100.h>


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


// PINS FOR SONIC SENSOR SIDE
const int TRIG_S = A8;
const int ECHO_S_1 = A9;


//CONTROLS CONSTANTS
const int SPEED = 255; // 0 - 255
const int TURNING_SPEED = 55; // 0 - 255, slow spin for the last bit of a turn
const int FAST_TURNING_SPEED = 150; // 0 - 255, fast spin for big turns


//ARENA CONSTANTS (meters)
const double SITE_X = 0.5; //mission site is always centered in B
const double STOP_Y = 0.795; //otv center when its front or back is 2 cm from the site
const double STOP_EARLY = 0.007; //the vision system is a little behind, so the otv rolls about 1 cm past where we stop it
const double BACKUP_Y = 0.84; //far enough from the site to turn around
const double LANE_1_X = 0.9; //lane in front of column 1
const double LANE_2_X = 1.9; //lane between column 1 and column 2
const double ROW_1_Y = 0.5; //obstacle rows (one obstacle in each row)
const double ROW_2_Y = 1.0;
const double ROW_3_Y = 1.5;
const double PAST_COL_2_X = 2.95; //past both columns
const double LIMBO_X = 3.05; //line up in front of the limbo here
const double LIMBO_Y = 1.5; //middle of the limbo opening
const double GOAL_X = 3.75; //whole otv past the limbo


//SENSOR CONSTANTS (cm, measured from lane 1)
const double COL_1_DISTANCE = 70.0; //closer than this = solid obstacle in column 1 (about 37 cm)
const double COL_2_DISTANCE = 160.0; //closer than this = solid obstacle in column 2 (about 117 cm)
                                     //farther = nothing solid in this row, so it is the rumble's row


void forwardDrive();
void backwardDrive();
void spinLeft(int); // input: pwm speed
void spinRight(int);
void rotate(double, double); // input: angle to face in radians, how close is close enough
void brake();
void driveTo(double, double); // input: x and y to drive to
void lineUpBehindSite(double); // input: x to line the back edge up with
double backEdgeX();
double getX();
double getY();
double getTheta();
double sideDistance();
int readRow(double); // input: y of a row, returns what is in it: 1, 2 or 0 (rumble)


void setup() {
 // Initialize Enes100 Library
 // Team Name, Mission Type, Marker ID, Room Number, Wifi Module TX Pin, Wifi Module RX Pin
 Enes100.begin("Hydrogen Heroes", HYDROGEN, 68, 1120, 11, 10);
 // At this point we know we are connected.
 Enes100.println("Connected...");


 // SETUP FOR HBRIDGE 1
 pinMode(EN_LEFT_F, OUTPUT);
 pinMode(IN_LEFT_F_1, OUTPUT);
 pinMode(IN_LEFT_F_2, OUTPUT);
 pinMode(IN_LEFT_B_1, OUTPUT);
 pinMode(IN_LEFT_B_2, OUTPUT);
 pinMode(EN_LEFT_B, OUTPUT);


 // SETUP FOR HBRIDGE 2
 pinMode(EN_RIGHT_F, OUTPUT);
 pinMode(IN_RIGHT_F_1, OUTPUT);
 pinMode(IN_RIGHT_F_2, OUTPUT);
 pinMode(IN_RIGHT_B_1, OUTPUT);
 pinMode(IN_RIGHT_B_2, OUTPUT);
 pinMode(EN_RIGHT_B, OUTPUT);


 // SETUP FOR SONIC SENSOR SIDE
 pinMode(TRIG_S, OUTPUT);
 pinMode(ECHO_S_1, INPUT);


 brake();
}


void loop() {
 delay(1000);


 //moving to the site
 Enes100.println("Going to the site");
 driveTo(SITE_X, STOP_Y + 0.1);
 rotate(-HALF_PI, 0.05);


 while(getY() > STOP_Y + STOP_EARLY) { //front 2 cm from the site
   forwardDrive();
 }
 brake();


 //back up and turn around so the photoresistors face the leds
 while(getY() < BACKUP_Y) {
   backwardDrive();
 }
 brake();
 double aimX = SITE_X;
 lineUpBehindSite(aimX);


 //back in, the back has to end up within 0.5 cm sideways
 for(int tries = 1; tries <= 3; tries++) {
   while(getY() > STOP_Y + STOP_EARLY) {
     backwardDrive();
   }
   brake();
   delay(300);


   double sideways = backEdgeX() - SITE_X;
   Enes100.print("Sideways cm: ");
   Enes100.println(sideways * 100);


   if(fabs(sideways) < 0.005 || tries == 3) {
     break;
   }


   while(getY() < BACKUP_Y) { //too far off, drive out and try again
     forwardDrive();
   }
   brake();
   lineUpBehindSite(aimX);
 }


 Enes100.println("Doing the mission!");
 delay(2000);


 //drive away from the site, just far enough to turn
 while(getY() < BACKUP_Y) {
   forwardDrive();
 }
 brake();


 //go over to lane 1, face up so the sensor looks at the columns, back down to row 1
 driveTo(LANE_1_X, BACKUP_Y);
 rotate(HALF_PI, 0.05);
 while(getY() > ROW_1_Y - 0.05) {
   backwardDrive();
 }
 brake();


 //read all three rows: 1 = solid in column 1, 2 = solid in column 2, 0 = rumble row
 Enes100.println("Checking for obstacles");
 int row1 = readRow(ROW_1_Y);
 int row2 = readRow(ROW_2_Y);
 int row3 = readRow(ROW_3_Y);
 Enes100.print("Rows: ");
 Enes100.print(row1);
 Enes100.print(row2);
 Enes100.println(row3);


 //cross column 1 in a row whose solid is in column 2 (so column 1 is empty there)
 //if there is none, both solids are in column 1, so the rumble's row is empty in column 1
 double cross1 = ROW_3_Y;
 if(row3 == 2) cross1 = ROW_3_Y;
 else if(row2 == 2) cross1 = ROW_2_Y;
 else if(row1 == 2) cross1 = ROW_1_Y;
 else if(row3 == 0) cross1 = ROW_3_Y;
 else if(row2 == 0) cross1 = ROW_2_Y;
 else cross1 = ROW_1_Y;


 //cross column 2 in a row whose solid is in column 1 (same idea)
 double cross2 = ROW_3_Y;
 if(row3 == 1) cross2 = ROW_3_Y;
 else if(row2 == 1) cross2 = ROW_2_Y;
 else if(row1 == 1) cross2 = ROW_1_Y;
 else if(row3 == 0) cross2 = ROW_3_Y;
 else if(row2 == 0) cross2 = ROW_2_Y;
 else cross2 = ROW_1_Y;


 Enes100.println("Found opening!");
 while(getY() > cross1) { //back down to the crossing row (no turning in the lane)
   backwardDrive();
 }
 brake();
 driveTo(LANE_2_X, cross1); //through column 1
 driveTo(LANE_2_X, cross2); //along the middle lane to the other crossing row
 driveTo(PAST_COL_2_X, cross2); //through column 2


 //under the limbo
 driveTo(LIMBO_X, LIMBO_Y);
 driveTo(GOAL_X, LIMBO_Y);
 brake();


 Enes100.println("Finished!");
 while(true) { //stay here instead of running loop() again
   delay(1000);
 }
}


// the vision system returns -1 when it can't see the marker, so wait until it can
double getX() {
 double x = Enes100.getX();
 while(x < 0) {
   brake();
   delay(100);
   x = Enes100.getX();
 }
 return x;
}


double getY() {
 double y = Enes100.getY();
 while(y < 0) {
   brake();
   delay(100);
   y = Enes100.getY();
 }
 return y;
}


double getTheta() {
 while(!Enes100.isVisible()) {
   brake();
   delay(100);
 }
 return Enes100.getTheta();
}


void rotate(double angle, double tolerance) {
 double difference = angle - getTheta();
 if(difference > PI) difference = difference - TWO_PI; //turn the short way
 if(difference < -PI) difference = difference + TWO_PI;


 while(fabs(difference) >= tolerance) {
   int speed = TURNING_SPEED;
   if(fabs(difference) > 0.4) speed = FAST_TURNING_SPEED; //far: spin fast


   if(difference > 0) {
     spinLeft(speed);
   }
   else {
     spinRight(speed);
   }


   if(fabs(difference) > 0.4) { //far: keep spinning fast until close
     while(fabs(difference) > 0.35) {
       difference = angle - getTheta();
       if(difference > PI) difference = difference - TWO_PI;
       if(difference < -PI) difference = difference + TWO_PI;
     }
   }
   else if(fabs(difference) > 0.25) { //medium: keep spinning slowly until close
     while(fabs(difference) > 0.2) {
       difference = angle - getTheta();
       if(difference > PI) difference = difference - TWO_PI;
       if(difference < -PI) difference = difference + TWO_PI;
     }
   }
   else if(fabs(difference) > 0.06) delay(100);
   else delay(40); //close: tiny nudge


   brake();
   delay(200); //let the vision system catch up


   difference = angle - getTheta();
   if(difference > PI) difference = difference - TWO_PI;
   if(difference < -PI) difference = difference + TWO_PI;
 }
}


void driveTo(double x, double y) {
 double dx = x - getX();
 double dy = y - getY();


 while(sqrt(dx * dx + dy * dy) > 0.03) {
   rotate(atan2(dy, dx), 0.08); //face the point
   forwardDrive();
   if(sqrt(dx * dx + dy * dy) > 0.3) delay(1500); //far: drive longer before checking
   else delay(300);
   brake();


   dx = x - getX();
   dy = y - getY();
 }
}


void lineUpBehindSite(double aimX) {
 driveTo(aimX, BACKUP_Y);
 rotate(HALF_PI, 0.015); //back toward the site


 for(int i = 0; i < 4; i++) {
   double sideways = aimX - backEdgeX();
   if(fabs(sideways) < 0.006) {
     return;
   }


   //face right or left, scoot over, face up again
   if(sideways > 0) rotate(0, 0.05);
   else rotate(PI, 0.05);


   double goal = getX() + sideways;
   if(sideways > 0) {
     while(getX() < goal) {
       forwardDrive();
     }
   }
   else {
     while(getX() > goal) {
       forwardDrive();
     }
   }
   brake();
   rotate(HALF_PI, 0.015);
 }
}


double backEdgeX() { //the photoresistors are on the back edge, average 5 readings
 double total = 0;
 for(int i = 0; i < 5; i++) {
   total = total + getX() - 0.175 * cos(getTheta()); //0.175 = half the otv length
   delay(110);
 }
 return total / 5;
}


int readRow(double rowY) { //facing up in lane 1: drive to the row, stop, look right
 while(getY() < rowY) {
   forwardDrive();
 }
 brake();
 delay(200);


 double distance = sideDistance();
 if(distance < COL_1_DISTANCE) return 1;
 if(distance < COL_2_DISTANCE) return 2;
 return 0;
}


double sideDistance() {
 digitalWrite(TRIG_S, LOW);
 delayMicroseconds(2);
 digitalWrite(TRIG_S, HIGH);
 delayMicroseconds(10);
 digitalWrite(TRIG_S, LOW);


 double duration = pulseIn(ECHO_S_1, HIGH, 30000);
 if(duration == 0) {
   return 999; //no echo, nothing in range
 }
 return (duration * .0343) / 2; //formula conversion to distance
}


void forwardDrive() {
 analogWrite(EN_LEFT_F, SPEED);
 analogWrite(EN_LEFT_B, SPEED);
 analogWrite(EN_RIGHT_F, SPEED);
 analogWrite(EN_RIGHT_B, SPEED);


 digitalWrite(IN_LEFT_F_1, HIGH);
 digitalWrite(IN_LEFT_F_2, LOW);
 digitalWrite(IN_LEFT_B_1, HIGH);
 digitalWrite(IN_LEFT_B_2, LOW);
 digitalWrite(IN_RIGHT_F_1, HIGH);
 digitalWrite(IN_RIGHT_F_2, LOW);
 digitalWrite(IN_RIGHT_B_1, LOW);
 digitalWrite(IN_RIGHT_B_2, HIGH);
}


void backwardDrive() {
 analogWrite(EN_LEFT_F, SPEED);
 analogWrite(EN_LEFT_B, SPEED);
 analogWrite(EN_RIGHT_F, SPEED);
 analogWrite(EN_RIGHT_B, SPEED);


 digitalWrite(IN_LEFT_F_1, LOW);
 digitalWrite(IN_LEFT_F_2, HIGH);
 digitalWrite(IN_LEFT_B_1, LOW);
 digitalWrite(IN_LEFT_B_2, HIGH);
 digitalWrite(IN_RIGHT_F_1, LOW);
 digitalWrite(IN_RIGHT_F_2, HIGH);
 digitalWrite(IN_RIGHT_B_1, HIGH);
 digitalWrite(IN_RIGHT_B_2, LOW);
}


void spinLeft(int speed) {
 analogWrite(EN_LEFT_F, speed);
 analogWrite(EN_LEFT_B, speed);
 analogWrite(EN_RIGHT_F, speed);
 analogWrite(EN_RIGHT_B, speed);


 digitalWrite(IN_LEFT_F_1, LOW);
 digitalWrite(IN_LEFT_F_2, HIGH);
 digitalWrite(IN_LEFT_B_1, LOW);
 digitalWrite(IN_LEFT_B_2, HIGH);
 digitalWrite(IN_RIGHT_F_1, HIGH);
 digitalWrite(IN_RIGHT_F_2, LOW);
 digitalWrite(IN_RIGHT_B_1, LOW);
 digitalWrite(IN_RIGHT_B_2, HIGH);
}


void spinRight(int speed) {
 analogWrite(EN_LEFT_F, speed);
 analogWrite(EN_LEFT_B, speed);
 analogWrite(EN_RIGHT_F, speed);
 analogWrite(EN_RIGHT_B, speed);


 digitalWrite(IN_LEFT_F_1, HIGH);
 digitalWrite(IN_LEFT_F_2, LOW);
 digitalWrite(IN_LEFT_B_1, HIGH);
 digitalWrite(IN_LEFT_B_2, LOW);
 digitalWrite(IN_RIGHT_F_1, LOW);
 digitalWrite(IN_RIGHT_F_2, HIGH);
 digitalWrite(IN_RIGHT_B_1, HIGH);
 digitalWrite(IN_RIGHT_B_2, LOW);
}


void brake() {
 analogWrite(EN_LEFT_F, 0);
 analogWrite(EN_RIGHT_F, 0);
 analogWrite(EN_LEFT_B, 0);
 analogWrite(EN_RIGHT_B, 0);
 digitalWrite(IN_LEFT_F_1, LOW);
 digitalWrite(IN_LEFT_F_2, LOW);
 digitalWrite(IN_LEFT_B_1, LOW);
 digitalWrite(IN_LEFT_B_2, LOW);
 digitalWrite(IN_RIGHT_F_1, LOW);
 digitalWrite(IN_RIGHT_F_2, LOW);
 digitalWrite(IN_RIGHT_B_1, LOW);
 digitalWrite(IN_RIGHT_B_2, LOW);
}
