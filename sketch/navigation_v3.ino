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
const int CREEP_SPEED = 128; // 0 - 255, half speed for the last few cm into the site


//OTV CONSTANTS
const double MARKER_AHEAD = 0.127; //the aruco marker is 5 in in front of the middle of the otv
const double OFF_LINE = 0.05; //drifted more than this off the line = steer back onto it
const double STOP_EARLY = 0.007; //the vision system is a little behind, so the otv rolls about 1 cm past where we stop it


//WAYPOINTS
//your numbers are where the MARKER reads. the code drives the MIDDLE of the otv,
//which is MARKER_AHEAD behind the marker in the direction the otv is facing.
const double SITE_X = 0.41; //marker (0.41, 0.67) facing -pi/2: balls and servo line up
const double SITE_Y = 0.67 + MARKER_AHEAD; //  -> middle at y = 0.797
const double TURN_Y = 0.77 + MARKER_AHEAD; //reverse until the marker reads 0.77 -> middle 0.897, spin around here
const double LANE_1_X = 0.8; //marker (0.8, 0.4) facing pi/2: start reading column 1
const double LANE_2_X = 1.9; //you said 1.8, but spinning needs 21.5 cm around the middle: column 1 ends at 1.6 and
                              //column 2 starts at 2.2, so 1.9 (the exact middle) is the only spot that clears both
const double SCAN_Y = 0.4 - MARKER_AHEAD; //  -> middle at y = 0.273
const double LAST_X = 2.8; //marker (2.8, 1.6) facing pi/2
const double LAST_Y = 1.6 - MARKER_AHEAD; //  -> middle at y = 1.473
const double GOAL_X = 3.8 - MARKER_AHEAD; //marker x = 3.8 facing 0 -> middle 3.673 (whole otv past the limbo)


//OBSTACLE ROWS (one obstacle in each row)
const double ROW_1_Y = 0.5;
const double ROW_2_Y = 1.0;
const double ROW_3_Y = 1.5;


//SENSOR CONSTANTS (cm)
const double LANE_1_COL_1 = 85.0; //from lane 1: closer than this = block in column 1 (about 48 cm)
const double LANE_1_COL_2 = 190.0; //from lane 1: closer than this = block in column 2 (about 128 cm), farther = rumble row
const double LANE_2_OPEN = 70.0; //from lane 2: farther than this = column 2 is open (a block reads about 28 cm)


double markerX, markerY, theta; //what the vision system says
double centerX, centerY; //the middle of the otv


void updatePosition();
void forwardDrive();
void creepForward();
void backwardDrive();
void spinLeft(int); // input: pwm speed
void spinRight(int);
void rotate(double, double); // input: angle to face in radians, how close is close enough
void brake();
void driveLine(double, double, double); // input: x and y for the middle of the otv, heading to drive at
void reverseLine(double, double, double); // same, but backing up while facing 'heading'
void lineUpX(double, double); // input: x to line the middle up with, heading to face after
double readRow(double); // input: y of a row, returns the side distance in cm there
double sideDistance();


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


 //moving to the site: face down, drive down the line x = 0.41, stop 7 cm above the drop spot
 Enes100.println("Going to the site");
 driveLine(SITE_X, SITE_Y + 0.07, -HALF_PI);


 //line up sideways within 1 cm here (the balls and servo need it), then creep straight in.
 //no turning near the site: a turn swings the corners into it.
 lineUpX(SITE_X, -HALF_PI);
 updatePosition();
 while(centerY > SITE_Y + STOP_EARLY / 2) { //half speed, so it rolls only half as far
   creepForward();
   updatePosition();
 }
 brake();


 Enes100.println("Doing the mission!"); //drop the balls and move the servo for the voltage here
 delay(2000);


 //reverse, then spin around so the photoresistors on the back face the leds
 updatePosition();
 while(centerY < TURN_Y) {
   backwardDrive();
   updatePosition();
 }
 brake();
 rotate(HALF_PI, 0.015);


 Enes100.println("Reading LEDs"); //read the photoresistors here
 delay(1000);


 //over to lane 1, face up, back down to where reading starts
 rotate(0, 0.05);
 driveLine(LANE_1_X, TURN_Y, 0);
 reverseLine(LANE_1_X, SCAN_Y, HALF_PI);


 //read the three rows from lane 1
 Enes100.println("Checking for obstacles");
 double lane1Row1 = readRow(ROW_1_Y);
 double lane1Row2 = readRow(ROW_2_Y);
 double lane1Row3 = readRow(ROW_3_Y);


 //cross column 1 in a row where its block is in column 2 (so column 1 is empty there).
 //if there is none, both blocks are in column 1, so the rumble's row is empty in column 1.
 double cross1 = -1;
 if(lane1Row3 >= LANE_1_COL_1 && lane1Row3 < LANE_1_COL_2) cross1 = ROW_3_Y;
 else if(lane1Row2 >= LANE_1_COL_1 && lane1Row2 < LANE_1_COL_2) cross1 = ROW_2_Y;
 else if(lane1Row1 >= LANE_1_COL_1 && lane1Row1 < LANE_1_COL_2) cross1 = ROW_1_Y;
 else if(lane1Row3 >= LANE_1_COL_2) cross1 = ROW_3_Y;
 else if(lane1Row2 >= LANE_1_COL_2) cross1 = ROW_2_Y;
 else if(lane1Row1 >= LANE_1_COL_2) cross1 = ROW_1_Y;


 if(cross1 < 0) {
   Enes100.println("No opening in column 1");
   brake();
   while(true) {
     delay(1000);
   }
 }
 Enes100.print("Crossing column 1 at y = ");
 Enes100.println(cross1);


 reverseLine(LANE_1_X, cross1, HALF_PI); //back down to the crossing row
 driveLine(LANE_2_X, cross1, 0); //through column 1


 //face up, back down to where reading starts in lane 2
 reverseLine(LANE_2_X, SCAN_Y, HALF_PI);


 //read the three rows from lane 2
 Enes100.println("Checking for obstacles");
 double lane2Row1 = readRow(ROW_1_Y);
 double lane2Row2 = readRow(ROW_2_Y);
 double lane2Row3 = readRow(ROW_3_Y);


 //cross column 2 in an open row. best is a row whose block was in column 1 (lane 1 saw it close),
 //because then column 2 is empty for sure (no rumble there)
 double cross2 = -1;
 if(lane2Row3 >= LANE_2_OPEN && lane1Row3 < LANE_1_COL_1) cross2 = ROW_3_Y;
 else if(lane2Row2 >= LANE_2_OPEN && lane1Row2 < LANE_1_COL_1) cross2 = ROW_2_Y;
 else if(lane2Row1 >= LANE_2_OPEN && lane1Row1 < LANE_1_COL_1) cross2 = ROW_1_Y;
 else if(lane2Row3 >= LANE_2_OPEN) cross2 = ROW_3_Y;
 else if(lane2Row2 >= LANE_2_OPEN) cross2 = ROW_2_Y;
 else if(lane2Row1 >= LANE_2_OPEN) cross2 = ROW_1_Y;


 if(cross2 < 0) {
   Enes100.println("No opening in column 2");
   brake();
   while(true) {
     delay(1000);
   }
 }
 Enes100.print("Crossing column 2 at y = ");
 Enes100.println(cross2);


 reverseLine(LANE_2_X, cross2, HALF_PI); //back down to the crossing row
 driveLine(LAST_X, cross2, 0); //through column 2


 //up or down to the last point, facing up
 updatePosition();
 if(centerY < LAST_Y) driveLine(LAST_X, LAST_Y, HALF_PI);
 else reverseLine(LAST_X, LAST_Y, HALF_PI);


 //turn right and go under the limbo
 driveLine(GOAL_X, LAST_Y, 0);
 brake();


 Enes100.println("Finished!");
 while(true) { //stay here instead of running loop() again
   delay(1000);
 }
}


//ask the vision system where the marker is, and work out where the middle of the otv is.
//it returns -1 when it can't see the marker, so wait until it can.
void updatePosition() {
 markerX = Enes100.getX();
 while(markerX < 0) {
   brake();
   delay(100);
   markerX = Enes100.getX();
 }
 markerY = Enes100.getY();
 theta = Enes100.getTheta();
 centerX = markerX - MARKER_AHEAD * cos(theta);
 centerY = markerY - MARKER_AHEAD * sin(theta);
}


void rotate(double angle, double tolerance) {
 updatePosition();
 double difference = angle - theta;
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


   if(fabs(difference) > 0.25) { //keep spinning until close
     double closeEnough = 0.2;
     if(speed == FAST_TURNING_SPEED) closeEnough = 0.35;
     while(fabs(difference) > closeEnough) {
       updatePosition();
       difference = angle - theta;
       if(difference > PI) difference = difference - TWO_PI;
       if(difference < -PI) difference = difference + TWO_PI;
     }
   }
   else if(fabs(difference) > 0.06) delay(100);
   else delay(40); //close: tiny nudge


   brake();
   delay(200); //let the vision system catch up


   updatePosition();
   difference = angle - theta;
   if(difference > PI) difference = difference - TWO_PI;
   if(difference < -PI) difference = difference + TWO_PI;
 }
}


//drive the middle of the otv straight to (x, y) while facing 'heading'.
//if it drifts more than OFF_LINE off the line, steer back onto the line and keep going.
void driveLine(double x, double y, double heading) {
 rotate(heading, 0.05);


 while(true) {
   updatePosition();
   double remaining = (x - centerX) * cos(heading) + (y - centerY) * sin(heading); //how far still to go
   double off = (centerY - y) * cos(heading) - (centerX - x) * sin(heading); //how far left of the line


   if(remaining < STOP_EARLY) {
     break;
   }


   if(fabs(off) > OFF_LINE) {
     //aim at a point on the line a little ahead, drive until back on the line, face 'heading' again
     brake();
     double ahead = 0.15;
     if(remaining < ahead) ahead = remaining;
     double aimX = x - (remaining - ahead) * cos(heading);
     double aimY = y - (remaining - ahead) * sin(heading);
     rotate(atan2(aimY - centerY, aimX - centerX), 0.05);


     while(fabs(off) > 0.01 && remaining > STOP_EARLY) {
       forwardDrive();
       updatePosition();
       remaining = (x - centerX) * cos(heading) + (y - centerY) * sin(heading);
       off = (centerY - y) * cos(heading) - (centerX - x) * sin(heading);
     }
     brake();
     rotate(heading, 0.05);
   }
   else {
     forwardDrive();
   }
 }
 brake();
}


//back the middle of the otv straight to (x, y) while facing 'heading' (the point is behind it).
//if it drifts more than OFF_LINE off the line, point the back at the line, back onto it, face 'heading' again.
void reverseLine(double x, double y, double heading) {
 rotate(heading, 0.05);


 while(true) {
   updatePosition();
   double remaining = (centerX - x) * cos(heading) + (centerY - y) * sin(heading); //how far still to back up
   double off = (centerY - y) * cos(heading) - (centerX - x) * sin(heading);


   if(remaining < STOP_EARLY) {
     break;
   }


   if(fabs(off) > OFF_LINE) {
     brake();
     double ahead = 0.15;
     if(remaining < ahead) ahead = remaining;
     double aimX = x + (remaining - ahead) * cos(heading); //a point on the line a little behind us
     double aimY = y + (remaining - ahead) * sin(heading);
     rotate(atan2(centerY - aimY, centerX - aimX), 0.05); //face away from it, so the back points at it


     while(fabs(off) > 0.01 && remaining > STOP_EARLY) {
       backwardDrive();
       updatePosition();
       remaining = (centerX - x) * cos(heading) + (centerY - y) * sin(heading);
       off = (centerY - y) * cos(heading) - (centerX - x) * sin(heading);
     }
     brake();
     rotate(heading, 0.05);
   }
   else {
     backwardDrive();
   }
 }
 brake();
}


//get the middle of the otv within 1 cm of x (average of 5 readings), then face 'heading'
void lineUpX(double x, double heading) {
 for(int i = 0; i < 4; i++) {
   rotate(heading, 0.015);
   double total = 0;
   for(int j = 0; j < 5; j++) {
     updatePosition();
     total = total + centerX;
     delay(110); //a new vision reading every 0.1 s
   }
   double error = x - total / 5;
   if(fabs(error) < 0.01) {
     return;
   }


   //face right or left, scoot over, face 'heading' again
   if(error > 0) rotate(0, 0.05);
   else rotate(PI, 0.05);
   updatePosition();
   double goal = centerX + error;
   if(error > 0) {
     while(centerX < goal) {
       forwardDrive();
       updatePosition();
     }
   }
   else {
     while(centerX > goal) {
       forwardDrive();
       updatePosition();
     }
   }
   brake();
 }
 rotate(heading, 0.015);
}


double readRow(double rowY) { //facing up: drive until the middle of the otv is at the row, stop, look right
 updatePosition();
 while(centerY < rowY) {
   forwardDrive();
   updatePosition();
 }
 brake();
 delay(200);
 return sideDistance();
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


void creepForward() { //same as forwardDrive, at half speed
 analogWrite(EN_LEFT_F, CREEP_SPEED);
 analogWrite(EN_LEFT_B, CREEP_SPEED);
 analogWrite(EN_RIGHT_F, CREEP_SPEED);
 analogWrite(EN_RIGHT_B, CREEP_SPEED);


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
