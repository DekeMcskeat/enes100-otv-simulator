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


// PINS FOR SONIC SENSOR FRONT
const int TRIG_F = 0;
const int ECHO_F_1 = 1;
const int ECHO_F_2 = 2;
const int ECHO_F_3 = 3;


// PINS FOR SONIC SENSOR SIDE
const int TRIG_S = A8;
const int ECHO_S_1 = A9;
const int ECHO_S_2 = 3;
const int ECHO_S_3 = 4;


//CONTROLS CONSTANTS
const int SPEED = 255; // 0 - 255
const int TURNING_SPEED = 55; // 0 - 255


const int STARTING_ANGLE = HALF_PI; // otv facing mission site in radians
const int ANGLE_TO_LOG = 0; //otv facing log
const int TIME_TO_COL = 4000; //time it takes for otv to reach next column of obstacles
const int TIME_TO_MISSION_SITE = 5000;
const int DISTANCE_FROM_OBSTACLE = .4; //a centered otvs distance from the obstacle


void forwardDrive();
void backwardDrive();
void rotate(double); // input: desired angle in radians (relative to the front of the OTV)
void climb();
void brake();
int checkForOpening();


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


 // SETUP FOR SONIC SENSOR FRONT
 pinMode(TRIG_F, OUTPUT);
 pinMode(ECHO_F_1, INPUT);
 pinMode(ECHO_F_2, INPUT);
 pinMode(ECHO_F_3, INPUT);


 // SETUP FOR SONIC SENSOR SIDE
 pinMode(TRIG_S, OUTPUT);
 pinMode(ECHO_S_1, INPUT);
 pinMode(ECHO_S_2, INPUT);
 pinMode(ECHO_S_3, INPUT);
}


void loop() {
 delay(8000);


 //moving to the site
 if(Enes100.getY() > 1) {
   Enes100.println("Above");
   rotate(-HALF_PI);

   while(Enes100.getY() > .69) {
     Enes100.print("Y: ");
     Enes100.print(Enes100.getY());
     Enes100.println("Running to negative!");
     forwardDrive();
     delay(10);
   }
 }


 else {
   Enes100.println("Below");
   rotate(HALF_PI);

   while(Enes100.getY() < 1.5) {
     Enes100.println("Running to negative!");
     forwardDrive();
     delay(10);
   }
 }


 brake();


 Enes100.println("Doing the mission!");


 delay(2000);




 if(Enes100.getY() > 1) {
   while(Enes100.getY() > .69) {
       backwardDrive();
       delay(10);
   }

   delay(2000);


   // rotate(-HALF_PI);


   while(Enes100.getY() < 1.1) {
     backwardDrive();
     delay(10);
   }
 }


 else {
   while(Enes100.getY() < .78) {
       backwardDrive();
       delay(10);
   }


   rotate(HALF_PI);


   while(Enes100.getY() > .89) {
     backwardDrive();
     delay(10);
   }
 }


 while(!(.75 < Enes100.getY() && .8 > Enes100.getY())) {
   forwardDrive();
 }


 brake();
  rotate(0);
 delay(500);


 while(Enes100.getX() < 0.7) {
   forwardDrive();
 }


 brake();
  rotate(HALF_PI);


 while(Enes100.getY() > .58) {
     backwardDrive();
 }


 brake();

 //look for clearing to col 1 and col 2

 Enes100.println("Checking for obstacles");


 while(checkForOpening() == 0) {
   forwardDrive();
 }


 Enes100.println("Found opening!");


 brake();
 rotate(0);


 while(Enes100.getX() < 1.85) {
   forwardDrive();
 }
       delay(10);


 brake();


 rotate(-HALF_PI);


 while(Enes100.getY() > .5) {
   backwardDrive();
 }


 brake();


 while(checkForOpening() == 0) {
   forwardDrive();
 }


 brake();
 rotate(0);


 while(Enes100.getX() < 2.85) {
   forwardDrive();
 }


 brake();


 while (Enes100.getY() < 1.5) {
   rotate(-HALF_PI);


   forwardDrive();
 }


 brake();
 rotate(0);


 while(Enes100.getX() < 3.6) {
   forwardDrive();
 }


 brake();


 Enes100.println("Finished!");
}




void forwardDrive() {
 analogWrite(EN_LEFT_F, SPEED);
 analogWrite(EN_LEFT_B, SPEED);
 analogWrite(EN_RIGHT_F, SPEED);
 analogWrite(EN_RIGHT_B, SPEED);


 digitalWrite(IN_LEFT_F_1, HIGH);
 digitalWrite(IN_LEFT_F_2, LOW);


 digitalWrite(IN_RIGHT_F_1, HIGH);
 digitalWrite(IN_RIGHT_F_2, LOW);
 delay(500);


 digitalWrite(IN_LEFT_B_1, HIGH);
 digitalWrite(IN_LEFT_B_2, LOW);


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
 delay(500);


 digitalWrite(IN_LEFT_B_1, LOW);
 digitalWrite(IN_LEFT_B_2, HIGH);
 delay(500);


 digitalWrite(IN_RIGHT_F_1, LOW);
 digitalWrite(IN_RIGHT_F_2, HIGH);
 delay(500);


 digitalWrite(IN_RIGHT_B_1, HIGH);
 digitalWrite(IN_RIGHT_B_2, LOW);
}


void rotate(double angle) {
 double tolerance = 0.03;
 analogWrite(EN_LEFT_F, TURNING_SPEED);
 analogWrite(EN_LEFT_B, TURNING_SPEED);
 analogWrite(EN_RIGHT_F, TURNING_SPEED);
 analogWrite(EN_RIGHT_B, TURNING_SPEED);


 while(abs(Enes100.getTheta() - angle) >= tolerance) {
   /*
   Enes100.print("Angle difference: ");
   Enes100.print(abs(Enes100.getTheta() - angle));
   Enes100.print(" | Desired Angle: ");
   Enes100.print(angle);
   Enes100.print(" | Current Angle: ");
   Enes100.println(Enes100.getTheta());
   */


   digitalWrite(IN_LEFT_F_1, LOW);
   digitalWrite(IN_LEFT_F_2, HIGH);
   digitalWrite(IN_LEFT_B_1, LOW);
   digitalWrite(IN_LEFT_B_2, HIGH);
   digitalWrite(IN_RIGHT_F_1, HIGH);
   digitalWrite(IN_RIGHT_F_2, LOW);
   digitalWrite(IN_RIGHT_B_1, LOW);
   digitalWrite(IN_RIGHT_B_2, HIGH);


   delay(10);
 }


 brake();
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


int checkForOpening() {
 digitalWrite(TRIG_S, LOW);
 delay(10);
 digitalWrite(TRIG_S, HIGH);
 delay(10);
 digitalWrite(TRIG_S, LOW);




 float duration, distance;
 duration = pulseIn(ECHO_S_1, HIGH);
 distance = (duration*.0343)/2; //formula conversion to distance


 Enes100.println(distance);


 if(distance >= DISTANCE_FROM_OBSTACLE) {
   return 1;
 }
 else {
   return 0;
 }
}
