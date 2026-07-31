#include <Servo.h>
#include <Arduino.h>

// Initialize the three servo objects
Servo SERVO_B;
Servo SERVO_S;
Servo SERVO_E;

// Save fixed arm link lengths as global constants (cm)
const double link_A = 15;
const double link_B = 15;

// Save starting angle which servos move to on startup; for now 90 deg.
const double START_ANG = 90;

const int row = 5;

const double coords[row][3] = {
  {0, 21.21, 0}, // Row 0
  {0, 15, 15},  // Row 1
  {0, -15, 15},  // Row 2
  {0, 22.5, 15*sin(PI/3)},  // Row 3
  {0, 15+15*cos(PI/6), 15*sin(PI/6)}  // Row 4
};

// 465, 2380
int min_us = 465;   // pulse width that gives true mechanical 0
int max_us = 2380;  // pulse width that gives true mechanical 180

void setup() {
    // Attach base, shoulder, and elbow servo to respective PWM pins on Arduino/ESP32
    SERVO_B.attach(9, 400, 2400);
    SERVO_S.attach(10, 400, 2400);
    SERVO_E.attach(11, 400, 2400);

    // On start up, all three servos start at 90 degrees, 
    SERVO_E.writeMicroseconds(angleToMicroseconds(90, min_us, max_us));
    SERVO_B.writeMicroseconds(angleToMicroseconds(90, min_us, max_us));
    delay(1000);
    // SERVO_S.writeMicroseconds(angleToMicroseconds(0, min_us, max_us));
    // delay(1000);
    // SERVO_S.writeMicroseconds(angleToMicroseconds(45, min_us, max_us));
    // delay(1000);
    // SERVO_S.writeMicroseconds(angleToMicroseconds(90, min_us, max_us));
    // //SERVO_B.writeMicroseconds(angleToMicroseconds(90, min_us, max_us));
    // delay(1000);
    // SERVO_E.writeMicroseconds(angleToMicroseconds(0, min_us, max_us));
    // delay(1000);
    // SERVO_E.writeMicroseconds(angleToMicroseconds(45, min_us, max_us));
    // delay(1000);
    SERVO_E.writeMicroseconds(angleToMicroseconds(90, min_us, max_us));
    //SERVO_S.write(START_ANG);

    // Set baud rate
    Serial.begin(9600);

    delay(500);
}

void loop() {

    for(int i = 0; i < row; i++){
    double x_p = coords[i][0];
    double y_p = coords[i][1];
    double z_p = coords[i][2];

    Serial.print("Coordinates (mm): (x = ");
    Serial.print(x_p); 
    Serial.print(", y = ");
    Serial.print(y_p);
    Serial.print(", z = ");
    Serial.print(z_p);
    Serial.println(")"); 
        
    // Calculate radius of target point from origin (the shoulder in this case)
    double r = sqrt(sq(x_p) + sq(y_p) + sq(z_p));

    // Calculate SERVO_B (base) angle using target coordinates
    double theta_B = rad2deg(atan2(y_p, x_p)) - 90;

    // Calculate SERVO_S (shoulder) angle using law of cosines
    double theta_S = rad2deg(getShoulderAngle(r, x_p, y_p, z_p));
    
    //Calculate SERVO_E (elbow) angle using law of cosines
    double theta_E = rad2deg(getElbowAngle(r));

    if(y_p < 0){
        theta_S = 180 - theta_S;
        theta_E = -theta_E; 

    }

    // Map & constrain angles for each servo's output, rounding since 
    // Servo.write() uses truncation on the raw input instead, introducing error
    int B_cmd = constrain(theta_B+90, 0, 180);
    int S_cmd = constrain(theta_S, 0, 180);
    int E_cmd = constrain(theta_E+90, 0, 180);



    Serial.print("Base Angle: ");
    Serial.println(theta_B);
    Serial.print("Shoulder Angle: ");
    Serial.println(theta_S);
    Serial.print("Elbow Angle: ");
    Serial.println(theta_E);
    Serial.println("---");

    // Call method to move servos smoother instead of having them snap to new position
        SERVO_B.writeMicroseconds(angleToMicroseconds(B_cmd, min_us, max_us));
        SERVO_S.writeMicroseconds(angleToMicroseconds(S_cmd, min_us, max_us));
        SERVO_E.writeMicroseconds(angleToMicroseconds(E_cmd, min_us, max_us));
    
    delay(2000);
    }
}

double rad2deg(double radians){
    return radians * (180/(PI));
}

double getElbowAngle(double r){
    // D,E = cos(alpha),sin(alpha) where alpha is the interior angle between the two arm links
    double D = (sq(link_A) + sq(link_B) - sq(r)) / (2 * link_A * link_B);
    double E = sqrt(1 - sq(D));
    
    // divide E/D for tan(alpha) and get alpha in radians with arctangent.
    double alpha = atan2(E,D);

    // theta_E is the difference between pi & interior angle alpha.
    return alpha - PI ;
}

// Note that x_p and y_p are currently global doubles, but in the future this wouldn't be the case
double getShoulderAngle(double r, double x_p, double y_p, double z_p){
    // Calculate target vector length when projected onto xy plane
    double ground_dist = sqrt(sq(x_p) + sq(y_p));
    
    // Calculate between target vector and xy plane
    double beta = atan2(z_p, ground_dist);

    // K,L = cos(gamma),sin(gamma) where gamma is the interior angle between the target vector and the first arm link.
    double K = (sq(link_A) + sq(r) - sq(link_B)) / (2 * link_A * r);
    double L = sqrt(1 - sq(K));

    // divide L/K for tan(alpha) and get alpha in radians with arctangent.
    double gamma = atan2(L,K);

    // theta_S is the difference between the angles between target vector and the ground and between arm link 1 and the target vector 
    return (beta+gamma);
}

// check if an target coordinate is even within theoretical reach of the arm; set the origin at the shoulder 
bool isReachable(double x, double y, double z){
    double r = sqrt(sq(x) + sq(y) + sq(z));
    double maxReach = link_A + link_B;
    double minReach = fabs(link_A - link_B);
    return (r <= maxReach && r >= minReach);
}

int angleToMicroseconds(double deg, int us_min, int us_max) {
    deg = constrain(deg, 0.0, 180.0);
    return (int)round(us_min + (deg / 180.0) * (us_max - us_min));
}

