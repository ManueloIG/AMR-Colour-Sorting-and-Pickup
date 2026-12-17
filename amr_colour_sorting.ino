#include <Servo.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>

Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);

// ── PIN DEFINITIONS ──
#define S0 5
#define S1 6
#define S2 3
#define S3 4
#define sensorOut 2 

#define trigPin 7
#define echoPin 8

#define IN1 12
#define IN2 13
#define IN3 A0
#define IN4 A1
#define ENA 11
#define ENB A2

#define ARM_SERVO_PIN   9
#define GRIP_SERVO_PIN  10

// ── CONSTANTS ──
#define DETECT_DISTANCE   10
#define MOTOR_SPEED       130
#define TURN_SPEED        150

#define ARM_TRAVEL        0
#define ARM_PICKUP        90
#define ARM_DEPOSIT       75
#define GRIP_OPEN         0
#define GRIP_CLOSE        60

#define RED_TURN_TIME     600
#define GREEN_DRIVE_TIME  800
#define BLUE_TURN_TIME    600

int pos = 0;    // variable to store the servo position

// ── CALIBRATION VARIABLES ──
int R_white, G_white, B_white;
int R_black, G_black, B_black;

#define COLOUR_THRESHOLD_MARGIN  0

// ── SERVO OBJECTS ──
Servo armServo;
Servo gripServo;

// ════════════════════════════════════════
// SETUP
// ════════════════════════════════════════
void setup() {
  Serial.begin(9600);
  Serial.println("Initialising system...");
  // Sensor pins
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(sensorOut, INPUT);

  // Ultrasonic pins
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  // Motor driver pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  // Attach servos
  armServo.attach(ARM_SERVO_PIN);
  gripServo.attach(GRIP_SERVO_PIN);

  // Set default positions
  armServo.write(ARM_TRAVEL);
  gripServo.write(GRIP_OPEN);
  delay(500);

  // Set TCS3200 frequency scaling to 20%
  digitalWrite(S0, HIGH);
  digitalWrite(S1, LOW);

 // Initialise TCS34725
  // SDA connects to Arduino A4
  // SCL connects to Arduino A5
  // VCC connects to Arduino 3.3V or 5V (Adafruit board is 5V tolerant)
  // GND connects to GND
  if (tcs.begin()) {
    Serial.println("TCS34725 found and initialised.");
  } else {
    Serial.println("ERROR: TCS34725 not found. Check wiring.");
    while (1); // Halt if sensor not detected
  }

  Serial.println("System ready. Starting sorting cycle.");
  delay(1000);


  /* Serial for debugging
  Serial.begin(9600);
  Serial.println("Starting calibration...");

  // Run calibration
  calibrateSensor();

  Serial.println("Calibration complete. Starting robot.");
  delay(1000);*/
}

// ════════════════════════════════════════
// MAIN LOOP
// ════════════════════════════════════════
void loop() {
  long distance = measureDistance();
  Serial.print("Distance: ");
  Serial.println(distance);

  if (distance > DETECT_DISTANCE) {
    driveForward();
  } else {
    stopMotors();
    delay(300);

    int colour = readColour();
    Serial.print("Colour detected: ");
    Serial.println(colour);

    if (colour == 0) {
      // Unrecognised colour — resume search
      Serial.println("Unrecognised. Resuming.");
      delay(500);
      return;
    }

    sortObject(colour);
  }
}

// ════════════════════════════════════════
// SENSOR CALIBRATION
// ════════════════════════════════════════
/*void calibrateSensor() {
  Serial.println("Place WHITE surface in front of sensor...");
  delay(3000);

  digitalWrite(S2, LOW);  digitalWrite(S3, LOW);
  delay(100);
  R_white = pulseIn(sensorOut, LOW);

  digitalWrite(S2, HIGH); digitalWrite(S3, HIGH);
  delay(100);
  G_white = pulseIn(sensorOut, LOW);

  digitalWrite(S2, LOW);  digitalWrite(S3, HIGH);
  delay(100);
  B_white = pulseIn(sensorOut, LOW);

  Serial.println("Now place BLACK surface in front of sensor...");
  delay(3000);

  digitalWrite(S2, LOW);  digitalWrite(S3, LOW);
  delay(100);
  R_black = pulseIn(sensorOut, LOW);

  digitalWrite(S2, HIGH); digitalWrite(S3, HIGH);
  delay(100);
  G_black = pulseIn(sensorOut, LOW);

  digitalWrite(S2, LOW);  digitalWrite(S3, HIGH);
  delay(100);
  B_black = pulseIn(sensorOut, LOW);

  Serial.println("Calibration values recorded.");
}
*/
// ════════════════════════════════════════
// COLOUR READING AND CLASSIFICATION
// ════════════════════════════════════════
int readColour() {
  uint16_t r, g, b, c;
  /*int R_raw, G_raw, B_raw;
  int R, G, B;*/
 // Wait for integration cycle to complete
  //delay(tcs.getIntegrationTime());

    // Read raw RGBC values from TCS34725
  tcs.getRawData(&r, &g, &b, &c);

  Serial.print("Raw R="); Serial.print(r);
  Serial.print(" G="); Serial.print(g);
  Serial.print(" B="); Serial.print(b);
  Serial.print(" C="); Serial.println(c);

  // Avoid division by zero if no light detected
  if (c == 0) return 0;

  // Normalise R, G, B as a proportion of the clear channel
  // Multiply by 1000 to work in integers
  uint16_t normR = (uint32_t)r * 1000 / c;
  uint16_t normG = (uint32_t)g * 1000 / c;
  uint16_t normB = (uint32_t)b * 1000 / c;

  Serial.print("Norm R="); Serial.print(normR);
  Serial.print(" G="); Serial.print(normG);
  Serial.print(" B="); Serial.println(normB);

  // Classify by dominant normalised channel
  // with minimum margin of COLOUR_THRESHOLD_MARGIN
  if (normR > normG + COLOUR_THRESHOLD_MARGIN &&
      normR > normB + COLOUR_THRESHOLD_MARGIN) {
    Serial.println("Classified: RED");
    return 1;
  }
  if (normG > normR + COLOUR_THRESHOLD_MARGIN &&
      normG > normB + COLOUR_THRESHOLD_MARGIN) {
    Serial.println("Classified: GREEN");
    return 2;
  }
  if (normB > normR + COLOUR_THRESHOLD_MARGIN &&
      normB > normG + COLOUR_THRESHOLD_MARGIN) {
    Serial.println("Classified: BLUE");
    return 3;
  }

  Serial.println("Classified: UNRECOGNISED");
  return 0;

/*
  // Read red channel
  digitalWrite(S2, LOW);
  digitalWrite(S3, LOW);
  delay(50);
  R_raw = pulseIn(sensorOut, LOW);

  // Read green channel
  digitalWrite(S2, HIGH);
  digitalWrite(S3, HIGH);
  delay(50);
  G_raw = pulseIn(sensorOut, LOW);

  // Read blue channel
  digitalWrite(S2, LOW);
  digitalWrite(S3, HIGH);
  delay(50);
  B_raw = pulseIn(sensorOut, LOW);

  // Normalise to 0-255 scale
  R = map(R_raw, R_white, R_black, 255, 0);
  G = map(G_raw, G_white, G_black, 255, 0);
  B = map(B_raw, B_white, B_black, 255, 0);

  // Clamp values to valid range
  R = constrain(R, 0, 255);
  G = constrain(G, 0, 255);
  B = constrain(B, 0, 255);

  Serial.print("R="); Serial.print(R);
  Serial.print(" G="); Serial.print(G);
  Serial.print(" B="); Serial.println(B);

  // Classify by dominant channel with minimum margin
  if (R > G + 30 && R > B + 30) return 1;  // Red
  if (G > R + 30 && G > B + 30) return 2;  // Green
  if (B > R + 30 && B > G + 30) return 3;  // Blue
  return 0;  */                                // Unrecognised
}

// ════════════════════════════════════════
// DISTANCE MEASUREMENT
// ════════════════════════════════════════
long measureDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH);
  long distance = duration / 58;
  return distance;
}

// ════════════════════════════════════════
// MOTOR CONTROL
// ════════════════════════════════════════
void driveForward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED);
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void turnLeft(int duration) {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  delay(duration);
  stopMotors();
  delay(200);
}

void turnRight(int duration) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  delay(duration);
  stopMotors();
  delay(200);
}

void driveForwardTimed(int duration) {
  driveForward();
  delay(duration);
  stopMotors();
  delay(200);
}

void driveReverse(int duration) {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, MOTOR_SPEED);
  analogWrite(ENB, MOTOR_SPEED);
  delay(duration);
  stopMotors();
  delay(200);
}

// ════════════════════════════════════════
// SORT OBJECT
// ════════════════════════════════════════
void sortObject(int colour) {
  // Lower arm to pickup position
  //armServo.write(ARM_PICKUP);
  for (pos = ARM_TRAVEL; pos <= ARM_PICKUP; pos += 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    armServo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(25);                       // waits 15 ms for the servo to reach the position
  }
  delay(600);

  // Close gripper
  //gripServo.write(GRIP_CLOSE);
  for (pos = GRIP_OPEN; pos <= GRIP_CLOSE; pos += 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    gripServo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(25);                       // waits 15 ms for the servo to reach the position
  }
  delay(400);

  // Raise arm to travel position
  //armServo.write(ARM_TRAVEL);
  for (pos = ARM_PICKUP; pos >= ARM_TRAVEL; pos -= 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    armServo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(25);                       // waits 15 ms for the servo to reach the position
  }
  delay(600);

  // Navigate to correct bin
  if (colour == 1) {
    // Red bin: turn left
    turnLeft(RED_TURN_TIME);
    driveForwardTimed(600);
  } else if (colour == 2) {
    // Green bin: drive straight
    driveForwardTimed(GREEN_DRIVE_TIME);
  } else if (colour == 3) {
    // Blue bin: turn right
    turnRight(BLUE_TURN_TIME);
    driveForwardTimed(600);
  }

  // Lower arm over bin
  //armServo.write(ARM_DEPOSIT);
  for (pos = ARM_TRAVEL; pos <= ARM_DEPOSIT; pos += 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    armServo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(25);                       // waits 15 ms for the servo to reach the position
  }
  delay(500);

  // Open gripper — release object
  //gripServo.write(GRIP_OPEN);
  for (pos = GRIP_CLOSE; pos >= GRIP_OPEN; pos -= 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    gripServo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(25);                       // waits 15 ms for the servo to reach the position
  }
  delay(400);

  // Raise arm
  //armServo.write(ARM_TRAVEL);
  for (pos = ARM_DEPOSIT; pos >= ARM_TRAVEL; pos -= 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    armServo.write(pos);              // tell servo to go to position in variable 'pos'
    delay(25);                       // waits 15 ms for the servo to reach the position
  }
  delay(500);

  // Return to search position
  returnToSearch(colour);
}

// ════════════════════════════════════════
// RETURN TO SEARCH POSITION
// ════════════════════════════════════════
void returnToSearch(int colour) {

  if (colour == 1) {
    // ── RED BIN RETURN ──
    // Robot turned left, then drove forward to reach red bin.
    // Step 1: Reverse the forward drive to reach bin
    driveReverse(600);
    delay(200);
    // Step 2: Reverse the left turn (turn right by same duration)
    turnRight(RED_TURN_TIME);
    delay(200);
    // Step 3: Robot is now back at detection point, facing original heading
    // Small reverse nudge to clear detection zone before resuming search
    driveReverse(300);
    delay(200);

  } else if (colour == 2) {
    // ── GREEN BIN RETURN ──
    // Robot drove straight forward to reach green bin.
    // No turn was made so only reverse the forward drive distance.
    // Step 1: Reverse the drive to bin
    driveReverse(GREEN_DRIVE_TIME);
    delay(200);
    // Step 2: Small reverse nudge to clear detection zone
    driveReverse(300);
    delay(200);

  } else if (colour == 3) {
    // ── BLUE BIN RETURN ──
    // Robot turned right, then drove forward to reach blue bin.
    // Step 1: Reverse the forward drive to reach bin
    driveReverse(600);
    delay(200);
    // Step 2: Reverse the right turn (turn left by same duration)
    turnLeft(BLUE_TURN_TIME);
    delay(200);
    // Step 3: Small reverse nudge to clear detection zone
    driveReverse(300);
    delay(200);
  }

  // Allow robot to settle before resuming main loop
  delay(400);
}