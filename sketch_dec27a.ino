// Written by Aleandro Torres
#include <Arduino.h>
#include <Servo.h>

// Motor pins
#define speedPinR 9
#define RightMotorDirPin1 22
#define RightMotorDirPin2 24
#define LeftMotorDirPin1 26
#define LeftMotorDirPin2 28
#define speedPinL 10

#define speedPinRB 11
#define RightMotorDirPin1B 5
#define RightMotorDirPin2B 6
#define LeftMotorDirPin1B 7
#define LeftMotorDirPin2B 8
#define speedPinLB 12

// Line sensors
#define sensor1 A4
#define sensor2 A3
#define sensor3 A2
#define sensor4 A1
#define sensor5 A0

// Ultrasonic + Servo
#define Trig_PIN 30
#define Echo_PIN 31
#define SERVO_PIN 4
Servo scanServo;

// Speeds
#define LOW_SPEED 80
#define MID_SPEED 100
#define HIGH_SPEED 120
#define DELAY_TIME 40
#define OBSTACLE_DIST 13  // cm

// ----- Motor control -----
void FR_fwd(int s){ digitalWrite(RightMotorDirPin1,HIGH); digitalWrite(RightMotorDirPin2,LOW); analogWrite(speedPinR,s);}
void FR_bck(int s){ digitalWrite(RightMotorDirPin1,LOW); digitalWrite(RightMotorDirPin2,HIGH); analogWrite(speedPinR,s);}
void FL_fwd(int s){ digitalWrite(LeftMotorDirPin1,HIGH); digitalWrite(LeftMotorDirPin2,LOW); analogWrite(speedPinL,s);}
void FL_bck(int s){ digitalWrite(LeftMotorDirPin1,LOW); digitalWrite(LeftMotorDirPin2,HIGH); analogWrite(speedPinL,s);}
void RR_fwd(int s){ digitalWrite(RightMotorDirPin1B,HIGH); digitalWrite(RightMotorDirPin2B,LOW); analogWrite(speedPinRB,s);}
void RR_bck(int s){ digitalWrite(RightMotorDirPin1B,LOW); digitalWrite(RightMotorDirPin2B,HIGH); analogWrite(speedPinRB,s);}
void RL_fwd(int s){ digitalWrite(LeftMotorDirPin1B,HIGH); digitalWrite(LeftMotorDirPin2B,LOW); analogWrite(speedPinLB,s);}
void RL_bck(int s){ digitalWrite(LeftMotorDirPin1B,LOW); digitalWrite(LeftMotorDirPin2B,HIGH); analogWrite(speedPinLB,s);}

// ----- Motion helpers -----
void forward(int sl,int sr){ RL_fwd(sl); RR_fwd(sr); FR_fwd(sr); FL_fwd(sl);}
void reverse(int s){ RL_bck(s); RR_bck(s); FR_bck(s); FL_bck(s);}
void stop_bot(){ analogWrite(speedPinLB,0); analogWrite(speedPinRB,0); analogWrite(speedPinL,0); analogWrite(speedPinR,0); delay(20);}
void sharpRightTurn(int sl,int sr){ RL_fwd(sl); RR_bck(sr); FR_bck(sr); FL_fwd(sl);}
void sharpLeftTurn(int sl,int sr){ RL_bck(sl); RR_fwd(sr); FR_fwd(sr); FL_bck(sl);}

// ----- GPIO setup -----
void init_GPIO(){
  pinMode(RightMotorDirPin1, OUTPUT); pinMode(RightMotorDirPin2, OUTPUT); pinMode(speedPinR, OUTPUT);
  pinMode(LeftMotorDirPin1, OUTPUT); pinMode(LeftMotorDirPin2, OUTPUT); pinMode(speedPinL, OUTPUT);
  pinMode(RightMotorDirPin1B, OUTPUT); pinMode(RightMotorDirPin2B, OUTPUT); pinMode(speedPinRB, OUTPUT);
  pinMode(LeftMotorDirPin1B, OUTPUT); pinMode(LeftMotorDirPin2B, OUTPUT); pinMode(speedPinLB, OUTPUT);

  pinMode(sensor1, INPUT); pinMode(sensor2, INPUT); pinMode(sensor3, INPUT); pinMode(sensor4, INPUT); pinMode(sensor5, INPUT);

  pinMode(Trig_PIN, OUTPUT);
  pinMode(Echo_PIN, INPUT);

  scanServo.attach(SERVO_PIN);
  scanServo.write(90);

  stop_bot();
}

// ----- Ultrasonic -----
long readUltrasonicCM() {
  digitalWrite(Trig_PIN, LOW); delayMicroseconds(2);
  digitalWrite(Trig_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(Trig_PIN, LOW);
  long duration = pulseIn(Echo_PIN, HIGH);
  return duration / 29 / 2;  // cm
}

// ----- Servo scan -----
int scanLeft(){
  scanServo.write(170);
  delay(400);
  int d = readUltrasonicCM();
  scanServo.write(90);
  return d;
}

int scanRight(){
  scanServo.write(10);
  delay(400);
  int d = readUltrasonicCM();
  scanServo.write(90);
  return d;
}

// ----- Triangular obstacle avoidance with side decision -----
void triangleAvoid(int goLeft){
  stop_bot(); delay(100);

  if(goLeft){ 
    // Move around obstacle to left
    sharpLeftTurn(MID_SPEED, MID_SPEED); delay(400); stop_bot();
    forward(MID_SPEED,MID_SPEED); delay(800); stop_bot();
    sharpRightTurn(MID_SPEED, MID_SPEED); delay(400); stop_bot();
    forward(MID_SPEED,MID_SPEED); delay(900); stop_bot();
    sharpRightTurn(MID_SPEED, MID_SPEED); delay(400); stop_bot();
    forward(MID_SPEED,MID_SPEED); delay(800); stop_bot();
    sharpLeftTurn(MID_SPEED, MID_SPEED); delay(300); stop_bot();
  } else {
    // Move around obstacle to right
    sharpRightTurn(MID_SPEED, MID_SPEED); delay(400); stop_bot();
    forward(MID_SPEED,MID_SPEED); delay(800); stop_bot();
    sharpLeftTurn(MID_SPEED, MID_SPEED); delay(400); stop_bot();
    forward(MID_SPEED,MID_SPEED); delay(900); stop_bot();
    sharpLeftTurn(MID_SPEED, MID_SPEED); delay(400); stop_bot();
    forward(MID_SPEED,MID_SPEED); delay(800); stop_bot();
    sharpRightTurn(MID_SPEED, MID_SPEED); delay(300); stop_bot();
  }
}

// ----- Line tracking -----
void tracking(){
  int s0 = !digitalRead(sensor1);
  int s1 = !digitalRead(sensor2);
  int s2 = !digitalRead(sensor3);
  int s3 = !digitalRead(sensor4);
  int s4 = !digitalRead(sensor5);

  String senstr = String(s0)+String(s1)+String(s2)+String(s3)+String(s4);
  Serial.println(senstr);

  if(senstr=="10000" || senstr=="01000" || senstr=="11000"){ sharpLeftTurn(LOW_SPEED,MID_SPEED); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="11100" || senstr=="10100"){ forward(0,HIGH_SPEED); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="01100" || senstr=="11110" || senstr=="10010" || senstr=="10110" || senstr=="11010"){ forward(LOW_SPEED,MID_SPEED); delay(DELAY_TIME); }
  else if(senstr=="01110" || senstr=="01010" || senstr=="00100" || senstr=="10001" || senstr=="10101" || senstr=="10011" || senstr=="11101" || senstr=="10111" || senstr=="11011" || senstr=="11001"){ forward(MID_SPEED,MID_SPEED); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="00110" || senstr=="01111" || senstr=="01001" || senstr=="01011" || senstr=="01101"){ forward(MID_SPEED,LOW_SPEED); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="00111" || senstr=="00101"){ forward(HIGH_SPEED,0); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="00001" || senstr=="00010" || senstr=="00011"){ sharpRightTurn(MID_SPEED,LOW_SPEED); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="00000"){ reverse(MID_SPEED); delay(DELAY_TIME); stop_bot(); }
  else if(senstr=="11111"){ sharpRightTurn(MID_SPEED,MID_SPEED); delay(DELAY_TIME); stop_bot(); }
}

// ----- Main -----
void setup() {
  init_GPIO();
  Serial.begin(9600);
}

void loop() {
  long distance = readUltrasonicCM();
  Serial.print("Front Distance(cm): "); Serial.println(distance);

  if(distance>0 && distance<OBSTACLE_DIST){
    stop_bot();
    int leftDist = scanLeft();
    int rightDist = scanRight();
    bool goLeft = leftDist > rightDist;  // choose side with more space
    triangleAvoid(goLeft);
  } else {
    tracking();
  }
}