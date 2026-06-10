#include <WiFi.h>
#include <WebServer.h>

const char* ssid = "Karim_2.4"; 
const char* password = "the25thBAM777";
WebServer server(80); 

const int leftFront_IN1 = 32;
const int leftFront_IN2 = 26; 
const int leftRear_IN3 = 25;
const int leftRear_IN4 = 33; 

const int rightFront_IN1 = 5;
const int rightFront_IN2 = 18; 
const int rightRear_IN3 = 16;
const int rightRear_IN4 = 17; 

const int left_ENA = 22;  
const int left_ENB = 23;  
const int right_ENA = 15; 
const int right_ENB = 2;  

const int ROVER_SPEED = 65; 

const int VEER_OUTSIDE_SPEED = 125;
const int VEER_INSIDE_SPEED = 0;    

const int TURN_90_MS = 300;
const int TURN_180_MS = 525; 

unsigned long actionStopTime = 0; 
bool actionHasTimer = false;

void setup() {
  Serial.begin(115200); 

  pinMode(leftFront_IN1, OUTPUT); pinMode(leftFront_IN2, OUTPUT); 
  pinMode(leftRear_IN3, OUTPUT); pinMode(leftRear_IN4, OUTPUT); 
  pinMode(rightFront_IN1, OUTPUT); pinMode(rightFront_IN2, OUTPUT);
  pinMode(rightRear_IN3, OUTPUT); pinMode(rightRear_IN4, OUTPUT); 

  pinMode(left_ENA, OUTPUT); pinMode(left_ENB, OUTPUT);
  pinMode(right_ENA, OUTPUT); pinMode(right_ENB, OUTPUT);

  WiFi.begin(ssid, password); 
  while (WiFi.status() != WL_CONNECTED) { 
    delay(500); 
    Serial.print(".");
  }

  Serial.println("");
  Serial.print("Successfully connected! Your Rover's IP Address is: ");
  Serial.println(WiFi.localIP());

  server.on("/forward", []() { cancelTimer(); driveForward(); server.send(200, "text/plain", "Forward"); });
  server.on("/backward", []() { cancelTimer(); driveBackward(); server.send(200, "text/plain", "Backward"); });
  server.on("/stop", []() { cancelTimer(); stopCar(); server.send(200, "text/plain", "Stopped"); });
  server.on("/left", []() { cancelTimer(); steerLeft(); server.send(200, "text/plain", "Continuous Left"); });
  server.on("/right", []() { cancelTimer(); steerRight(); server.send(200, "text/plain", "Continuous Right"); });
  server.on("/veerLeft", []() { cancelTimer(); veerLeft(); server.send(200, "text/plain", "Veer Left"); });
  server.on("/veerRight", []() { cancelTimer(); veerRight(); server.send(200, "text/plain", "Veer Right"); });
  server.on("/left90", []() { startTurnTimer(); steerLeft(); server.send(200, "text/plain", "Executing 90 Left"); });
  server.on("/right90", []() { startTurnTimer(); steerRight(); server.send(200, "text/plain", "Executing 90 Right"); }); 
  server.on("/left180", []() { startTurn180Timer(); steerLeft(); server.send(200, "text/plain", "Executing 180 Left"); });
  server.on("/right180", []() { startTurn180Timer(); steerRight(); server.send(200, "text/plain", "Executing 180 Right"); }); 

  server.begin();
  stopCar(); 
  Serial.println("started !!!!!!!!!!!!!!!!!!!!!!!!!!");
}

void loop() {
  server.handleClient();
  if (actionHasTimer && millis() >= actionStopTime) { 
    stopCar();
    actionHasTimer = false; 
  }
}

void startTurnTimer() { actionStopTime = millis() + TURN_90_MS; actionHasTimer = true; }
void startTurn180Timer() { actionStopTime = millis() + TURN_180_MS; actionHasTimer = true; }
void cancelTimer() { actionHasTimer = false; }

void setSpeed(int speed) {
  analogWrite(left_ENA, speed); analogWrite(left_ENB, speed);
  analogWrite(right_ENA, speed); analogWrite(right_ENB, speed);
}


void driveForward() {
  setSpeed(ROVER_SPEED);
  digitalWrite(leftFront_IN1, HIGH); digitalWrite(leftFront_IN2, LOW); 
  digitalWrite(leftRear_IN3, HIGH);  digitalWrite(leftRear_IN4, LOW);
  digitalWrite(rightFront_IN1, LOW); digitalWrite(rightFront_IN2, HIGH);
  digitalWrite(rightRear_IN3, HIGH); digitalWrite(rightRear_IN4, LOW);
}

void veerLeft() {
  analogWrite(left_ENA, VEER_INSIDE_SPEED);  analogWrite(left_ENB, VEER_INSIDE_SPEED);
  analogWrite(right_ENA, VEER_OUTSIDE_SPEED); analogWrite(right_ENB, VEER_OUTSIDE_SPEED);

  digitalWrite(leftFront_IN1, HIGH); digitalWrite(leftFront_IN2, LOW); 
  digitalWrite(leftRear_IN3, HIGH);  digitalWrite(leftRear_IN4, LOW);
  digitalWrite(rightFront_IN1, LOW); digitalWrite(rightFront_IN2, HIGH);
  digitalWrite(rightRear_IN3, HIGH); digitalWrite(rightRear_IN4, LOW);
}

void veerRight() {
  analogWrite(left_ENA, VEER_OUTSIDE_SPEED); analogWrite(left_ENB, VEER_OUTSIDE_SPEED);
  analogWrite(right_ENA, VEER_INSIDE_SPEED);  analogWrite(right_ENB, VEER_INSIDE_SPEED);

  digitalWrite(leftFront_IN1, HIGH); digitalWrite(leftFront_IN2, LOW); 
  digitalWrite(leftRear_IN3, HIGH);  digitalWrite(leftRear_IN4, LOW);
  digitalWrite(rightFront_IN1, LOW); digitalWrite(rightFront_IN2, HIGH);
  digitalWrite(rightRear_IN3, HIGH); digitalWrite(rightRear_IN4, LOW);
}

void driveBackward() {
  setSpeed(ROVER_SPEED);
  digitalWrite(leftFront_IN1, LOW);  digitalWrite(leftFront_IN2, HIGH);
  digitalWrite(leftRear_IN3, LOW);   digitalWrite(leftRear_IN4, HIGH); 
  digitalWrite(rightFront_IN1, HIGH); digitalWrite(rightFront_IN2, LOW);
  digitalWrite(rightRear_IN3, LOW);  digitalWrite(rightRear_IN4, HIGH);
}

void steerLeft() {
  setSpeed(255); 
  digitalWrite(leftFront_IN1, LOW);  digitalWrite(leftFront_IN2, HIGH); 
  digitalWrite(leftRear_IN3, LOW);   digitalWrite(leftRear_IN4, HIGH);
  digitalWrite(rightFront_IN1, LOW); digitalWrite(rightFront_IN2, HIGH);
  digitalWrite(rightRear_IN3, HIGH); digitalWrite(rightRear_IN4, LOW);
}

void steerRight() {
  setSpeed(255); 
  digitalWrite(leftFront_IN1, HIGH); digitalWrite(leftFront_IN2, LOW); 
  digitalWrite(leftRear_IN3, HIGH);  digitalWrite(leftRear_IN4, LOW);
  digitalWrite(rightFront_IN1, HIGH); digitalWrite(rightFront_IN2, LOW);
  digitalWrite(rightRear_IN3, LOW);   digitalWrite(rightRear_IN4, HIGH);
}

void stopCar() {
  setSpeed(0);
  digitalWrite(leftFront_IN1, LOW); digitalWrite(leftFront_IN2, LOW); 
  digitalWrite(leftRear_IN3, LOW);  digitalWrite(leftRear_IN4, LOW); 
  digitalWrite(rightFront_IN1, LOW); digitalWrite(rightFront_IN2, LOW);
  digitalWrite(rightRear_IN3, LOW);  digitalWrite(rightRear_IN4, LOW); 
}