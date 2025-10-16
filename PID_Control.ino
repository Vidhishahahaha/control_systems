//Arduino code for 2D PID ball balancer 
//Author: Barry Li

#include <Servo.h>

//Pins numbers
const int trigPin = 10;       //Ultrasonic Sensor Trig Pin
const int echoPin = 9;     //Ultrasonic Sensor Echo Pin
const int servoPin = 13;    //Servo Pin

//Variables
long duration;          //Time it Took for Sound to Comeback
float distance;           //Location of Ball from Sensor
int pos = 0;          //Servo Position
double StartAngle = 10;    //Angle of servo when beam is parallel to the ground
double pError,iError,dError;  //Error values associated with PID
double Output;          //Sum of error values multiplied by their corresponding gains
double prevError;         //Error from previous iteration
unsigned long prevTime,now;   //Previous time and current time
double dt;            //Change in time

int Setpoint = 17;         //Desired point on the beam

//Gains
float Kp = 16;        //Proportional constant
float Ki = 0.005;       //Integration constant
float Kd = 700;           //Derivation constant

Servo servo;            //Create servo object to control the servo

//Initial setup
void setup() {
  pinMode(trigPin, OUTPUT);   //Sets the trigPin as an Output
  pinMode(echoPin, INPUT);    //Sets the echoPin as an Input

  servo.attach(servoPin);     //Attaches the servo on pin 13 to the servo object
  servo.write(StartAngle);    //Initiate the motor to the horizonal angle
  Serial.begin(9600);       //Starts the serial communication
}
void loop() {
  //Clears the trigPin
  digitalWrite(trigPin, LOW);
  delayMicroseconds(1);
  
  //Sets the trigPin on HIGH state for 10 micro seconds
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(trigPin, LOW);
  
  //Reads the echoPin, returns the sound wave travel time in microseconds
  duration = pulseIn(echoPin, HIGH);
  //Calculating the distance
  distance= 30 - duration*0.034/2;
  Serial.print("Distance");
  Serial.println(distance);
  //Prints the distance on the Serial Monitor
  if (distance > 30 or distance < -30) {
    distance = 30;       // Anything above or below this value is just disturbances
  }
  if (distance == 0 or distance == 0) {
    distance = 0;         //Adjust for sensor noise
  }


  //PID Algorithm
  now = millis();
  dt = (now - prevTime);
  pError = Setpoint - distance;
  dError = (pError - prevError) / dt;
  iError = iError + (pError * dt);
  if (iError > 20) {
    iError = 20;        //Error greater than 10 are ignored; noise
  }

  Output = Kp * pError + Ki * iError + Kd * dError;
//  Output = Kp * pError + Kd * dError;
  //Upper and Lower Bound of PID
  if (Output >90) {
    Output = 90;
  }
  if (Output <-90) {
    Output = -90;
  }

  servo.write(StartAngle + Output);

//  //Serial output
  Serial.print("PID: ");
  Serial.println(Output);
  
  //Set previous error and time
  prevError = pError;
  prevTime = now;

}
