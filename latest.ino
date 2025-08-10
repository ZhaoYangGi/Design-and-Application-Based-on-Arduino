#include <Servo.h>

#define PINA 2 // A output of the quadrature encoder attached to PIN 2 of the Arduino
#define PINB 3 // A output of the quadrature encoder attached to PIN 3 of the Arduino

#define LEFT_SENSOR A1
#define CENTER_SENSOR A2
#define RIGHT_SENSOR A3

const long black_threhold = 400;  
const long left;
const long center;
const long right;

unsigned long previousMillis = 0;  
const long period = 50;   
int step=1;      

// Servo_Motors();
volatile long encCount; // Pulse count from the quadrature encoder
volatile float wheelAngle; // Angle of the output shaft of the gear motor, attached to the wheel
const int pinAI1 = 7;       // Pin allocation for AI1
const int pinAI2 = 8;       // Pin allocation for AI2
const int pinPWM_A = 5;       // Pin allocation for the PWM pin
const int pinStandBy = 26;   // Pin allocation for the standby pin
const int pinBI1 = 12;       // Pin allocation for BI1 10
const int pinBI2 = 13;       // Pin allocation for BI2 12
const int pinPWM_B = 11;       // Pin allocation for the PWM_B pin 11
boolean AI1 = 0;            // AI1 pin value
boolean AI2 = 0;            // AI2 pin value
boolean standBy = 0;        // standBy pin Value
boolean BI1 = 0;            // BI1 pin value
boolean BI2 = 0;            // BI2 pin value
boolean rotDirect = 0;      // Rotation direction variable
unsigned char pwmValue = 0; // PWM value to be written to the output
unsigned char pwmValue_A = 0; // PWM value to be written to the output
unsigned char pwmValue_B = 0; // PWM value to be written to the output
//////////////////////////////////////////////////////////////////////
//IR sensors
//No1 IR sensor
//Declare Global variables
int potAnalogPin = 0; // The Potentiometer is connected to analog 0
int potAnalogPin_first = 1; // The Potentiometer is connected to analog 0
int potAnalogPin_second = 2; // The Potentiometer is connected to analog 0
int LEDpin = 11;      // The LED to pin 11 (PWM pin)
int potReading;      // the analog reading from the FSR resistor divider
int potReading_first;      // the analog reading from the FSR resistor divider
int potReading_second;      // the analog reading from the FSR resistor divider
float interpVal;
float interpVal_first;
float interpVal_second;
int LEDbrightness;
// Define the elements in lookup table 1
float LuT_1_xElements[] = {98, 102, 106, 116, 123, 135, 150, 170, 190, 222, 265, 340, 480};
float LuT_1_yElements[] = {70, 65, 60, 55, 50, 45, 40, 35, 30, 25, 20, 15, 10};
// initialise  the lookup Table Array size variables
float LuT_1_xSize = 0; // Initialise variable as 0, to be calculated in setup()
// Function prototypes for the lookup Table functionsx
float LookUpTable1D(float inVal, float elementsArraySize, float xElements[], float yElements[]);
void CheckLuTArrays (float xArraySize, float yArraySize, float xElements[], float yElements[]);

Servo servo2, servo3;
const float L2 = 7.875;  // First to second joint
const float L3 = 13.729;  // Second to third joint

float servoRadAngle2, servoRadAngle3;
int servoPulseWidth2, servoPulseWidth3;

const int refPulseWidth2 = 1780;
const int refPulseWidth3 = 2100;

// defines pins numbers
const int trigPin = 52;
const int echoPin = 53;
// defines variables
long duration;
int distance;

void setup() {

	Serial.begin(9600);
  servo2.attach(9);
  servo3.attach(10);
  
  
  Serial.print("servo setup ");

  servoPulseWidth2 = moveServo(servo2, refPulseWidth2, -0.75);
  servoPulseWidth3 = moveServo(servo3, refPulseWidth3, -1.57);
  delay(500);
  //servoPulseWidth3 = moveServo(servo3, refPulseWidth3, 0.50);
  setting_EncoderMotor();
  setting_IRS();
  pinMode(LEFT_SENSOR, INPUT);
  pinMode(CENTER_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);
  // pinMode(SERVO2, OUTPUT);
  // pinMode(SERVO3, OUTPUT);

  // moveArm(10,10);
}

void loop() {

  int left = analogRead(LEFT_SENSOR);
  int center = analogRead(CENTER_SENSOR);
  int right = analogRead(RIGHT_SENSOR);

 
  unsigned long currentMillis = millis(); // store the current time
  if (currentMillis - previousMillis >= period) 
  { // check if 1000ms passed
   previousMillis = currentMillis;   // save the last time you blinked the LED
    Serial.print("Left value = ");
    Serial.print(left);
    Serial.print(", Center value = ");
    Serial.print(center);
    Serial.print(", Right value = ");
    Serial.print(right);
    Serial.print(", Distance = ");
    Serial.print(distance);
    Serial.print(", Step = ");
    Serial.println(step);
    // start_IRS(); 
    ultrasound();
    print_allValues();
    // delay(800);
  }
  

  switch (step) 
  {
  case 1:
  //   servoPulseWidth2 = moveServo(servo2, refPulseWidth2, -0.75);
  // servoPulseWidth3 = moveServo(servo3, refPulseWidth3, 0);
// quick_turnLeft();
// initial_forward();
    start_wheel();
    step++;
    Serial.println("step is ");
    Serial.print(step);
    break;
  case 2:
    
    if(distance > 20 ||distance < 5 )
    {
      initial_forward();
      //go_forward();

    }else
    {
      stop();
      step++;
    }
    // step++;
    break;
  // // // 更多 case 语句
  case 3:
  anticlockwise();
  if(right > black_threhold)
  {
    stop();
    step++;
  }
  break;
  case 4:

  //   if (center > black_threhold)
  //  {
  //   Serial.print("1 ");
  //   go_forward();
  //    // stop();
  //   //  delay(5);
  //  }
    
      if (left > black_threhold&&center > black_threhold&&right > black_threhold)
   {
    Serial.print("1 ");
    initial_forward();
    //go_forward();
     // stop();
    //  delay(5);
   }
   //quick turn
    if (left < black_threhold&&center < black_threhold&&right > black_threhold) 
    {
      Serial.print("quick turn right ");
      quick_turnRight();
      // delay(500);
    } 
    if (right < black_threhold&&center < black_threhold&&left > black_threhold) 
    {
      Serial.print("quick turn left ");
      quick_turnLeft();
      // delay(500);
    } 
    //slow turn
    if (left < black_threhold&&center > black_threhold&&right > black_threhold) 
    {
      Serial.print("slow turn right ");
      slow_turnRight();
      // delay(500);
    } 
    if (right < black_threhold&&center > black_threhold&&left > black_threhold) 
    {
      Serial.print("slow turn left ");
      slow_turnLeft();
      // delay(500);
    } 
    if (right < black_threhold&&center < black_threhold&&left < black_threhold) 
    {
      Serial.print("stop ");
      stop();
      // delay(500);
    } 
    if(distance < 14 ||distance < 5 )
    {
      stop();
      step++;
    }
    // stop();
    // step++;

    Serial.println(step);
    break;

  case 5:
    Serial.print("step 5 ");
    for (int i = 10; i<=15; i++) {
        inverseKinematics(i, 10, &servoRadAngle2, &servoRadAngle3);
        servoPulseWidth2 = moveServo(servo2, refPulseWidth2, servoRadAngle2);
        // delay(200);
        servoPulseWidth3 = moveServo(servo3, refPulseWidth3, -servoRadAngle3);
        // give the servo some time to respond:
        //delay(200); // milliseconds
  }
    step++;
    break;
    case 6:
    servoPulseWidth2 = moveServo(servo2, refPulseWidth2, -0.75);
    servoPulseWidth3 = moveServo(servo3, refPulseWidth3, -1.57);
    encCount = 0;
    anticlockwise();//go forward

      while (encCount < 2800)//6400
   {
     // stop();
     delay(5);
    //  print_allValues();
   }
   stop();
   step++;
      break;
   case 7:
    if(distance > 17.5 ||distance < 5 )
    {
      go_forward();

    }else
    {
      stop();
      step++;
    }
    break;
  case 8:
      encCount = 0;
      anticlockwise();//go forward

      while (encCount < 2400)//6400
   {
     // stop();
     delay(5);
    //  print_allValues();
   }
   stop();
   step++;
      break;
  case 9:
    // if(distance > 17.5 ||distance < 5 )
    // {
      
      // if (distance > 25 || distance < 5 )
      // if (distance > 25 || distance < 5 )
      // {
          initial_forward();
          //go_forward();
          delay(5000);
          servoPulseWidth2 = moveServo(servo2, refPulseWidth2, -0.75);
          servoPulseWidth3 = moveServo(servo3, refPulseWidth3, 0);
         stop();
      // }else {
      //   stop();
        step++;
      //   Serial.print("case 9 stop ");
      //   break;
      // }
      break;
  case 10:

  //   }else
  //   {
  //     stop();
//    if (distance > 10 || distance < 5) {
   

      //delay(200); 
    //}
   
     
  //   }

  // stop();


   step++;
      break;
  default:
      //   servoPulseWidth2 = moveServo(servo2, refPulseWidth2, -0.75);
      // servoPulseWidth3 = moveServo(servo3, refPulseWidth3, 0);
    stop();
   }
  
}
void quick_turnRight()
{
    AI1 = false;
    AI2 = true;
    pwmValue_A = 70;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);
    pwmValue_B = 70;
    BI1 = false;
    BI2 = true;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
}
void quick_turnLeft()
{
    AI1 = true;
    AI2 = false;
    pwmValue_A = 75;//right wheel
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);
    pwmValue_B = 75;
    BI1 = true;
    BI2 = false;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
}
void slow_turnRight()
{
    AI1 = true;
    AI2 = false;
    pwmValue_A = 170;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);
    pwmValue_B = 186;
    BI1 = false;
    BI2 = true;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
}
void slow_turnLeft()
{
    AI1 = true;
    AI2 = false;
    pwmValue_A = 170;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);
    pwmValue_B = 170;
    BI1 = false;
    BI2 = true;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    // analogWrite(pinPWM_B, pwmValue_B);
    analogWrite(pinPWM_B,pwmValue_B);
}
void print_allValues()
{
 
  //print encoder&wheel moter
  // Serial.print("pinPWM_A output value = ");
  // Serial.print(pwmValue);
  // Serial.print(", Standby = ");
  // Serial.print(standBy);
  // Serial.print(", AI1 = ");
  // Serial.print(AI1);
  // Serial.print(", AI2 = ");
  // Serial.println(AI2);

  // Serial.print("pinPWM_B output value = ");
  // Serial.print(pwmValue);
  // Serial.print(", Standby = ");
  // Serial.print(standBy);
  // Serial.print(", BI1 = ");
  // Serial.print(BI1);
  // Serial.print(", BI2 = ");
  // Serial.println(BI2);
  //print IRS values
  // Serial.print(", Analog reading = ");
  // Serial.print(potReading);
//  Serial.print("  Analog reading first = ");
//  Serial.print(potReading_first);
//  Serial.print("  Analog reading second = ");
//  Serial.print(potReading_second);
  // Serial.print(", Look - up Values = ");
  // Serial.println(interpVal);
//  Serial.print(", Look - up Values first = ");
//  Serial.println(interpVal_first);
//  Serial.print(", Look - up Values second = ");
//  Serial.println(interpVal_second);
  // Serial.print("Encoder Pulse Count = ");
  // Serial.print(encCount);

  // Serial.print(", Left value = ");
  // Serial.print(left);
  // Serial.print(", Center value = ");
  // Serial.print(center);
  // Serial.print(", Right value = ");
  // Serial.println(right);
  // Serial.print("Wheel angle = ");  // the \t in the string prints a tab character to the serial monitor
  // Serial.print(wheelAngle);
  // Serial.println("°"); 
  Serial.println("test print command ");
  // delay(100);

}
void Encoder_wheelMotors()
{
  volatile long encCount; // Pulse count from the quadrature encoder
  volatile float wheelAngle; // Angle of the output shaft of the gear motor, attached to the wheel
  const int pinAI1 = 7;       // Pin allocation for AI1
  const int pinAI2 = 8;       // Pin allocation for AI2
  const int pinPWM_A = 5;       // Pin allocation for the PWM pin
  const int pinStandBy = 9;   // Pin allocation for the standby pin
  const int pinBI1 = 10;       // Pin allocation for BI1 10
  const int pinBI2 = 12;       // Pin allocation for BI2 12
  const int pinPWM_B = 11;       // Pin allocation for the PWM_B pin 11
  boolean AI1 = 0;            // AI1 pin value
  boolean AI2 = 0;            // AI2 pin value
  boolean standBy = 0;        // standBy pin Value
  boolean BI1 = 0;            // BI1 pin value
  boolean BI2 = 0;            // BI2 pin value
  boolean rotDirect = 0;      // Rotation direction variable
  unsigned char pwmValue = 0; // PWM value to be written to the output
}
void IRS()
{
  //No1 IR sensor
  //Declare Global variables
  int potAnalogPin = 0; // The Potentiometer is connected to analog 0
  int potAnalogPin_first = 1; // The Potentiometer is connected to analog 0
  int potAnalogPin_second = 2; // The Potentiometer is connected to analog 0
  int LEDpin = 11;      // The LED to pin 11 (PWM pin)
  int potReading;      // the analog reading from the FSR resistor divider
  int potReading_first;      // the analog reading from the FSR resistor divider
  int potReading_second;      // the analog reading from the FSR resistor divider
  float interpVal;
  float interpVal_first;
  float interpVal_second;
  int LEDbrightness;
  // Define the elements in lookup table 1
  float LuT_1_xElements[] = {98, 102, 106, 116, 123, 135, 150, 170, 190, 222, 265, 340, 480};
  float LuT_1_yElements[] = {70, 65, 60, 55, 50, 45, 40, 35, 30, 25, 20, 15, 10};
  // initialise  the lookup Table Array size variables
  float LuT_1_xSize = 0; // Initialise variable as 0, to be calculated in setup()
  // Function prototypes for the lookup Table functionsx
  float LookUpTable1D(float inVal, float elementsArraySize, float xElements[], float yElements[]);
  void CheckLuTArrays (float xArraySize, float yArraySize, float xElements[], float yElements[]);
}

void start_wheel()
{
  //clockwise 45
    
   encCount = 0;
    clockwise();//go forward
  //  delay(500);
   while (encCount > -4400)//6400
   {
     // stop();
     delay(5);
    //  print_allValues();
   }
   stop();
   delay(500);
  //  delay(1000);

  // encCount = 0;
  // clockwise();
  //  while (encCount > -5200)
  //  {
  //    // stop();
  //    delay(5);
  //  }
  //  stop();
  //  delay(100);

}

void setting_EncoderMotor()
{
  pinMode(PINA, INPUT);
  pinMode(PINB, INPUT);
  pinMode(pinAI1, OUTPUT);
  pinMode(pinAI2, OUTPUT);
  pinMode(pinPWM_A, OUTPUT);
  pinMode(pinStandBy, OUTPUT);

  pinMode(pinBI1, OUTPUT);
  pinMode(pinBI2, OUTPUT);
  pinMode(pinPWM_B, OUTPUT);
  // pinMode(pinStandBy, OUTPUT);
  // Drive the standby pin high to enable the output
  standBy = true;
  digitalWrite(pinStandBy, standBy);
  // set an initial value for the PWM value
  pwmValue = 50;
  // Attach interrupt to PINA. When the pin changes state, the fnction channelA() function is called.
  attachInterrupt(digitalPinToInterrupt(PINA),channelA, CHANGE);
  // Attach interrupt to PINB. When the pin changes state, the fnction channelB() function is called.
  attachInterrupt(digitalPinToInterrupt(PINB),channelB, CHANGE);
  encCount = 0;
  wheelAngle = 0;
  Serial.print("pinPWM_A output value = ");
  Serial.print(pwmValue);
  Serial.print(", Standby = ");
  Serial.print(standBy);
  Serial.print(", AI1 = ");
  Serial.print(AI1);
  Serial.print(", AI2 = ");
  Serial.println(AI2);

  Serial.print("pinPWM_B output value = ");
  Serial.print(pwmValue);
  Serial.print(", Standby = ");
  Serial.print(standBy);
  Serial.print(", BI1 = ");
  Serial.print(BI1);
  Serial.print(", BI2 = ");
  Serial.println(BI2);

}
void go_forward()
{
    AI1 = true;
    AI2 = false;
    //changed this
    pwmValue_A = 168;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);

    BI1 = false;
    BI2 = true;
    pwmValue_B = 160;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
    // delay(3000);
    
}
void initial_forward() {
   AI1 = true;
    AI2 = false;
    //changed this
    pwmValue_A = 145;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);

    BI1 = false;
    BI2 = true;
    pwmValue_B = 148;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
    // delay(3000);
}
void black_forward() {
  AI1 = true;
    AI2 = false;
    //changed this
    pwmValue_A = 165;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);

    BI1 = false;
    BI2 = true;
    pwmValue_B = 170;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
    // delay(3000);
}
void clockwise()
{
    AI1 = false;
    AI2 = true;
    pwmValue_A = 200;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);
    pwmValue_B = 200;
    BI1 = false;
    BI2 = true;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);

}
void anticlockwise()
{
    AI1 = true;
    AI2 = false;
    pwmValue_A = 85;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);
    pwmValue_B = 80;
    BI1 = true;
    BI2 = false;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
}
void stop()
{
    AI1 = false;
    AI2 = false;
    pwmValue_A = 50;
    digitalWrite(pinAI1, AI1);
    digitalWrite(pinAI2, AI2);
    analogWrite(pinPWM_A, pwmValue_A);

    BI1 = false;
    BI2 = false;
    pwmValue_B = 50;
    digitalWrite(pinBI1, BI1);
    digitalWrite(pinBI2, BI2);
    analogWrite(pinPWM_B, pwmValue_B);
}
void channelA() {

  if(digitalRead(PINA) == HIGH) {
    if(digitalRead(PINB) == LOW){
      encCount--; // Encoder rotating in one direction, e.g. clockwise
    }
    else {
    encCount++; // Encoder rotating in the opposite direction, e.g. counter clockwise
    }
  }
  else{
    if(digitalRead(PINB) == HIGH){
      encCount--; // Encoder rotating in one direction, e.g. clockwise
    }
    else {
    encCount++; // Encoder rotating in the opposite direction, e.g. counter clockwise
    }
  }  
  
  wheelAngle = ((float)encCount)*360/(960*4); //comput the angle of rotation of the wheel using the pulse count, encCount

}
void channelB() {
  // Use function channelA() as a template
  // This time focus on the rows of the table where Output B is changing

    if(digitalRead(PINB) == HIGH) {
    if(digitalRead(PINA) == HIGH){
      encCount--; // Encoder rotating in one direction, e.g. clockwise
    }
    else {
    encCount++; // Encoder rotating in the opposite direction, e.g. counter clockwise
    }
  }
  else{
    if(digitalRead(PINA) == LOW){
      encCount--; // Encoder rotating in one direction, e.g. clockwise
    }
    else {
    encCount++; // Encoder rotating in the opposite direction, e.g. counter clockwise
    }
  }  
  
  wheelAngle = ((float)encCount)*360/(960*4); //comput the angle of rotation of the wheel using the pulse count, encCount
}
void setting_IRS()
{
  pinMode(LEDpin, OUTPUT); // Set the pin mode for the LED pin
  //Calculate the size of the lookup table, LuT_1, xElements Array and yElements Array
  LuT_1_xSize = sizeof(LuT_1_xElements) / sizeof(LuT_1_xElements[0]);
  float LuT_1_ySize = sizeof(LuT_1_yElements) / sizeof(LuT_1_yElements[0]); //Note this is a local variable
  // Check the LuT_1 Arrays for size and increasing xElement Values
  CheckLuTArrays(LuT_1_xSize, LuT_1_ySize, LuT_1_xElements, LuT_1_yElements);
}
void start_IRS()
{
  float DistReading = 0;
  float DistReading_1 = 0;
  float DistReading_2 = 0;
  int a=50;
  for (int n = 0; n < a; n++) 
  {
  DistReading = DistReading + (float)analogRead(potAnalogPin);
  DistReading_1 = DistReading_1 + (float)analogRead(potAnalogPin_first);
  DistReading_2 = DistReading_2 + (float)analogRead(potAnalogPin_second);

  // delay(10);
  }
  potReading = DistReading / (float)a;
  potReading_first = DistReading_1 / (float)a;
  potReading_second = DistReading_2 / (float)a;

  // Read the potentiometer Value
  // potReading = analogRead(potAnalogPin);
  // potReading_first = analogRead(potAnalogPin_first);
  // potReading_second = analogRead(potAnalogPin_second);
  // Perform the lookup table operation
  interpVal = LookUpTable1D(potReading, LuT_1_xSize, LuT_1_xElements, LuT_1_yElements);
  interpVal_first = LookUpTable1D(potReading_first, LuT_1_xSize, LuT_1_xElements, LuT_1_yElements);
  interpVal_second = LookUpTable1D(potReading_second, LuT_1_xSize, LuT_1_xElements, LuT_1_yElements);

  // Use the output value from lookup table to control the brightness of an LED
  LEDbrightness = interpVal;
  analogWrite(LEDpin, LEDbrightness); // here you are using PWM !!!

  // Delay the next iteration of the loop
  // delay(200);
}
float LookUpTable1D (float inVal, float elementsArraySize, float xElements[], float yElements[]) {

  //declare and initialise local variables
  float fraction = 0.0;

  // Scan through the gaps between the elements in the xElement array, and find where the inVal is
  // located. Perform a simple linear interpolation between indexes n and n+1, of xElements
  // and yElements, to calculate the lookup output value relating to the input value

  for (int n = 0; n <= elementsArraySize - 2; n++) {
    if ((inVal >= xElements[n]) && (inVal <= xElements[n + 1])) {
      fraction = (inVal - xElements[n]) / (xElements[n + 1] - xElements[n]);

      // Return the output value and exit the function
      return (fraction * (yElements[n + 1] - yElements[n])) + yElements[n];
    }

  }
  // Return an overflow value of the input value is not within the input range of the xElements array
  return 0xFFFFFFFF;
}
void CheckLuTArrays (float xArraySize, float yArraySize, float xElements[], float yElements[]) {

  // Check for array size missmatch between the xElements and yElements arrays
  // If found display an error message, then block the execution of the remainder
  // of the code
  if (xArraySize != yArraySize) { // check for array size missmatch
    Serial.println();
    Serial.println("Error: Number of elements in xElements array is not equal to the number of");
    Serial.println("elements in the yElements array.");
    Serial.println();
    Serial.println("This program will not execute further, and sit in an infinite loop");
    while (1); // Hold the execution at this point
  }

  //Check that the values in xElements are increasing as the index values increase
  // If not display an error message then block the execution of the remainder of the code
  for (int n = 0; n <= xArraySize - 2; n++) {
    // Scan through the xElement indexes
    if (LuT_1_xElements[n] >= LuT_1_xElements[n + 1]) {
      Serial.println();
      Serial.println("Error: the values in xElements are not all increasing with increasing");
      Serial.println("index values");
      Serial.println();
      Serial.println("This program will not execute further, and sit in an infinite loop");
      while (1); // Hold the execution at this point
    }
  }
}

int moveServo(Servo servo, int refPulseWidth, float servoRadAngle){
  const float Pi = 3.142;
  float minPulseWidth = float(refPulseWidth)-1000.0;
  int cmdSignal = (servoRadAngle+(Pi/2))*(2000.0/Pi)+minPulseWidth;
  servo.writeMicroseconds(cmdSignal);
  return cmdSignal;
}

void inverseKinematics(float x, float y, float *theta2, float *theta3) {
  *theta3 = acos ((x*x + y*y - L2*L2 - L3*L3) / (2 * L2 * L3)); 
  *theta2 = atan2 (y, x) - atan2 (L3 * sin(*theta3), L2 + L3*cos(*theta3)); 
}

void moveArm(float x, float y){
  inverseKinematics(x, y, &servoRadAngle2, &servoRadAngle3);
  servoPulseWidth2 = moveServo(servo2, refPulseWidth2, servoRadAngle2);
  servoPulseWidth3 = moveServo(servo3, refPulseWidth3, -servoRadAngle3);
}

void ultrasound() {
  // Clears the trigPin
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  // Sets the trigPin on HIGH state for 10 micro seconds
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  // Reads the echoPin, returns the sound wave travel time in microseconds
  duration = pulseIn(echoPin, HIGH);
  // Calculating the distance
  distance = duration * 0.034 / 2;
  // Prints the distance on the Serial Monitor
  Serial.print("Distance: ");
  Serial.println(distance);
}