#include <Wire.h>
#include <VL53L0X.h>
#include <PID_v1.h>

        // PID controller wall based
//constants should be tested 
double kp_W = .9, ki_W = 0, kd_W = 0.6;
//Target values(setpoint)
float rightWallDesiredOffset=5;// the desired distance between right laser sensor and right wall in cm
int currentRightDistance;
int distanceToRotateIfNoWall=150;
//
float controlSignal_W = 0; 
float previousTime_W = 0; //for calculating delta t
float previousError_W = 0; //for calculating the derivative 
float currentTime_W = 0; //time in the moment of calculation
float deltaTime_W = 0; //time difference
float errorValue_W = 0; //error
float errorPropotional_W = 0; //propotional error
float errorIntegral_W = 0; //integral error
float errorDerivative_W = 0; //derivative error



//ready to use PID library 
double Input,Output;
double Kp=.8;
double Ki=3;
double Kd=2.7;
double Setpoint=0;
PID centerPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

double InputWall,OutputWall;
double KpWall=2.35;
double KiWall=0;
double KdWall=2;
double SetpointWall=0;
PID wallFollowerPID(&InputWall, &OutputWall, &SetpointWall, KpWall, KiWall, KdWall, DIRECT);

//motors
struct Motor {
  int en;  
  int in1;
  int in2;
};



Motor LMotor = {32, 33, 25};  
Motor RMotor = {14, 27, 26};  
int motorLowestPWM=58; //lower than this motor can't rotate 

//ENcoders
const int LEFT_ENC_A  = 36;
const int LEFT_ENC_B  = 39;
const int RIGHT_ENC_A = 34;
const int RIGHT_ENC_B = 35;

volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;
int PPR=840; // encoder pulses per wheel revelution


//laser
VL53L0X sensorFront;
VL53L0X sensorRight;
// ---------- SENSOR XSHUT ----------
const int XSHUT_FRONT = 19;
const int XSHUT_RIGHT = 18;
long leftDistance;
long rightDistance;


//IR
const int IRPin  = 4;
bool wallInFront=false;




int baseSpeed=64;
float Kp_S=.3;
int distanceToRotateWhenReached=100;//the distance to stop when reached(between robot and wall by front laser sensor) while moving forward in mm
int numbersOfRotationsToMakeATurn=150; // the number of encoder pulses to make a 90 degree turn  


// Encoders reading 
void ReadLeftEncoder() 
{
  // int b=digitalRead(LEFT_ENC_B);

  // if(b>0)
  //   leftEncoderCount--;
  // else 
  //   leftEncoderCount++;

  leftEncoderCount++;

}

void ReadRightEncoder ()
{
  // int b=digitalRead(RIGHT_ENC_B);

  // if(b>0)
  //   rightEncoderCount++;
  // else 
  //   rightEncoderCount--;
  rightEncoderCount++;
}

void setup() {
  Wire.begin();
  Serial.begin(115200);

  // ---------- VL53L0X SETUP ----------
  pinMode(XSHUT_FRONT, OUTPUT);
  pinMode(XSHUT_RIGHT, OUTPUT);

  digitalWrite(XSHUT_FRONT, LOW);
  digitalWrite(XSHUT_RIGHT, LOW);
  delay(20);

  digitalWrite(XSHUT_RIGHT, HIGH);
  delay(20);
  sensorRight.init();
  sensorRight.setAddress(0x30);
  sensorRight.startContinuous();

  digitalWrite(XSHUT_FRONT, HIGH);
  delay(20);
  sensorFront.init();
  sensorFront.setAddress(0x31);
  sensorFront.startContinuous();


  ledcAttach(LMotor.en,20000,8);
  ledcAttach(RMotor.en,20000,8);




//motors enable PWM and direction pins
  pinMode(RMotor.in1, OUTPUT);
  pinMode(RMotor.in2, OUTPUT);
  pinMode(LMotor.in1, OUTPUT);
  pinMode(LMotor.in2, OUTPUT);
  pinMode(LMotor.en, OUTPUT);
  pinMode(RMotor.en, OUTPUT);


//encoders pins set up and attach intuurupts
  pinMode(LEFT_ENC_A, INPUT);
  pinMode(LEFT_ENC_B, INPUT);
  pinMode(RIGHT_ENC_A, INPUT);
  pinMode(RIGHT_ENC_B, INPUT);
  pinMode(IRPin, INPUT);

//GET QUADRATURE SIGNAL for each encoder
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), ReadLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B), ReadLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), ReadRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), ReadRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(IRPin), WallInFront, RISING);


  StopMotorsAndResetPIDs();


  centerPID.SetMode(AUTOMATIC);
  centerPID.SetOutputLimits(-7, 7);

  wallFollowerPID.SetMode(AUTOMATIC);
  wallFollowerPID.SetOutputLimits(-7, 7);


// get some time to connect the wires  3.5 seconds
  delay(1000);
}



void loop() 
{
//   if(wallInFront)
//   {
//     StopMotor(LMotor);
//     StopMotor(RMotor);
//     delay(500);
//     UpdateLaserMesures();
//     if(rightDistance>=distanceToRotateIfNoWall)
//     {
//       // MakeItStraight();
//       // delay(500);
//       Rotate(true);
//       delay(250);

//       long PSeconds = millis() / 1000;
//       long CSeconds = millis() / 1000;
//       while(CSeconds<PSeconds+2)
//       {
//         CenteringPID(false,true);
//         CSeconds = millis() / 1000;
//       }

//       delay(200);
//     } 
//     else if(leftDistance>=distanceToRotateIfNoWall)
//     {
//       // MakeItStraight();
//       // delay(500);
//       Rotate(false);
//       delay(250);

//       long PSeconds = millis() / 1000;
//       long CSeconds = millis() / 1000;
//       while(CSeconds<PSeconds+2)
//       {
//         CenteringPID(false,false);
//         CSeconds = millis() / 1000;
//       }


//       delay(200);
//     }
//     else
//     {
//       StopMotor(LMotor);
//       StopMotor(RMotor);
//       while(1)
//         delay(100);
//     }
//     wallInFront=false;
//   }
// else
//   {
//     CenteringPID(true,false);
//     delay(10);
//   }



if(wallInFront)
{
  StopMotor(LMotor);
  StopMotor(RMotor);
  delay(250);
  Rotate(true);
  delay(250);
  wallInFront=false;
}
else
{
  //CenteringPID();
  FollowWallPID(false);
  delay(10);
}



  
  // if(wallInFront)
  // {
  //   StopMotor(LMotor);
  //   StopMotor(RMotor);
  //   delay(500);
  //   // SetMotor(LMotor, baseSpeed, false);
  //   // SetMotor(LMotor, baseSpeed, false);
  //   Rotate(true);
  //   delay(250);
  //   Rotate(true);
  //   delay(250);
  //   wallInFront=false;
  // }
  // else
  // {
  //   CenteringPID();
  //   delay(10);
  // }

  // delay(10);
  // MoveStraight(true,8);
  // delay(500);
  // Rotate(true);
  // delay(500);

  //Test();

}

void UpdateLaserMesures()
{
  leftDistance = sensorFront.readRangeContinuousMillimeters();
  rightDistance = sensorRight.readRangeContinuousMillimeters();
}

// moving the motor takes the motor name , the spee as int (0-255) and the movement direction (clock wise and counter clock wise)true is forward
void SetMotor(const Motor& motor, int speed, bool forward) {
  digitalWrite(motor.in1, forward ? HIGH : LOW);
  digitalWrite(motor.in2, forward ? LOW : HIGH);
  analogWrite(motor.en, speed);
}

//pass the name of motor u want to stop
void StopMotor(const Motor& motor) {
  analogWrite(motor.en, 0);
  digitalWrite(motor.in1, LOW);
  digitalWrite(motor.in2, LOW);
}



void MoveStraight(bool forward,float distance)
{
  ResetEncoders();
  long neededPulsesForDistance=distance/((3.14*4.2)/PPR);
  while(true)
  {
    noInterrupts();
    long leftCount = leftEncoderCount;
    long rightCount = rightEncoderCount;
    interrupts();
    if(abs(leftCount)+abs(rightCount)>=2*neededPulsesForDistance) break;
    StraightPID(forward);
    delay(20);
  }

  StopMotor(LMotor);
  StopMotor(RMotor);

}

void Rotate(bool right)
{
  // left lowest PWM 46 right 42  after som tries right is is stronger than left approximitly by 3
  ResetEncoders();
  while (true) {
    noInterrupts();
    long leftCount = leftEncoderCount;
    long rightCount = rightEncoderCount;
    interrupts();
    long  error = leftCount - rightCount;
    int leftPWM  = baseSpeed - Kp_S * error;
    int rightPWM = baseSpeed + Kp_S * error;
    leftPWM  = constrain(leftPWM,  0, 255);
    rightPWM = constrain(rightPWM, 0, 255);
    if(right)
    {
      SetMotor(LMotor, leftPWM,true);     // left forward
      SetMotor(RMotor, rightPWM,false);    // right backward
    }
    else
    {
      SetMotor(LMotor, leftPWM,false);    
      SetMotor(RMotor, rightPWM,true);   
    }

    if ((abs(leftCount)+abs(rightCount))/2.0 >= .46*PPR) break;
    delay(10); 
  }
  StopMotor(LMotor);
  StopMotor(RMotor);

}

// Reset encoder counters safely
void ResetEncoders() {
  noInterrupts();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  interrupts();
}


void StraightPID(bool forward)  
{
  noInterrupts();
  long leftCount=leftEncoderCount;
  long rightCount=rightEncoderCount;
  interrupts();
  long error;
if(forward)
  error = leftCount - rightCount;
else
  error = rightCount - leftCount;


  int leftPWM  = baseSpeed - Kp_S * error;
  int rightPWM = baseSpeed + Kp_S * error;
  leftPWM  = constrain(leftPWM,  0, 255);
  rightPWM = constrain(rightPWM, 0, 255);
  SetMotor(LMotor,leftPWM,forward);
  SetMotor(RMotor,rightPWM,forward);
  
}



void StopMotorsAndResetPIDs()
{
//stop motors
  StopMotor(LMotor);
  StopMotor(RMotor);

//reset wall follower PID
  controlSignal_W = 0; 
  previousTime_W = 0;
  previousError_W = 0;
  currentTime_W = 0; 
  deltaTime_W = 0; 
  errorValue_W = 0; 
  errorPropotional_W = 0; 
  errorIntegral_W = 0;
  errorDerivative_W = 0; 

  rightEncoderCount=0;
  leftEncoderCount=0;

}

//follow the right wall
// if wall at Front and no wall at right rotate right 
// if wall at Front and wall at right rotate left 
// if no wall at Front and no wall at right and no wall at left  spin around for 2 sec
void Test()
{
  while(leftDistance<6000||rightDistance<6000)
  {
    UpdateLaserMesures();
    ResetEncoders();
    while (leftDistance>80) {
      UpdateLaserMesures();
      noInterrupts();
      long leftCount = leftEncoderCount;
      long rightCount = rightEncoderCount;
      interrupts();
      long  error = (65 - rightDistance)*.1;
      int leftPWM  = baseSpeed - Kp_S * error;
      int rightPWM = baseSpeed + Kp_S * error;
      leftPWM  = constrain(leftPWM,  0, 255);
      rightPWM = constrain(rightPWM, 0, 255);
      SetMotor(LMotor,leftPWM -2, true);
      SetMotor(RMotor,rightPWM +3 , true);

      //delay(10); 
    }
    StopMotor(LMotor);
    StopMotor(RMotor);
    delay(500); 

    if(rightDistance>120)
      Rotate(true);
    else
      Rotate(false);
    delay(500); 
  }
  
    StopMotor(LMotor);
    StopMotor(RMotor);
}






//nonFunctional

//motor speed calculater
void motorsSpeedCalculater()
{
  noInterrupts();
  int startEncoderCount=rightEncoderCount;
  int startEncoderCountl=leftEncoderCount;
  interrupts();
  delay(500);
  noInterrupts();
  int endEncoderCount=rightEncoderCount;
  int endEncoderCountl=leftEncoderCount;
  interrupts();
  Serial.println("right : ");
  Serial.println((endEncoderCount-startEncoderCount)/.5);
  Serial.println("left");
  Serial.println((endEncoderCountl-startEncoderCountl)/.5);

}

//encoders Debuger
void EncodersCountDebuger()
{
  noInterrupts();
  long rightCount=rightEncoderCount;
  long leftCount=leftEncoderCount;
  interrupts();
  Serial.print("left encoder pulses: ");
  Serial.println(leftCount);
  Serial.print("rigth encoder pulses: ");
  Serial.println(rightCount);
}

//laser reading Debuger
void LaserDistanceDebuger()
{
  UpdateLaserMesures();
  Serial.print("left Distance  ");
  Serial.println(leftDistance);
  Serial.print("rigth distance: ");
  Serial.println(rightDistance);
}













// not used just a ref

void RightWallOffsetBasedPID()
{


  //Determining the elapsed time
  currentTime_W = micros(); //current time
  deltaTime_W = (currentTime_W - previousTime_W) / 1000000.0; //time difference in seconds  
  previousTime_W = currentTime_W; //save the current time for the next iteration to get the time difference


//pid calculations 
  errorValue_W = rightWallDesiredOffset-currentRightDistance; //Current position - target position (or setpoint)
  errorPropotional_W = kp_W * (errorValue_W) ;  //propotional term
  errorIntegral_W    =   ki_W * (errorIntegral_W + (errorValue_W * deltaTime_W)); //integral term 
  errorDerivative_W  = kd_W * ((errorValue_W - previousError_W) / deltaTime_W); // derivative term
  controlSignal_W = errorPropotional_W + errorIntegral_W + errorDerivative_W;
  previousError_W = errorValue_W; //save the error for the next iteration to get the difference

  Serial.println(controlSignal_W);

}


void DriveMotorByPID(const Motor& motor,float CS, float EV)
{
  int speed = (int)fabs(CS); //PWM values cannot be negative and have to be integers
  if (speed > 255) 
  {
    speed = 255; 
  }
  SetMotor(motor,speed,true);
}

void FollowRightWall()
{
// forward movement while no wall at the front , the checking for wall and decision making if exist will be haneled at the loop Void
  //left motor will move at a constant speed and the right one will be adjusted using the PID depending on how far is the right wall 
    RightWallOffsetBasedPID();
    SetMotor(LMotor,baseSpeed,true);
  if(controlSignal_W>0)
  {
    DriveMotorByPID(RMotor,baseSpeed + controlSignal_W,errorValue_W);
  }
  else
  {
    DriveMotorByPID(RMotor,baseSpeed-1 ,errorValue_W);
  }
}

void WallInFront()
{
  wallInFront=true;
}



void CenteringPID()
{
    UpdateLaserMesures();
    Input=(rightDistance-leftDistance)/10.0;
    centerPID.Compute();
    float bias=0;
    int RPWM=constrain(baseSpeed +Output-bias,0,255);
    int LPWM=constrain(baseSpeed -Output+bias,0,255);
    SetMotor(RMotor, RPWM, true);
    SetMotor(LMotor, LPWM, true);
}

void FollowWallPID(bool right)
{
    UpdateLaserMesures();
    if(right)
      InputWall=(rightDistance)/10.0;
    else
      InputWall=(leftDistance-38)/10.0;

    wallFollowerPID.Compute();
    float bias=0;
    int RPWM=constrain(baseSpeed -OutputWall-bias,0,255);
    int LPWM=constrain(baseSpeed +OutputWall+bias,0,255);
    SetMotor(RMotor, RPWM, true);
    SetMotor(LMotor, LPWM, true);
}


void MakeItStraight()
{
    noInterrupts();
    long leftCount = leftEncoderCount;
    long rightCount = rightEncoderCount;
    interrupts();


    if(leftCount>rightCount)
    {
      int neededPulses=leftCount-rightCount;
      ResetEncoders();
      long rightCount=0;
      while(rightCount<(neededPulses)/2)
      {
        SetMotor(RMotor, baseSpeed, true);
        noInterrupts();
        rightCount = rightEncoderCount;
        interrupts();
      }

    }
    else if(rightCount>leftCount)
    {
      int neededPulses=rightCount-leftCount;
      ResetEncoders();
      long leftCount=0;
      while(leftCount<(neededPulses)/2)
      {
        SetMotor(LMotor, baseSpeed, true);
        noInterrupts();
        leftCount = leftEncoderCount;
        interrupts();
      }

    }
    


}



void FollowWall(bool right)
{
  if(right)
  {
      //الحق الحيط شمال

  }



}




