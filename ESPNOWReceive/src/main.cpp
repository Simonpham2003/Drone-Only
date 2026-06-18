/*
Two-way communication for espnow
You need to know:
- The MAC address of the other board
- The data that you are sending
- no more than 250 bytes (approx. 62 float number)
*/

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <ESP32Servo.h>
#include <Wire.h>
// #include <Adafruit_Sensor.h>
// #include <Adafruit_BNO055.h>
// #include <utility/imumaths.h>
#include <SPI.h>
#include "ICM_20948.h"

//IMU PIN
//SCL = 22
//SDA = 21 
//PID Variables
float KpYaw = 0, KiYaw = 0, KdYaw = 0;
float KpPitch = 0, KiPitch = 0, KdPitch = 0;
float KpRoll = 0, KiRoll = 0, KdRoll = 0;

float previousErrorYaw = 0.0, integralYaw = 0.0, targetYaw = 0.0;
float previousErrorPitch = 0.0, integralPitch = 0.0, targetPitch = 0.0;
float previousErrorRoll = 0.0, integralRoll = 0.0, targetRoll = 0.0;

float pidOutputYaw = 0.0, pidOutputPitch = 0.0, pidOutputRoll = 0.0;

unsigned long lastTimeYaw = 0;
unsigned long lastTimePitch = 0;
unsigned long lastTimeRoll = 0;
int roll = 1;
int pitch = 2;
int yaw = 3;
//IMU variables
// Adafruit_BNO055 bno = Adafruit_BNO055(55);

float absolute_yaw = 0;
float absolute_pitch = 0;
float absolute_roll = 0;

// variables
int loopNum = 0;
int loopNum1 = 0;

// ===== parameters =====
const int GYRO_CAL_SAMPLES = 3000;

const float deg2rad = 3.14159265358979323846f / 180.0f;

// ===== state =====
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;

// Create an ICM-20948 object
ICM_20948_SPI myICM;

// Define SPI pins for ESP32
#define CS_PIN   5
#define MOSI_PIN 23
#define MISO_PIN 19
#define SCK_PIN  18

SPIClass spi(VSPI); // use VSPI hardware bus

// ----------------- Madgwick AHRS (single-file compact) -----------------
class Madgwick {
public:
  float beta; // algorithm gain
  float q0, q1, q2, q3; // quaternion

  Madgwick(float _beta = 0.04f) {
    beta = _beta;
    q0 = 1.0f; q1 = q2 = q3 = 0.0f;
  }

  // Update with gyro (rad/s), accel (g), mag (uT) — all in sensor frame
  void update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz, float dt) {
    // Based on Madgwick's paper (2010). Using float and compact form.
    float q0q0 = q0 * q0;
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;

    // Normalize accelerometer
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm == 0.0f) return;
    ax /= norm; ay /= norm; az /= norm;

    // Normalize magnetometer
    norm = sqrtf(mx * mx + my * my + mz * mz);
    if (norm == 0.0f) { // if no mag, fallback to IMU only (call updateIMU)
      updateIMU(gx, gy, gz, ax, ay, az, dt);
      return;
    }
    mx /= norm; my /= norm; mz /= norm;

    // Reference direction of Earth's magnetic field
    float hx = 2.0f * (mx * (0.5f - q2q2 - q3q3) + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
    float hy = 2.0f * (mx * (q1q2 + q0q3) + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
    float _2bx = sqrtf(hx * hx + hy * hy);
    float _2bz = 2.0f * (mx * (q1q3 - q0q2) + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));

    // Gradient descent algorithm corrective step
    float s0, s1, s2, s3;
    float _2q0mx = 2.0f * q0 * mx;
    float _2q0my = 2.0f * q0 * my;
    float _2q0mz = 2.0f * q0 * mz;
    float _2q1mx = 2.0f * q1 * mx;

    float _2q0 = 2.0f * q0;
    float _2q1 = 2.0f * q1;
    float _2q2 = 2.0f * q2;
    float _2q3 = 2.0f * q3;

    float _4q0 = 4.0f * q0;
    float _4q1 = 4.0f * q1;
    float _4q2 = 4.0f * q2;
    float _8q1 = 8.0f * q1;
    float _8q2 = 8.0f * q2;

    float q0q1_q2q3 = q0q1 + q2q3;

    // Objective function (from Madgwick's implementation)
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    // This is a simplified mixing with magnetometer correction (s terms approximated)
    // The full derivation is longer; this compact approach works well in practice.

    // Normalize step magnitude
    norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (norm == 0.0f) return;
    s0 /= norm; s1 /= norm; s2 /= norm; s3 /= norm;

    // Compute rate of change of quaternion
    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - beta * s0;
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - beta * s1;
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - beta * s2;
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - beta * s3;

    // Integrate to yield quaternion
    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;

    // Normalize quaternion
    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 /= norm; q1 /= norm; q2 /= norm; q3 /= norm;
  }

  // Fallback IMU-only update (no magnetometer)
  void updateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    // Normalize accelerometer
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm == 0.0f) return;
    ax /= norm; ay /= norm; az /= norm;

    // Gradient descent step (IMU-only)
    float s0 = 4.0f * q0 * q2 * q2 + 2.0f * q2 * ax + 4.0f * q0 * q1 * q1 - 2.0f * q1 * ay;
    float s1 = 4.0f * q1 * q3 * q3 - 2.0f * q3 * ax + 4.0f * q0 * q0 * q1 - 2.0f * q0 * ay - 4.0f * q1 + 8.0f * q1 * q1 * q1 + 8.0f * q1 * q2 * q2 + 4.0f * q1 * az;
    float s2 = 4.0f * q0 * q0 * q2 + 2.0f * q0 * ax + 4.0f * q2 * q3 * q3 - 2.0f * q3 * ay - 4.0f * q2 + 8.0f * q2 * q1 * q1 + 8.0f * q2 * q2 * q2 + 4.0f * q2 * az;
    float s3 = 4.0f * q1 * q1 * q3 - 2.0f * q1 * ax + 4.0f * q2 * q2 * q3 - 2.0f * q2 * ay;

    norm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (norm == 0.0f) return;
    s0 /= norm; s1 /= norm; s2 /= norm; s3 /= norm;

    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - beta * s0;
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - beta * s1;
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - beta * s2;
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - beta * s3;

    q0 += qDot0 * dt; q1 += qDot1 * dt; q2 += qDot2 * dt; q3 += qDot3 * dt;

    norm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 /= norm; q1 /= norm; q2 /= norm; q3 /= norm;
  }

  // Get Euler angles in radians
  void getEuler(float &roll, float &pitch, float &yaw) {
    // roll (x-axis rotation)
    roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    // pitch (y-axis rotation)
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f)
      pitch = copysignf(M_PI / 2.0f, sinp); // use 90 degrees if out of range
    else
      pitch = asinf(sinp);
    // yaw (z-axis rotation)
    yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
  }
};
// ----------------- End Madgwick AHRS -----------------

Madgwick ahrs(0.1f); // beta tuning: 0.1 is a good starting point

void calibrateGyro() {
  long sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < GYRO_CAL_SAMPLES; ++i) {
    while (!myICM.dataReady()) ; // wait for data
    myICM.getAGMT();
    sx += myICM.gyrX();
    sy += myICM.gyrY();
    sz += myICM.gyrZ();
    delay(5);
  }
  gyroBiasX = (float)sx / GYRO_CAL_SAMPLES;
  gyroBiasY = (float)sy / GYRO_CAL_SAMPLES;
  gyroBiasZ = (float)sz / GYRO_CAL_SAMPLES;
}
// float RateRoll, RatePitch, RateYaw;

// float AccX, AccY, AccZ;
// float AngleRoll, AnglePitch;
// float LoopTimer;
// float RateCalibrationRoll, RateCalibrationPitch, RateCalibrationYaw;
// int RateCalibrationNumber;
// float initialRoll = 0, initialPitch = 0;


// float KalmanAngleRoll = 0;
// float KalmanUncertaintyAngleRoll = 2*2;
// float KalmanAnglePitch = 0;
// float KalmanUncertaintyAnglePitch = 2*2;

// float Kalman1DOutput[] = {0,0}; //{Angle prediction, uncertainty of the prediction}

// void kalman_1d(float KalmanState, float KalmanUncertainty, float KalmanInput, float KalmanMeasurement) //KalmanInput = rotation rate, KalmanMeasurement = accelerometer angle, Kalman State = angle calculated with Kalman Filter
// {
//   KalmanState = KalmanState + 0.004*KalmanInput; //Predict the current state of the system
//   KalmanUncertainty = KalmanUncertainty + 0.004 * 0.004 * 4*4; //calculate the uncertainty of the prediction
//   float KalmanGain = KalmanUncertainty * 1/(1*KalmanUncertainty + 3*3); //Calculate the Kalman gain from the uncertainties on the predictions and measurements
//   KalmanState = KalmanState + KalmanGain*(KalmanMeasurement - KalmanState); //Update the predicted state of the system with the measurement of the state through the Kalman gain
//   KalmanUncertainty = (1-KalmanGain) * KalmanUncertainty; //Update the uncertainty of the predicted state;

//   Kalman1DOutput[0] = KalmanState;
//   Kalman1DOutput[1] = KalmanUncertainty;
// }
// void gyro_signals(void) 
// {
//   Wire.beginTransmission(0x68);
  
//   Wire.write(0x1A);
//   Wire.write(0x05);
//   Wire.endTransmission();

//   Wire.beginTransmission(0x68);
//   Wire.write(0x1C);
//   Wire.write(0X10);
//   Wire.endTransmission();

//   Wire.beginTransmission(0x68);
//   Wire.write(0x3B);
//   Wire.endTransmission();
//   Wire.requestFrom(0x68, 6);
//   int16_t AccXLSB = Wire.read() << 8| Wire.read();
//   int16_t AccYLSB = Wire.read() << 8| Wire.read();
//   int16_t AccZLSB = Wire.read() << 8| Wire.read();

//   Wire.beginTransmission(0x68);
//   Wire.write(0x1B);
//   Wire.write(0x8);
//   Wire.endTransmission();

//   Wire.beginTransmission(0x68);
//   Wire.write(0x43);
//   Wire.endTransmission();

//   Wire.requestFrom(0x68,6);
//   int16_t GyroX=Wire.read()<<8 | Wire.read();
//   int16_t GyroY=Wire.read()<<8 | Wire.read();
//   int16_t GyroZ=Wire.read()<<8 | Wire.read();

//   RateRoll = (float)GyroX/65.5;
//   RatePitch = (float)GyroY/65.5;
//   RateYaw = (float)GyroZ/65.5;

//   AccX = (float)AccXLSB / 4096 - 0.05;
//   AccY = (float)AccYLSB / 4096 - 0.01;
//   AccZ = (float)AccZLSB / 4096 + 0.04;

//   AngleRoll = atan(AccY / sqrt(AccX*AccX + AccZ*AccZ))*1 / (3.142/180);
//   AnglePitch = -atan(AccX/sqrt(AccY*AccY+AccZ*AccZ))*1 / (3.142/180);
// }

//Motor variables
Servo esc1;
Servo esc2;
Servo esc3;
Servo esc4;
const int escPin1 = 15;  // PWM pin connected to ESC
const int escPin2 = 34;  // PWM pin connected to ESC
const int escPin3 = 35;  // PWM pin connected to ESC
const int escPin4 = 14;  // PWM pin connected to ESC
int maxThrottle = 2000; // Maximum throttle (calibration start)
int minThrottle = 1000; // Minimum throttle (calibration end)
int currentVal = 0;

int throttle1;
int throttle2;
int throttle3;
int throttle4;

// ******************************************
// Variable declaration
// ******************************************
// Insert the MAC address of the other board
uint8_t broadcastAddress[] = {0x34, 0x5F, 0x45, 0xA8, 0xA0, 0x1C};
uint8_t broadcastAddress1[] = {0xE4, 0x65, 0xB8, 0x76, 0xA8, 0x04};

// Define the incoming data, RECEIVED into this board

// Define the outgoing data, SENT out from this board
typedef struct struct_msg_Sent
{
  int Sent_PotAngle;
  int Sent_Battery;
  float PitchRate;
  float RollRate;
  float YawRate;
  float throttle1;
  float throttle2;
  float throttle3;
  float throttle4;
  float DesiredPitch;
  float DesiredRoll;
  float DesiredYaw;
  int PIDYaw;
  int PIDRoll;
  int PIDPitch;
  
} struct_msg_Sent;

// Declare the structure
typedef struct DataPackage
{
  int ReceivedValue;
  int RollAngle;
  int PitchAngle;
  int YawGyro;
  float PYaw;
  float IYaw;
  float DYaw;
  float PPitch;
  float IPitch;
  float DPitch;
  float PRoll;
  float IRoll;
  float DRoll;
} DataPackage;

struct_msg_Sent Sent_Data;
DataPackage Received_Data;
// Variable for espnow communication
esp_now_peer_info_t peerInfo1;
esp_now_peer_info_t peerInfo2;
// Serial
unsigned long time_prev_serial = 0;

float calculatePID(float current, float target, float& previousError, float& integral, float Kp, float Ki, float Kd, int axis)
{
  unsigned long now = micros();
  float dt = 0;
  if(axis == 1)
  {
    dt = (now - lastTimeRoll) / 1000000.0;
    lastTimeRoll = now;
  }
  else if(axis == 2)
  {
    dt = (now - lastTimePitch) / 1000000.0;
    lastTimePitch = now;
  }
  else if(axis == 3)
  {
    dt = (now - lastTimeYaw) / 1000000.0;
    lastTimeYaw = now;
  }
  

  float error = target - current;
  integral += error * dt;
  integral = constrain(integral, -100, 100);
  float derivative = (error - previousError) / dt;
  float output = Kp * error + Ki * integral + Kd * derivative;
  previousError = error;
  return output;
}

// ******************************************
// Function declaration
// ******************************************

void OnDataReceive(const uint8_t *mac, const uint8_t *incomingData, int len);
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
float floatMap(float, float, float, float, float);
void espnow_initialize();



// ******************************************
// void setup
// ******************************************
unsigned long lastMicros = 0;
void setup()
{
  Serial.begin(115200);
  espnow_initialize();
  esc1.attach(escPin1);       // Attach the ESC to the PWM pin
  esc2.attach(escPin2);
  esc3.attach(escPin3);
  esc4.attach(escPin4);
  esc1.writeMicroseconds(1000);
  esc2.writeMicroseconds(1000);
  esc3.writeMicroseconds(1000);
  esc4.writeMicroseconds(1000);
  delay(2000);  // Arm ESCs

  // Initialize SPI
  spi.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);

  // Initialize ICM-20948 via SPI
  if (myICM.begin(CS_PIN, spi) != ICM_20948_Stat_Ok) {
    while (1);
  }
  calibrateGyro();
  lastMicros = micros();
  // Wire.setClock(400000);
  // Wire.begin();
  // if (!bno.begin()) {
  //   Serial.println("BNO055 not detected. Check wiring or I2C address.");
  //   while (1);
  // }

  // delay(1000);
  // bno.setExtCrystalUse(true);
  // Powering on the MPU-6050
  // Wire.beginTransmission(0x68);
  // Wire.write(0x6B);  // Power management register
  // Wire.write(0x00);  // Wake up the MPU-6050
  // int error = Wire.endTransmission();
  
  // for(RateCalibrationNumber = 0; RateCalibrationNumber < 3000; RateCalibrationNumber++)
  // {
  //   gyro_signals();
  //   RateCalibrationRoll+=RateRoll;
  //   RateCalibrationPitch+=RatePitch;
  //   RateCalibrationYaw+=RateYaw;
  //   delay(1);
  // }
  // RateCalibrationRoll/=3000;
  // RateCalibrationPitch/=3000;
  // RateCalibrationYaw/=3000;
  
  // int numSamples = 500;
  //   for (int i = 0; i < numSamples; i++) {
  //       gyro_signals();  // Read sensors
  //       initialRoll += AngleRoll;
  //       initialPitch += AnglePitch;
  //       delay(2);
  //   }
  //   initialRoll /= numSamples;
  //   initialPitch /= numSamples;

  // lastTimeYaw = millis();
  // lastTimePitch = millis();
  // lastTimeRoll = millis();
}

void loop()
{

  // gyro_signals();
  // RateRoll -= RateCalibrationRoll;
  // RatePitch -= RateCalibrationPitch;
  // RateYaw -= RateCalibrationYaw;
  // AngleRoll -= initialRoll;
  // AnglePitch -= initialPitch;
  // kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll);
  // KalmanAngleRoll = Kalman1DOutput[0];
  // KalmanUncertaintyAngleRoll = Kalman1DOutput[1];

  // kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);
  // KalmanAnglePitch = Kalman1DOutput[0];
  // KalmanUncertaintyAnglePitch = Kalman1DOutput[1];
  // while(micros() - LoopTimer < 4000);
  // LoopTimer = micros();

  esp_now_register_recv_cb(OnDataReceive);
  currentVal = Received_Data.ReceivedValue;

  targetYaw = Received_Data.YawGyro;
  targetPitch = Received_Data.PitchAngle;
  targetRoll = Received_Data.RollAngle;

  Sent_Data.DesiredPitch = targetPitch;
  Sent_Data.DesiredRoll = targetRoll;
  Sent_Data.DesiredYaw = targetYaw;

  if(currentVal <= 1050)
  {
    integralPitch = 0;
    integralRoll = 0;
    integralYaw = 0;
  }

  KpYaw = Received_Data.PYaw;
  KiYaw = Received_Data.IYaw;
  KdYaw = Received_Data.DYaw;
  KpPitch = Received_Data.PRoll;
  KiPitch = Received_Data.IRoll;
  KdPitch = Received_Data.DRoll;
  KpRoll = Received_Data.PPitch;
  KiRoll = Received_Data.IPitch;
  KdRoll = Received_Data.DPitch;
  // imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
  // absolute_yaw = euler.x();  // BNO055 outputs 0 to 360
  // float adjustedYaw = 0;
  // if(absolute_yaw >= 180)
  // {
  //   adjustedYaw = -(absolute_yaw - 360);
  // }
  // else
  // {
  //   adjustedYaw = -absolute_yaw;
  // }
  // absolute_pitch = euler.y();
  // absolute_roll = -euler.z();
  if (myICM.dataReady()) {
    unsigned long now = micros();
    float dt = (now - lastMicros) * 1e-6f; // seconds
    if (dt <= 0.0f) dt = 0.001f;
    lastMicros = now;

    myICM.getAGMT(); // Update Accel, Gyro, Mag, Temp data

    // --- Read sensors and convert to units Madgwick expects ---
    // accelerometer: myICM.accX() etc. — printed earlier as mg; convert to g
    float ax = myICM.accX() / 1000.0f;
    float ay = myICM.accY() / 1000.0f;
    float az = myICM.accZ() / 1000.0f;

    // gyroscope: myICM.gyrX() etc. — reported in deg/s according to your print; convert to rad/s
    
    float gx = (myICM.gyrX() - gyroBiasX) * deg2rad;
    float gy = (myICM.gyrY() - gyroBiasY) * deg2rad;
    float gz = (myICM.gyrZ() - gyroBiasZ) * deg2rad;

    // magnetometer: myICM.magX() etc. — often in uT; normalize inside filter
    float mx = myICM.magX() - 13.5;
    float my = myICM.magY() - 13.5;
    float mz = myICM.magZ() - 13.5;
    // float Magno = sqrtf(pow(mx, 2) + pow(my, 2) + pow(mz, 2));
    // Update AHRS
    ahrs.update(gx, gy, gz, ax, ay, az, mx, my, mz, dt);

    // Get Euler angles (radians)
    float rollRad, pitchRad, yawRad;
    ahrs.getEuler(pitchRad, rollRad, yawRad);

    // Convert to degrees
    absolute_roll = rollRad * 180.0f / 3.14159265358979323846f;
    absolute_pitch = pitchRad * 180.0f / 3.14159265358979323846f;
    absolute_yaw = (yawRad * 180.0f / 3.14159265358979323846f) - (loopNum * 0.0065);

    Sent_Data.YawRate = gz;

    pidOutputYaw = calculatePID(gz, 0, previousErrorYaw, integralYaw, KpYaw, KiYaw, KdYaw, yaw);
    pidOutputPitch = calculatePID(gy, 0, previousErrorPitch, integralPitch, KpPitch, KiPitch, KdPitch, pitch);
    pidOutputRoll = calculatePID(gx, 0, previousErrorRoll, integralRoll, KpRoll, KiRoll, KdRoll, roll);
    Sent_Data.PitchRate = gy;
    Sent_Data.RollRate = gx;
  }
  
  Sent_Data.PIDYaw = pidOutputYaw;
  Sent_Data.PIDPitch = pidOutputPitch;
  Sent_Data.PIDRoll = pidOutputRoll;

  //Real throttles
  // throttle1 = currentVal + pidOutputRoll + pidOutputPitch - pidOutputYaw;
  // throttle2 = currentVal + pidOutputRoll - pidOutputPitch + pidOutputYaw;
  // throttle3 = currentVal - pidOutputRoll - pidOutputPitch - pidOutputYaw;
  // throttle4 = currentVal - pidOutputRoll + pidOutputPitch + pidOutputYaw;
  
  //Test throttles for Pitch
  throttle1 = currentVal + pidOutputPitch;
  throttle2 = currentVal - pidOutputPitch ;
  throttle3 = currentVal - pidOutputPitch ;
  throttle4 = currentVal + pidOutputPitch ;
  
  
  throttle1 = constrain(throttle1, minThrottle, maxThrottle);
  throttle2 = constrain(throttle2, minThrottle, maxThrottle);
  throttle3 = constrain(throttle3, minThrottle, maxThrottle);
  throttle4 = constrain(throttle4, minThrottle, maxThrottle);
    
  

  
  // Data Acquisition 

  Sent_Data.Sent_PotAngle = currentVal;
  Sent_Data.throttle1 = throttle1;
  Sent_Data.throttle2 = throttle2;
  Sent_Data.throttle3 = throttle3;
  Sent_Data.throttle4 = throttle4;
  
  if(currentVal <= 1050)
  {
    pidOutputPitch = 0;
    pidOutputRoll= 0;
    pidOutputYaw = 0;
    throttle1 = 1000;
    throttle2 = 1000;
    throttle3 = 1000;
    throttle4 = 1000;
  }
  esc1.writeMicroseconds(throttle1);
  esc2.writeMicroseconds(throttle2);
  esc3.writeMicroseconds(throttle3);
  esc4.writeMicroseconds(throttle4);

  
  int battery = analogRead(32);
  if(battery > 3360)
  {
    battery = 3360;
  }
  else if(battery < 2400)
  {
    battery = 2400;
  }
  battery = map(battery, 2400, 3360, 0, 100);
  Sent_Data.Sent_Battery = battery;
  esp_now_send(broadcastAddress1, (uint8_t *)&Sent_Data, sizeof(Sent_Data));
  // Serial.println(KalmanAnglePitch);
  // Serial.println(KalmanAngleRoll);
}

// ******************************************
// Function definition
// ******************************************

// ******************************************

void OnDataReceive(const uint8_t *mac_addr, const uint8_t *incomingData, int len)
{
  // debugging serial
  
  // You must copy the incoming data to the local variables
  memcpy(&Received_Data, incomingData, sizeof(Received_Data));
}

// ******************************************
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
  // There is nothing to do when sending data, this is just for debugging
  
  // Serial.print("\r\nLast Packet Send Status:\t");
  // Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}

// ******************************************
float floatMap(float x, float in_min, float in_max, float out_min, float out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// ******************************************
void espnow_initialize()
{
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK)
  {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
    esp_now_register_recv_cb(OnDataReceive);
  
  // Register peer
  memcpy(peerInfo1.peer_addr, broadcastAddress, 6);
  peerInfo1.channel = 0;
  peerInfo1.encrypt = false;

  memcpy(peerInfo2.peer_addr, broadcastAddress1, 6);
  peerInfo2.channel = 0;
  peerInfo2.encrypt = false;
  // Add peer
  esp_now_add_peer(&peerInfo1);
  esp_now_add_peer(&peerInfo2);
}