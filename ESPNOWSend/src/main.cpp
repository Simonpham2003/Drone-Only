/*
Two-way communication for espnow
You need to know:
- The MAC address of the other board
- The data that you are sending
- no more than 250 bytes (approx. 62 float number)
*/

//PID first then PRY. Ex: PR 3.1 = Proportional and Roll

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <ESP32Servo.h>

float alpha = 0.1;  // Smoothing factor (0.0 - 1.0)
float filteredPot = 0;
float filteredRoll = 0;
float filteredPitch = 0;
float filteredYaw = 0;

int potPin = 33;
int potRoll = 32;
int potPitch = 35;
int potYaw = 34;

int motorCmd = 1000;
int rollCmd = 0;
int pitchCmd = 0;
int yawCmd = 0;

float KpYaw = 1.0, KiYaw = 0.1, KdYaw = 0.01;
float KpPitch = 0.0, KiPitch = 0.0, KdPitch = 0.0;
float KpRoll = 0.0, KiRoll = 0.00, KdRoll = 0.0;
// ******************************************
// Variable declaration
// ******************************************
// Insert the MAC address of the other board
uint8_t broadcastAddress[] = {0xE8, 0x6B, 0xEA, 0xD4, 0x3A, 0xC0};

// Define the incoming data, RECEIVED into this board
// typedef struct struct_msg_Receive
// {
//   int Receive_PotValue;
// } struct_msg_Receive;

// Define the outgoing data, SENT out from this board
typedef struct struct_msg_Sent
{
  int Sent_PotAngle;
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
} struct_msg_Sent;

// typedef struct DataPackage
// {
//   int Sent_PotAngle;
//   int Sent_Battery;
//   float AnglePitch;
//   float AngleRoll;
//   float YawRate;
//   float throttle1;
//   float throttle2;
//   float throttle3;
//   float throttle4;
//   float DesiredPitch;
//   float DesiredRoll;
//   float DesiredYaw;
// } DataPackage;
// Declare the structure
// struct_msg_Receive Receive_Data;

struct_msg_Sent Sent_Data;
// DataPackage Received_Data;
// Variable for espnow communication
esp_now_peer_info_t peerInfo;

// Serial
unsigned long time_prev_serial = 0;

// ******************************************
// Function declaration
// ******************************************

// void OnDataReceive(const uint8_t *mac, const uint8_t *incomingData, int len);
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
float floatMap(float, float, float, float, float);
void espnow_initialize();

void parsePIDInput(String input){
  if(input.length() < 4)
  {
    return;
  }
  char type = input.charAt(0);  // P, I, or D
  char axis = input.charAt(1);  // R, P, or Y
  float value = input.substring(3).toFloat();  // skip space

  if (type == 'P') {
    if (axis == 'R') KpRoll = value;
    else if (axis == 'P') KpPitch = value;
    else if (axis == 'Y') KpYaw = value;
  } 
  else if (type == 'I') {
    if (axis == 'R') KiRoll = value;
    else if (axis == 'P') KiPitch = value;
    else if (axis == 'Y') KiYaw = value;
  } 
  else if (type == 'D') {
    if (axis == 'R') KdRoll = value;
    else if (axis == 'P') KdPitch = value;
    else if (axis == 'Y') KdYaw = value;
  } 
  else {
    
    return;
  }
  Sent_Data.PYaw = KpYaw;
  Sent_Data.IYaw = KiYaw;
  Sent_Data.DYaw = KdYaw;
  Sent_Data.PPitch = KpPitch;
  Sent_Data.IPitch = KiPitch;
  Sent_Data.DPitch = KdPitch;
  Sent_Data.PRoll = KpRoll;
  Sent_Data.IRoll = KiRoll;
  Sent_Data.DRoll = KdRoll;

  Serial.println("New Parameter Updated");
}

void parseCommand(String input) {
  input.trim();   // remove whitespace/newline
  if (input.length() == 0) return;

  int spaceIndex = input.indexOf(' ');
  if (spaceIndex == -1) return;  // invalid command

  String cmd = input.substring(0, spaceIndex);
  float value = input.substring(spaceIndex + 1).toFloat();

  if (cmd.equalsIgnoreCase("motor")) {
    motorCmd = constrain((int)value, 1000, 2000);
  } else if (cmd.equalsIgnoreCase("roll")) {
    rollCmd = (int)value;  // e.g. -45 to +45
  } else if (cmd.equalsIgnoreCase("pitch")) {
    pitchCmd = (int)value;
  } else if (cmd.equalsIgnoreCase("yaw")) {
    yawCmd = (int)value;
  } else {
    Serial.println("Unknown command");
    return;
  }

  Serial.print("Updated "); Serial.print(cmd); Serial.print(" = "); Serial.println(value);
}
// ******************************************
// void setup
// ******************************************
void setup()
{
  Serial.begin(115200);
  espnow_initialize();
  Sent_Data.PYaw = KpYaw;
  Sent_Data.IYaw = KiYaw;
  Sent_Data.DYaw = KdYaw;
  Sent_Data.PPitch = KpPitch;
  Sent_Data.IPitch = KiPitch;
  Sent_Data.DPitch = KdPitch;
  Sent_Data.PRoll = KpRoll;
  Sent_Data.IRoll = KiRoll;
  Sent_Data.DRoll = KdRoll;
  Serial.println("PID first then PRY. Ex: PR 3.1");
  
}

void loop()
{

  // Data sent over espnow

  // filteredPot = alpha * PotValue + (1 - alpha) * filteredPot;
  // filteredRoll = alpha * RollValue + (1 - alpha) * filteredRoll;
  // filteredPitch = alpha * PitchValue + (1 - alpha) * filteredPitch;
  // filteredYaw = alpha * YawValue + (1 - alpha) * filteredYaw;
  
  // filteredPot = map(filteredPot, 0, 4095, 1000, 1900);
  // filteredRoll = map(filteredRoll, 0, 4095, 0, 45);
  // filteredPitch = map(filteredPitch, 0, 4095, 0, 45);
  // filteredYaw = map(filteredYaw, 0, 4095, 0, 45);

  // Sent_Data.Sent_PotAngle = (int)filteredPot;
  // Sent_Data.RollAngle = (int)filteredRoll;
  // Sent_Data.PitchAngle = (int)filteredPitch;
  // Sent_Data.YawGyro = (int)filteredYaw;

  
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    // Try PID tuning first
    if (input.length() >= 4 && 
        (input.charAt(0) == 'P' || input.charAt(0) == 'I' || input.charAt(0) == 'D')) {
      parsePIDInput(input);
    }
    // Otherwise treat it as motor/PRY command
    else {
      parseCommand(input);
    }
  }

  Sent_Data.Sent_PotAngle = motorCmd;
  Sent_Data.RollAngle = rollCmd;
  Sent_Data.PitchAngle = pitchCmd;
  Sent_Data.YawGyro = yawCmd;


  esp_now_send(broadcastAddress, (uint8_t *)&Sent_Data, sizeof(Sent_Data));
    // Data Acquisition 
  
  
  delay(10);
  // esp_now_register_recv_cb(OnDataReceive);
  
  
  
}

// ******************************************
// Function definition
// ******************************************
void SerialDataWrite()
{
  Serial.print(micros() / 1000);
  // Serial.print("\t");
  // Serial.print(Receive_Data.Receive_PotValue);
  Serial.print("\t");
  Serial.print(Sent_Data.Sent_PotAngle);
  Serial.println();
}

// ******************************************
// void OnDataReceive(const uint8_t *mac, const uint8_t *incomingData, int len)
// {
//   // debugging serial
  
//   // You must copy the incoming data to the local variables
//   memcpy(&Received_Data, incomingData, sizeof(Received_Data));
//   Serial.print("Speed: ");
//   Serial.print(Received_Data.Sent_PotAngle);
//   Serial.print("  Angle Roll: ");
//   Serial.print(Received_Data.AngleRoll);
//   Serial.print("  Angle Pitch: ");
//   Serial.print(Received_Data.AnglePitch);
//   Serial.print("  Yaw Rate: ");
//   Serial.print(Received_Data.YawRate);
//   Serial.print("  TarRoll: ");
//   Serial.print(Received_Data.DesiredRoll);
//   Serial.print("  TarPitch: ");
//   Serial.print(Received_Data.DesiredPitch);
//   Serial.print("  TarYaw: ");
//   Serial.print(Received_Data.DesiredYaw);
//   Serial.print("  M1: ");
//   Serial.print(Received_Data.throttle1);
//   Serial.print("  M2: ");
//   Serial.print(Received_Data.throttle2);
//   Serial.print("  M3: ");
//   Serial.print(Received_Data.throttle3);
//   Serial.print("  M4: ");
//   Serial.print(Received_Data.throttle4);
//   Serial.print("  Battery: ");
//   Serial.print(Received_Data.Sent_Battery);
//   Serial.println("%");
// }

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
  // esp_now_register_recv_cb(OnDataReceive);
  esp_now_register_send_cb(OnDataSent);

  // Register peer
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  // Add peer
  if (esp_now_add_peer(&peerInfo) != ESP_OK)
  {
    Serial.println("Failed to add peer");
    return;
  }
}

