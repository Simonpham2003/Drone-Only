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
// typedef struct struct_msg_Sent
// {
//   int Sent_PotAngle;
//   int RollAngle;
//   int PitchAngle;
//   int YawGyro;
// } struct_msg_Sent;

typedef struct DataPackage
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
  float PRoll1;
} DataPackage;
// Declare the structure
// struct_msg_Receive Receive_Data;

// struct_msg_Sent Sent_Data;
DataPackage Received_Data;
// Variable for espnow communication
esp_now_peer_info_t peerInfo;

// Serial
unsigned long time_prev_serial = 0;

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
void setup()
{
  Serial.begin(115200);
  espnow_initialize();
  Serial.println("Success");
  
}

void loop()
{

  // Data sent over espnow
  

  

  // esp_now_send(broadcastAddress, (uint8_t *)&Sent_Data, sizeof(Sent_Data));
    // Data Acquisition 
  
  
  delay(10);
  esp_now_register_recv_cb(OnDataReceive);
  
  
}

// ******************************************
// Function definition
// ******************************************
// void SerialDataWrite()
// {
//   Serial.print(micros() / 1000);
//   // Serial.print("\t");
//   // Serial.print(Receive_Data.Receive_PotValue);
//   Serial.print("\t");
//   Serial.print(Sent_Data.Sent_PotAngle);
//   Serial.println();
// }

// ******************************************
void OnDataReceive(const uint8_t *mac, const uint8_t *incomingData, int len)
{
  // debugging serial
  
  // You must copy the incoming data to the local variables
  memcpy(&Received_Data, incomingData, sizeof(Received_Data));
  Serial.print(Received_Data.Sent_PotAngle);
  Serial.print(",");
  Serial.print(Received_Data.RollRate);
  Serial.print(",");
  Serial.print(Received_Data.PitchRate);
  Serial.print(",");
  Serial.print(Received_Data.YawRate);
  Serial.print(",");
  Serial.print(Received_Data.DesiredRoll);
  Serial.print(",");
  Serial.print(Received_Data.DesiredPitch);
  Serial.print(",");
  Serial.print(Received_Data.DesiredYaw);
  Serial.print(",");
  // Serial.print(Received_Data.PRoll1);
  // Serial.print(",");
  Serial.print(Received_Data.PIDRoll);
  Serial.print(",");
  Serial.print(Received_Data.PIDPitch);
  Serial.print(",");
  Serial.print(Received_Data.PIDYaw);
  Serial.print(",");
  Serial.print(Received_Data.throttle1);
  Serial.print(",");
  Serial.print(Received_Data.throttle2);
  Serial.print(",");
  Serial.print(Received_Data.throttle3);
  Serial.print(",");
  Serial.print(Received_Data.throttle4);
  Serial.print(",");
  Serial.println(Received_Data.Sent_Battery);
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