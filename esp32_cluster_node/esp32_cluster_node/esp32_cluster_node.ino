#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include "DFRobot_C4001.h"
#include "HUSKYLENS.h"
#include <time.h>
#include <sys/time.h>

// ================= NETWORK & CLUSTER CONFIG =================
const char* ssid = "BigBros";
const char* password = "Password";
const char* server_ip = "10.150.177.250"; // Central Computer IP
const int udp_port = 5005;

const char* CLUSTER_ID = "ESP32_NODE_02"; // Unique per ESP32 board

// ================= PIN DEFINITIONS =================
#define THERMAL_SDA 6
#define THERMAL_SCL 7
#define RADAR_SDA 42   // Hardware presence interrupt pin
#define RADAR_SCL 41   // Hardware presence interrupt pin
#define HUSKY_RX 20       // Connect to HuskyLens TX
#define HUSKY_TX 19       // Connect to HuskyLens RX

WiFiUDP udp;
Adafruit_MLX90640 mlx;
DFRobot_C4001_I2C radar(&Wire1, 0x2A); 
HUSKYLENS huskylens;
HardwareSerial HuskySerial(2);

float mlxFrame[32 * 24]; 

void setup() {
  Serial.begin(115200);

  // --- 1. Initialize Bus 1 for MLX90640 ---
  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  Wire.setClock(400000); 

  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    Serial.println("MLX90640 not found on Bus 1!");
  } else {
    mlx.setMode(MLX90640_CHESS);
    mlx.setResolution(MLX90640_ADC_18BIT);
    mlx.setRefreshRate(MLX90640_4_HZ);
  }

  // --- 2. Initialize Bus 2 for C4001 Radar ---
  Wire1.begin(RADAR_SDA, RADAR_SCL);
  Wire1.setClock(400000);

  while (!radar.begin()) {
    Serial.println("C4001 Radar not found on Bus 2, retrying...");
    delay(1000);
  }
  
  // Set radar to exist Mode
  radar.setSensorMode(eExitMode);

  // Configure detection range: min 30cm, max 1000cm, trig 1000cm
  if(radar.setDetectionRange(30, 1000, 1000)){
    Serial.println("set detection range successfully!");
  }
  
  // Configure trigger sensitivity to 1
  if(radar.setTrigSensitivity(1)){
    Serial.println("set trig sensitivity successfully!");
  }

  // Configure keep sensitivity to 2
  if(radar.setKeepSensitivity(2)){
    Serial.println("set keep sensitivity successfully!");
  }
  
  // Configure trigger delay (100 * 0.01s = 1s) and keep timeout (4 * 0.5s = 2s)
  if(radar.setDelay(100, 4)){
    Serial.println("set delay successfully!");
  }

  // --- 3. Initialize HuskyLens ---
  HuskySerial.begin(9600, SERIAL_8N1, HUSKY_RX, HUSKY_TX);
  huskylens.begin(HuskySerial);

  // --- 4. Connect Wi-Fi & Sync Time ---
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected to Wi-Fi!");

  Serial.print("Syncing time with NTP");
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  
  time_t now = time(nullptr);
  // Wait until the time is valid (past year 1970)
  while (now < 24 * 3600) { 
    delay(500);
    Serial.print(".");
    now = time(nullptr);
  }
  Serial.println("\nTime synchronized. Streaming UDP...");
}

void loop() {
  // Get current UNIX timestamp with millisecond precision
  struct timeval tv;
  gettimeofday(&tv, NULL);
  unsigned long long timestamp_ms = (unsigned long long)(tv.tv_sec) * 1000 + (unsigned long long)(tv.tv_usec) / 1000;
  
  // Convert 64-bit int to string safely for JSON
  char ts_str[24];
  snprintf(ts_str, sizeof(ts_str), "%llu", timestamp_ms);

  // Determine whether the object is moving using existence mode
  bool presence = radar.motionDetection();

  if (!presence) {
    String sleepPayload = "{\"cluster_id\":\"" + String(CLUSTER_ID) + 
                          "\",\"packet_unix_timestamp_ms\":" + String(ts_str) + 
                          ",\"awake\":false,\"mmwave\":{\"motion\":false,\"targets\":0,\"range\":0.0,\"energy\":0}}";
    udp.beginPacket(server_ip, udp_port);
    udp.print(sleepPayload);
    udp.endPacket();
    delay(500); 
    return;
  }

  // Fallback metrics for Speed Mode dependencies when using Exist Mode
  uint8_t targetCount = presence ? 1 : 0;
  float targetRange = 0.0; 
  uint32_t targetEnergy = presence ? 100 : 0; 

  int status = mlx.getFrame(mlxFrame);

  int huskyCount = 0;
  String huskyBoxesJson = "[";
  if (huskylens.request()) {
    huskyCount = huskylens.count();
    bool firstBox = true;
    while (huskylens.available()) {
      HUSKYLENSResult result = huskylens.read();
      if (!firstBox) huskyBoxesJson += ",";
      huskyBoxesJson += "{\"x\":" + String(result.xCenter) + 
                        ",\"y\":" + String(result.yCenter) + 
                        ",\"w\":" + String(result.width) + 
                        ",\"h\":" + String(result.height) + 
                        ",\"id\":" + String(result.ID) + "}";
      firstBox = false;
    }
  }
  huskyBoxesJson += "]";

  String payload;
  payload.reserve(4800);
  payload = "{\"cluster_id\":\"" + String(CLUSTER_ID) + "\",";
  payload += "\"packet_unix_timestamp_ms\":" + String(ts_str) + ",";
  payload += "\"awake\":true,";
  payload += "\"mmwave\":{\"motion\":true,\"targets\":" + String(targetCount) + 
             ",\"range\":" + String(targetRange, 2) + 
             ",\"energy\":" + String(targetEnergy) + "},";
  payload += "\"husky\":{\"count\":" + String(huskyCount) + ",\"boxes\":" + huskyBoxesJson + "},";
  payload += "\"thermal\":[";
  if (status == 0) {
    for (int i = 0; i < 768; i++) {
      float val = mlxFrame[i];
      if (isnan(val) || isinf(val)) val = 22.0; 
      payload += String(val, 1);
      if (i < 767) payload += ",";
    }
  }
  payload += "]}";

  udp.beginPacket(server_ip, udp_port);
  udp.write((const uint8_t*)payload.c_str(), payload.length());
  udp.endPacket();

  delay(200); 
}