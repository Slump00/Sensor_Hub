#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include "DFRobot_C4001.h"
#include "HUSKYLENS.h"
#include <time.h>
#include <sys/time.h>

// ================= NETWORK & CLUSTER CONFIG =================
const char* ssid = "Kelm Family";
const char* password = "Owendog1";
const char* server_url = "http://192.168.4.33:8021/api/telemetry"; // Ensure endpoint path is correct

const char* CLUSTER_ID = "ESP32_NODE_01"; // Unique per ESP32 board

// Static JSON string for poses and profiles to save dynamic memory
const String STATIC_PROFILES = "\"pose\":{\"x_offset\":-3.9753,\"y_offset\":-1.9959,\"z_offset\":3.0357,\"yaw_deg\":52.393,\"pitch_deg\":-42.844,\"mlx_fov_h\":99.0,\"husky_fov_h\":60.0},"
                               "\"sensor_poses\":{\"thermal\":{\"x_offset\":-3.9753,\"y_offset\":-1.9959,\"z_offset\":3.0357,\"yaw_deg\":47.491,\"pitch_deg\":-37.098},\"mmwave\":{\"x_offset\":-3.9753,\"y_offset\":-1.9959,\"z_offset\":3.0357,\"yaw_deg\":52.393,\"pitch_deg\":-42.844},\"husky\":{\"x_offset\":-3.9753,\"y_offset\":-1.9959,\"z_offset\":3.0357,\"yaw_deg\":37.801,\"pitch_deg\":-34.511}},"
                               "\"sensor_profiles\":{\"thermal\":{\"width\":32,\"height\":24,\"hfov\":99.0,\"range_m\":3.5,\"hz\":8.0,\"profile\":\"measured\",\"model\":\"MLX90640 thermal array\",\"vfov\":82.57514112677462},\"mmwave\":{\"hfov\":180.0,\"range_m\":2.4,\"hz\":10.0,\"profile\":\"measured\",\"model\":\"DFRobot Gravity C4001 SEN0610\"},\"husky\":{\"width\":320,\"height\":240,\"hfov\":60.0,\"range_m\":9.0,\"hz\":2.0,\"profile\":\"measured\",\"model\":\"HuskyLens\",\"vfov\":46.82644889274108}},";

// ================= PIN DEFINITIONS =================
#define THERMAL_SDA 6
#define THERMAL_SCL 7
#define RADAR_SDA 42   // Hardware presence interrupt pin
#define RADAR_SCL 41   // Hardware presence interrupt pin
#define HUSKY_RX 20    // Connect to HuskyLens TX
#define HUSKY_TX 19    // Connect to HuskyLens RX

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
  Serial.println("\nTime synchronized. Streaming HTTP...");
}

void sendHttpPost(const String& payload) {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin(server_url);
    http.addHeader("Content-Type", "application/json");
    
    int httpResponseCode = http.POST(payload);
    
    if (httpResponseCode <= 0) {
      Serial.print("HTTP Error: ");
      Serial.println(http.errorToString(httpResponseCode));
    }
    http.end();
  } else {
    Serial.println("WiFi Disconnected. Cannot send data.");
  }
}

void loop() {
  // Get current UNIX timestamp with millisecond precision
  struct timeval tv;
  gettimeofday(&tv, NULL);
  unsigned long long timestamp_ms = (unsigned long long)(tv.tv_sec) * 1000 + (unsigned long long)(tv.tv_usec) / 1000;
  
  char ts_str[24];
  snprintf(ts_str, sizeof(ts_str), "%llu", timestamp_ms);

  // Determine whether the object is moving using existence mode
  bool presence = radar.motionDetection();

  if (!presence) {
    String sleepPayload = "{\"cluster_id\":\"" + String(CLUSTER_ID) + "\"," +
                          "\"awake\":false," +
                          "\"packet_unix_timestamp_ms\":" + String(ts_str) + "," +
                          STATIC_PROFILES + 
                          "\"thermal\":{\"width\":32,\"height\":24,\"ambient_c\":24.0,\"min_c\":0.0,\"max_c\":0.0,\"average_c\":0.0,\"pixels_c\":[]}," +
                          "\"husky\":{\"width\":320,\"height\":240,\"count\":0,\"boxes\":[]}," +
                          "\"mmwave\":{\"presence\":false,\"motion\":false,\"targets\":0,\"energy\":0}}";
    sendHttpPost(sleepPayload);
    delay(500); 
    return;
  }

  // Fallback metrics for mmWave
  uint8_t targetCount = presence ? 1 : 0;
  uint32_t targetEnergy = presence ? 100 : 0; 
  String motionStr = presence ? "true" : "false";

  // Thermal Data gathering and metric calculations
  int status = mlx.getFrame(mlxFrame);
  float min_c = 999.0;
  float max_c = -999.0;
  float sum_c = 0.0;
  
  if (status == 0) {
    for (int i = 0; i < 768; i++) {
      float val = mlxFrame[i];
      if (isnan(val) || isinf(val)) {
        val = 24.0; // Default ambient baseline
        mlxFrame[i] = val;
      }
      if (val < min_c) min_c = val;
      if (val > max_c) max_c = val;
      sum_c += val;
    }
  } else {
    min_c = 24.0;
    max_c = 24.0;
  }
  float avg_c = (status == 0) ? (sum_c / 768.0) : 24.0;

  // HuskyLens Data gathering
  int huskyCount = 0;
  String huskyBoxesJson = "[";
  if (huskylens.request()) {
    huskyCount = huskylens.count();
    bool firstBox = true;
    while (huskylens.available()) {
      HUSKYLENSResult result = huskylens.read();
      if (!firstBox) huskyBoxesJson += ",";
      huskyBoxesJson += "{\"xCenter\":" + String(result.xCenter) + 
                        ",\"yCenter\":" + String(result.yCenter) + 
                        ",\"width\":" + String(result.width) + 
                        ",\"height\":" + String(result.height) + 
                        ",\"ID\":" + String(result.ID) + "}";
      firstBox = false;
    }
  }
  huskyBoxesJson += "]";

  // Construct active payload matching JSON structure
  String payload;
  payload.reserve(6500); 
  
  payload = "{\"cluster_id\":\"" + String(CLUSTER_ID) + "\",";
  payload += "\"awake\":true,";
  payload += "\"packet_unix_timestamp_ms\":" + String(ts_str) + ",";
  payload += STATIC_PROFILES;
  
  // Thermal Object
  payload += "\"thermal\":{\"width\":32,\"height\":24,\"ambient_c\":24.0,";
  payload += "\"min_c\":" + String(min_c, 2) + ",\"max_c\":" + String(max_c, 2) + ",\"average_c\":" + String(avg_c, 2) + ",";
  payload += "\"pixels_c\":[";
  if (status == 0) {
    for (int i = 0; i < 768; i++) {
      payload += String(mlxFrame[i], 1); // single decimal matching reference data
      if (i < 767) payload += ",";
    }
  }
  payload += "]},";
  
  // Husky Object
  payload += "\"husky\":{\"width\":320,\"height\":240,\"count\":" + String(huskyCount) + ",\"boxes\":" + huskyBoxesJson + "},";
  
  // mmWave Object
  payload += "\"mmwave\":{\"presence\":true,\"motion\":" + motionStr + 
             ",\"targets\":" + String(targetCount) + 
             ",\"energy\":" + String(targetEnergy) + "}}";

  sendHttpPost(payload);

  delay(200); 
}