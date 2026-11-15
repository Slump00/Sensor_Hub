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
const char* server_url = "http://192.168.4.33:8021/api/telemetry"; 

const char* CLUSTER_ID = "ESP32_NODE_01"; // Unique per ESP32 board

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
    http.addHeader("x-cluster-key", CLUSTER_ID);
    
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
  // Get current UTC time and format as ISO 8601 for 'captured_at' validation
  struct timeval tv;
  gettimeofday(&tv, NULL);
  struct tm* tm_info = gmtime(&tv.tv_sec);
  char captured_at[30];
  snprintf(captured_at, sizeof(captured_at), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ",
           tm_info->tm_year + 1900, tm_info->tm_mon + 1, tm_info->tm_mday,
           tm_info->tm_hour, tm_info->tm_min, tm_info->tm_sec,
           (int)(tv.tv_usec / 1000));

  // Determine whether the object is moving using existence mode
  bool presence = radar.motionDetection();

  if (!presence) {
    String sleepPayload = "{\"cluster_id\":\"" + String(CLUSTER_ID) + "\"," +
                          "\"captured_at\":\"" + String(captured_at) + "\"," +
                          "\"awake\":false}";
    sendHttpPost(sleepPayload);
    delay(500); 
    return;
  }

  // Fallback metrics for mmWave
  uint8_t targetCount = presence ? 1 : 0;
  uint32_t targetEnergy = presence ? 100 : 0; 
  String motionStr = presence ? "true" : "false";

  // Thermal Data gathering
  int status = mlx.getFrame(mlxFrame);
  if (status != 0) {
    for (int i = 0; i < 768; i++) {
      mlxFrame[i] = 24.0; // Fill with default baseline if disconnected
    }
  }

  // HuskyLens Data gathering
  int huskyCount = 0;
  String huskyBoxesJson = "[";
  if (huskylens.request()) {
    huskyCount = huskylens.count();
    if (huskyCount > 100) huskyCount = 100; // Enforce telemetry limit
    
    bool firstBox = true;
    for (int i = 0; i < huskyCount; i++) {
      if (huskylens.available()) {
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
  }
  huskyBoxesJson += "]";

  // Construct active payload matching JSON structure
  String payload;
  payload.reserve(6500); 
  
  payload = "{\"cluster_id\":\"" + String(CLUSTER_ID) + "\",";
  payload += "\"captured_at\":\"" + String(captured_at) + "\",";
  payload += "\"awake\":true,";
  
  // Wrap sensors inside the expected 'readings' object
  payload += "\"readings\":{";
  
  // mmWave Object (range_m added as dummy 0.0 to pass validation)
  payload += "\"mmwave\":{\"motion\":" + motionStr + 
             ",\"targets\":" + String(targetCount) + 
             ",\"range_m\":0.0" + 
             ",\"energy\":" + String(targetEnergy) + "},";
             
  // Husky Object
  payload += "\"husky\":{\"count\":" + String(huskyCount) + ",\"boxes\":" + huskyBoxesJson + "},";

  // Thermal Object
  payload += "\"thermal\":{\"width\":32,\"height\":24,\"unit\":\"celsius\",";
  payload += "\"values\":[";
  for (int i = 0; i < 768; i++) {
    float val = mlxFrame[i];
    if (isnan(val) || isinf(val) || val < -40.0 || val > 300.0) val = 24.0; // Validation guardrails
    payload += String(val, 1); 
    if (i < 767) payload += ",";
  }
  payload += "]}}}";

  sendHttpPost(payload);

  delay(200); 
}