#include <WiFi.h>
#include <WiFiClient.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include "DFRobot_C4001.h"
#include "HUSKYLENS.h"

// ================= NETWORK & CLUSTER CONFIG =================
const char* ssid = "BigBros";
const char* password = "Password";
const char* server_ip = "10.150.177.250"; // Central Computer IP
const uint16_t server_port = 8021;
const char* cluster_key = "CLUSTER-1"

const char* CLUSTER_ID = "ESP32_NODE_02"; // Unique per ESP32 board

// ================= PIN DEFINITIONS =================
#define THERMAL_SDA 6
#define THERMAL_SCL 7
#define RADAR_SDA 42   // Hardware presence interrupt pin
#define RADAR_SCL 41   // Hardware presence interrupt pin
#define HUSKY_RX 20       // Connect to HuskyLens TX
#define HUSKY_TX 19       // Connect to HuskyLens RX

WiFiClient httpClient;
Adafruit_MLX90640 mlx;
DFRobot_C4001_I2C radar(&Wire1, 0x2A); 
HUSKYLENS huskylens;
HardwareSerial HuskySerial(2);

float mlxFrame[32 * 24]; 
bool sendTelemetry(const String& payload) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("HTTP: Wi-Fi disconnected.");
    return false;
  }

  // Connect to the backend using TCP.
  if (!httpClient.connect(server_ip, server_port)) {
    Serial.println("HTTP: Could not connect to backend.");
    httpClient.stop();
    return false;
  }

  // Send an HTTP POST request with a JSON body.
  httpClient.println("POST /telemetry HTTP/1.1");
  httpClient.print("Host: ");
  httpClient.println(server_ip);
  httpClient.println("Content-Type: application/json");
  httpClient.println("Accept: application/json");
  httpClient.print("Content-Length: ");
  httpClient.println(payload.length());
  httpClient.println("Connection: close");
  httpClient.println("X-Cluster-Key: ");
  httpClient.println(cluster_key);
  httpClient.println();

  httpClient.print(payload);

  // Read the HTTP status line.
  unsigned long start = millis();

  while (!httpClient.available() &&
         httpClient.connected() &&
         millis() - start < 5000) {
    delay(10);
  }

  if (!httpClient.available()) {
    Serial.println("HTTP: No response from backend.");
    httpClient.stop();
    return false;
  }

  String statusLine = httpClient.readStringUntil('\n');
  statusLine.trim();

  Serial.print("HTTP response: ");
  Serial.println(statusLine);

  // Read the remaining response headers.
  while (httpClient.connected() || httpClient.available()) {
    if (httpClient.available()) {
      String line = httpClient.readStringUntil('\n');

      if (line == "\r" || line.length() == 0) {
        break;
      }
    } else {
      delay(1);
    }
  }

  httpClient.stop();

  // The endpoint should return HTTP 201 when a reading is accepted.
  return statusLine.startsWith("HTTP/1.1 201") ||
         statusLine.startsWith("HTTP/1.0 201");
}

String getCapturedAt() {
  // Temporary fixed timestamp for initial validation.
  // Replace this with unix time stamp converion
  return "2026-10-26T12:00:00.000Z";
}

String buildTelemetryPayload(
    bool awake,
    bool motion,
    uint8_t targetCount,
    float targetRangeMeters,
    uint32_t targetEnergy,
    int huskyCount,
    const String& huskyBoxesJson,
    const float* thermalValues,
    bool thermalValid
) {
  String payload;
  payload.reserve(6000);

  payload = "{";
  payload += "\"cluster_id\":\"" + String(CLUSTER_ID) + "\",";
  payload += "\"captured_at\":\"" + getCapturedAt() + "\",";
  payload += "\"awake\":";
  payload += awake ? "true" : "false";

  if (awake) {
    payload += ",\"readings\":{";

    // mmWave reading.
    payload += "\"mmwave\":{";
    payload += "\"motion\":";
    payload += motion ? "true" : "false";
    payload += ",\"targets\":" + String(targetCount);
    payload += ",\"range_m\":" + String(targetRangeMeters, 2);
    payload += ",\"energy\":" + String(targetEnergy);
    payload += "}";

    // HuskyLens reading.
    payload += ",\"husky\":{";
    payload += "\"count\":" + String(huskyCount);
    payload += ",\"boxes\":" + huskyBoxesJson;
    payload += "}";

    // Include thermal only when a valid frame was obtained.
    if (thermalValid) {
      payload += ",\"thermal\":{";
      payload += "\"width\":32,";
      payload += "\"height\":24,";
      payload += "\"unit\":\"celsius\",";
      payload += "\"values\":[";

      for (int i = 0; i < 768; i++) {
        float value = thermalValues[i];

        if (isnan(value) || isinf(value)) {
          value = 22.0f;
        }

        payload += String(value, 1);

        if (i < 767) {
          payload += ",";
        }
      }

      payload += "]}";
    }

    payload += "}";
  }

  payload += "}";
  return payload;
}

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

  // Connect Wi-Fi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected! Sending HTTP telemetry.");

  Serial.print("ESP32 IP address: ");
  Serial.println(WiFi.localIP());

  Serial.print("Backend IP address: ");
  Serial.println(server_ip);

  Serial.print("Backend TCP port: ");
  Serial.println(server_port);
}

void loop() {
  // Determine whether an object is present.
  bool presence = radar.motionDetection();

  // If the cluster is asleep, send a minimal telemetry update.
  if (!presence) {
    String payload = buildTelemetryPayload(
      false,  // awake
      false,  // motion
      0,      // target count
      0.0f,   // target range in meters
      0,      // target energy
      0,      // HuskyLens count
      "[]",   // HuskyLens boxes
      nullptr,
      false   // thermal frame valid
    );

    sendTelemetry(payload);

    delay(500);
    return;
  }

  // Fallback values for the radar's existence mode.
  uint8_t targetCount = 1;
  float targetRangeMeters = 0.0f;
  uint32_t targetEnergy = 100;

  // Capture a thermal frame.
  int status = mlx.getFrame(mlxFrame);
  bool thermalValid = (status == 0);

  // Collect HuskyLens results.
  int huskyCount = 0;
  String huskyBoxesJson = "[";

  if (huskylens.request()) {
    bool firstBox = true;

    while (huskylens.available()) {
      HUSKYLENSResult result = huskylens.read();

      if (!firstBox) {
        huskyBoxesJson += ",";
      }

      huskyBoxesJson += "{\"x\":" + String(result.xCenter);
      huskyBoxesJson += ",\"y\":" + String(result.yCenter);
      huskyBoxesJson += ",\"w\":" + String(result.width);
      huskyBoxesJson += ",\"h\":" + String(result.height);
      huskyBoxesJson += ",\"id\":" + String(result.ID) + "}";

      firstBox = false;
      huskyCount++;
    }
  }

  huskyBoxesJson += "]";

  // Build the backend-compatible JSON body.
  String payload = buildTelemetryPayload(
    true,                // awake
    presence,            // motion
    targetCount,
    targetRangeMeters,
    targetEnergy,
    huskyCount,
    huskyBoxesJson,
    mlxFrame,
    thermalValid
  );

  // Transmit the telemetry over HTTP.
  bool success = sendTelemetry(payload);

  if (success) {
    Serial.println("Telemetry accepted by backend.");
  } else {
    Serial.println("Telemetry transmission failed.");
  }

  delay(200);
}