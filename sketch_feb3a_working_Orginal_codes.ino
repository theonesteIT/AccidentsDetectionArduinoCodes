#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <MPU9250_asukiaaa.h>
#include <TinyGPSPlus.h>

/* ================= WIFI ================= */
const char* AP_SSID   = "ESP32_CAR";
const char* AP_PASS   = "12345678";

const char* WIFI_SSID = "Airtel_4G_SMARTBOX_01FC";
const char* WIFI_PASS = "E3EF0C20077";

const char* SERVER_URL = "http://192.168.1.185:3000/accident";
const char* PLATE_NUMBER = "RAB123C";

WebServer server(80);

/* ================= MPU ================= */
MPU9250_asukiaaa mpu;

/* ================= GPS ================= */
#define GPS_RX 18
#define GPS_TX 19
HardwareSerial gpsSerial(2);
TinyGPSPlus gps;

/* ================= L298N ================= */
#define IN1 25
#define IN2 26
#define IN3 27
#define IN4 14
#define ENA 33
#define ENB 32

/* ================= PWM ================= */
#define PWM_FREQ 5000
#define PWM_RES 8
#define PWM_CH_A 0
#define PWM_CH_B 1

/* ================= THRESHOLDS ================= */
#define ACC_THRESHOLD 4.0
#define TILT_THRESHOLD 60.0

/* ================= VARIABLES ================= */
float ax, ay, az, roll, pitch;
bool accidentDetected = false;
bool dataSent = false;
int speedValue = 150;

/* ================= MOTOR STOP ================= */
void stopCar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  ledcWrite(PWM_CH_A, 0);
  ledcWrite(PWM_CH_B, 0);
  Serial.println("⛔ CAR STOPPED");
}

/* ================= WIFI CONNECT ================= */
void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.print("📶 Connecting to WiFi");
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 20) {
    delay(500);
    Serial.print(".");
    retry++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi CONNECTED");
    Serial.print("IP Address : ");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI       : ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
  } else {
    Serial.println("\n❌ WiFi CONNECTION FAILED");
  }
}

/* ================= SERIAL DISPLAY ================= */
void printSerialStatus() {
  Serial.println("\n================ ESP32 STATUS ================");

  Serial.println("📶 WIFI");
  Serial.println(WiFi.status() == WL_CONNECTED ? "CONNECTED ✅" : "DISCONNECTED ❌");

  Serial.println("\n🧭 MPU9250");
  Serial.printf("AX: %.2f | AY: %.2f | AZ: %.2f\n", ax, ay, az);
  Serial.printf("ROLL: %.2f | PITCH: %.2f\n", roll, pitch);

  Serial.println("\n📍 GPS");
  if (gps.location.isValid()) {
    Serial.printf("Lat: %.6f | Lng: %.6f\n",
                  gps.location.lat(), gps.location.lng());
    Serial.print("Satellites: ");
    Serial.println(gps.satellites.value());
  } else {
    Serial.println("Waiting for GPS fix...");
  }

  Serial.println("\n🚗 VEHICLE");
  Serial.print("Speed PWM : ");
  Serial.println(speedValue);
  Serial.print("Accident  : ");
  Serial.println(accidentDetected ? "YES 🚨" : "NO ✅");
  Serial.print("Data Sent : ");
  Serial.println(dataSent ? "YES 📡" : "NO ⏳");

  Serial.println("==============================================");
}

/* ================= SEND TO NODE ================= */
void sendToNode(double lat, double lng) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("❌ Cannot send data — WiFi disconnected");
    return;
  }

  HTTPClient http;
  http.begin(SERVER_URL);
  http.addHeader("Content-Type", "application/json");

  String json =
    "{"
    "\"plate_number\":\"" + String(PLATE_NUMBER) + "\","
    "\"status\":\"ACCIDENT\","
    "\"latitude\":" + String(lat, 6) + ","
    "\"longitude\":" + String(lng, 6) + ","
    "\"ax\":" + String(ax, 2) + ","
    "\"ay\":" + String(ay, 2) + ","
    "\"az\":" + String(az, 2) + ","
    "\"roll\":" + String(roll, 2) + ","
    "\"pitch\":" + String(pitch, 2) +
    "}";

  Serial.println("\n📡 Sending accident + sensor data...");
  Serial.println(json);

  int httpCode = http.POST(json);

  if (httpCode > 0) {
    Serial.print("✅ Server Response Code: ");
    Serial.println(httpCode);
    Serial.println(http.getString());
  } else {
    Serial.print("❌ HTTP Error: ");
    Serial.println(http.errorToString(httpCode));
  }

  http.end();
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA, PWM_CH_A);
  ledcAttachPin(ENB, PWM_CH_B);

  ledcWrite(PWM_CH_A, speedValue);
  ledcWrite(PWM_CH_B, speedValue);

  stopCar();

  Wire.begin(21, 22);
  mpu.setWire(&Wire);
  mpu.beginAccel();
  mpu.beginGyro();

  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  connectWiFi();

  Serial.println("🚀 SYSTEM READY");
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
}

/* ================= LOOP ================= */
void loop() {
  connectWiFi();

  mpu.accelUpdate();
  ax = mpu.accelX();
  ay = mpu.accelY();
  az = mpu.accelZ();

  roll  = atan2(ay, az) * 180 / PI;
  pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180 / PI;

  if (!accidentDetected &&
      (abs(ax) > ACC_THRESHOLD ||
       abs(ay) > ACC_THRESHOLD ||
       abs(az) > ACC_THRESHOLD ||
       abs(roll) > TILT_THRESHOLD ||
       abs(pitch) > TILT_THRESHOLD)) {

    accidentDetected = true;
    stopCar();
    Serial.println("\n🚨🚨🚨 ACCIDENT DETECTED 🚨🚨🚨");
  }

  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  if (accidentDetected && gps.location.isValid() && !dataSent) {
    sendToNode(gps.location.lat(), gps.location.lng());
    dataSent = true;
  }

  printSerialStatus();
  delay(1000);
}
