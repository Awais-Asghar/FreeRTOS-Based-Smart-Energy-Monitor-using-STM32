#include <Arduino.h>
#include <WiFi.h>
#include <FirebaseESP32.h>

// ================= WIFI =================
// Put your own values here. Never share or upload this file with real secrets.
#define WIFI_SSID     "YOUR_WIFI_NAME"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// ================= FIREBASE =================
#define DATABASE_URL    "https://power-monitoring-and-billing-default-rtdb.firebaseio.com/"
#define DATABASE_SECRET "YOUR_NEW_FIREBASE_DATABASE_SECRET"

// ================= FIREBASE OBJECTS =================
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ================= ENERGY PARAMETERS =================
float vrms = 0.0;
float irms = 0.0;
float power = 0.0;        // estimated real power in watts
float energy_kWh = 0.0;
float bill = 0.0;

// Assumed power factor. This is an estimate, not a measurement.
float powerFactor = 0.9;
float costPerUnit = 6.5;  // rupees per kWh

unsigned long lastCalcTime = 0;

// ================= RTOS =================
SemaphoreHandle_t dataMutex;

// ================= UART PARSER =================
// Expected packet: <VRMS=229.85,IRMS=0.4123>
bool parsePacket(const String &pkt)
{
  int v = pkt.indexOf("VRMS=");
  int i = pkt.indexOf("IRMS=");
  int comma = pkt.indexOf(',');
  int end = pkt.indexOf('>');

  // Reject damaged or incomplete packets
  if (v < 0 || i < 0 || comma < 0 || end < 0) return false;
  if (!(v < comma && comma < i && i < end)) return false;

  float v_val = pkt.substring(v + 5, comma).toFloat();
  float i_val = pkt.substring(i + 5, end).toFloat();

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  vrms = v_val;
  irms = i_val;
  xSemaphoreGive(dataMutex);

  return true;
}

// ================= ENERGY CALC =================
void calculateEnergy()
{
  unsigned long now = millis();
  if (lastCalcTime == 0) {
    lastCalcTime = now;
    return;
  }

  float dt = (now - lastCalcTime) / 3600000.0;   // elapsed time in hours
  lastCalcTime = now;

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  power = vrms * irms * powerFactor;
  energy_kWh += power * dt / 1000.0;
  bill = energy_kWh * costPerUnit;
  xSemaphoreGive(dataMutex);
}

// ================= SERIAL PRINT =================
void printToSerial()
{
  xSemaphoreTake(dataMutex, portMAX_DELAY);

  Serial.println("===== ENERGY MONITOR =====");
  Serial.printf("Voltage   : %.2f V\n", vrms);
  Serial.printf("Current   : %.4f A\n", irms);
  Serial.printf("Power     : %.2f W\n", power);
  Serial.printf("Energy    : %.6f kWh\n", energy_kWh);
  Serial.printf("Bill      : Rs %.2f\n", bill);
  Serial.println("==========================\n");

  xSemaphoreGive(dataMutex);
}

// ================= FIREBASE UPLOAD =================
void uploadToCloud()
{
  FirebaseJson json;

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  json.set("voltage_V_x100", (int)(vrms * 100));
  json.set("current_mA", (int)(irms * 1000));
  json.set("power_W_x10", (int)(power * 10));
  json.set("energy_Wh", (int)(energy_kWh * 1000));
  json.set("bill_x100", (int)(bill * 100));
  xSemaphoreGive(dataMutex);

  if (Firebase.setJSON(fbdo, "/energy_meter/live", json)) {
    Serial.println("Firebase upload OK");
  } else {
    Serial.println(fbdo.errorReason());
  }
}

// ================= TASKS =================

// UART receive task (core 1)
void uartTask(void *pv)
{
  String rx = "";

  for (;;) {
    while (Serial1.available()) {
      char c = Serial1.read();
      if (c == '<') rx = "";          // start of a new packet
      rx += c;
      if (rx.length() > 64) rx = "";  // protect against runaway garbage
      if (c == '>') {
        parsePacket(rx);
        rx = "";
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// Energy calculation task (core 1)
void energyTask(void *pv)
{
  for (;;) {
    calculateEnergy();
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

// Cloud task (core 0), so slow network calls never block UART parsing
void cloudTask(void *pv)
{
  for (;;) {
    uploadToCloud();
    printToSerial();
    vTaskDelay(5000 / portTICK_PERIOD_MS);
  }
}

// ================= SETUP =================
void setup()
{
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, 16, 17);   // RX = 16, TX = 17

  dataMutex = xSemaphoreCreateMutex();

  // WiFi
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected");

  // Firebase
  config.database_url = DATABASE_URL;
  config.signer.tokens.legacy_token = DATABASE_SECRET;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  // Task creation: function, name, stack, parameter, priority, handle, core
  xTaskCreatePinnedToCore(uartTask,   "UART Task",   4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(energyTask, "Energy Task", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(cloudTask,  "Cloud Task",  8192, NULL, 1, NULL, 0);

  Serial.println("ESP32 Energy Monitor (FreeRTOS)");
}

// ================= LOOP =================
void loop()
{
  // Empty on purpose: FreeRTOS tasks do all the work
}
