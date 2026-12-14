#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <WiFiManager.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "Adafruit_Si7021.h"
#include <Adafruit_Sensor.h>
#include "SparkFun_BMA400_Arduino_Library.h"
#include <SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library.h>
#include "esp_sleep.h"
#include "vl53l5cx_plugin_xtalk.h"  
#include <Preferences.h>
#include "vl53l5cx_buffers.h"
#include <Update.h>
#include <WiFiClientSecure.h>

#define CURRENT_FIRMWARE_VERSION "3.0"

// Buffer for storing/staging the raw Xtalk profile:
static constexpr size_t XTALK_DATA_SIZE = VL53L5CX_XTALK_BUFFER_SIZE;
uint8_t           xtalkData[XTALK_DATA_SIZE];

//— calibration parameters (ST’s “Table 1” suggests these defaults) ——
static constexpr uint16_t XTALK_DISTANCE_MM   = 600;
static constexpr uint8_t  XTALK_SAMPLES       = 4;
static constexpr uint8_t  XTALK_REFLECTANCE   = 18;

//— how big is the raw crosstalk data in bytes?  
//  your plugin header or docs should give you this.  

Preferences      prefs;
bool              hasXtalk = false;


// Sensor objects
SparkFun_VL53L5CX myImager;
VL53L5CX_ResultsData measurementData;
SFE_MAX1704X lipo;
BMA400 accelerometer;

// I2C address for BMA400
uint8_t i2cAddress = BMA400_I2C_ADDRESS_DEFAULT; // 0x14

// GPIO pin for interrupt
int interruptPin = 2;
#define INTERRUPT_PIN 2
volatile bool interruptOccurred = false;


// WiFi and server configuration
const char* serverName = "https://relod.fly.dev/measurement";
long TIME_TO_SLEEP = 10800; // Time ESP32 will go to sleep (in seconds)

void setupWiFi();
void initSensors();
void processRangingData();
void sendDataToServer(float temperature, float humidity, float acceleration_x, float acceleration_y, float acceleration_z, float voltage_pin3, float voltage_pin0, float voltage_pin1);
String readMacAddress();
void bma400InterruptHandler();

// Initialize flags and counters
uint8_t errorCnt = 0;
double voltage = 0; // Variable to keep track of LiPo voltage
double soc = 0; // Variable to keep track of LiPo state-of-charge (SOC)
bool alert; // Variable to keep track of whether alert has been triggered
int dataArray[64];
Adafruit_Si7021 sensor = Adafruit_Si7021();

String getFirmwareUpdateUrl() {
  HTTPClient http;
  String firmwareUrl = "";

  http.begin("https://relod.fly.dev/latest_firmware");
  int httpCode = http.GET();

  if (httpCode == 200) {
    String payload = http.getString();
    Serial.println("🔧 Received firmware info: " + payload);

    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, payload);
    if (!error) {
      const char* latestVersion = doc["version"];
      const char* signedUrl = doc["url"];

      if (String(latestVersion) != CURRENT_FIRMWARE_VERSION) {
        Serial.println("🚀 New firmware available: " + String(latestVersion));
        firmwareUrl = String(signedUrl);
      } else {
        Serial.println("✅ Firmware is up to date.");
      }
    } else {
      Serial.println("❌ JSON parse error");
    }
  } else {
    Serial.printf("❌ Firmware check HTTP error: %d\n", httpCode);
  }

  http.end();
  return firmwareUrl;
}

bool performOTA(String firmwareUrl) {
  WiFiClientSecure client;
  client.setInsecure();  // Use only if S3 certs are trusted

  HTTPClient http;
  Serial.println("⬇️  Starting OTA from: " + firmwareUrl);

  http.begin(client, firmwareUrl);
  int httpCode = http.GET();

  if (httpCode == 200) {
    int contentLength = http.getSize();
    bool canBegin = Update.begin(contentLength);

    if (canBegin) {
      Serial.println("📦 Writing firmware...");
      size_t written = Update.writeStream(http.getStream());

      if (written == contentLength) {
        Serial.println("✅ Firmware written successfully!");
      } else {
        Serial.printf("❌ Only %d/%d bytes written. Abort.\n", written, contentLength);
        return false;
      }

      if (Update.end()) {
        if (Update.isFinished()) {
          Serial.println("🔄 Update complete! Rebooting...");
          delay(1000);
          ESP.restart();
          return true;
        } else {
          Serial.println("❌ Update not finished.");
        }
      } else {
        Serial.printf("❌ Update.end() error #%d\n", Update.getError());
      }
    } else {
      Serial.println("❌ Not enough space to start OTA.");
    }
  } else {
    Serial.printf("❌ OTA HTTP GET failed: %d\n", httpCode);
  }

  http.end();
  return false;
}


void setup() {
  Serial.begin(115200);
  // Set ADC resolution to 12 bits (default is 12, but ensure it's set before other initializations)
  delay(200);                // give the USB‐serial a moment
  analogReadResolution(12);

  pinMode(3, INPUT);
  pinMode(1, INPUT);
  pinMode(0, INPUT);

  Wire.begin();
  Wire.setClock(100000);

  // 1.1) Espera hasta 3s a que abra el Serial Monitor
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  // 1.2) Limpia cualquier basura en el buffer
  while (Serial.available()) Serial.read();

  // 2) Prompt de recalibración (solo aquí)
  Serial.println();
  Serial.println(F("**** MODO RECALIBRACION ****"));
  Serial.println(F(" Presiona 'r' y ENTER en 5s para recalibrar"));
  bool doRecal = false;
  t0 = millis();
  while (millis() - t0 < 5000) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c=='r' || c=='R') {
        doRecal = true;
        break;
      }
    }
    delay(50);
  }
  if (doRecal) {
    Serial.println(F("🗑 Borrando calibraciones previas..."));
    // limpia flags y prefs
    prefs.begin("relod", false);
    prefs.remove("xtalk");       // just blow away the Xtalk profile
    prefs.remove("offset");      // if you also saved an offset there
    prefs.end();
    delay(500);          // un momento para soltar la tecla
  }
  initSensors();
  // Setup GPIO2 as the wakeup source for deep sleep
  esp_deep_sleep_enable_gpio_wakeup(1 << INTERRUPT_PIN, ESP_GPIO_WAKEUP_GPIO_HIGH);

  WiFi.mode(WIFI_STA);
  setupWiFi();

  String updateUrl = getFirmwareUpdateUrl();
  if (updateUrl != "") {
    performOTA(updateUrl);  // This will reboot if OTA succeeds
  }


  Serial.println("Setup complete");
}

bool firstRun = true; // Flag to check if it's the first run

void loop() {
  float temperature, humidity, acc_x, acc_y, acc_z;

  // Disable Wi-Fi before reading analog input to avoid conflict
  // WiFi.mode(WIFI_OFF);

    // anywhere in your loop check for a “delete” command:
  // if (Serial.available() && Serial.read()=='d') {
  //   prefs.remove("xtalk");
  //   Serial.println("🗑 Xtalk data erased; reboot to recalibrate.");
  //   ESP.restart();
  // }

  int analogValue_pin3 = analogRead(3);
  int analogValue_pin1 = analogRead(1);
  int analogValue_pin0 = analogRead(0);

  // Convert the analog value to a voltage (0 - 3.3V)
  float voltage_pin3 = analogValue_pin3 * (3.3 / 4095.0);
  float voltage_pin1 = analogValue_pin1 * (3.3 / 4095.0);
  float voltage_pin0 = analogValue_pin0 * (3.3 / 4095.0);

  // Print the voltage of the pins
  Serial.print("Voltage Red LED: ");
  Serial.println(voltage_pin0);
  Serial.print("Voltage Green LED: ");
  Serial.println(voltage_pin1);
  Serial.print("Voltage Yellow LED: ");
  Serial.println(voltage_pin3);

  // Re-enable Wi-Fi after analog read
  // WiFi.mode(WIFI_STA);
  // WiFi.begin();

  voltage = lipo.getVoltage();
  soc = lipo.getSOC();
  alert = lipo.getAlert();

  Serial.printf("Voltage: %.2f V\nPercentage: %.2f %%\nAlert: %d\n\n", voltage, soc, alert);

  // Skip wakeup procedure on the first run as the device is already awake
  if (!firstRun) {
    bool wakeup_response = myImager.setPowerMode(SF_VL53L5CX_POWER_MODE::WAKEUP);
    if (wakeup_response) {
      Serial.println(F("Set device to wakeup mode."));
    } else {
      Serial.println(F("Cannot wakeup device. Freezing..."));
      while (1);
    }
    delay(100); // Short delay to allow the sensor to wake up
  } else {
    firstRun = false; // Reset the flag after the first run
  }

  delay(100); // Short delay to allow the sensor to wake up
  processRangingData();

  // Attempt to stop ranging before setting sleep mode
  myImager.stopRanging();
  Serial.println("Ranging stopped.");

  // Set imager to sleep mode
  bool sleep_response = myImager.setPowerMode(SF_VL53L5CX_POWER_MODE::SLEEP);
  if (sleep_response) {
    Serial.println(F("Set device to sleep mode."));
  } else {
    Serial.println(F("Cannot set device to sleep mode. Freezing..."));
    while (1);
  }

  humidity = sensor.readHumidity();
  temperature = sensor.readTemperature();
  Serial.printf("Humidity: %.2f RH\nTemperature: %.2f °C\n\n", humidity, temperature);

  accelerometer.getSensorData();

  // Print acceleration data
  Serial.print("Acceleration in g's");
  Serial.print("\t");
  Serial.print("X: ");
  Serial.print(accelerometer.data.accelX, 3);
  acc_x = accelerometer.data.accelX, 2;
  Serial.print("\t");
  Serial.print("Y: ");
  Serial.print(accelerometer.data.accelY, 3);
  acc_y = accelerometer.data.accelY, 2;
  Serial.print("\t");
  Serial.print("Z: ");
  Serial.println(accelerometer.data.accelZ, 3);
  acc_z = accelerometer.data.accelZ, 2;

  delay(20); // Print 50x per second

  String device_id = readMacAddress();
  Serial.printf("[DEFAULT] ESP32 Board MAC Address: %s\n", device_id.c_str());
  Serial.printf("Free heap before processing: %d\n", ESP.getFreeHeap());

  if (WiFi.status() == WL_CONNECTED) {
    sendDataToServer(temperature, humidity, acc_x, acc_y, acc_z, voltage_pin0, voltage_pin3, voltage_pin1);
  } else {
    Serial.println("WiFi not connected");
  }

  Serial.printf("Entering deep sleep for %d seconds...\n", TIME_TO_SLEEP);
  delay(10);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  esp_sleep_enable_timer_wakeup(TIME_TO_SLEEP * 1000000ULL);
  esp_deep_sleep_start();
}

void setupWiFi() {
  WiFiManager wm;
  bool res = wm.autoConnect("relod", "password");
  if (!res) {
    Serial.println("Failed to connect");
  } else {
    Serial.println("connected...yeey :)");
  }

  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.print(".");
  }
  Serial.println("\nWiFi Connected");
}

void initSensors() {

  Serial.println(F(">> initSensors"));

  // 1) Bring up I²C at 400 kHz (reliable for large writes)
  Wire.begin();
  Wire.setClock(400000);
  Serial.println(F(">> I²C at 400 kHz"));

  // 2) Start the sensor at address 0x29
  constexpr uint8_t L5_ADDR = 0x29;
  if (!myImager.begin(L5_ADDR, Wire)) {
    Serial.printf("❌ VL53L5CX not found @0x%02X\n", L5_ADDR);
    while (1) {
      delay(500);
      Serial.println(F("  waiting for VL53L5CX…"));
    }
  }
  Serial.println(F("✔ VL53L5CX begin() succeeded"));

  // 3) Confirm the device is connected
  if (!myImager.isConnected()) {
    Serial.println(F("❌ VL53L5CX isConnected() failed!"));
    while (1) delay(500);
  }
  Serial.println(F("✔ VL53L5CX isConnected() OK"));

  // 4) Wake it up (in case it was sleeping)
  Serial.println(F("▶︎ Waking VL53L5CX"));
  myImager.setPowerMode(SF_VL53L5CX_POWER_MODE::WAKEUP);
  delay(10);
  if (myImager.getPowerMode() != SF_VL53L5CX_POWER_MODE::WAKEUP) {
    Serial.println(F("❌ Failed to wake VL53L5CX!"));
    while (1) delay(500);
  }
  Serial.println(F("✔ VL53L5CX is awake"));

  // 5) Force 8×8 resolution (plugin requires 64 zones)
  // Serial.println(F("▶︎ Setting resolution to 8×8"));
  // myImager.setResolution(8 * 8);

  // 6) Start/stop ranging to ensure the engine is “live”
  // Serial.println(F("▶︎ Waking ranging engine"));
  // myImager.startRanging();
  // delay(50);
  // myImager.stopRanging();
  // Serial.println(F("   …engine active"));

  // 7) Xtalk flow (store or fresh calibrate)
  prefs.begin("relod", false);
  if (prefs.getBytesLength("xtalk") == XTALK_DATA_SIZE) {
    // Already calibrated → just reapply
    prefs.getBytes("xtalk", xtalkData, XTALK_DATA_SIZE);
    vl53l5cx_set_caldata_xtalk(myImager.Dev, xtalkData);
    Serial.println(F("✔ Loaded saved Xtalk"));
  } else {
    // First‐time calibration: MUST use EXACTLY 600 mm, reflectance=18
    static constexpr uint16_t XTALK_DISTANCE_MM = 600;  // ← 600 mm, not 700
    static constexpr uint8_t  XTALK_SAMPLES     = 4;
    static constexpr uint8_t  XTALK_REFLECTANCE = 18;   // 18 % gray card

    Serial.println(F("⚙️  Starting Xtalk calibration—"));
    Serial.println(F("   * Use FLAT 18% gray card @600 mm (covers entire 8×8)"));
    Serial.print  (F("   * Distance = ")); Serial.print(XTALK_DISTANCE_MM); Serial.println(F(" mm"));
    Serial.print  (F("   * Samples = "));   Serial.println(XTALK_SAMPLES);
    Serial.print  (F("   * Reflectance = ")); Serial.print(XTALK_REFLECTANCE); Serial.println(F("%"));

    // ← Correct parameter order: (distance, samples, reflectance)
    uint8_t status = vl53l5cx_calibrate_xtalk(
      myImager.Dev,
      XTALK_DISTANCE_MM,
      XTALK_SAMPLES,
      XTALK_REFLECTANCE
    );
    Serial.print(F("   calibrate_xtalk status = "));
    Serial.println(status);

    if (status == 0) {
      Serial.println(F("⚙️  Retrieving calibrated Xtalk buffer…"));
      status = vl53l5cx_get_caldata_xtalk(myImager.Dev, xtalkData);
      Serial.print(F("   get_caldata_xtalk status = "));
      Serial.println(status);
      if (status == 0) {
        prefs.putBytes("xtalk", xtalkData, XTALK_DATA_SIZE);
        Serial.println(F("✔ Calibrated Xtalk saved to NVS"));
      } else {
        Serial.println(F("‼️ get_caldata_xtalk failed. No Xtalk saved."));
      }
    } else {
      Serial.println(F("‼️ Calibration plugin returned non-zero. No Xtalk saved."));
    }
    myImager.stopRanging();
  }

  // 8) Resume normal ranging and continue with other inits
  myImager.startRanging();

  // Initialize Si7021 sensor
  Serial.println("Si7021 test!");
  if (!sensor.begin()) {
    Serial.println("Did not find Si7021 sensor!");
    while (true);
  }

  // Initialize BMA400 accelerometer
  Serial.println("Initializing BMA400 Accelerometer...");
  while(accelerometer.beginI2C(i2cAddress) != BMA400_OK) {
    Serial.println("Error: BMA400 not connected, check wiring and I2C address!");
    delay(1000);
  }
  Serial.println("BMA400 connected!");

  // Configure accelerometer interrupt and auto power management
  accelerometer.setMode(BMA400_MODE_LOW_POWER);

  bma400_wakeup_conf wakeupConfig = {
    .wakeup_ref_update = BMA400_UPDATE_ONE_TIME,
    .sample_count = BMA400_SAMPLE_COUNT_1,
    .wakeup_axes_en = BMA400_AXIS_XYZ_EN,
    .int_wkup_threshold = 4,
    .int_wkup_ref_x = 0,
    .int_wkup_ref_y = 0,
    .int_wkup_ref_z = 64,
    .int_chan = BMA400_INT_CHANNEL_1
  };
  accelerometer.setWakeupInterrupt(&wakeupConfig);

  bma400_auto_lp_conf autoLPConfig = {
    .auto_low_power_trigger = BMA400_AUTO_LP_TIME_RESET_EN,
    .auto_lp_timeout_threshold = 400
  };
  accelerometer.setAutoLowPower(&autoLPConfig);

  bma400_gen_int_conf config = {
    .gen_int_thres = 5,
    .gen_int_dur = 1,
    .axes_sel = BMA400_AXIS_XYZ_EN,
    .data_src = BMA400_DATA_SRC_ACCEL_FILT_2,
    .criterion_sel = BMA400_ACTIVITY_INT,
    .evaluate_axes = BMA400_ANY_AXES_INT,
    .ref_update = BMA400_UPDATE_EVERY_TIME,
    .hysteresis = BMA400_HYST_48_MG,
    .int_thres_ref_x = 0,
    .int_thres_ref_y = 0,
    .int_thres_ref_z = 512,
    .int_chan = BMA400_UNMAP_INT_PIN
  };
  accelerometer.setGeneric2Interrupt(&config);

  accelerometer.setInterruptPinMode(BMA400_INT_CHANNEL_1, BMA400_INT_PUSH_PULL_ACTIVE_1);
  accelerometer.enableInterrupt(BMA400_AUTO_WAKEUP_EN, true);
  accelerometer.enableInterrupt(BMA400_GEN2_INT_EN, true);

  // Attach interrupt handler
  attachInterrupt(digitalPinToInterrupt(interruptPin), bma400InterruptHandler, RISING);

  // Initialize MAX1704x fuel gauge
  if (!lipo.begin()) {
    Serial.println(F("MAX17043 not detected. Please check wiring. Freezing."));
    while (1);
  }
  lipo.quickStart();
  lipo.setThreshold(20);
}

void processRangingData() {
  int imageResolution = myImager.getResolution();
  int imageWidth = sqrt(imageResolution);
  int dataIndex = 0;

  memset(dataArray, 0, sizeof(dataArray));

  if (myImager.isDataReady()) {
    Serial.println("\n********************************\n");

    if (myImager.getRangingData(&measurementData)) {
      for (int y = 0; y <= imageWidth * (imageWidth - 1); y += imageWidth) {
        for (int x = imageWidth - 1; x >= 0; x--) {
          Serial.print("\t");
          Serial.print(measurementData.distance_mm[x + y]);
          if (dataIndex < 64) {
            dataArray[dataIndex++] = measurementData.distance_mm[x + y];
          }
        }
        Serial.println();
      }
      Serial.println();

      long sum = 0;
      for (int i = 0; i < dataIndex; i++) {
        sum += dataArray[i];
      }

      float average = (dataIndex > 0) ? sum / (float)dataIndex : 0;
      Serial.printf("Average distance: %.2f\n", average);

      for (int i = 0; i < dataIndex; i++) {
        Serial.println(dataArray[i]);
      }
    } else {
      Serial.println("Error retrieving ranging data.");
    }
  } else {
    Serial.println("Data not ready.");
  }
}

void sendDataToServer(float temperature, float humidity, float acceleration_x, float acceleration_y, float acceleration_z, float voltage_red, float voltage_yellow, float voltage_green) {
  HTTPClient http;
  Serial.println("WiFi Connected");
  http.begin(serverName);
  http.addHeader("Content-Type", "application/json");

  StaticJsonDocument<1024> jsonDoc;
  jsonDoc["device_id"] = readMacAddress();
  jsonDoc["temperature"] = temperature;
  jsonDoc["humidity"] = humidity;
  jsonDoc["voltage"] = voltage;
  jsonDoc["soc"] = soc;
  jsonDoc["voltage_red"] = voltage_red;
  jsonDoc["voltage_yellow"] = voltage_yellow;
  jsonDoc["voltage_green"] = voltage_green;

  JsonArray distanceArray = jsonDoc.createNestedArray("distance_mm");
  for (int i = 0; i < 64; i++) {
    distanceArray.add(dataArray[i]);
  }

  jsonDoc["acceleration_x"] = acceleration_x;
  jsonDoc["acceleration_y"] = acceleration_y;
  jsonDoc["acceleration_z"] = acceleration_z;

  String requestBody;
  serializeJson(jsonDoc, requestBody);

  Serial.printf("Request body: %s\nFree heap before POST: %d\n", requestBody.c_str(), ESP.getFreeHeap());
  int httpResponseCode = http.POST(requestBody);
  Serial.printf("Free heap after POST: %d\n", ESP.getFreeHeap());

  if (httpResponseCode > 0) {
    Serial.println(httpResponseCode);
    Serial.println(http.getString());
  } else {
      while (httpResponseCode <= 0) { // Loop until the POST request is successful
          errorCnt++;
          Serial.printf("Error Count: %d\nError on sending POST: %d\n%s\nWIFI Status: %d\n", errorCnt, httpResponseCode, http.errorToString(httpResponseCode).c_str(), WL_CONNECTED);

          // Optionally, restart the device after a certain number of failures
          if (errorCnt > 5) {
              ESP.restart();
          }

          Serial.println("Error on sending POST: ");
          Serial.println(httpResponseCode);
          Serial.println(http.errorToString(httpResponseCode).c_str()); // Print the error string
          Serial.println("WIFI Status: ");
          Serial.println(WL_CONNECTED);
          
          // delay(100);
          Serial.println("Trying to send POST again:");
          httpResponseCode = http.POST(requestBody); // Retry the POST request
          Serial.println(httpResponseCode);
          Serial.println(http.getString());
      }
  }

  delay(100);
  http.end();
}

String readMacAddress() {
  uint8_t baseMac[6];
  esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
  if (ret == ESP_OK) {
    char macStr[18];
    snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x", baseMac[0], baseMac[1], baseMac[2], baseMac[3], baseMac[4], baseMac[5]);
    return String(macStr);
  } else {
    Serial.println("Failed to read MAC address");
    return String();
  }
}

void bma400InterruptHandler() {
  interruptOccurred = true;
}
