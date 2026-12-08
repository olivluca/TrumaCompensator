#include <Arduino.h>
#ifndef ENABLE_WIFI
#define ENABLE_WIFI 0
#endif
#if ENABLE_WIFI
#include "wifi.h"
#include <ESP32MQTTClient.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#endif
#include <Wire.h>
#include <string>
#include <Adafruit_BMP280.h>
#include <esp_task_wdt.h>
#include "compensator.hpp"

// --- board pin mapping ---
// ESP32 devkit: input 13, test output 12, normal output 14, I2C 21/22.
//
// ESP32-C3 SuperMini: only GPIO0-10 and GPIO20/21 are broken out; GPIO12-17
// belong to the on-chip SPI flash.  The heater signals use GPIO1/3/10 and I2C
// uses GPIO6/7, so the default I2C pins (8/9) stay free for the onboard LED
// (GPIO8, active low) and the BOOT button (GPIO9).
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #ifndef INPIN
  #define INPIN 1
  #endif
  #ifndef TESTPIN
  #define TESTPIN 3
  #endif
  #ifndef OUTPIN
  #define OUTPIN 10
  #endif
  #ifndef I2C_SDA_PIN
  #define I2C_SDA_PIN 6
  #endif
  #ifndef I2C_SCL_PIN
  #define I2C_SCL_PIN 7
  #endif
  #ifndef STATUS_LED_PIN
  #define STATUS_LED_PIN 8
  #endif
  #ifndef STATUS_LED_ACTIVE_LOW
  #define STATUS_LED_ACTIVE_LOW true
  #endif
#else
  #ifndef INPIN
  #define INPIN 13
  #endif
  #ifndef TESTPIN
  #define TESTPIN 12
  #endif
  #ifndef OUTPIN
  #define OUTPIN 14
  #endif
  #ifndef I2C_SDA_PIN
  #define I2C_SDA_PIN 21
  #endif
  #ifndef I2C_SCL_PIN
  #define I2C_SCL_PIN 22
  #endif
  #ifndef STATUS_LED_PIN
  #define STATUS_LED_PIN BUILTIN_LED
  #endif
  #ifndef STATUS_LED_ACTIVE_LOW
  #define STATUS_LED_ACTIVE_LOW false
  #endif
#endif

#if ENABLE_WIFI
#define STATUS_TOPIC "trumacomp/status/online"
#define STATUS_OFFLINE "offline"
#define STATUS_ONLINE "online"
#endif

// --- standard atmosphere ---
// The BMP280 is inside the cabin, so its temperature is not the combustion
// intake temperature and cannot be used to compute the air density.  The best
// available estimate of the outside air is therefore the ISA pressure altitude
// derived from the measured pressure.
#define ISA_T0 288.15f                    // K, ISA sea-level temperature
#define ISA_LAPSE_RATE 0.0065f            // K/m
#define ISA_SEA_LEVEL_PRESSURE 101325.0f  // Pa
#define ISA_PRESSURE_EXPONENT 5.25588f    // g/(R*L)
#define ISA_ALTITUDE_FACTOR (ISA_T0 / ISA_LAPSE_RATE) // ~44330.8 m

// Read the sensor less often than the 1 s main loop and smooth the result.  The
// BMP itself already applies a X16 IIR filter, so this mainly removes the last
// few counts of sensor noise and prevents the fuel rate from following them.
#define BMP_SAMPLE_INTERVAL_MS 5000UL
#define ALTITUDE_ALPHA 0.2f // EMA weight; ~25 s time constant at 5 s

// ISA pressure altitude from pressure in Pa.
static float PressureAltitude(float pressure_pa) {
  if (pressure_pa <= 0.0f) {
    return NAN;
  }
  return ISA_ALTITUDE_FACTOR *
         (1.0f - powf(pressure_pa / ISA_SEA_LEVEL_PRESSURE,
                      1.0f / ISA_PRESSURE_EXPONENT));
}

// ESP32MQTTClient 1.1.5 publishes std::string, not Arduino String.  Format the
// float here directly so the payload never passes through the Arduino String
// type.  Two decimals matches the old String(float) default.
#if ENABLE_WIFI
static std::string FloatToPayload(float value) {
  char buffer[24];
  snprintf(buffer, sizeof(buffer), "%.2f", value);
  return std::string(buffer);
}
#endif

#if ENABLE_WIFI
int wificonnections = 0;
int mqttconnections = 0;
#endif

//see
//https://www.circuitstate.com/pinouts/doit-esp32-devkit-v1-wifi-development-board-pinout-diagram-and-reference/
//for the ESP32 devkit pinout; the board-specific I2C pins are set above.
Adafruit_BMP280 bmp;
TCompensator compensator(INPIN,OUTPIN,TESTPIN,STATUS_LED_PIN,STATUS_LED_ACTIVE_LOW);
float compensation_factor = 9.0; //9% starting value
boolean bmpok;
boolean simulate_altitude;
float simulated_altitude;
float smoothed_altitude = -1.0f; // -1: no valid sample yet
unsigned long last_bmp_sample;

boolean serial_debug = false;

#if ENABLE_WIFI
boolean mqtt_publish = true;
int publish_cycles = -1;

unsigned int lastwifi;
boolean wifistarted = false;
int oldin = true;
boolean mqttok = false;
boolean inota = false;
ESP32MQTTClient  mqttClient;
#endif

void CompensatorLoop(void * pvParameters);
void TestPinLoop(void * pvParameters);

//the test pulse thread is created on demand and deletes itself when the
//interval goes back to zero
static volatile bool test_task_running = false;
//StartTestTask() can be called from setup(), loop() and the MQTT task, so the
//check-and-set needs to be atomic
static portMUX_TYPE test_task_mux = portMUX_INITIALIZER_UNLOCKED;

static void StartTestTask() {
  portENTER_CRITICAL(&test_task_mux);
  bool start = !test_task_running && compensator.TestPulseEnabled();
  if (start) {
    test_task_running = true;
  }
  portEXIT_CRITICAL(&test_task_mux);
  if (!start) {
    return;
  }
  if (xTaskCreate(TestPinLoop, "TestPinLoop", 2048, NULL, 1, NULL) != pdPASS) {
    portENTER_CRITICAL(&test_task_mux);
    test_task_running = false;
    portEXIT_CRITICAL(&test_task_mux);
  }
}

void setup() {
  Serial.begin(115200);

  //configure the pins and attach the input edge interrupt
  compensator.Begin();

  /*
  serial_debug = true;
  compensator.SetSerialDebug(true);
  */

  // Select the I2C pins before Adafruit_BMP280::begin() starts the bus with
  // Wire.begin().  Wire.setPins() stores the pins without initializing the bus.
  Wire.setPins(I2C_SDA_PIN, I2C_SCL_PIN);

  if (!bmp.begin(BMP280_ADDRESS, BMP280_CHIPID)) {
    /* too early to have serial debug, will report to the mqtt broker 
    Serial.println("Could not find a valid BMP280 sensor, check wiring or "
                        "try a different address!"); */
    bmpok=false;
  } else {
    bmpok=true;

    /* Settings for standard resolution from datasheet. */
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,     /* Operating Mode. */
                    Adafruit_BMP280::SAMPLING_X1,     /* Temp. oversampling */
                    Adafruit_BMP280::SAMPLING_X4,     /* Pressure oversampling */
                    Adafruit_BMP280::FILTER_X16,      /* Filtering. */
                    Adafruit_BMP280::STANDBY_MS_500); /* Standby time. */
  }

#if ENABLE_WIFI
  WiFi.mode(WIFI_STA);
  WiFi.begin(WLAN_SSID, WLAN_PASS);
  lastwifi=millis();
#endif
  last_bmp_sample=millis() - BMP_SAMPLE_INTERVAL_MS;

#if ENABLE_WIFI
  //starts the mqtt connection to the broker
  mqttClient.setURI(MQTT_URI, MQTT_USERNAME, MQTT_PASSWORD);
  mqttClient.setKeepAlive(30);
  mqttClient.enableLastWillMessage(STATUS_TOPIC, STATUS_OFFLINE,true);
  mqttClient.enableDebuggingMessages(false);
  mqttClient.loopStart();
#endif
  
  //watchdog, just in case something goes wrong.  Initialize it before the
  //tasks are created so their esp_task_wdt_add() cannot race the config.
  esp_task_wdt_init(10,true);

  //manage the compensator in it's own thread.  Pin it to the Arduino core so
  //it can never be scheduled on the core that runs the WiFi task; that task
  //runs at a much higher priority and starves the burst scheduler during
  //scans/reconnects (observable on the single-core C3).
  xTaskCreatePinnedToCore (
      CompensatorLoop,     // Function to implement the task
      "CompensatorLoop",   // Name of the task
      3000,      // Stack size in bytes
      NULL,      // Task input parameter
      1,         // Priority of the task (same as the main loop otherwise the main loop would never run)
      NULL,      // Task handle
      ARDUINO_RUNNING_CORE // Task core (1 on ESP32, 0 on C3)
    );

  //test pulses in their own thread: a long test interval must not delay the
  //heater output.  Only created when a test interval is configured.
  StartTestTask();

#if ENABLE_WIFI
  //enable OTA  
  ArduinoOTA
        .onStart([]() {
          String type;
          if (ArduinoOTA.getCommand() == U_FLASH)
            type = "sketch";
          else // U_SPIFFS
            type = "filesystem";

          // NOTE: if updating SPIFFS this would be the place to unmount SPIFFS using SPIFFS.end()
          inota=true;
          if (serial_debug) {
            Serial.println("Start updating " + type);
          }
        })
        .onEnd([]() {
          inota=false;
          if (serial_debug) {
            Serial.println("\nEnd");
          }
        })
        .onProgress([](unsigned int progress, unsigned int total) {
          if (serial_debug) {
            Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
          }
          esp_task_wdt_reset();
          delay(1);
        })
        .onError([](ota_error_t error) {
          inota=false;
          if (serial_debug) {
            Serial.printf("Error[%u]: ", error);
            if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
            else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
            else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
            else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
            else if (error == OTA_END_ERROR) Serial.println("End Failed");
          }
        });
#endif

  //the main loop is monitored too
  esp_task_wdt_add(NULL);
}

#if ENABLE_WIFI
//checks and restart the wifi connection
void CheckWifi() {
  // check wifi connectivity
  if (WiFi.status()==WL_CONNECTED) {
    lastwifi=millis();
    if (!wifistarted) {
      if (serial_debug) {
        Serial.print("IP address ");
        Serial.println(WiFi.localIP());
      }
      ArduinoOTA.setHostname("trumacomp");
      ArduinoOTA.begin();
      wifistarted=true;
      wificonnections++;
      //ShowErrorOrStatus();
    } 
  } else {
    if (wifistarted) {
      if (serial_debug) {
        Serial.println("Wifi connection lost");
      }
      ArduinoOTA.end();
      inota=false;
      wifistarted=false;
      mqttok=false;
    }
    unsigned long elapsed=millis()-lastwifi;
    if (elapsed>10000) {
    WiFi.reconnect();
    lastwifi=millis();
    }
  }
}
#endif

//Do the compensation
void CompensatorLoop(void * pvParameters) {
  esp_task_wdt_add(NULL);
  while(1) {
    compensator.Loop();
    esp_task_wdt_reset();
  }
}

void TestPinLoop(void * pvParameters) {
  //TestLoop() emits one burst per call and returns false once the interval is
  //cleared, at which point this thread removes itself
  while(compensator.TestLoop()) {
  }
  portENTER_CRITICAL(&test_task_mux);
  test_task_running = false;
  portEXIT_CRITICAL(&test_task_mux);
  vTaskDelete(NULL);
}

//Main loop, just checks/restarts the wifi and read the altitude
void loop() {
  //idempotent: also repairs the case where the interval was re-enabled while
  //the test thread was already exiting
  StartTestTask();
#if ENABLE_WIFI
  CheckWifi();
  if (wifistarted) {
    ArduinoOTA.handle();
  }
#endif
  esp_task_wdt_reset();
  delay(1000);
#if ENABLE_WIFI
  if (mqtt_publish) {
    if (publish_cycles++ >= 1) {
      publish_cycles = 0;
    }
  } else {
    publish_cycles = -1;
  }
  if (publish_cycles == 0) {
    mqttClient.publish("trumacomp/status/infreq",FloatToPayload(compensator.InputFrequency()/1000.0));
    mqttClient.publish("trumacomp/status/outfreq",FloatToPayload(compensator.OutputFrequency()/1000.0));
    mqttClient.publish("trumacomp/status/dutycycle",FloatToPayload(compensator.DutyCycle()));
  }
#endif
  // Sample pressure/temperature less often than the 1 s main-loop cadence and
  // smooth the resulting pressure altitude.
  // The first reading happens immediately because last_bmp_sample is initialized
  // in the past by BMP_SAMPLE_INTERVAL_MS
  if (bmpok && millis() - last_bmp_sample >= BMP_SAMPLE_INTERVAL_MS) {
    last_bmp_sample = millis();

    float temperature = bmp.readTemperature();
    float pressure = bmp.readPressure(); // Pa
#if ENABLE_WIFI
    if (mqtt_publish) {
      mqttClient.publish("trumacomp/status/temperature",FloatToPayload(temperature));
    }
#endif
    if (serial_debug) {
      Serial.print("Temperature ");
      Serial.print(temperature);
      Serial.print(" C, pressure ");
      Serial.print(pressure);
      Serial.println(" Pa");
    }

    float pressure_altitude = PressureAltitude(pressure);
    if (!isnan(pressure_altitude)) {
      if (pressure_altitude < 0) {
        pressure_altitude = 0;
      }
      if (pressure_altitude > 3000) {
        pressure_altitude = 3000;
      }
      if (smoothed_altitude < 0) {
        smoothed_altitude = pressure_altitude; // first valid sample
      } else {
        smoothed_altitude +=
            ALTITUDE_ALPHA * (pressure_altitude - smoothed_altitude);
      }
    }
  }

  // Simulated altitude bypasses the sensor and the filter so it can be used to
  // test the mechanism immediately.
  float altitude;
  bool have_altitude = false;
  if (simulate_altitude) {
    altitude = simulated_altitude;
    have_altitude = true;
  } else if (bmpok && smoothed_altitude >= 0) {
    altitude = smoothed_altitude;
    have_altitude = true;
  }
  if (have_altitude) {
    //the compensation_factor is for every 1000m of altitude
    float compensation=altitude*compensation_factor/1000.0;
    compensator.SetCompensation(compensation);
#if ENABLE_WIFI
    if (publish_cycles == 0) {
      mqttClient.publish("trumacomp/status/altitude",FloatToPayload(altitude));
      mqttClient.publish("trumacomp/status/compensation",FloatToPayload(compensation));
    }
#endif
    if (serial_debug) {
      Serial.print("Pressure altitude ");
      Serial.print(altitude);
      Serial.print(" m, compensation ");
      Serial.print(compensation);
      Serial.println("%");
    }
  }
  //print the debug messages queued by the input interrupt
  compensator.FlushDebugEvents();
}

#if ENABLE_WIFI
/* mqtt handling */
esp_err_t handleMQTT(esp_mqtt_event_handle_t event) {
  if (event->event_id==MQTT_EVENT_DISCONNECTED || event->event_id == MQTT_EVENT_ERROR) {
    mqttok=false;
  } 
  mqttClient.onEventCallback(event);
  return ESP_OK;
}

void callback_testpulse(const std::string& payload) {
  int test_pulse_interval=atoi(payload.c_str())*1000;
  compensator.SetTestPulseInterval(test_pulse_interval);
  //no thread yet? start it.  zero stops it (it deletes itself)
  StartTestTask();
  if (serial_debug) {
    Serial.print("set test_pulse_interval to ");
    Serial.print(test_pulse_interval);
  }
}

void callback_testpulsedutycycle(const std::string& payload) {
  int test_pulse_duty_cycle=atoi(payload.c_str());
  compensator.SetTestPulseDutyCycle(test_pulse_duty_cycle);
  if (serial_debug) {
    Serial.print("set test_pulse_duty_cycle to ");
    Serial.print(test_pulse_duty_cycle);
  }
}

void callback_compensation(const std::string& payload) {
  float new_compensation_factor=atof(payload.c_str());
  if (new_compensation_factor>=0.0 && new_compensation_factor<=20.0) {
      compensation_factor=new_compensation_factor;
  }
  if (serial_debug) {
    if (new_compensation_factor<0 || new_compensation_factor>20) {
      Serial.print("new factor not between 0.0 and 20.0, kept old compensation factor ");
    } else {
      Serial.print("set compensation factor to ");
    }
    Serial.print(compensation_factor);
  }
}

void callback_altitude(const std::string& payload) {
  float new_altitude=atof(payload.c_str());
  if (new_altitude>=0.0) {
    simulated_altitude=new_altitude;
    simulate_altitude=true;
  } else {
    simulate_altitude=false;
  }
  if (serial_debug) {
    if (new_altitude>=0.0) {
      Serial.print("Simulating altitude ");
      Serial.print(simulated_altitude);
    } else {
      Serial.print("Stop simulating altitude");
    }
  }
}

void callback_debug(const std::string& payload) {
  boolean old_serial_debug = serial_debug;
  serial_debug=(payload=="1" || payload=="yes" || payload=="true");
  compensator.SetSerialDebug(serial_debug);
  if (serial_debug || old_serial_debug) {
    if (serial_debug) {
      Serial.print("serial debug activated");
    } else {
      Serial.print("serial debug deactivated");
    }
    if (!serial_debug) {
      Serial.println("");
      Serial.flush();
    }
  }
}

void callback_level(const std::string& payload) {
  uint8_t level;
  if (payload=="1" || payload=="HIGH" || payload=="high") {
    level = HIGH;
  } else {
    level = LOW;
  }
  compensator.SetTestPulseLevel(level);
  if (serial_debug) {
    Serial.print("test signal level set to ");
    if (level == HIGH) {
      Serial.print("HIGH");
    } else {
      Serial.print("LOW");
    }
  }
}

void callback_publish(const std::string& payload) {
  mqtt_publish=(payload=="1" || payload=="yes" || payload=="true");
  if (serial_debug) {
    if (mqtt_publish) {
      Serial.print("mqtt publish enabled");
    } else {
      Serial.print("mqtt_publish disabled");
    }
  }
}

void mqtt_callback(const std::string& topic, const std::string& payload) {
  if (serial_debug) {
    Serial.print("Received mqtt message [");
    Serial.print(topic.c_str());
    Serial.print("] payload \"");
    Serial.print(payload.c_str());
    Serial.print("\" ");
  }
  if (topic=="trumacomp/set/testpulse") {
    callback_testpulse(payload);
  } else if (topic=="trumacomp/set/testlevel") {
    callback_level(payload);
  } else if (topic=="trumacomp/set/dutycycle") {
    callback_testpulsedutycycle(payload);
  } else if (topic=="trumacomp/set/altitude") {
    callback_altitude(payload);
  } else if (topic=="trumacomp/set/compensation") {
    callback_compensation(payload);
  } else if (topic=="trumacomp/set/debug") {
    callback_debug(payload);
  } else if (topic=="trumacomp/set/publish") {
    callback_publish(payload);
  } else {
    if (serial_debug) {
      Serial.print("unknown topic");
    }
  }
  if (serial_debug) {
    Serial.println("");
    Serial.flush();
  }
}

void PublishStatus() {
  mqttClient.publish(STATUS_TOPIC,STATUS_ONLINE,2,true);
  //publish bmp with retain
  if (bmpok) {
    mqttClient.publish("trumacomp/status/bmpdetected","yes",0,true);
  } else {
    mqttClient.publish("trumacomp/status/bmpdetected","no",0,true);
  }
}

// connection to the broker established, subscribe to the settings and
// publish the status
void onMqttConnect(esp_mqtt_client_handle_t client) {
  mqttok=true;
  if (serial_debug) {
    Serial.println("mqtt connected");
  }
  mqttClient.subscribe("trumacomp/set/#",mqtt_callback);
  PublishStatus();
}
#endif
