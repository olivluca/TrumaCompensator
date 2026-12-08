#include <Arduino.h>
#include "wifi.h"
#include <ESP32MQTTClient.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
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

// --- WiFi enable strap ---
// WiFi/MQTT/OTA are always compiled in; on the C3 they are switched at run
// time.  With this pin strapped to ground the radio is started, left open the
// internal pull-up keeps it off and the burst timing stays clean.  The pin is
// only read from loop(), and only two consecutive equal readings (about two
// seconds apart) are acted on, so a switch can be moved while the board runs
// without a bounce toggling the radio.
// GPIO4 and GPIO5 are free on the SuperMini; change the define if the strap is
// wired elsewhere.
// The devkit has no strap and no spare timing to protect: WiFi is always on.
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #ifndef WIFI_STRAP_PIN
  #define WIFI_STRAP_PIN 4
  #endif
#else
  #define WIFI_STRAP_PIN -1
#endif

#define STATUS_TOPIC "trumacomp/status/online"
#define STATUS_OFFLINE "offline"
#define STATUS_ONLINE "online"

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

// The correction is specified up to 3000 m.  Everything is clamped to this
// range so a bad sensor reading or a typo in a set/altitude command cannot push
// the fuel reduction beyond what the heater can take.
#define ALTITUDE_MIN 0.0f
#define ALTITUDE_MAX 3000.0f

static float ClampAltitude(float altitude) {
  if (altitude < ALTITUDE_MIN) {
    return ALTITUDE_MIN;
  }
  if (altitude > ALTITUDE_MAX) {
    return ALTITUDE_MAX;
  }
  return altitude;
}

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
static std::string FloatToPayload(float value) {
  char buffer[24];
  snprintf(buffer, sizeof(buffer), "%.2f", value);
  return std::string(buffer);
}

int wificonnections = 0;
int mqttconnections = 0;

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

// --- serial host detection ---
// The C3 is wired through its USB Serial/JTAG peripheral, which reports
// whether a host is on the bus: the host sends a SOF packet every millisecond,
// and the core turns that into HWCDC::isPlugged().  A board with a USB-UART
// bridge (the WROOM devkit) or a plain UART has no way to tell whether anyone
// is listening, so there the flag stays under manual (mqtt) control.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && \
    defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE
#define SERIAL_HOST_DETECT 1
#else
#define SERIAL_HOST_DETECT 0
#endif

boolean serial_debug = false;

//Follow the USB host: enable the debug output when a computer is plugged in and
//disable it when it goes away.  Only the transitions are applied, so while the
//cable stays plugged the mqtt set/debug command keeps working.
static void FollowSerialHost() {
#if SERIAL_HOST_DETECT
  static boolean plugged_before = false;
  boolean plugged = Serial.isPlugged();
  if (plugged != plugged_before) {
    plugged_before = plugged;
    serial_debug = plugged;
    compensator.SetSerialDebug(plugged);
  }
#endif
}

boolean mqtt_publish = true;
int publish_cycles = -1;

unsigned int lastwifi;
boolean wifistarted = false;
int oldin = true;
boolean mqttok = false;
boolean inota = false;
//the broker client only exists while the radio is on: it is created when the
//strap enables wifi and deleted when the strap disables it, so nothing keeps
//retrying in the background after the radio is gone
static ESP32MQTTClient *mqttClient = nullptr;

//wifi/mqtt/ota run state: set by the strap, see SetWifiActive()
boolean wifi_active = false;

//configure and start the broker client.
static void StartMqtt() {
  if (mqttClient != nullptr) {
    return;
  }
  ESP32MQTTClient *client = new ESP32MQTTClient();
  client->setURI(MQTT_URI, MQTT_USERNAME, MQTT_PASSWORD);
  client->setKeepAlive(30);
  client->enableLastWillMessage(STATUS_TOPIC, STATUS_OFFLINE,true);
  client->enableDebuggingMessages(false);
  if (!client->loopStart()) {
    //loopStart() already destroyed the IDF handle, so this is immediate
    delete client;
    return;
  }
  mqttClient = client;
}

//Delete the client to stop it: the library offers no stop().  The radio is
//already off at this point, so the broker sees the link drop and raises the
//retained last will (that is how "offline" reaches the status topic; a clean
//disconnect would cancel it and leave the retained "online" behind).  The
//stop then waits for the esp-mqtt task to notice: normally one poll (<1s,
//hidden by the main loop's own 1s sleep), longer if the client is already
//sitting in its reconnect wait, and longer still if it holds its API lock in
//a connect attempt.  The compensator keeps running in its own task and the
//radio is quiet, so the main task is simply taken off the watchdog for the
//wait instead of resetting the board.
static void StopMqtt() {
  if (mqttClient == nullptr) {
    return;
  }
  mqttok = false;
  esp_task_wdt_delete(NULL);
  delete mqttClient;
  mqttClient = nullptr;
  esp_task_wdt_add(NULL);
}

//publish only while a broker client exists; the sensor sampling runs whether
//or not the radio is on
static bool Publish(const std::string &topic, const std::string &payload,
                    int qos = 0, bool retain = false) {
  return mqttClient != nullptr && mqttClient->publish(topic, payload, qos, retain);
}

//start or stop wifi, mqtt and ota together.  Turning them off leaves the
//compensator as the only task, which is what the timing tests need; turning
//them back on reconnects and resumes publishing without a reboot.
static void SetWifiActive(boolean active) {
  if (active == wifi_active) {
    return;
  }
  wifi_active = active;
  if (active) {
    if (serial_debug) {
      Serial.println("wifi enabled");
    }
    WiFi.mode(WIFI_STA);
    WiFi.begin(WLAN_SSID, WLAN_PASS);
    lastwifi = millis();
    StartMqtt();
  } else {
    if (serial_debug) {
      Serial.println("wifi disabled");
    }
    if (wifistarted) {
      ArduinoOTA.end();
      wifistarted = false;
      inota = false;
    }
    //turn the radio off first, then delete the client: the broker then raises
    //the last will, which is what announces the device as offline
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    StopMqtt();
  }
}

void CompensatorLoop(void * pvParameters);
void TestPinLoop(void * pvParameters);
static void PollSerialCommands();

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

#if WIFI_STRAP_PIN >= 0
  //strapped to ground = wifi/mqtt/ota on, open = off (internal pull-up)
  pinMode(WIFI_STRAP_PIN, INPUT_PULLUP);
#endif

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

  //the devkit has no strap: start the radio here.  On the C3 loop() starts it
  //once the switch has settled.
  #if WIFI_STRAP_PIN<0
  SetWifiActive(true);
  #endif
  last_bmp_sample=millis() - BMP_SAMPLE_INTERVAL_MS;
  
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

  //the main loop is monitored too
  esp_task_wdt_add(NULL);
}

//checks and restart the wifi connection
void CheckWifi() {
  if (!wifi_active) {
    return;
  }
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
  //keep the debug output in step with the USB host (C3 only, see above)
  FollowSerialHost();
  //serial console, same commands as the mqtt set topics
  PollSerialCommands();
  //wifi/mqtt/ota follow the strap: off leaves the compensator alone on the
  //single-core C3, on reconnects and resumes publishing without a reboot
  #if WIFI_STRAP_PIN>=0
  static int oldstrap = HIGH;
  int strap = digitalRead(WIFI_STRAP_PIN);
  if (strap == oldstrap) {
    SetWifiActive(strap==LOW);
  }
  oldstrap = strap;
  #endif
  //idempotent: also repairs the case where the interval was re-enabled while
  //the test thread was already exiting
  StartTestTask();
  if (wifi_active) {
    CheckWifi();
    if (wifistarted) {
      ArduinoOTA.handle();
    }
  }
  esp_task_wdt_reset();
  delay(1000);
  if (wifi_active) {
    if (mqtt_publish) {
      if (publish_cycles++ >= 1) {
        publish_cycles = 0;
      }
    } else {
      publish_cycles = -1;
    }
    if (publish_cycles == 0) {
      Publish("trumacomp/status/infreq",FloatToPayload(compensator.InputFrequency()/1000.0));
      Publish("trumacomp/status/outfreq",FloatToPayload(compensator.OutputFrequency()/1000.0));
      Publish("trumacomp/status/dutycycle",FloatToPayload(compensator.DutyCycle()));
    }
  }
  // Sample pressure/temperature less often than the 1 s main-loop cadence and
  // smooth the resulting pressure altitude.
  // The first reading happens immediately because last_bmp_sample is initialized
  // in the past by BMP_SAMPLE_INTERVAL_MS
  if (bmpok && millis() - last_bmp_sample >= BMP_SAMPLE_INTERVAL_MS) {
    last_bmp_sample = millis();

    float temperature = bmp.readTemperature();
    float pressure = bmp.readPressure(); // Pa
    if (mqtt_publish) {
      Publish("trumacomp/status/temperature",FloatToPayload(temperature));
    }
    if (serial_debug) {
      Serial.print("Temperature ");
      Serial.print(temperature);
      Serial.print(" C, pressure ");
      Serial.print(pressure);
      Serial.println(" Pa");
    }

    float pressure_altitude = PressureAltitude(pressure);
    if (!isnan(pressure_altitude)) {
      pressure_altitude = ClampAltitude(pressure_altitude);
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
    //clamp once more where the correction is derived, so neither path (sensor
    //or simulated) can exceed the supported range
    altitude = ClampAltitude(altitude);
    //the compensation_factor is for every 1000m of altitude
    float compensation=altitude*compensation_factor/1000.0;
    compensator.SetCompensation(compensation);
    if (publish_cycles == 0) {
      Publish("trumacomp/status/altitude",FloatToPayload(altitude));
      Publish("trumacomp/status/compensation",FloatToPayload(compensation));
    }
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

/* mqtt handling.  The library registers this as the event handler; events can
   only arrive while a client exists, but the pointer is checked anyway. */
esp_err_t handleMQTT(esp_mqtt_event_handle_t event) {
  if (event->event_id==MQTT_EVENT_DISCONNECTED || event->event_id == MQTT_EVENT_ERROR) {
    mqttok=false;
  } 
  if (mqttClient != nullptr) {
    mqttClient->onEventCallback(event);
  }
  return ESP_OK;
}

/* set commands.  They are shared by the mqtt "trumacomp/set/..." topics and the
   serial console, so a standalone build can be configured the same way. */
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
    simulated_altitude=ClampAltitude(new_altitude);
    simulate_altitude=true;
  } else {
    simulate_altitude=false;
  }
  if (serial_debug) {
    if (new_altitude>=0.0) {
      Serial.print("Simulating altitude ");
      Serial.print(simulated_altitude);
      Serial.print(" m");
      if (new_altitude>ALTITUDE_MAX) {
        Serial.print(" (capped from ");
        Serial.print(new_altitude);
        Serial.print(")");
      }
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

/* one set command; the name is what follows trumacomp/set/ on mqtt and the first
   word on the serial console */
void HandleSetCommand(const std::string& name, const std::string& payload) {
  if (name=="testpulse") {
    callback_testpulse(payload);
  } else if (name=="testlevel") {
    callback_level(payload);
  } else if (name=="dutycycle") {
    callback_testpulsedutycycle(payload);
  } else if (name=="altitude") {
    callback_altitude(payload);
  } else if (name=="compensation") {
    callback_compensation(payload);
  } else if (name=="debug") {
    callback_debug(payload);
  } else if (name=="publish") {
    callback_publish(payload);
  } else if (serial_debug) {
    Serial.print("unknown command \"");
    Serial.print(name.c_str());
    Serial.print("\", try help");
  }
}

/* serial console.  One command per line, in the same form as the mqtt
   set topics: "<name> <value>", also accepted as "set <name> <value>" or with
   the full topic name.  Commands are handled even when the debug output is
   off, so "debug 1" can be typed on a board that has no mqtt. */
#define SERIAL_LINE_MAX 64

static void PrintSerialHelp() {
  Serial.println();
  Serial.println("commands (same as the trumacomp/set/ topics):");
  Serial.println("  testpulse <ms>       test pulse interval, 0 disables");
  Serial.println("  testlevel <0|1>      test pulse idle level");
  Serial.println("  dutycycle <percent>  test pulse duty cycle");
  Serial.println("  altitude <m>         simulated altitude 0..3000m, -1 stops");
  Serial.println("  compensation <pct>   compensation factor per 1000m, 0..20");
  Serial.println("  debug <0|1>          verbose serial output");
  Serial.println("  publish <0|1>        mqtt publishing");
  Serial.println("  help                 this list");
  Serial.println();
}

static void HandleSerialLine(char *line) {
  char *p = line;
  while (*p==' ' || *p=='\t') p++;
  char *e = p + strlen(p);
  while (e>p && (e[-1]==' ' || e[-1]=='\t')) e--;
  *e = 0;
  if (!*p) {
    return;
  }
  //accept a pasted mqtt topic and an explicit "set"
  static const char topic_prefix[] = "trumacomp/set/";
  if (strncmp(p,topic_prefix,sizeof(topic_prefix)-1)==0) {
    p += sizeof(topic_prefix)-1;
  }
  static const char set_prefix[] = "set ";
  if (strncmp(p,set_prefix,sizeof(set_prefix)-1)==0) {
    p += sizeof(set_prefix)-1;
  }
  char *name = p;
  char *value = p;
  while (*value && *value!=' ' && *value!='\t') value++;
  if (*value) {
    *value++ = 0;
    while (*value==' ' || *value=='\t') value++;
  }
  if (!*name) {
    return;
  }
  if (strcmp(name,"help")==0) {
    PrintSerialHelp();
    return;
  }
  HandleSetCommand(name,value);
  if (serial_debug) {
    Serial.println("");
    Serial.flush();
  }
}

//drain the receive buffer; called from loop(), so a typed line is handled
//within a second
static void PollSerialCommands() {
  static char line[SERIAL_LINE_MAX];
  static size_t len = 0;
  static boolean overflow = false;
  while (Serial.available()>0) {
    int c = Serial.read();
    if (c<0) {
      break;
    }
    if (c=='\n' || c=='\r') {
      if (len>0 && !overflow) {
        line[len] = 0;
        HandleSerialLine(line);
      }
      len = 0;
      overflow = false;
    } else if (overflow) {
      //discard the rest of an overlong line instead of running a fragment
    } else if (len<SERIAL_LINE_MAX-1) {
      line[len++] = (char)c;
    } else {
      overflow = true;
      len = 0;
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
  static const char topic_prefix[] = "trumacomp/set/";
  if (topic.compare(0,sizeof(topic_prefix)-1,topic_prefix)==0) {
    HandleSetCommand(topic.substr(sizeof(topic_prefix)-1),payload);
  } else if (serial_debug) {
    Serial.print("unknown topic");
  }
  if (serial_debug) {
    Serial.println("");
    Serial.flush();
  }
}

void PublishStatus() {
  Publish(STATUS_TOPIC,STATUS_ONLINE,2,true);
  //publish bmp with retain
  if (bmpok) {
    Publish("trumacomp/status/bmpdetected","yes",0,true);
  } else {
    Publish("trumacomp/status/bmpdetected","no",0,true);
  }
}

// connection to the broker established, subscribe to the settings and
// publish the status
void onMqttConnect(esp_mqtt_client_handle_t client) {
  mqttok=true;
  if (serial_debug) {
    Serial.println("mqtt connected");
  }
  if (mqttClient != nullptr) {
    mqttClient->subscribe("trumacomp/set/#",mqtt_callback);
  }
  PublishStatus();
}
