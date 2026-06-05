/**
 * MQTT Smart Fan Controller
 * 
 * ESP32-S2 based smart fan with:
 * - 3-speed fan control via relays
 * - LED indicators with auto-brightness
 * - DS18B20 temperature sensor
 * - MQTT integration for Home Assistant
 * - Captive portal for WiFi/MQTT configuration
 * - Non-blocking connectivity (buttons always work)
 */

#include <BfButtonManager.h>
#include <BfButton.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <PubSubClient.h>
#include <EEPROM.h>
#include <Preferences.h>

#include "OneWireNg_CurrentPlatform.h"
#include "drivers/DSTherm.h"
#include "utils/Placeholder.h"
#include "LED.h"
#include "Relay.h"

// ============================================================
// Pin Configuration
// ============================================================

// Number of fan speeds (0 = off, 1-3 = speeds)
const unsigned int NUM_OF_SPEEDS = 4;

// LED pins and PWM channels
LED leds[NUM_OF_SPEEDS] = {LED(3, 0), LED(5, 1), LED(7, 2), LED(9, 3)};

// Relay pins (one per active speed)
Relay relays[NUM_OF_SPEEDS - 1] = {Relay(16), Relay(18), Relay(33)};

// OneWire temperature sensor pin
const unsigned int ONE_WIRE_PIN = 11;
#define PARASITE_POWER false

// Analog button input pin
const unsigned int ANALOG_BUTTONS_PIN = 1;

// Light sensor pins
const unsigned int LIGHT_SENSOR_PIN = 13;
const unsigned int LIGHT_SENSOR_ENABLE_PIN = 14;

// ============================================================
// Timing Configuration
// ============================================================

const unsigned int AUTOBRIGHTNESS_INTERVAL_S  = 3;       // seconds
const unsigned int PWM_ANIMATION_INTERVAL_US  = 500;     // microseconds
const unsigned int TEMPERATURE_INTERVAL_S     = 60;      // seconds
const unsigned long WIFI_CONNECT_TIMEOUT_MS   = 15000;   // ms before starting AP
const unsigned long MQTT_RECONNECT_INTERVAL_MS = 5000;   // ms between MQTT reconnect attempts

// ============================================================
// EEPROM Layout (legacy - brightness/speed persistence)
// ============================================================

const unsigned int EEPROM_SIZE = 10;
const unsigned int SPEED_ADDR = 0;
const unsigned int BRIGHTNESS_ADDR = 1;

// ============================================================
// Network Configuration (stored in Preferences/NVS)
// ============================================================

struct NetworkConfig {
  char wifi_ssid[64];
  char wifi_password[64];
  char mqtt_broker[64];
  char mqtt_username[64];
  char mqtt_password[64];
  uint16_t mqtt_port;
  char mqtt_base_topic[32];  // e.g. "thafan"
};

NetworkConfig net_config;
Preferences preferences;

// ============================================================
// MQTT Topics (built from base topic)
// ============================================================

char topic_subscribe[48];   // "thafan/#"
char pwm_topic[48];         // "thafan/led/brightness/state"
char pwm_set_topic[48];     // "thafan/led/brightness/set"
char led_topic[48];         // "thafan/led/state"
char led_set_topic[48];     // "thafan/led/set"
char temp_topic[48];        // "thafan/temp"
char spd_topic[48];         // "thafan/spd/state"
char spd_set_topic[48];     // "thafan/spd/set"
char on_topic[48];          // "thafan/on/state"
char on_set_topic[48];      // "thafan/on/set"
char btn_debug_topic[48];   // "thafan/debug/buttons"

// ============================================================
// State Variables
// ============================================================

static uint8_t last_spd = 0;       // Current fan speed
static uint8_t last_spd2 = 1;      // Previous non-zero speed (for toggle)
static uint16_t pwm = 255;         // Target LED brightness
static uint16_t true_pwm = 255;    // Current animated LED brightness
static uint16_t last_light = 255;  // Last ambient light reading

// ============================================================
// Connectivity State
// ============================================================

enum ConnState {
  CONN_DISCONNECTED,
  CONN_WIFI_CONNECTING,
  CONN_WIFI_CONNECTED,
  CONN_MQTT_CONNECTING,
  CONN_MQTT_CONNECTED,
  CONN_AP_MODE          // Serving config portal
};

ConnState conn_state = CONN_DISCONNECTED;
unsigned long wifi_connect_start = 0;
unsigned long last_mqtt_attempt = 0;
bool ap_mode_active = false;

// ============================================================
// Objects
// ============================================================

WiFiClient espClient;
PubSubClient mqttClient(espClient);
WebServer webServer(80);
DNSServer dnsServer;

static Placeholder<OneWireNg_CurrentPlatform> _ow;

BfButtonManager manager(ANALOG_BUTTONS_PIN, NUM_OF_SPEEDS);
BfButton btn1(BfButton::ANALOG_BUTTON_ARRAY, 0);
BfButton btn2(BfButton::ANALOG_BUTTON_ARRAY, 1);
BfButton btn3(BfButton::ANALOG_BUTTON_ARRAY, 2);
BfButton btn4(BfButton::ANALOG_BUTTON_ARRAY, 3);

// Timer flags (set by ISR, cleared in loop)
volatile bool flag_brightness = true;
volatile bool flag_pwm_animate = true;
volatile bool flag_temperature = true;

hw_timer_t *timer[3] = {NULL, NULL, NULL};

// ============================================================
// Configuration Portal HTML
// ============================================================

const char CONFIG_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Smart Fan Setup</title>
  <style>
    body { font-family: Arial, sans-serif; max-width: 400px; margin: 40px auto; padding: 0 20px; }
    h1 { color: #333; }
    label { display: block; margin-top: 12px; font-weight: bold; }
    input { width: 100%; padding: 8px; margin-top: 4px; box-sizing: border-box; border: 1px solid #ccc; border-radius: 4px; }
    button { margin-top: 20px; padding: 12px; width: 100%; background: #2196F3; color: white; border: none; border-radius: 4px; font-size: 16px; cursor: pointer; }
    button:hover { background: #1976D2; }
    .info { color: #666; font-size: 12px; margin-top: 2px; }
  </style>
</head>
<body>
  <h1>Smart Fan Setup</h1>
  <form action="/save" method="POST">
    <label>WiFi SSID</label>
    <input type="text" name="ssid" value="%SSID%" required>
    <label>WiFi Password</label>
    <input type="password" name="wifi_pass" value="%WIFI_PASS%">
    <label>MQTT Broker IP</label>
    <input type="text" name="mqtt_broker" value="%MQTT_BROKER%" required>
    <label>MQTT Port</label>
    <input type="number" name="mqtt_port" value="%MQTT_PORT%">
    <label>MQTT Username</label>
    <input type="text" name="mqtt_user" value="%MQTT_USER%">
    <label>MQTT Password</label>
    <input type="password" name="mqtt_pass" value="%MQTT_PASS%">
    <label>MQTT Base Topic</label>
    <input type="text" name="mqtt_topic" value="%MQTT_TOPIC%">
    <p class="info">Topics will be: {base}/on/set, {base}/spd/set, etc.</p>
    <button type="submit">Save &amp; Restart</button>
  </form>
</body>
</html>
)rawliteral";

const char SAVE_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Saved</title>
  <style>body { font-family: Arial; max-width: 400px; margin: 40px auto; padding: 0 20px; text-align: center; }</style>
</head>
<body>
  <h1>Configuration Saved</h1>
  <p>The fan will restart and attempt to connect with the new settings.</p>
</body>
</html>
)rawliteral";

// ============================================================
// Configuration Management
// ============================================================

/** Load network configuration from NVS. Sets defaults if not configured. */
void load_config() {
  preferences.begin("fanconfig", true);  // read-only

  strlcpy(net_config.wifi_ssid, preferences.getString("ssid", "").c_str(), sizeof(net_config.wifi_ssid));
  strlcpy(net_config.wifi_password, preferences.getString("wifi_pass", "").c_str(), sizeof(net_config.wifi_password));
  strlcpy(net_config.mqtt_broker, preferences.getString("mqtt_broker", "10.0.0.9").c_str(), sizeof(net_config.mqtt_broker));
  strlcpy(net_config.mqtt_username, preferences.getString("mqtt_user", "").c_str(), sizeof(net_config.mqtt_username));
  strlcpy(net_config.mqtt_password, preferences.getString("mqtt_pass", "").c_str(), sizeof(net_config.mqtt_password));
  net_config.mqtt_port = preferences.getUShort("mqtt_port", 1883);
  strlcpy(net_config.mqtt_base_topic, preferences.getString("mqtt_topic", "thafan").c_str(), sizeof(net_config.mqtt_base_topic));

  preferences.end();
}

/** Save network configuration to NVS */
void save_config() {
  preferences.begin("fanconfig", false);  // read-write

  preferences.putString("ssid", net_config.wifi_ssid);
  preferences.putString("wifi_pass", net_config.wifi_password);
  preferences.putString("mqtt_broker", net_config.mqtt_broker);
  preferences.putString("mqtt_user", net_config.mqtt_username);
  preferences.putString("mqtt_pass", net_config.mqtt_password);
  preferences.putUShort("mqtt_port", net_config.mqtt_port);
  preferences.putString("mqtt_topic", net_config.mqtt_base_topic);

  preferences.end();
}

/** Build MQTT topic strings from the configured base topic */
void build_topics() {
  const char *base = net_config.mqtt_base_topic;
  snprintf(topic_subscribe, sizeof(topic_subscribe), "%s/#", base);
  snprintf(pwm_topic, sizeof(pwm_topic), "%s/led/brightness/state", base);
  snprintf(pwm_set_topic, sizeof(pwm_set_topic), "%s/led/brightness/set", base);
  snprintf(led_topic, sizeof(led_topic), "%s/led/state", base);
  snprintf(led_set_topic, sizeof(led_set_topic), "%s/led/set", base);
  snprintf(temp_topic, sizeof(temp_topic), "%s/temp", base);
  snprintf(spd_topic, sizeof(spd_topic), "%s/spd/state", base);
  snprintf(spd_set_topic, sizeof(spd_set_topic), "%s/spd/set", base);
  snprintf(on_topic, sizeof(on_topic), "%s/on/state", base);
  snprintf(on_set_topic, sizeof(on_set_topic), "%s/on/set", base);
  snprintf(btn_debug_topic, sizeof(btn_debug_topic), "%s/debug/buttons", base);
}

/** Check if WiFi credentials are configured */
bool has_wifi_config() {
  return strlen(net_config.wifi_ssid) > 0;
}

// ============================================================
// Captive Portal (AP Mode)
// ============================================================

/** Start the configuration access point and web server */
void start_ap_mode() {
  if (ap_mode_active) return;

  WiFi.disconnect();
  WiFi.mode(WIFI_AP);
  WiFi.softAP("SmartFan-Setup", "");  // Open AP

  // DNS server redirects all domains to our IP (captive portal)
  dnsServer.start(53, "*", WiFi.softAPIP());

  // Serve configuration page
  webServer.on("/", HTTP_GET, handle_config_page);
  webServer.on("/save", HTTP_POST, handle_save_config);
  webServer.onNotFound(handle_config_page);  // Captive portal redirect
  webServer.begin();

  ap_mode_active = true;
  conn_state = CONN_AP_MODE;

  Serial.print("AP Mode started. Connect to 'SmartFan-Setup', IP: ");
  Serial.println(WiFi.softAPIP());
}

/** Stop the AP and web server */
void stop_ap_mode() {
  if (!ap_mode_active) return;

  webServer.stop();
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);

  ap_mode_active = false;
  conn_state = CONN_DISCONNECTED;
}

/** Start web server on the local network (accessible at device IP) */
void start_local_webserver() {
  webServer.on("/", HTTP_GET, handle_config_page);
  webServer.on("/save", HTTP_POST, handle_save_config);
  webServer.begin();
  Serial.printf("Config portal available at http://%s/\n", WiFi.localIP().toString().c_str());
}

/** Replace template placeholders with current config values */
String build_config_page() {
  String page = FPSTR(CONFIG_PAGE);
  page.replace("%SSID%", net_config.wifi_ssid);
  page.replace("%WIFI_PASS%", "");  // Don't echo password back
  page.replace("%MQTT_BROKER%", net_config.mqtt_broker);
  page.replace("%MQTT_PORT%", String(net_config.mqtt_port));
  page.replace("%MQTT_USER%", net_config.mqtt_username);
  page.replace("%MQTT_PASS%", "");  // Don't echo password back
  page.replace("%MQTT_TOPIC%", net_config.mqtt_base_topic);
  return page;
}

void handle_config_page() {
  webServer.send(200, "text/html", build_config_page());
}

void handle_save_config() {
  // Read form values with length validation
  strlcpy(net_config.wifi_ssid, webServer.arg("ssid").c_str(), sizeof(net_config.wifi_ssid));
  strlcpy(net_config.mqtt_broker, webServer.arg("mqtt_broker").c_str(), sizeof(net_config.mqtt_broker));
  strlcpy(net_config.mqtt_username, webServer.arg("mqtt_user").c_str(), sizeof(net_config.mqtt_username));
  strlcpy(net_config.mqtt_base_topic, webServer.arg("mqtt_topic").c_str(), sizeof(net_config.mqtt_base_topic));
  net_config.mqtt_port = webServer.arg("mqtt_port").toInt();

  // Only update passwords if non-empty (allows keeping existing)
  String wifi_pass = webServer.arg("wifi_pass");
  if (wifi_pass.length() > 0) {
    strlcpy(net_config.wifi_password, wifi_pass.c_str(), sizeof(net_config.wifi_password));
  }
  String mqtt_pass = webServer.arg("mqtt_pass");
  if (mqtt_pass.length() > 0) {
    strlcpy(net_config.mqtt_password, mqtt_pass.c_str(), sizeof(net_config.mqtt_password));
  }

  // Validate port range
  if (net_config.mqtt_port == 0) net_config.mqtt_port = 1883;

  save_config();
  build_topics();

  webServer.send(200, "text/html", FPSTR(SAVE_PAGE));
  delay(1000);
  ESP.restart();
}

// ============================================================
// Non-blocking Network Connection
// ============================================================

/** Begin WiFi connection attempt (non-blocking) */
void start_wifi_connect() {
  if (!has_wifi_config()) {
    start_ap_mode();
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(net_config.wifi_ssid, net_config.wifi_password);
  wifi_connect_start = millis();
  conn_state = CONN_WIFI_CONNECTING;
  Serial.printf("Connecting to WiFi: %s\n", net_config.wifi_ssid);
}

/** 
 * Non-blocking connection state machine.
 * Call this every loop iteration. Buttons remain responsive.
 */
void update_connection() {
  switch (conn_state) {
    case CONN_DISCONNECTED:
      start_wifi_connect();
      break;

    case CONN_WIFI_CONNECTING:
      if (WiFi.status() == WL_CONNECTED) {
        conn_state = CONN_WIFI_CONNECTED;
        Serial.printf("WiFi connected. IP: %s\n", WiFi.localIP().toString().c_str());
      } else if (millis() - wifi_connect_start > WIFI_CONNECT_TIMEOUT_MS) {
        // WiFi connection timed out - start AP for configuration
        Serial.println("WiFi connection timeout. Starting config portal.");
        start_ap_mode();
      }
      break;

    case CONN_WIFI_CONNECTED:
      // Start web server on local network for config access
      start_local_webserver();
      // Set up MQTT and attempt connection
      mqttClient.setServer(net_config.mqtt_broker, net_config.mqtt_port);
      mqttClient.setCallback(mqtt_callback);
      conn_state = CONN_MQTT_CONNECTING;
      last_mqtt_attempt = 0;  // Force immediate attempt
      break;

    case CONN_MQTT_CONNECTING:
      webServer.handleClient();
      if (WiFi.status() != WL_CONNECTED) {
        conn_state = CONN_DISCONNECTED;
        break;
      }
      // Attempt MQTT connection periodically (non-blocking)
      if (millis() - last_mqtt_attempt > MQTT_RECONNECT_INTERVAL_MS) {
        last_mqtt_attempt = millis();
        String client_id = "esp32-fan-" + String(WiFi.macAddress());
        Serial.printf("MQTT connecting to %s:%d...\n", net_config.mqtt_broker, net_config.mqtt_port);
        if (mqttClient.connect(client_id.c_str(), net_config.mqtt_username, net_config.mqtt_password)) {
          mqttClient.subscribe(topic_subscribe);
          conn_state = CONN_MQTT_CONNECTED;
          Serial.println("MQTT connected.");
          publish_current_state();
        } else {
          Serial.printf("MQTT failed, rc=%d\n", mqttClient.state());
        }
      }
      break;

    case CONN_MQTT_CONNECTED:
      webServer.handleClient();
      if (WiFi.status() != WL_CONNECTED) {
        conn_state = CONN_DISCONNECTED;
      } else if (!mqttClient.connected()) {
        conn_state = CONN_MQTT_CONNECTING;
      }
      break;

    case CONN_AP_MODE:
      dnsServer.processNextRequest();
      webServer.handleClient();
      break;
  }
}

/** Publish the current fan state (called after MQTT reconnect) */
void publish_current_state() {
  if (!mqttClient.connected()) return;

  char tmp[15];
  snprintf(tmp, sizeof(tmp), "%d", last_spd);
  mqttClient.publish(spd_topic, tmp);
  mqttClient.publish(on_topic, last_spd > 0 ? "t" : "f");
  snprintf(tmp, sizeof(tmp), "%u", pwm);
  mqttClient.publish(pwm_topic, tmp);
  mqttClient.publish(led_topic, pwm > 0 ? "t" : "f");
}

// ============================================================
// Light Sensor
// ============================================================

void init_light_sensor() {
  pinMode(LIGHT_SENSOR_ENABLE_PIN, OUTPUT);
  pinMode(LIGHT_SENSOR_PIN, INPUT);
}

/** Read ambient light level (0-1023, higher = brighter) */
uint16_t get_light() {
  digitalWrite(LIGHT_SENSOR_ENABLE_PIN, HIGH);
  uint16_t reading = analogRead(LIGHT_SENSOR_PIN);
  digitalWrite(LIGHT_SENSOR_ENABLE_PIN, LOW);
  return (8191 - reading) >> 3;
}

/** Calculate new brightness target based on ambient light change */
uint16_t update_pwm_targets() {
  uint16_t cur_light = get_light();
  int32_t target_pwm = (int32_t)pwm + cur_light - last_light;
  target_pwm = constrain(target_pwm, 1, 1023);
  last_light = cur_light;
  return (uint16_t)target_pwm;
}

// ============================================================
// Fan Speed Control
// ============================================================

/** Set initial fan speed on boot (no relay off sequence needed) */
void init_fan_speed(uint8_t spd) {
  if (spd >= NUM_OF_SPEEDS) return;

  leds[spd].on();
  if (spd == 0) {
    last_spd2 = last_spd;
  } else {
    relays[spd - 1].on();
  }
  last_spd = spd;

  EEPROM.put(SPEED_ADDR, last_spd);
  EEPROM.commit();

  publish_speed_state();
}

/** Change fan speed with proper relay sequencing */
void set_fan_speed(uint8_t spd) {
  if (spd >= NUM_OF_SPEEDS) return;

  if (spd != last_spd) {
    leds[last_spd].off();
    leds[spd].on();

    // Turn off current relay before engaging new one (break-before-make)
    if (last_spd != 0) {
      relays[last_spd - 1].off();
      delay(15);
    }

    if (spd == 0) {
      last_spd2 = last_spd;  // Remember last active speed for toggle
    } else {
      relays[spd - 1].on();
    }

    last_spd = spd;
  }

  EEPROM.put(SPEED_ADDR, last_spd);
  EEPROM.commit();

  publish_speed_state();
}

/** Publish speed and on/off state via MQTT */
void publish_speed_state() {
  if (!mqttClient.connected()) return;

  char tmp[5];
  snprintf(tmp, sizeof(tmp), "%d", last_spd);
  mqttClient.publish(spd_topic, tmp);
  mqttClient.publish(on_topic, last_spd > 0 ? "t" : "f");
}

// ============================================================
// LED Brightness Control
// ============================================================

/** Set LED brightness level and persist to EEPROM */
void set_pwm(uint16_t level) {
  if (pwm == level) return;

  pwm = level;
  EEPROM.put(BRIGHTNESS_ADDR, pwm);
  EEPROM.commit();

  if (!mqttClient.connected()) return;

  char tmp[15];
  snprintf(tmp, sizeof(tmp), "%u", pwm);
  mqttClient.publish(pwm_topic, tmp);
  mqttClient.publish(led_topic, pwm > 0 ? "t" : "f");
}

// ============================================================
// Temperature Sensor
// ============================================================

void setup_onewire() {
#ifdef PWR_CTRL_PIN
  #ifndef CONFIG_PWR_CTRL_ENABLED
    #error "CONFIG_PWR_CTRL_ENABLED needs to be enabled"
  #endif
  new (&_ow) OneWireNg_CurrentPlatform(ONE_WIRE_PIN, PWR_CTRL_PIN, false);
#else
  new (&_ow) OneWireNg_CurrentPlatform(ONE_WIRE_PIN, false);
#endif

  DSTherm drv(_ow);

#if (CONFIG_MAX_SRCH_FILTERS > 0)
  static_assert(CONFIG_MAX_SRCH_FILTERS >= DSTherm::SUPPORTED_SLAVES_NUM,
      "CONFIG_MAX_SRCH_FILTERS too small");
  drv.filterSupportedSlaves();
#endif
}

/** Read all temperature sensors and publish via MQTT */
void get_temps_and_publish() {
  if (!mqttClient.connected()) return;

  DSTherm drv(_ow);
  Placeholder<DSTherm::Scratchpad> _scrpd;

  drv.convertTempAll(DSTherm::SCAN_BUS, PARASITE_POWER);

  for (const auto &id : (OneWireNg &)_ow) {
    if (DSTherm::getFamilyName(id) != NULL) {
      if (drv.readScratchpad(id, &_scrpd) == OneWireNg::EC_SUCCESS) {
        char tmp[15];
        long temp = ((DSTherm::Scratchpad &)_scrpd).getTemp();
        snprintf(tmp, sizeof(tmp), "%.2f", (float)temp / 1000.0f);
        mqttClient.publish(temp_topic, tmp);
      } else {
        Serial.println("Temperature read: invalid CRC");
      }
    }
  }
}

// ============================================================
// Debug: Analog Button Reading
// ============================================================

/** Publish the raw analog reading from the button pin for calibration/debug */
void publish_button_reading() {
  if (!mqttClient.connected()) return;

  uint16_t reading = BfButtonManager::printReading(ANALOG_BUTTONS_PIN);
  char tmp[10];
  snprintf(tmp, sizeof(tmp), "%u", reading);
  mqttClient.publish(btn_debug_topic, tmp);
}

// ============================================================
// MQTT Callback
// ============================================================

/** Parse a byte buffer as an unsigned integer */
int parse_payload_int(byte *payload, unsigned int length) {
  int result = 0;
  for (unsigned int i = 0; i < length; i++) {
    if (payload[i] < '0' || payload[i] > '9') break;
    result = result * 10 + (payload[i] - '0');
  }
  return result;
}

/** Handle incoming MQTT messages */
void mqtt_callback(char *topic, byte *payload, unsigned int length) {
  Serial.printf("MQTT [%s] (%u): %.*s\n", topic, length, length, payload);

  if (strcmp(topic, pwm_set_topic) == 0) {
    set_pwm(parse_payload_int(payload, length));
  } else if (strcmp(topic, spd_set_topic) == 0) {
    set_fan_speed(parse_payload_int(payload, length));
  } else if (strcmp(topic, led_set_topic) == 0) {
    if (length > 0 && payload[0] == 'f') {
      set_pwm(0);
    }
  } else if (strcmp(topic, on_set_topic) == 0) {
    if (length > 0 && payload[0] == 'f') {
      set_fan_speed(0);
    } else if (length > 0 && payload[0] == 't') {
      set_fan_speed(last_spd2);
    }
  }
}

// ============================================================
// Button Handlers
// ============================================================

void press_handler(BfButton *btn, BfButton::press_pattern_t pattern) {
  set_fan_speed(btn->getID());
  Serial.printf("Button %d: %s\n", btn->getID(),
    pattern == BfButton::SINGLE_PRESS ? "single" :
    pattern == BfButton::DOUBLE_PRESS ? "double" : "long");
}

/** Long-press on button 0 toggles LED on/off */
void toggle_pwm_handler(BfButton *btn, BfButton::press_pattern_t pattern) {
  Serial.println("LED toggled");
  set_pwm(pwm == 0 ? get_light() : 0);
  last_light = pwm;
}

// ============================================================
// Timer ISRs
// ============================================================

void IRAM_ATTR on_brightness_timer() {
  flag_brightness = true;
}

void IRAM_ATTR on_pwm_animate_timer() {
  flag_pwm_animate = true;
}

void IRAM_ATTR on_temperature_timer() {
  flag_temperature = true;
}

// ============================================================
// Setup
// ============================================================

void setup() {
  Serial.begin(115200);

  // Load persisted brightness from EEPROM
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(BRIGHTNESS_ADDR, pwm);
  last_light = pwm;
  true_pwm = pwm;

  // Initialize LEDs with stored brightness
  for (LED &led : leds) {
    led.set_brightness(pwm);
  }
  leds[0].on();  // Indicate power-on

  Serial.printf("Restored brightness: %u\n", pwm);

  // Load network configuration from NVS
  load_config();
  build_topics();

  // Set up buttons (works immediately, no network needed)
  btn1.onPress(press_handler);
  btn1.onPressFor(toggle_pwm_handler, 1000);
  manager.addButton(&btn1, 5300, 5800);

  btn2.onPress(press_handler);
  manager.addButton(&btn2, 5900, 6500);

  btn3.onPress(press_handler);
  manager.addButton(&btn3, 6700, 7300);

  btn4.onPress(press_handler);
  manager.addButton(&btn4, 7900, 8200);

  pinMode(ANALOG_BUTTONS_PIN, INPUT);
  manager.begin();

  // Initialize peripherals
  init_light_sensor();
  setup_onewire();

  // Start non-blocking WiFi connection
  start_wifi_connect();

  // Set up hardware timers
  timer[0] = timerBegin(0, 80, true);
  timerAttachInterrupt(timer[0], &on_brightness_timer, true);
  timerAlarmWrite(timer[0], 1000000UL * AUTOBRIGHTNESS_INTERVAL_S, true);
  timerAlarmEnable(timer[0]);

  timer[1] = timerBegin(2, 80, true);
  timerAttachInterrupt(timer[1], &on_pwm_animate_timer, true);
  timerAlarmWrite(timer[1], PWM_ANIMATION_INTERVAL_US, true);
  timerAlarmEnable(timer[1]);

  timer[2] = timerBegin(3, 80, true);
  timerAttachInterrupt(timer[2], &on_temperature_timer, true);
  timerAlarmWrite(timer[2], 1000000UL * TEMPERATURE_INTERVAL_S, true);
  timerAlarmEnable(timer[2]);

  delay(1000);

  // Turn off startup indication LEDs
  for (LED &led : leds) {
    led.off();
  }

  // Restore last fan speed
  uint8_t saved_spd = 0;
  EEPROM.get(SPEED_ADDR, saved_spd);
  Serial.printf("Restored speed: %u\n", saved_spd);
  init_fan_speed(saved_spd);
}

// ============================================================
// Main Loop
// ============================================================

void loop() {
  // Buttons always responsive regardless of connection state
  manager.loop();

  // Non-blocking network management
  update_connection();

  // Process MQTT messages if connected
  if (conn_state == CONN_MQTT_CONNECTED) {
    mqttClient.loop();
  }

  // Auto-brightness adjustment
  if (flag_brightness) {
    set_pwm(update_pwm_targets());
    flag_brightness = false;
  }

  // Smooth PWM animation (ramp toward target)
  if (flag_pwm_animate && true_pwm != pwm) {
    true_pwm += (pwm > true_pwm) ? 1 : -1;
    for (LED &led : leds) {
      led.set_brightness(true_pwm);
    }
    flag_pwm_animate = false;
  }

  // Periodic temperature reading and publish
  if (flag_temperature) {
    get_temps_and_publish();
    publish_button_reading();
    flag_temperature = false;
  }
}
