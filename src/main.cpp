#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

#include <algorithm>
#include <vector>
#include <cmath>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <cctype>

#include <esp_sleep.h>
#include <esp_system.h>
#include <driver/gpio.h>

// ============================================================
// PIN CONFIGURATION
// ============================================================

constexpr uint8_t MAX_CS         = 16;
constexpr uint8_t MAX_SDI        = 17;
constexpr uint8_t MAX_SDO        = 18;
constexpr uint8_t MAX_CLK        = 19;
constexpr uint8_t BAT_PIN        = 13;
constexpr uint8_t SENSOR_PWR_PIN = 21;

/*
 * Optional configuration button:
 * Connect a normally-open momentary button between GPIO22 and GND.
 * Hold it while powering/resetting the ESP32 to open the setup portal.
 */
#define CONFIG_BUTTON_PIN 22

// ============================================================
// SECURITY
// ============================================================

#ifndef CONFIG_AP_PASSWORD
#define CONFIG_AP_PASSWORD "tempsensor"
#endif

static_assert(
    sizeof(CONFIG_AP_PASSWORD) - 1 >= 8,
    "CONFIG_AP_PASSWORD must contain at least 8 characters");

static_assert(
    sizeof(CONFIG_AP_PASSWORD) - 1 <= 63,
    "CONFIG_AP_PASSWORD must not exceed 63 characters");

// ============================================================
// MEASUREMENT AND NETWORK CONSTANTS
// ============================================================

constexpr float RREF_OHMS     = 430.0f;
constexpr float RNOMINAL_OHMS = 100.0f;

// Calibrated divider/ADC multiplier supplied for this hardware.
constexpr float BAT_CALIB = 2.026f;

/*
 * Below this no Wi-Fi connection is attempted. This provides margin
 * for the MCP1825 dropout and ESP32 Wi-Fi current peaks.
 */
constexpr float WIFI_BATTERY_CUTOFF_V = 3.45f;
constexpr float LOW_BATTERY_WARNING_V = 3.60f;

constexpr uint32_t DEFAULT_SLEEP_MINUTES = 10;
constexpr uint32_t MIN_SLEEP_MINUTES     = 1;
constexpr uint32_t MAX_SLEEP_MINUTES     = 1440;

constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;
constexpr uint16_t MQTT_SOCKET_TIMEOUT_S   = 4;
constexpr uint8_t MQTT_CONNECT_ATTEMPTS    = 2;
constexpr uint16_t CONFIG_PORTAL_TIMEOUT_S = 180;

constexpr bool MQTT_RETAIN_MESSAGE = true;

constexpr size_t MQTT_HOST_CAPACITY  = 64;
constexpr size_t MQTT_TOPIC_CAPACITY = 96;
constexpr size_t MQTT_USER_CAPACITY  = 33;
constexpr size_t MQTT_PASS_CAPACITY  = 65;

constexpr size_t MQTT_PACKET_BUFFER_SIZE = 896;

constexpr char DEFAULT_MQTT_HOST[]  = "192.168.1.10";
constexpr char DEFAULT_MQTT_TOPIC[] = "hangar/sensor1";
constexpr uint16_t DEFAULT_MQTT_PORT = 1883;
constexpr float DEFAULT_TEMP_OFFSET  = 0.0f;

// ============================================================
// MAX31865 REGISTERS AND CONFIGURATION
// ============================================================

constexpr uint8_t MAX31865_REG_CONFIG     = 0x00;
constexpr uint8_t MAX31865_REG_RTD_MSB    = 0x01;
constexpr uint8_t MAX31865_REG_FAULT_STAT = 0x07;

constexpr uint8_t MAX31865_CFG_VBIAS      = 0x80;
constexpr uint8_t MAX31865_CFG_MODE_AUTO  = 0x40;
constexpr uint8_t MAX31865_CFG_1SHOT      = 0x20;
constexpr uint8_t MAX31865_CFG_3WIRE      = 0x10;
constexpr uint8_t MAX31865_CFG_FAULT_CLEAR = 0x02;
constexpr uint8_t MAX31865_CFG_50HZ_FILTER = 0x01;

constexpr uint8_t MAX31865_BASE_CONFIG =
    MAX31865_CFG_3WIRE |
    MAX31865_CFG_50HZ_FILTER;

constexpr uint8_t MAX31865_CONFIG_VERIFY_MASK =
    MAX31865_CFG_VBIAS |
    MAX31865_CFG_MODE_AUTO |
    MAX31865_CFG_1SHOT |
    MAX31865_CFG_3WIRE |
    MAX31865_CFG_50HZ_FILTER;

// ============================================================
// CONFIGURATION TYPES
// ============================================================

struct Settings {
  char mqttHost[MQTT_HOST_CAPACITY];
  uint16_t mqttPort;

  char mqttTopic[MQTT_TOPIC_CAPACITY];
  char mqttUser[MQTT_USER_CAPACITY];
  char mqttPassword[MQTT_PASS_CAPACITY];

  uint32_t sleepMinutes;
  float temperatureOffset;

  char deviceName[33];
};

enum class TemperatureError : uint8_t {
  None,
  SpiCommunication,
  Max31865Fault,
  ResistanceRange,
  MathError
};

struct TemperatureReading {
  bool valid;
  float celsius;
  float resistance;
  uint16_t rawCode;
  uint8_t fault;
  TemperatureError error;
};

struct BatteryReading {
  bool valid;
  float voltage;
  float percentage;
};

struct Measurements {
  TemperatureReading temperature;
  BatteryReading battery;
};

enum class PublishResult : uint8_t {
  Success,
  SkippedLowBattery,
  NoWiFiCredentials,
  WiFiFailed,
  MqttFailed,
  SerializationFailed,
  PublishFailed
};

// ============================================================
// GLOBAL OBJECTS
// ============================================================

WiFiClient networkClient;
PubSubClient mqttClient(networkClient);

bool sensorPowered = false;
bool shouldSaveConfig = false;

// ============================================================
// RTC-PERSISTENT STATE
// ============================================================

constexpr uint32_t RTC_STATE_MAGIC = 0x51A7C10Du;

RTC_DATA_ATTR uint32_t rtcStateMagic = 0;
RTC_DATA_ATTR uint32_t rtcSequence = 0;
RTC_DATA_ATTR uint16_t rtcNetworkFailures = 0;

// ============================================================
// GENERAL HELPERS
// ============================================================

uint32_t atLeast(uint32_t value, uint32_t minimum) {
  return value < minimum ? minimum : value;
}

bool isBoundedCString(
    const char* value,
    size_t capacity,
    bool allowEmpty) {

  if (value == nullptr || capacity == 0) {
    return false;
  }

  const size_t length = strnlen(value, capacity);

  if (length >= capacity) {
    return false;
  }

  if (!allowEmpty && length == 0) {
    return false;
  }

  return true;
}

bool containsControlCharacters(const char* value) {
  if (value == nullptr) {
    return true;
  }

  for (const unsigned char* p =
           reinterpret_cast<const unsigned char*>(value);
       *p != '\0';
       ++p) {

    if (*p < 0x20 || *p == 0x7F) {
      return true;
    }
  }

  return false;
}

bool containsHtmlMetaCharacter(const char* value) {
  if (value == nullptr) {
    return true;
  }

  while (*value != '\0') {
    switch (*value) {
      case '<':
      case '>':
      case '&':
      case '"':
      case '\'':
        return true;

      default:
        break;
    }

    ++value;
  }

  return false;
}

bool copyStringChecked(
    const String& source,
    char* destination,
    size_t capacity,
    bool allowEmpty) {

  const size_t length = source.length();

  if ((!allowEmpty && length == 0) || length >= capacity) {
    return false;
  }

  memcpy(destination, source.c_str(), length);
  destination[length] = '\0';

  return true;
}

bool parseUnsignedStrict(
    const char* text,
    uint32_t minimum,
    uint32_t maximum,
    uint32_t& output) {

  if (text == nullptr) {
    return false;
  }

  while (std::isspace(static_cast<unsigned char>(*text))) {
    ++text;
  }

  if (*text == '\0' || *text == '-') {
    return false;
  }

  errno = 0;
  char* end = nullptr;
  const unsigned long value = strtoul(text, &end, 10);

  if (text == end || errno == ERANGE) {
    return false;
  }

  while (std::isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }

  if (*end != '\0' ||
      value < minimum ||
      value > maximum) {
    return false;
  }

  output = static_cast<uint32_t>(value);
  return true;
}

bool parseFloatStrict(
    const char* text,
    float minimum,
    float maximum,
    float& output) {

  if (text == nullptr) {
    return false;
  }

  while (std::isspace(static_cast<unsigned char>(*text))) {
    ++text;
  }

  if (*text == '\0') {
    return false;
  }

  errno = 0;
  char* end = nullptr;
  const float value = strtof(text, &end);

  if (text == end ||
      errno == ERANGE ||
      !std::isfinite(value)) {
    return false;
  }

  while (std::isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }

  if (*end != '\0' ||
      value < minimum ||
      value > maximum) {
    return false;
  }

  output = value;
  return true;
}

float roundTo(float value, float multiplier) {
  return roundf(value * multiplier) / multiplier;
}

void createMacText(char* output, size_t outputSize) {
  const uint64_t mac = ESP.getEfuseMac();

  snprintf(
      output,
      outputSize,
      "%04X%08X",
      static_cast<unsigned>((mac >> 32) & 0xFFFFu),
      static_cast<unsigned>(mac & 0xFFFFFFFFu));
}

void createClientId(char* output, size_t outputSize) {
  char macText[13];
  createMacText(macText, sizeof(macText));

  snprintf(
      output,
      outputSize,
      "climate-%s",
      macText);
}

void createSetupApName(char* output, size_t outputSize) {
  char macText[13];
  createMacText(macText, sizeof(macText));

  snprintf(
      output,
      outputSize,
      "Sensor-Setup-%s",
      macText + 6);
}

// ============================================================
// SETTINGS VALIDATION
// ============================================================

Settings makeDefaultSettings() {
  Settings settings{};

  snprintf(
      settings.mqttHost,
      sizeof(settings.mqttHost),
      "%s",
      DEFAULT_MQTT_HOST);

  settings.mqttPort = DEFAULT_MQTT_PORT;

  snprintf(
      settings.mqttTopic,
      sizeof(settings.mqttTopic),
      "%s",
      DEFAULT_MQTT_TOPIC);

  settings.mqttUser[0] = '\0';
  settings.mqttPassword[0] = '\0';

  settings.sleepMinutes = DEFAULT_SLEEP_MINUTES;
  settings.temperatureOffset = DEFAULT_TEMP_OFFSET;

  settings.deviceName[0] = '\0';

  return settings;
}

bool isValidMqttHost(const char* host) {
  if (!isBoundedCString(host, MQTT_HOST_CAPACITY, false) ||
      containsControlCharacters(host) ||
      containsHtmlMetaCharacter(host)) {
    return false;
  }

  if (strstr(host, "://") != nullptr) {
    return false;
  }

  for (const unsigned char* p =
           reinterpret_cast<const unsigned char*>(host);
       *p != '\0';
       ++p) {

    if (std::isspace(*p) ||
        *p == '/' ||
        *p == '\\' ||
        *p == '?' ||
        *p == '#') {
      return false;
    }
  }

  return true;
}

bool isValidMqttTopic(const char* topic) {
  if (!isBoundedCString(topic, MQTT_TOPIC_CAPACITY, false) ||
      containsControlCharacters(topic) ||
      containsHtmlMetaCharacter(topic)) {
    return false;
  }

  if (strchr(topic, '#') != nullptr ||
      strchr(topic, '+') != nullptr) {
    return false;
  }

  return true;
}

bool validateSettings(const Settings& settings) {
  if (!isValidMqttHost(settings.mqttHost)) {
    return false;
  }

  if (settings.mqttPort < 1) {
    return false;
  }

  if (!isValidMqttTopic(settings.mqttTopic)) {
    return false;
  }

  if (!isBoundedCString(
          settings.mqttUser,
          MQTT_USER_CAPACITY,
          true) ||
      containsControlCharacters(settings.mqttUser) ||
      containsHtmlMetaCharacter(settings.mqttUser)) {
    return false;
  }

  if (!isBoundedCString(
          settings.mqttPassword,
          MQTT_PASS_CAPACITY,
          true) ||
      containsControlCharacters(settings.mqttPassword)) {
    return false;
  }

  if (settings.mqttUser[0] == '\0' &&
      settings.mqttPassword[0] != '\0') {
    return false;
  }

  if (settings.sleepMinutes < MIN_SLEEP_MINUTES ||
      settings.sleepMinutes > MAX_SLEEP_MINUTES) {
    return false;
  }

  if (!std::isfinite(settings.temperatureOffset) ||
      settings.temperatureOffset < -20.0f ||
      settings.temperatureOffset > 20.0f) {
    return false;
  }

  if (!isBoundedCString(settings.deviceName, 33, true) ||
      containsControlCharacters(settings.deviceName) ||
      containsHtmlMetaCharacter(settings.deviceName)) {
    return false;
  }

  return true;
}

// ============================================================
// PREFERENCES STORAGE AND LEGACY MIGRATION
// ============================================================

constexpr char PREFERENCES_NAMESPACE[] = "sensor_cfg";
constexpr uint16_t SETTINGS_VERSION = 2;

bool saveSettings(const Settings& settings) {
  if (!validateSettings(settings)) {
    return false;
  }

  Preferences preferences;

  if (!preferences.begin(PREFERENCES_NAMESPACE, false)) {
    Serial.println("[CFG] Cannot open Preferences for writing");
    return false;
  }

  bool ok = true;

  if (preferences.putUShort("ver", 0) == 0) {
    ok = false;
  }

  if (preferences.putString("host", settings.mqttHost) == 0) {
    ok = false;
  }

  if (preferences.putUShort("mport", settings.mqttPort) == 0) {
    ok = false;
  }

  if (preferences.putString("topic", settings.mqttTopic) == 0) {
    ok = false;
  }

  if (settings.mqttUser[0] != '\0') {
    if (preferences.putString("user", settings.mqttUser) == 0) {
      ok = false;
    }
  } else {
    preferences.remove("user");
  }

  if (settings.mqttPassword[0] != '\0') {
    if (preferences.putString(
            "mpass",
            settings.mqttPassword) == 0) {
      ok = false;
    }
  } else {
    preferences.remove("mpass");
  }

  if (preferences.putUInt(
          "slpmin",
          settings.sleepMinutes) == 0) {
    ok = false;
  }

  if (preferences.putFloat(
          "toffset",
          settings.temperatureOffset) == 0) {
    ok = false;
  }

  if (settings.deviceName[0] != '\0') {
    if (preferences.putString("dname", settings.deviceName) == 0) {
      ok = false;
    }
  } else {
    preferences.remove("dname");
  }

  if (ok) {
    if (preferences.putUShort(
            "ver",
            SETTINGS_VERSION) == 0) {
      ok = false;
    }
  }

  if (!ok) {
    preferences.putUShort("ver", 0);
  }

  preferences.end();

  Serial.println(
      ok
          ? "[CFG] Configuration saved"
          : "[CFG] Configuration save failed");

  return ok;
}

bool readVersionedSettings(
    Preferences& preferences,
    Settings& settings) {

  Settings candidate = makeDefaultSettings();

  const String host =
      preferences.getString("host", "");

  const String topic =
      preferences.getString("topic", "");

  const String user =
      preferences.getString("user", "");

  const String password =
      preferences.getString("mpass", "");
    
  const String dname = 
      preferences.getString("dname", "");

  if (!copyStringChecked(
          host,
          candidate.mqttHost,
          sizeof(candidate.mqttHost),
          false) ||
      !copyStringChecked(
          topic,
          candidate.mqttTopic,
          sizeof(candidate.mqttTopic),
          false) ||
      !copyStringChecked(
          user,
          candidate.mqttUser,
          sizeof(candidate.mqttUser),
          true) ||
      !copyStringChecked(
          password,
          candidate.mqttPassword,
          sizeof(candidate.mqttPassword),
          true) ||
      !copyStringChecked(
          dname, 
          candidate.deviceName, 
          sizeof(candidate.deviceName), 
          true)) {
    return false;
  }

  candidate.mqttPort =
      preferences.getUShort("mport", 0);

  candidate.sleepMinutes =
      preferences.getUInt("slpmin", 0);

  candidate.temperatureOffset =
      preferences.getFloat("toffset", NAN);

  if (!validateSettings(candidate)) {
    return false;
  }

  settings = candidate;
  return true;
}

bool readLegacySettings(
    Preferences& preferences,
    Settings& settings) {

  const bool legacyFound =
      preferences.isKey("server") ||
      preferences.isKey("port") ||
      preferences.isKey("topic") ||
      preferences.isKey("sleep") ||
      preferences.isKey("t_offset");

  if (!legacyFound) {
    return false;
  }

  Settings candidate = makeDefaultSettings();

  String host =
      preferences.getString("server", DEFAULT_MQTT_HOST);

  String portText =
      preferences.getString("port", "1883");

  String topic =
      preferences.getString("topic", DEFAULT_MQTT_TOPIC);

  String sleepText =
      preferences.getString("sleep", "10");

  String offsetText =
      preferences.getString("t_offset", "0.0");

  host.trim();
  topic.trim();

  uint32_t port = 0;
  uint32_t sleepMinutes = 0;
  float offset = 0.0f;

  if (!copyStringChecked(
          host,
          candidate.mqttHost,
          sizeof(candidate.mqttHost),
          false) ||
      !copyStringChecked(
          topic,
          candidate.mqttTopic,
          sizeof(candidate.mqttTopic),
          false) ||
      !parseUnsignedStrict(
          portText.c_str(),
          1,
          65535,
          port) ||
      !parseUnsignedStrict(
          sleepText.c_str(),
          MIN_SLEEP_MINUTES,
          MAX_SLEEP_MINUTES,
          sleepMinutes) ||
      !parseFloatStrict(
          offsetText.c_str(),
          -20.0f,
          20.0f,
          offset)) {
    return false;
  }

  candidate.mqttPort =
      static_cast<uint16_t>(port);

  candidate.sleepMinutes = sleepMinutes;
  candidate.temperatureOffset = offset;
  candidate.mqttUser[0] = '\0';
  candidate.mqttPassword[0] = '\0';

  if (!validateSettings(candidate)) {
    return false;
  }

  settings = candidate;
  return true;
}

bool loadSettings(Settings& settings) {
  settings = makeDefaultSettings();

  Preferences preferences;

  if (!preferences.begin(PREFERENCES_NAMESPACE, true)) {
    Serial.println("[CFG] No Preferences namespace; using defaults");
    return false;
  }

  const uint16_t version =
      preferences.getUShort("ver", 0);

  bool valid = false;
  bool migrateLegacy = false;

  if (version == SETTINGS_VERSION) {
    valid = readVersionedSettings(preferences, settings);
  } else if (version == 0) {
    valid = readLegacySettings(preferences, settings);
    migrateLegacy = valid;
  }

  preferences.end();

  if (!valid) {
    settings = makeDefaultSettings();
    Serial.println("[CFG] Invalid or missing configuration; using defaults");
    return false;
  }

  if (migrateLegacy) {
    Serial.println("[CFG] Migrating old string configuration");
    saveSettings(settings);
  }

  return true;
}

// ============================================================
// SOFTWARE BIT-BANG SPI FOR MAX31865
// ============================================================

void maxWrite8(uint8_t reg, uint8_t data) {
  digitalWrite(MAX_CS, LOW);
  uint8_t addr = 0x80 | reg;
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    digitalWrite(MAX_SDI, (addr >> i) & 0x01);
    digitalWrite(MAX_CLK, HIGH);
  }
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    digitalWrite(MAX_SDI, (data >> i) & 0x01);
    digitalWrite(MAX_CLK, HIGH);
  }
  digitalWrite(MAX_CS, HIGH);
}

uint8_t maxRead8(uint8_t reg) {
  uint8_t data = 0;
  digitalWrite(MAX_CS, LOW);
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    digitalWrite(MAX_SDI, (reg >> i) & 0x01);
    digitalWrite(MAX_CLK, HIGH);
  }
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    delayMicroseconds(1);
    digitalWrite(MAX_CLK, HIGH);
    if (digitalRead(MAX_SDO)) data |= (1 << i);
  }
  digitalWrite(MAX_CS, HIGH);
  return data;
}

uint16_t maxRead16(uint8_t reg) {
  uint16_t data = 0;
  digitalWrite(MAX_CS, LOW);
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    digitalWrite(MAX_SDI, (reg >> i) & 0x01);
    digitalWrite(MAX_CLK, HIGH);
  }
  uint8_t msb = 0;
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    delayMicroseconds(1);
    digitalWrite(MAX_CLK, HIGH);
    if (digitalRead(MAX_SDO)) msb |= (1 << i);
  }
  uint8_t lsb = 0;
  for (int i = 7; i >= 0; i--) {
    digitalWrite(MAX_CLK, LOW);
    delayMicroseconds(1);
    digitalWrite(MAX_CLK, HIGH);
    if (digitalRead(MAX_SDO)) lsb |= (1 << i);
  }
  digitalWrite(MAX_CS, HIGH);
  return ((uint16_t)msb << 8) | lsb;
}

void maxClearFault() {
  uint8_t cfg = maxRead8(MAX31865_REG_CONFIG);
  cfg &= ~MAX31865_CFG_FAULT_CLEAR;  
  cfg |= 0x02;                      
  maxWrite8(MAX31865_REG_CONFIG, cfg & ~MAX31865_CFG_VBIAS); 
  delay(1);
  maxWrite8(MAX31865_REG_CONFIG, cfg);  
  delay(1);
  maxWrite8(MAX31865_REG_CONFIG, cfg & ~MAX31865_CFG_FAULT_CLEAR); 
}

// ============================================================
// SAFE SENSOR POWER AND GPIO STATES
// ============================================================

void releaseSensorGpioHolds() {
  gpio_deep_sleep_hold_dis();

  gpio_hold_dis(static_cast<gpio_num_t>(MAX_CS));
  gpio_hold_dis(static_cast<gpio_num_t>(MAX_CLK));
  gpio_hold_dis(static_cast<gpio_num_t>(MAX_SDI));
  gpio_hold_dis(static_cast<gpio_num_t>(SENSOR_PWR_PIN));
}

void setSensorPinsSafeOff() {
  pinMode(SENSOR_PWR_PIN, OUTPUT);
  digitalWrite(SENSOR_PWR_PIN, LOW);

  pinMode(MAX_CS, OUTPUT);
  pinMode(MAX_CLK, OUTPUT);
  pinMode(MAX_SDI, OUTPUT);
  pinMode(MAX_SDO, INPUT_PULLDOWN);

  digitalWrite(MAX_CS, LOW);
  digitalWrite(MAX_CLK, LOW);
  digitalWrite(MAX_SDI, LOW);
}

void sensorPowerOn() {
  if (sensorPowered) {
    return;
  }

  setSensorPinsSafeOff();

  pinMode(MAX_CS, OUTPUT);
  pinMode(MAX_CLK, OUTPUT);
  pinMode(MAX_SDI, OUTPUT);
  pinMode(MAX_SDO, INPUT);

  digitalWrite(MAX_CS, HIGH);
  digitalWrite(MAX_CLK, LOW);
  digitalWrite(MAX_SDI, LOW);

  digitalWrite(SENSOR_PWR_PIN, HIGH);

  delay(50);

  digitalWrite(MAX_CS, HIGH);
  delayMicroseconds(5);

  sensorPowered = true;
}

void sensorPowerOff() {
  if (sensorPowered) {
    maxWrite8(
        MAX31865_REG_CONFIG,
        MAX31865_BASE_CONFIG);

    delayMicroseconds(10);
  }

  pinMode(MAX_CS, OUTPUT);
  pinMode(MAX_CLK, OUTPUT);
  pinMode(MAX_SDI, OUTPUT);
  pinMode(MAX_SDO, INPUT_PULLDOWN);

  digitalWrite(MAX_CS, LOW);
  digitalWrite(MAX_CLK, LOW);
  digitalWrite(MAX_SDI, LOW);

  delayMicroseconds(5);

  pinMode(SENSOR_PWR_PIN, OUTPUT);
  digitalWrite(SENSOR_PWR_PIN, LOW);

  sensorPowered = false;
}

void holdSensorPinsLowDuringSleep() {
  sensorPowerOff();

  digitalWrite(MAX_CS, LOW);
  digitalWrite(MAX_CLK, LOW);
  digitalWrite(MAX_SDI, LOW);
  digitalWrite(SENSOR_PWR_PIN, LOW);

  gpio_hold_en(static_cast<gpio_num_t>(MAX_CS));
  gpio_hold_en(static_cast<gpio_num_t>(MAX_CLK));
  gpio_hold_en(static_cast<gpio_num_t>(MAX_SDI));
  gpio_hold_en(static_cast<gpio_num_t>(SENSOR_PWR_PIN));

  gpio_deep_sleep_hold_en();
}

// ============================================================
// PT100 CALLENDAR–VAN DUSEN CONVERSION
// ============================================================

float pt100ResistanceAtTemperature(float temperature) {
  constexpr float A = 3.9083e-3f;
  constexpr float B = -5.775e-7f;
  constexpr float C = -4.183e-12f;

  if (temperature >= 0.0f) {
    return RNOMINAL_OHMS *
           (1.0f +
            A * temperature +
            B * temperature * temperature);
  }

  return RNOMINAL_OHMS *
         (1.0f +
          A * temperature +
          B * temperature * temperature +
          C *
              (temperature - 100.0f) *
              temperature *
              temperature *
              temperature);
}

bool pt100TemperatureFromResistance(
    float resistance,
    float& temperature) {

  constexpr float A = 3.9083e-3f;
  constexpr float B = -5.775e-7f;

  if (!std::isfinite(resistance)) {
    return false;
  }

  const float minimumResistance =
      pt100ResistanceAtTemperature(-200.0f);

  const float maximumResistance =
      pt100ResistanceAtTemperature(850.0f);

  if (resistance < minimumResistance ||
      resistance > maximumResistance) {
    return false;
  }

  if (resistance >= RNOMINAL_OHMS) {
    const float ratio = resistance / RNOMINAL_OHMS;

    const float discriminant =
        A * A -
        4.0f * B * (1.0f - ratio);

    if (discriminant < 0.0f) {
      return false;
    }

    temperature =
        (-A + sqrtf(discriminant)) /
        (2.0f * B);

    return std::isfinite(temperature) &&
           temperature >= -0.1f &&
           temperature <= 850.1f;
  }

  float low = -200.0f;
  float high = 0.0f;

  for (uint8_t i = 0; i < 40; ++i) {
    const float middle = (low + high) * 0.5f;
    const float middleResistance =
        pt100ResistanceAtTemperature(middle);

    if (middleResistance < resistance) {
      low = middle;
    } else {
      high = middle;
    }
  }

  temperature = (low + high) * 0.5f;
  return std::isfinite(temperature);
}

// ============================================================
// MAX31865 TEMPERATURE MEASUREMENT
// ============================================================

TemperatureReading readTemperatureOneShot(float offset) {
  TemperatureReading result{};

  result.valid = false;
  result.celsius = NAN;
  result.resistance = NAN;
  result.rawCode = 0;
  result.fault = 0;
  result.error = TemperatureError::SpiCommunication;

  maxClearFault();

  maxWrite8(
      MAX31865_REG_CONFIG,
      MAX31865_BASE_CONFIG);

  delay(1);

  const uint8_t configReadback =
      maxRead8(MAX31865_REG_CONFIG);

  if ((configReadback & MAX31865_CONFIG_VERIFY_MASK) !=
      MAX31865_BASE_CONFIG) {
    return result;
  }

  maxWrite8(
      MAX31865_REG_CONFIG,
      MAX31865_BASE_CONFIG |
          MAX31865_CFG_VBIAS);

  delay(12);

  maxWrite8(
      MAX31865_REG_CONFIG,
      MAX31865_BASE_CONFIG |
          MAX31865_CFG_VBIAS |
          MAX31865_CFG_1SHOT);

  delay(70);

  const uint16_t packedRtd =
      maxRead16(MAX31865_REG_RTD_MSB);

  maxWrite8(
      MAX31865_REG_CONFIG,
      MAX31865_BASE_CONFIG);

  result.rawCode = packedRtd >> 1;

  if ((packedRtd & 0x0001u) != 0) {
    result.fault =
        maxRead8(MAX31865_REG_FAULT_STAT);

    result.error =
        TemperatureError::Max31865Fault;

    maxClearFault();
    return result;
  }

  result.resistance =
      static_cast<float>(result.rawCode) *
      RREF_OHMS /
      32768.0f;

  float uncorrectedTemperature = NAN;

  if (!pt100TemperatureFromResistance(
          result.resistance,
          uncorrectedTemperature)) {
    result.error =
        TemperatureError::ResistanceRange;

    return result;
  }

  result.celsius =
      uncorrectedTemperature + offset;

  if (!std::isfinite(result.celsius)) {
    result.error =
        TemperatureError::MathError;

    return result;
  }

  result.valid = true;
  result.error = TemperatureError::None;

  return result;
}

TemperatureReading measureTemperature(float offset) {
  sensorPowerOn();

  const TemperatureReading result =
      readTemperatureOneShot(offset);

  sensorPowerOff();

  return result;
}

const char* temperatureStatus(
    const TemperatureReading& reading) {

  switch (reading.error) {
    case TemperatureError::None:
      return "ok";

    case TemperatureError::SpiCommunication:
      return "spi_error";

    case TemperatureError::Max31865Fault:
      return "max31865_fault";

    case TemperatureError::ResistanceRange:
      return "rtd_range_error";

    case TemperatureError::MathError:
      return "math_error";
  }

  return "unknown_error";
}

// ============================================================
// BATTERY MEASUREMENT
// ============================================================

float estimateBatteryPercentage(float voltage) {
  static const float voltageTable[] = {
      4.05f,
      4.00f,
      3.90f,
      3.80f,
      3.70f,
      3.60f,
      3.50f,
      3.40f,
      3.30f
  };

  static const float percentageTable[] = {
      100.0f,
      95.0f,
      80.0f,
      60.0f,
      40.0f,
      20.0f,
      10.0f,
      5.0f,
      0.0f
  };

  constexpr size_t tableSize =
      sizeof(voltageTable) /
      sizeof(voltageTable[0]);

  if (voltage >= voltageTable[0]) {
    return 100.0f;
  }

  if (voltage <= voltageTable[tableSize - 1]) {
    return 0.0f;
  }

  for (size_t i = 0; i < tableSize - 1; ++i) {
    if (voltage <= voltageTable[i] &&
        voltage >= voltageTable[i + 1]) {

      const float voltageRange =
          voltageTable[i] -
          voltageTable[i + 1];

      const float percentageRange =
          percentageTable[i] -
          percentageTable[i + 1];

      const float position =
          (voltage - voltageTable[i + 1]) /
          voltageRange;

      return percentageTable[i + 1] +
             position * percentageRange;
    }
  }

  return 0.0f;
}

BatteryReading readBattery() {
  BatteryReading result{};

  result.valid = false;
  result.voltage = NAN;
  result.percentage = NAN;

  pinMode(BAT_PIN, INPUT);

  analogReadResolution(12);
  analogSetPinAttenuation(BAT_PIN, ADC_11db);

  for (uint8_t i = 0; i < 8; ++i) {
    analogReadMilliVolts(BAT_PIN);
    delayMicroseconds(500);
  }

  constexpr size_t sampleCount = 64;
  uint32_t samples[sampleCount];

  for (size_t i = 0; i < sampleCount; ++i) {
    samples[i] = analogReadMilliVolts(BAT_PIN);
    delayMicroseconds(300);
  }

  std::sort(samples, samples + sampleCount);

  uint64_t sum = 0;
  size_t acceptedSamples = 0;

  for (size_t i = sampleCount / 4;
       i < (sampleCount * 3) / 4;
       ++i) {
    sum += samples[i];
    ++acceptedSamples;
  }

  if (acceptedSamples == 0) {
    return result;
  }

  const float adcMillivolts =
      static_cast<float>(sum) /
      static_cast<float>(acceptedSamples);

  result.voltage =
      adcMillivolts *
      BAT_CALIB /
      1000.0f;

  if (!std::isfinite(result.voltage) ||
      result.voltage < 2.50f ||
      result.voltage > 4.50f) {
    return result;
  }

  result.percentage =
      estimateBatteryPercentage(result.voltage);

  result.valid = true;
  return result;
}

// ============================================================
// NETWORK POWER CONTROL
// ============================================================

void stopNetwork() {
  if (mqttClient.connected()) {
    mqttClient.disconnect();
    delay(20);
  }

  networkClient.stop();

  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_OFF);

  delay(50);
}

Measurements takeMeasurements(float temperatureOffset) {
  stopNetwork();

  Measurements measurements{};

  measurements.temperature =
      measureTemperature(temperatureOffset);

  measurements.battery =
      readBattery();

  return measurements;
}

// ============================================================
// CONFIGURATION BUTTON AND PORTAL
// ============================================================

void saveConfigCallback() {
  shouldSaveConfig = true;
}

bool configurationButtonHeld() {
#if CONFIG_BUTTON_PIN >= 0
  pinMode(CONFIG_BUTTON_PIN, INPUT_PULLUP);
  delay(20);

  if (digitalRead(CONFIG_BUTTON_PIN) != LOW) {
    pinMode(CONFIG_BUTTON_PIN, INPUT);
    return false;
  }

  const uint32_t start = millis();

  while (millis() - start < 800) {
    if (digitalRead(CONFIG_BUTTON_PIN) != LOW) {
      pinMode(CONFIG_BUTTON_PIN, INPUT);
      return false;
    }

    delay(10);
  }

  pinMode(CONFIG_BUTTON_PIN, INPUT);
  return true;
#else
  return false;
#endif
}

bool hasSavedWiFiCredentials() {
  WiFiManager manager;
  return manager.getWiFiIsSaved();
}

String makePreviewHtml(
    const Measurements& preview) {

  String html;
  html.reserve(600);

  html += F(
      "<div class='notice'>"
      "<b>Настройка датчика</b><br>"
      "После изменения параметров нажмите Save, затем Exit."
      "</div>");

  html += F(
      "<div class='reading-card'>"
      "<h3>Предварительные показания</h3>");

  if (preview.temperature.valid) {
    html += F("<p>Температура <span>");
    html += String(preview.temperature.celsius, 2);
    html += F(" &deg;C</span></p>");
  } else {
    html += F("<p>Температура <span>");
    html += temperatureStatus(preview.temperature);

    if (preview.temperature.error ==
        TemperatureError::Max31865Fault) {
      html += F(" 0x");

      String faultHex(
          preview.temperature.fault,
          HEX);

      faultHex.toUpperCase();
      html += faultHex;
    }

    html += F("</span></p>");
  }

  if (preview.battery.valid) {
    html += F("<p>Батарея <span>");
    html += String(preview.battery.voltage, 3);
    html += F(" V / ");
    html += String(
        static_cast<int>(
            lroundf(preview.battery.percentage)));
    html += F("%</span></p>");
  } else {
    html += F(
        "<p>Батарея <span>Ошибка ADC</span></p>");
  }

  html += F("</div>");

  return html;
}

bool parsePortalSettings(
    const Settings& current,
    WiFiManagerParameter& hostParameter,
    WiFiManagerParameter& portParameter,
    WiFiManagerParameter& topicParameter,
    WiFiManagerParameter& userParameter,
    WiFiManagerParameter& passwordParameter,
    WiFiManagerParameter& sleepParameter,
    WiFiManagerParameter& offsetParameter,
    WiFiManagerParameter& nameParameter,
    Settings& output,
    String& error) {

  Settings candidate = current;

  String host =
      hostParameter.getValue() != nullptr
          ? hostParameter.getValue()
          : "";

  String topic =
      topicParameter.getValue() != nullptr
          ? topicParameter.getValue()
          : "";

  String user =
      userParameter.getValue() != nullptr
          ? userParameter.getValue()
          : "";

  String passwordEntry =
      passwordParameter.getValue() != nullptr
          ? passwordParameter.getValue()
          : "";

  host.trim();
  topic.trim();
  user.trim();

  uint32_t port = 0;
  uint32_t sleepMinutes = 0;
  float offset = 0.0f;

  if (!copyStringChecked(
          host,
          candidate.mqttHost,
          sizeof(candidate.mqttHost),
          false)) {
    error = F("Invalid MQTT host length");
    return false;
  }

  if (!parseUnsignedStrict(
          portParameter.getValue(),
          1,
          65535,
          port)) {
    error = F("MQTT port must be 1..65535");
    return false;
  }

  if (!copyStringChecked(
          topic,
          candidate.mqttTopic,
          sizeof(candidate.mqttTopic),
          false)) {
    error = F("Invalid MQTT topic length");
    return false;
  }

  if (!copyStringChecked(
          user,
          candidate.mqttUser,
          sizeof(candidate.mqttUser),
          true)) {
    error = F("Invalid MQTT username length");
    return false;
  }

  if (candidate.mqttUser[0] == '\0') {
    candidate.mqttPassword[0] = '\0';
  } else if (passwordEntry == "-") {
    candidate.mqttPassword[0] = '\0';
  } else if (passwordEntry.length() > 0) {
    if (!copyStringChecked(
            passwordEntry,
            candidate.mqttPassword,
            sizeof(candidate.mqttPassword),
            true)) {
      error = F("Invalid MQTT password length");
      return false;
    }
  }

  if (!parseUnsignedStrict(
          sleepParameter.getValue(),
          MIN_SLEEP_MINUTES,
          MAX_SLEEP_MINUTES,
          sleepMinutes)) {
    error = F("Sleep interval must be 1..1440 minutes");
    return false;
  }

  if (!parseFloatStrict(
          offsetParameter.getValue(),
          -20.0f,
          20.0f,
          offset)) {
    error = F("Temperature offset must be -20..20");
    return false;
  }

  String dname = nameParameter.getValue() != nullptr ? nameParameter.getValue() : "";
  dname.trim();

  if (!copyStringChecked(dname, candidate.deviceName, sizeof(candidate.deviceName), true)) {
    error = F("Invalid Sensor Name length");
    return false;
  }

  candidate.mqttPort =
      static_cast<uint16_t>(port);

  candidate.sleepMinutes = sleepMinutes;
  candidate.temperatureOffset = offset;

  if (!validateSettings(candidate)) {
    error = F("One or more settings are invalid");
    return false;
  }

  output = candidate;
  return true;
}

void runConfigurationPortal(
    Settings& settings,
    bool& configurationValid,
    const Measurements& preview) {

  char portText[6];
  char sleepText[6];
  char offsetText[16];

  snprintf(
      portText,
      sizeof(portText),
      "%u",
      settings.mqttPort);

  snprintf(
      sleepText,
      sizeof(sleepText),
      "%lu",
      static_cast<unsigned long>(
          settings.sleepMinutes));

  snprintf(
      offsetText,
      sizeof(offsetText),
      "%.3f",
      settings.temperatureOffset);

  const String previewHtml =
      makePreviewHtml(preview);

  static const char PORTAL_HEAD[] = R"HTML(
<style>
body {
  background: #f1f3f6;
  color: #2d3748;
  font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
}
button {
  background: linear-gradient(135deg, #3182ce, #2b6cb0);
  color: white;
  border: 0;
  border-radius: 10px;
  font-weight: 600;
  padding: 14px;
  width: 100%;
  margin-top: 15px;
}
input {
  border: 2px solid #e2e8f0;
  border-radius: 10px;
  padding: 12px;
  font-size: 16px;
}
.notice {
  background: #e2e8f0;
  border-left: 6px solid #4a5568;
  border-radius: 10px;
  color: #1a202c;
  padding: 12px;
  margin-bottom: 20px;
}
.reading-card {
  background: white;
  border-top: 6px solid #48bb78;
  border-radius: 12px;
  padding: 18px;
  margin-bottom: 20px;
}
.reading-card h3 {
  color: #2f855a;
  margin-top: 0;
}
.reading-card p {
  display: flex;
  justify-content: space-between;
  border-bottom: 1px dashed #edf2f7;
  padding-bottom: 6px;
}
.reading-card span {
  font-weight: 700;
}
</style>
)HTML";

  WiFiManager manager;

  manager.setSaveConfigCallback(saveConfigCallback);
  manager.setSaveParamsCallback(saveConfigCallback);
  manager.setConfigPortalTimeout(CONFIG_PORTAL_TIMEOUT_S);
  manager.setConnectTimeout(10);
  manager.setCustomHeadElement(PORTAL_HEAD);

  std::vector<const char*> menu = {
      "wifi",
      "param",
      "info",
      "exit"
  };

  manager.setMenu(menu);

  WiFiManagerParameter information(
      previewHtml.c_str());

  WiFiManagerParameter hostParameter(
      "server",
      "MQTT server / IP",
      settings.mqttHost,
      sizeof(settings.mqttHost) - 1);

  WiFiManagerParameter portParameter(
      "port",
      "MQTT port",
      portText,
      sizeof(portText) - 1,
      "type='number' min='1' max='65535' step='1'");

  WiFiManagerParameter topicParameter(
      "topic",
      "MQTT publish topic",
      settings.mqttTopic,
      sizeof(settings.mqttTopic) - 1);

  WiFiManagerParameter userParameter(
      "muser",
      "MQTT username (blank = anonymous)",
      settings.mqttUser,
      sizeof(settings.mqttUser) - 1);

  WiFiManagerParameter passwordParameter(
      "mpass",
      "MQTT password (blank=keep, -=clear)",
      "",
      sizeof(settings.mqttPassword) - 1,
      "type='password' autocomplete='new-password'");

  WiFiManagerParameter sleepParameter(
      "sleep",
      "Sleep interval, minutes",
      sleepText,
      sizeof(sleepText) - 1,
      "type='number' min='1' max='1440' step='1'");

  WiFiManagerParameter offsetParameter(
      "t_offset",
      "Temperature offset, C",
      offsetText,
      sizeof(offsetText) - 1,
      "type='number' min='-20' max='20' step='0.01'");
  WiFiManagerParameter nameParameter(
      "dname",
      "Sensor Name / Location (e.g. Hangar 1. Row 3)",
      settings.deviceName,
      sizeof(settings.deviceName) - 1);

  manager.addParameter(&information);
  manager.addParameter(&hostParameter);
  manager.addParameter(&portParameter);
  manager.addParameter(&topicParameter);
  manager.addParameter(&userParameter);
  manager.addParameter(&passwordParameter);
  manager.addParameter(&sleepParameter);
  manager.addParameter(&offsetParameter);
  manager.addParameter(&nameParameter);

  char apName[32];
  createSetupApName(apName, sizeof(apName));

  shouldSaveConfig = false;

  Serial.printf("[CFG] Starting secured AP: %s\n", apName);

  const bool portalConnected =
      manager.startConfigPortal(
          apName);

  if (shouldSaveConfig ||
      (!configurationValid && portalConnected)) {

    Settings candidate{};
    String error;

    if (parsePortalSettings(
            settings,
            hostParameter,
            portParameter,
            topicParameter,
            userParameter,
            passwordParameter,
            sleepParameter,
            offsetParameter,
            nameParameter,
            candidate,
            error)) {

      if (saveSettings(candidate)) {
        settings = candidate;
        configurationValid = true;
      }
    } else {
      Serial.print("[CFG] Rejected portal settings: ");
      Serial.println(error);
    }
  }

  stopNetwork();
}

// ============================================================
// MQTT PUBLISHING
// ============================================================

PublishResult publishMeasurements(
    const Settings& settings,
    const Measurements& measurements,
    bool configurationValid,
    bool wifiCredentialsSaved,
    uint32_t sequence,
    uint16_t previousNetworkFailures,
    esp_reset_reason_t resetReason) {

  if (!wifiCredentialsSaved) {
    return PublishResult::NoWiFiCredentials;
  }

  char clientId[32];
  createClientId(clientId, sizeof(clientId));

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(clientId);
  WiFi.setAutoReconnect(false);

  WiFi.persistent(false);

  WiFi.begin();

  const uint32_t connectionStart = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - connectionStart <
             WIFI_CONNECT_TIMEOUT_MS) {
    delay(250);
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.printf(
        "[WiFi] Connection failed, status=%d\n",
        static_cast<int>(WiFi.status()));

    stopNetwork();
    return PublishResult::WiFiFailed;
  }

  networkClient.setTimeout(
      MQTT_SOCKET_TIMEOUT_S * 1000UL);

  mqttClient.setServer(
      settings.mqttHost,
      settings.mqttPort);

  mqttClient.setSocketTimeout(
      MQTT_SOCKET_TIMEOUT_S);

  mqttClient.setKeepAlive(10);

  if (!mqttClient.setBufferSize(
          MQTT_PACKET_BUFFER_SIZE)) {
    Serial.println("[MQTT] Buffer allocation failed");
    stopNetwork();
    return PublishResult::SerializationFailed;
  }

  bool mqttConnected = false;

  for (uint8_t attempt = 0;
       attempt < MQTT_CONNECT_ATTEMPTS;
       ++attempt) {

    if (settings.mqttUser[0] != '\0') {
      mqttConnected = mqttClient.connect(
          clientId,
          settings.mqttUser,
          settings.mqttPassword);
    } else {
      mqttConnected =
          mqttClient.connect(clientId);
    }

    if (mqttConnected) {
      break;
    }

    Serial.printf(
        "[MQTT] Connection attempt %u failed, state=%d\n",
        attempt + 1,
        mqttClient.state());

    networkClient.stop();

    if (attempt + 1 < MQTT_CONNECT_ATTEMPTS) {
      delay(300);
    }
  }

  if (!mqttConnected) {
    stopNetwork();
    return PublishResult::MqttFailed;
  }

  StaticJsonDocument<768> document;

  document["device_id"] = clientId;

  if (settings.deviceName[0] != '\0') {
    document["device_name"] = settings.deviceName;
  } else {
    document["device_name"] = clientId;
  }

  document["seq"] = sequence;
  document["reset_reason"] =
      static_cast<uint8_t>(resetReason);

  document["sample_interval_min"] =
      settings.sleepMinutes;

  document["config_valid"] =
      configurationValid;

  document["failed_wakes"] =
      previousNetworkFailures;

  document["rssi_dbm"] =
      WiFi.RSSI();

  document["awake_ms"] =
      millis();

  const char* sensorState =
      temperatureStatus(measurements.temperature);

  document["sensor_status"] =
      sensorState;

  if (measurements.temperature.valid) {
    document["temp_c"] =
        serialized(String(measurements.temperature.celsius, 2));

    document["rtd_ohm"] =
        serialized(String(measurements.temperature.resistance, 2));
  } else {
    document["temp_c"] = nullptr;
    document["rtd_raw"] =
        measurements.temperature.rawCode;

    if (measurements.temperature.error ==
        TemperatureError::Max31865Fault) {
      document["max31865_fault"] =
          measurements.temperature.fault;
    }
  }

  const char* batteryState = "adc_error";

  if (measurements.battery.valid) {
    document["battery_v"] =
        serialized(String(measurements.battery.voltage, 2));

    int percentage =
        static_cast<int>(
            lroundf(
                measurements.battery.percentage));

    if (percentage < 0) {
      percentage = 0;
    } else if (percentage > 100) {
      percentage = 100;
    }

    document["battery_pct"] = percentage;
    document["battery_pct_estimated"] = true;

    batteryState =
        measurements.battery.voltage <
                LOW_BATTERY_WARNING_V
            ? "low"
            : "ok";
  } else {
    document["battery_v"] = nullptr;
    document["battery_pct"] = nullptr;
  }

  document["battery_status"] =
      batteryState;

  if (!measurements.temperature.valid) {
    document["status"] = sensorState;
  } else if (!measurements.battery.valid) {
    document["status"] = "battery_adc_error";
  } else if (measurements.battery.voltage <
             LOW_BATTERY_WARNING_V) {
    document["status"] = "low_battery";
  } else {
    document["status"] = "ok";
  }

  if (document.overflowed()) {
    Serial.println("[MQTT] JSON document overflow");
    stopNetwork();
    return PublishResult::SerializationFailed;
  }

  char payload[640];

  const size_t requiredLength =
      measureJson(document);

  if (requiredLength + 1 > sizeof(payload)) {
    Serial.println("[MQTT] JSON payload buffer too small");
    stopNetwork();
    return PublishResult::SerializationFailed;
  }

  const size_t payloadLength =
      serializeJson(
          document,
          payload,
          sizeof(payload));

  const bool published =
      mqttClient.publish(
          settings.mqttTopic,
          reinterpret_cast<const uint8_t*>(payload),
          static_cast<unsigned int>(payloadLength),
          MQTT_RETAIN_MESSAGE);

  if (published) {
    mqttClient.loop();
    delay(80);
  }

  stopNetwork();

  if (!published) {
    Serial.println("[MQTT] Publish failed");
    return PublishResult::PublishFailed;
  }

  Serial.println("[MQTT] Retained measurement published");
  return PublishResult::Success;
}

// ============================================================
// RTC STATE AND DEEP SLEEP
// ============================================================

void initializeRtcState(
    esp_reset_reason_t resetReason) {

  if (rtcStateMagic != RTC_STATE_MAGIC ||
      resetReason == ESP_RST_POWERON) {

    rtcStateMagic = RTC_STATE_MAGIC;
    rtcSequence = 0;
    rtcNetworkFailures = 0;
  }
}

bool isNetworkFailure(PublishResult result) {
  return result == PublishResult::WiFiFailed ||
         result == PublishResult::MqttFailed ||
         result == PublishResult::SerializationFailed ||
         result == PublishResult::PublishFailed;
}

const char* publishResultText(PublishResult result) {
  switch (result) {
    case PublishResult::Success:
      return "success";

    case PublishResult::SkippedLowBattery:
      return "skipped_low_battery";

    case PublishResult::NoWiFiCredentials:
      return "no_wifi_credentials";

    case PublishResult::WiFiFailed:
      return "wifi_failed";

    case PublishResult::MqttFailed:
      return "mqtt_failed";

    case PublishResult::SerializationFailed:
      return "serialization_failed";

    case PublishResult::PublishFailed:
      return "publish_failed";
  }

  return "unknown";
}

void goToSleep(uint32_t minutes) {
  stopNetwork();
  sensorPowerOff();

  if (minutes < MIN_SLEEP_MINUTES ||
      minutes > MAX_SLEEP_MINUTES) {
    minutes = DEFAULT_SLEEP_MINUTES;
  }

  const uint64_t sleepMicroseconds =
      static_cast<uint64_t>(minutes) *
      60ULL *
      1000000ULL;

  esp_err_t error =
      esp_sleep_enable_timer_wakeup(
          sleepMicroseconds);

  if (error != ESP_OK) {
    Serial.printf(
        "[SLEEP] Timer setup failed: %d; using default\n",
        static_cast<int>(error));

    const uint64_t fallbackMicroseconds =
        static_cast<uint64_t>(
            DEFAULT_SLEEP_MINUTES) *
        60ULL *
        1000000ULL;

    error =
        esp_sleep_enable_timer_wakeup(
            fallbackMicroseconds);

    if (error != ESP_OK) {
      Serial.println(
          "[SLEEP] Fallback timer failed; restarting");

      Serial.flush();
      delay(1000);
      ESP.restart();
    }

    minutes = DEFAULT_SLEEP_MINUTES;
  }

  Serial.printf(
      "[SLEEP] Deep sleep for %lu minute(s)\n",
      static_cast<unsigned long>(minutes));

  Serial.flush();

#if CONFIG_BUTTON_PIN >= 0
  pinMode(CONFIG_BUTTON_PIN, INPUT);
#endif

  holdSensorPinsLowDuringSleep();

  delay(10);
  esp_deep_sleep_start();

  while (true) {
    delay(1000);
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  releaseSensorGpioHolds();
  setSensorPinsSafeOff();

  Serial.begin(115200);
  delay(20);

  const esp_reset_reason_t resetReason =
      esp_reset_reason();

  initializeRtcState(resetReason);

  Settings settings;
  bool configurationValid =
      loadSettings(settings);

  bool wifiCredentialsSaved =
      hasSavedWiFiCredentials();

  const bool configButtonRequested =
      configurationButtonHeld();

  const bool initialSetupBoot =
      resetReason == ESP_RST_POWERON ||
      resetReason == ESP_RST_EXT ||
      resetReason == ESP_RST_SW ||
      resetReason == ESP_RST_UNKNOWN;

  const bool portalRequested =
      configButtonRequested ||
      ((!wifiCredentialsSaved ||
        !configurationValid) &&
       initialSetupBoot);

  if (portalRequested) {
    const Measurements preview =
        takeMeasurements(
            settings.temperatureOffset);

    const bool portalPowerSafe =
        !preview.battery.valid ||
        preview.battery.voltage >=
            WIFI_BATTERY_CUTOFF_V;

    if (portalPowerSafe) {
      runConfigurationPortal(
          settings,
          configurationValid,
          preview);

      wifiCredentialsSaved =
          hasSavedWiFiCredentials();
    } else {
      Serial.println(
          "[CFG] Portal skipped because battery is too low");
    }
  }

  const Measurements measurements =
      takeMeasurements(
          settings.temperatureOffset);

  ++rtcSequence;

  if (rtcSequence == 0) {
    rtcSequence = 1;
  }

  Serial.printf(
      "[MEAS] Sequence: %lu\n",
      static_cast<unsigned long>(rtcSequence));

  if (measurements.temperature.valid) {
    Serial.printf(
        "[MEAS] Temperature: %.2f C, RTD: %.3f ohm\n",
        measurements.temperature.celsius,
        measurements.temperature.resistance);
  } else {
    Serial.printf(
        "[MEAS] Temperature error: %s, fault=0x%02X\n",
        temperatureStatus(
            measurements.temperature),
        measurements.temperature.fault);
  }

  if (measurements.battery.valid) {
    Serial.printf(
        "[MEAS] Battery: %.3f V, %.1f %% estimated\n",
        measurements.battery.voltage,
        measurements.battery.percentage);
  } else {
    Serial.println("[MEAS] Battery ADC error");
  }

  const uint16_t previousNetworkFailures =
      rtcNetworkFailures;

  PublishResult publishResult;

  const bool batteryTooLowForRadio =
      measurements.battery.valid &&
      measurements.battery.voltage <
          WIFI_BATTERY_CUTOFF_V;

  if (batteryTooLowForRadio) {
    Serial.println(
        "[POWER] Wi-Fi skipped due to low battery");

    publishResult =
        PublishResult::SkippedLowBattery;
  } else {
    publishResult =
        publishMeasurements(
            settings,
            measurements,
            configurationValid,
            wifiCredentialsSaved,
            rtcSequence,
            previousNetworkFailures,
            resetReason);
  }

  Serial.printf(
      "[RESULT] %s\n",
      publishResultText(publishResult));

  if (publishResult == PublishResult::Success) {
    rtcNetworkFailures = 0;
  } else if (isNetworkFailure(publishResult)) {
    if (rtcNetworkFailures < UINT16_MAX) {
      ++rtcNetworkFailures;
    }
  }

  uint32_t effectiveSleepMinutes =
      settings.sleepMinutes;

  if (publishResult ==
          PublishResult::NoWiFiCredentials ||
      !configurationValid) {
    effectiveSleepMinutes =
        atLeast(effectiveSleepMinutes, 30);
  }

  if (rtcNetworkFailures >= 3) {
    effectiveSleepMinutes =
        atLeast(effectiveSleepMinutes, 30);
  }

  if (rtcNetworkFailures >= 10) {
    effectiveSleepMinutes =
        atLeast(effectiveSleepMinutes, 60);
  }

  if (publishResult ==
      PublishResult::SkippedLowBattery) {
    effectiveSleepMinutes =
        atLeast(effectiveSleepMinutes, 60);
  }

  if (effectiveSleepMinutes >
      MAX_SLEEP_MINUTES) {
    effectiveSleepMinutes =
        MAX_SLEEP_MINUTES;
  }

  goToSleep(effectiveSleepMinutes);
}

void loop() {
}