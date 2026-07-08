#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h> 
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <algorithm>
#include <vector>

// ================= НАСТРОЙКИ ПИНОВ =================
#define MAX_CS    16
#define MAX_SDI   17  
#define MAX_SDO   18  
#define MAX_CLK   19
#define BAT_PIN   13  

#define RREF      430.0
#define RNOMINAL  100.0

// Коэффициент калибровки батареи (2.026 - вычисленный для твоей платы)
#define BAT_CALIB 2.026  

// ================= РЕГИСТРЫ MAX31865 =================
#define MAX31865_REG_CONFIG     0x00
#define MAX31865_REG_RTD_MSB    0x01
#define MAX31865_REG_RTD_LSB    0x02
#define MAX31865_REG_FAULT_STAT 0x07

#define MAX31865_CFG_VBIAS      0x80  
#define MAX31865_CFG_1SHOT      0x20  
#define MAX31865_CFG_3WIRE      0x10  
#define MAX31865_CFG_FAULTSTAT  0x02  
#define MAX31865_CFG_50HZ_FILT  0x01  

WiFiClient espClient;
PubSubClient mqttClient(espClient);
Preferences preferences;

// ================= ПЕРЕМЕННЫЕ НАСТРОЕК =================
char mqtt_server[40] = "192.168.1.10";
char mqtt_port[6]    = "1883";
char mqtt_topic[50]  = "hangar/sensor1";
char sleep_time[5]   = "10";
char temp_offset[10] = "0.00"; 

bool shouldSaveConfig = false;

// Единый колбэк для фиксации любых сохранений
void saveConfigCallback() {
  shouldSaveConfig = true;
}

// ================= 1. ПРЯМОЙ BIT-BANG SPI К MAX31865 =================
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
  cfg &= ~MAX31865_CFG_FAULTSTAT;  
  cfg |= 0x02;                      
  maxWrite8(MAX31865_REG_CONFIG, cfg & ~MAX31865_CFG_VBIAS); 
  delay(1);
  maxWrite8(MAX31865_REG_CONFIG, cfg);  
  delay(1);
  maxWrite8(MAX31865_REG_CONFIG, cfg & ~MAX31865_CFG_FAULTSTAT); 
}

// ================= 2. ИНВЕРСНАЯ КОНВЕРСИЯ (Полином drhaney) =================
float celsiusFromResistance(float R) {
  const float c0 = -245.19f;
  const float c1 =   2.5293f;
  const float c2 =  -0.066046f;
  const float c3 =   4.0422E-3f;
  const float c4 =  -2.0697E-6f;
  const float c5 =  -0.025422f;
  const float c6 =   1.6883E-3f;
  const float c7 =  -1.3601E-6f;
  
  float num   = R * (c1 + R * (c2 + R * (c3 + R * c4)));
  float denom = 1.0f + R * (c5 + R * (c6 + R * c7));
  return c0 + (num / denom);
}

// ================= 3. ONE-SHOT ЧТЕНИЕ ТЕМПЕРАТУРЫ =================
float readTempOneShot(float cal_offset) {
  maxWrite8(MAX31865_REG_CONFIG, MAX31865_CFG_3WIRE | MAX31865_CFG_50HZ_FILT);
  delay(10);
  maxWrite8(MAX31865_REG_CONFIG, MAX31865_CFG_VBIAS | MAX31865_CFG_3WIRE | MAX31865_CFG_50HZ_FILT);
  delay(65);  
  maxWrite8(MAX31865_REG_CONFIG, MAX31865_CFG_VBIAS | MAX31865_CFG_1SHOT | MAX31865_CFG_3WIRE | MAX31865_CFG_50HZ_FILT);
  delay(65);
  uint16_t rtd_raw = maxRead16(MAX31865_REG_RTD_MSB);
  maxWrite8(MAX31865_REG_CONFIG, MAX31865_CFG_3WIRE | MAX31865_CFG_50HZ_FILT);
  
  if (rtd_raw & 0x0001) {
    uint8_t fault = maxRead8(MAX31865_REG_FAULT_STAT);
    Serial.printf("[MAX31865] КРИТИЧЕСКИЙ СБОЙ: 0x%02X\n", fault);
    maxClearFault();
    return -999.0;
  }
  rtd_raw >>= 1;
  float R_rtd = ((float)rtd_raw * RREF) / 32768.0;
  float T_raw = celsiusFromResistance(R_rtd);
  
  return T_raw + cal_offset; 
}

// ================= 4. КОММЕРЧЕСКАЯ МАТЕМАТИКА РАЗРЯДА LI-ION =================
float getBatteryPercentage(float v) {
  // Напряжение выше 4.05 В мы считаем за 100%, чтобы скрыть быстрый сброс поверхностного заряда
  // Основное "плоскогорье" (3.90В - 3.70В) растягиваем на главные проценты (80% -> 40%)
  // Всё, что ниже 3.30В - это уже пустая батарея для ESP32
  const float volt_table[] = {4.05, 4.00, 3.90, 3.80, 3.70, 3.60, 3.40, 3.20};
  const float perc_table[] = {100,  95,   80,   60,   40,   20,   5,    0};
  const int table_size = 8;

  if (v >= volt_table[0]) return 100.0;
  if (v <= volt_table[table_size - 1]) return 0.0;

  for (int i = 0; i < table_size - 1; i++) {
    if (v <= volt_table[i] && v >= volt_table[i + 1]) {
      float v_range = volt_table[i] - volt_table[i + 1];
      float p_range = perc_table[i] - perc_table[i + 1];
      float v_diff = v - volt_table[i + 1];
      return perc_table[i + 1] + (v_diff / v_range) * p_range;
    }
  }
  return 0.0;
}

// ================= 5. ЗАМЕР БАТАРЕИ С ОВЕРСЕМПЛИНГОМ =================
void readBattery(float &voltage, float &percent) {
  const int N = 64;
  uint32_t samples[N];
  for (int i = 0; i < N; i++) {
    samples[i] = analogReadMilliVolts(BAT_PIN);
    delayMicroseconds(200 + (esp_random() & 0x1FF)); 
  }
  std::sort(samples, samples + N);
  
  uint32_t sum = 0;
  int count = 0;
  for (int i = N/4; i < 3*N/4; i++) {
    sum += samples[i];
    count++;
  }
  float mv_raw = (float)sum / count;
  
  voltage = (mv_raw * BAT_CALIB) / 1000.0;
  percent = getBatteryPercentage(voltage);
}

// ================= ОТПРАВКА В ГЛУБОКИЙ СОН =================
void goToSleep(int minutes) {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  maxWrite8(MAX31865_REG_CONFIG, MAX31865_CFG_3WIRE | MAX31865_CFG_50HZ_FILT);
  
  uint64_t sleep_us = (uint64_t)minutes * 60 * 1000000ULL;
  esp_sleep_enable_timer_wakeup(sleep_us);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  
  pinMode(MAX_CS, OUTPUT);
  pinMode(MAX_CLK, OUTPUT);
  pinMode(MAX_SDI, OUTPUT);
  pinMode(MAX_SDO, INPUT);
  digitalWrite(MAX_CS, HIGH);
  digitalWrite(MAX_CLK, LOW);

  delay(100);

  preferences.begin("sensor_cfg", false);
  strcpy(mqtt_server, preferences.getString("server", mqtt_server).c_str());
  strcpy(mqtt_port, preferences.getString("port", mqtt_port).c_str());
  strcpy(mqtt_topic, preferences.getString("topic", mqtt_topic).c_str());
  strcpy(sleep_time, preferences.getString("sleep", sleep_time).c_str());
  strcpy(temp_offset, preferences.getString("t_offset", temp_offset).c_str());

  // === СНИМАЕМ ПОКАЗАНИЯ В ТИШИНЕ ===
  float final_temp = readTempOneShot(atof(temp_offset));
  float bat_v = 0, bat_pct = 0;
  readBattery(bat_v, bat_pct);

  esp_reset_reason_t reset_reason = esp_reset_reason();

  // ================= РЕЖИМ НАСТРОЙКИ (ВЕБ-ПОРТАЛ) =================
  if (reset_reason == ESP_RST_POWERON || reset_reason == ESP_RST_EXT) {
    
    WiFiManager wm;
    
    // ПРИВЯЗЫВАЕМ ОБА КОЛБЭКА!
    wm.setSaveConfigCallback(saveConfigCallback); // Для меню WiFi
    wm.setSaveParamsCallback(saveConfigCallback); // Для меню Parameters (КРИТИЧЕСКИ ВАЖНО)
    
    std::vector<const char *> menu = {"wifi", "param", "info", "exit"};
    wm.setMenu(menu);
    
    String custom_html = 
      "<style>"
      "body { background-color: #f1f3f6; color: #2d3748; font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif; }"
      "button { background: linear-gradient(135deg, #3182ce 0%, #2b6cb0 100%); color: white; border-radius: 10px; font-weight: 600; padding: 14px; border: none; width: 100%; margin-top: 15px; cursor: pointer; box-shadow: 0 4px 12px rgba(49,130,206,0.3); transition: 0.2s; }"
      "button:hover { transform: translateY(-1px); box-shadow: 0 6px 16px rgba(49,130,206,0.4); }"
      "input[type='text'] { border: 2px solid #e2e8f0; border-radius: 10px; padding: 12px; font-size: 16px; transition: 0.2s; }"
      ".alert-box { background: #e2e8f0; color: #1a202c; padding: 12px; border-radius: 10px; margin-bottom: 20px; font-size: 14px; border-left: 6px solid #4a5568; }"
      ".data-card { background: white; border-radius: 12px; padding: 20px; margin-bottom: 25px; box-shadow: 0 4px 6px rgba(0,0,0,0.02); border-top: 6px solid #48bb78; }"
      ".data-card h3 { margin-top: 0; color: #2f855a; font-size: 18px; margin-bottom: 12px; }"
      ".data-card p { margin: 8px 0; font-size: 16px; color: #4a5568; display: flex; justify-content: space-between; border-bottom: 1px dashed #edf2f7; padding-bottom: 6px; }"
      ".data-card span { font-weight: 700; color: #1a202c; }"
      "</style>"
      "<div class='alert-box'>"
      "<b>ВНИМАНИЕ:</b> Чтобы поменять Смещение (Offset) или сервер, нажмите <b>Setup Parameters</b>. После сохранения нажмите <b>Exit</b>, чтобы датчик запустился."
      "</div>"
      "<div class='data-card'>"
      "<h3>Текущие показания:</h3>"
      "<p>🌡️ Температура: <span>" + (final_temp < -150.0 ? "Ошибка" : (String(final_temp, 2) + " °C")) + "</span></p>"
      "<p>🔋 Заряд: <span>" + String((int)bat_pct) + " %</span></p>"
      "<p>⚡ АКБ: <span>" + String(bat_v, 2) + " В</span></p>"
      "</div>";

    wm.setCustomHeadElement(custom_html.c_str());

    WiFiManagerParameter custom_mqtt_server("server", "IP-адрес шкафа", mqtt_server, 40);
    WiFiManagerParameter custom_mqtt_port("port", "Порт MQTT (1883)", mqtt_port, 6);
    WiFiManagerParameter custom_mqtt_topic("topic", "Топик датчика в шкафу", mqtt_topic, 50);
    WiFiManagerParameter custom_sleep_time("sleep", "Интервал сна (мин)", sleep_time, 5);
    WiFiManagerParameter custom_temp_offset("t_offset", "Смещение t° (Offset)", temp_offset, 10);

    wm.addParameter(&custom_mqtt_server);
    wm.addParameter(&custom_mqtt_port);
    wm.addParameter(&custom_mqtt_topic);
    wm.addParameter(&custom_sleep_time);
    wm.addParameter(&custom_temp_offset);

    wm.setConfigPortalTimeout(180);
    
    // Просто запускаем портал. Мы убрали 'if (!wm.startConfigPortal...) goToSleep();'
    // Теперь, если нажать Exit или выйдет время, код спокойно пойдет дальше вниз!
    wm.startConfigPortal("Sensor Setup");

    // Этот блок теперь сработает гарантированно, если мы нажимали Save!
    if (shouldSaveConfig) {
      preferences.putString("server", custom_mqtt_server.getValue());
      preferences.putString("port", custom_mqtt_port.getValue());
      preferences.putString("topic", custom_mqtt_topic.getValue());
      preferences.putString("sleep", custom_sleep_time.getValue());
      preferences.putString("t_offset", custom_temp_offset.getValue());
      
      strcpy(mqtt_server, custom_mqtt_server.getValue());
      strcpy(mqtt_port, custom_mqtt_port.getValue());
      strcpy(mqtt_topic, custom_mqtt_topic.getValue());
      strcpy(sleep_time, custom_sleep_time.getValue());
      strcpy(temp_offset, custom_temp_offset.getValue());
      
      final_temp = readTempOneShot(atof(temp_offset));
    }
  } 
  
  // ================= РАБОЧИЙ РЕЖИМ =================
  WiFi.mode(WIFI_STA);
  WiFi.begin();
  
  int wifi_timeout = 0;
  while (WiFi.status() != WL_CONNECTED && wifi_timeout < 20) {
    delay(500);
    wifi_timeout++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    mqttClient.setServer(mqtt_server, atoi(mqtt_port));
    mqttClient.setSocketTimeout(5);
    
    if (mqttClient.connect("ESP32_Climate_Sensor")) {
      StaticJsonDocument<200> doc;
      doc["temp_c"] = round(final_temp * 100.0) / 100.0; 
      doc["battery_v"] = round(bat_v * 1000.0) / 1000.0; 
      doc["battery_pct"] = (int)bat_pct;
      doc["status"] = (final_temp < -150.0 || final_temp > 500.0) ? "error" : "ok";

      char jsonBuffer[200];
      serializeJson(doc, jsonBuffer);
      mqttClient.publish(mqtt_topic, jsonBuffer);
      delay(100); 
    }
  }

  // Только после попытки отправки данных уходим в сон!
  goToSleep(atoi(sleep_time));
}

void loop() {}