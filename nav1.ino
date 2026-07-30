#include <Arduino.h>
#include <Wire.h>
#include <GyverOLED.h>
#include <TinyGPS++.h>
#include <Preferences.h> 
#include <driver/rtc_io.h>
#include <esp_sleep.h>

// =========================================================================
// НАСТРОЙКА ПИНОВ И ОБЪЕКТОВ
// =========================================================================
#define I2C_SDA 8          // Физический пин SDA (GPIO 8)
#define I2C_SCL 9          // Физический пин SCL (GPIO 9)

#define BAT_ADC_PIN 10     // Аналоговый пин измерения батареи (GPIO 10)
#define CHG_DETECT_PIN 3   // Цифровой пин детекта зарядки TP4056 (GPIO 3)

#define GPS_RX_PIN 4       // Пин RX для ESP32-S3 (к TX GPS)
#define GPS_TX_PIN 5       // Пин TX для ESP32-S3 (к RX GPS)
#define GPS_BAUD 9600      // Скорость GPS (NEO-M6N)

#define BTN1_PIN 38        // Кнопка 1 (Переключение / Выход по удержанию)
#define BTN2_PIN 17        // Кнопка 2 (Выбор / Подтверждение / Пробуждение)

#define BUZZER_PIN 19      // Пьезоизлучатель / Буззер (GPIO 19)

// Мёртвая зона GPS (в метрах)
const float ARRIVED_THRESHOLD = 12.0; 

GyverOLED<SSH1106_128x64, OLED_BUFFER> oled;
Preferences pref; 
TinyGPSPlus gps;

// Часовой пояс (смещение относительно UTC)
const int UTC_OFFSET = 8;

bool lowBatWarningShown = false;

struct GPSData {
  double lat;
  double lng;
  bool isSet;
};

struct Button {
  uint8_t pin;
  bool lastState;
  bool state;
  uint32_t lastDebounceTime;
  uint32_t pressTime;
  bool holdHandled;
};

enum State {
  STATE_BOOT,
  STATE_MENU,
  STATE_ADD, 
  STATE_NAV,
  STATE_TIME,
  STATE_VOLUME,
  STATE_LOW_BAT_WARNING,
  STATE_CRITICAL_SLEEP
};

State currentState = STATE_BOOT;

const int maxPoints = 5;
GPSData points[maxPoints]; 

const int ITEM_ADD_NEW = maxPoints;          // Индекс 5
const int ITEM_CLOCK   = maxPoints + 1;      // Индекс 6
const int ITEM_VOLUME  = maxPoints + 2;      // Индекс 7
const int TOTAL_MENU_ITEMS = maxPoints + 3; // Всего 8 пунктов

int menuCursor = 0;        
int targetPointIndex = 0;  
bool redrawFlag = true;

double myLat = 0.0;
double myLng = 0.0;
float lastHeading = 0.0; 
int currentBatteryPercent = 100;

const uint32_t INACTIVITY_TIMEOUT = 20 * 60 * 1000; 
uint32_t lastActionTime = 0;

Button btn1 = {BTN1_PIN, HIGH, HIGH, 0, 0, false};
Button btn2 = {BTN2_PIN, HIGH, HIGH, 0, 0, false};

const uint32_t DEBOUNCE_DELAY = 40;  
const uint32_t HOLD_DELAY = 800;     

#define BUZZER_RESOLUTION 8   
uint8_t soundVolume = 5; 
const uint8_t volumeDutyTable[11] = {0, 2, 4, 8, 15, 25, 40, 60, 80, 100, 128};

// Прототипы
bool checkClick(Button &btn);
bool checkHold(Button &btn);
void handleMenu(bool b1_click, bool b2_click, bool b2_hold);
void handleAdding(bool b1_click, bool b2_click);
void handleNavigation(bool b1_hold);
void handleTime(bool b1_click);
void handleVolume(bool b1_click, bool b2_click);
void handleLowBatWarning(bool b1_click, bool b2_click);
void handleCriticalSleep();
void triggerRedraw();
void loadAllPoints();
void saveAllPoints();
void drawBatteryAndSats(int x, int yRow);
void updateGPS();
void goToSleep();
void showSplashScreen();
void drawPawPrint(int cx, int cy);
void checkBatteryStatus();

// =========================================================================
// ЗВУКОВЫЕ ФУНКЦИИ
// =========================================================================
void initBuzzer() {
  pref.begin("nav_settings", true);
  soundVolume = pref.getUChar("volume", 5);
  if (soundVolume > 10) soundVolume = 5;
  pref.end();

  ledcAttach(BUZZER_PIN, 2000, BUZZER_RESOLUTION);
  ledcWrite(BUZZER_PIN, 0);
}

void setVolumeRAM(uint8_t newVol) {
  soundVolume = constrain(newVol, 0, 10);
}

void saveVolumeToNVS() {
  pref.begin("nav_settings", false);
  pref.putUChar("volume", soundVolume);
  pref.end();
}

void playTone(uint32_t frequency, uint32_t duration) {
  if (soundVolume == 0) return;
  uint8_t duty = volumeDutyTable[soundVolume];
  ledcWriteTone(BUZZER_PIN, frequency);
  ledcWrite(BUZZER_PIN, duty);
  delay(duration);
  ledcWrite(BUZZER_PIN, 0);
}

void toneClick() { playTone(2400, 25); }
void toneSelect() { playTone(1800, 60); delay(80); playTone(2600, 80); }
void toneDelete() { playTone(2200, 50); delay(60); playTone(1200, 100); }
void toneBootup() { playTone(1318, 90); delay(110); playTone(1567, 90); delay(110); playTone(2093, 160); delay(180); }

// =========================================================================
// РУЧНАЯ ОБРАБОТКА КНОПОК
// =========================================================================
bool checkClick(Button &btn) {
  bool reading = digitalRead(btn.pin);
  if (reading != btn.lastState) {
    btn.lastDebounceTime = millis();
  }
  btn.lastState = reading;

  if ((millis() - btn.lastDebounceTime) > DEBOUNCE_DELAY) {
    if (reading != btn.state) {
      btn.state = reading;
      if (btn.state == LOW) {
        btn.pressTime = millis();
        btn.holdHandled = false;
      } else {
        if (!btn.holdHandled) return true;
      }
    }
  }
  return false;
}

bool checkHold(Button &btn) {
  if (btn.state == LOW && !btn.holdHandled) {
    if ((millis() - btn.pressTime) >= HOLD_DELAY) {
      btn.holdHandled = true;
      return true;
    }
  }
  return false;
}

// =========================================================================
// SETUP
// =========================================================================
void setup() {
  // Снимаем фиксацию пинов с прошлого сна
  gpio_hold_dis((gpio_num_t)GPS_TX_PIN);
  
  rtc_gpio_deinit(GPIO_NUM_17);
  rtc_gpio_deinit(GPIO_NUM_38);

  pinMode(BTN1_PIN, INPUT_PULLUP);
  pinMode(BTN2_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  delay(100);

  initBuzzer();

  // Инициализация UART GPS
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial1.setRxBufferSize(1024);

  // Будим GPS модуль (любой байт в UART заставляет u-blox проснуться из PMREQ)
  Serial1.println(); 
  Serial1.flush();

  pinMode(CHG_DETECT_PIN, INPUT_PULLUP); 
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50); 

  oled.init();
  oled.clear();
  oled.setContrast(255);
  oled.setPower(true);
  oled.update();

  showSplashScreen();
  loadAllPoints();
  
  lastActionTime = millis(); 
  currentState = STATE_MENU;
  triggerRedraw();
}

// =========================================================================
// LOOP
// =========================================================================
void loop() {
  updateGPS();
  checkBatteryStatus();

  bool b1_click = checkClick(btn1);
  bool b1_hold  = checkHold(btn1);
  bool b2_click = checkClick(btn2);
  bool b2_hold  = checkHold(btn2);

  if (b1_click || b1_hold || b2_click || b2_hold) {
    lastActionTime = millis();
  }

  // Автоматический уход в сон по таймауту бездействия
  if (currentState != STATE_NAV && currentState != STATE_CRITICAL_SLEEP) {
    if (millis() - lastActionTime >= INACTIVITY_TIMEOUT) {
      goToSleep();
    }
  } else {
    lastActionTime = millis();
  }

  switch (currentState) {
    case STATE_MENU: 
      handleMenu(b1_click, b2_click, b2_hold); 
      break;

    case STATE_ADD: 
      handleAdding(b1_click, b2_click); 
      break;

    case STATE_NAV: 
      handleNavigation(b1_hold); 
      break;

    case STATE_TIME: 
      handleTime(b1_click); 
      break;

    case STATE_VOLUME: 
      handleVolume(b1_click, b2_click); 
      break;

    case STATE_LOW_BAT_WARNING: 
      handleLowBatWarning(b1_click, b2_click); 
      break;

    case STATE_CRITICAL_SLEEP: 
      handleCriticalSleep(); 
      break;

    default:
      currentState = STATE_MENU;
      break;
  }
}

// =========================================================================
// ОПТИМИЗИРОВАННЫЙ ВЫХОД В DEEP SLEEP
// =========================================================================
void goToSleep() {
  Serial.println("Preparing for Deep Sleep...");

  // 1. Отключаем звук
  ledcWrite(BUZZER_PIN, 0);
  ledcDetach(BUZZER_PIN);

  // 2. Команда перевода u-blox NEO-6M в режим Backup / Sleep
  // UBX-RXM-PMREQ (Sleep mode)
  uint8_t gpsSleepCmd[] = {
    0xB5, 0x62, 0x02, 0x41, 0x08, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
    0x4D, 0x3B
  };
  Serial1.write(gpsSleepCmd, sizeof(gpsSleepCmd));
  Serial1.flush();
  delay(50); // Даем время микросхеме GPS обработать пакет
  Serial1.end();

  // Отключаем и фиксируем пины UART GPS, чтобы они не наводили шум
  pinMode(GPS_TX_PIN, INPUT_PULLUP);
  pinMode(GPS_RX_PIN, INPUT_PULLUP);
  gpio_hold_en((gpio_num_t)GPS_TX_PIN);

  // 3. Отключаем экран
  oled.clear();
  oled.update();
  oled.setPower(false);

  // 4. Завершаем I2C
  Wire.end();

  // 5. Ожидаем отпускания кнопок
  pinMode(BTN1_PIN, INPUT_PULLUP);
  pinMode(BTN2_PIN, INPUT_PULLUP);
  uint32_t releaseTimeout = millis();
  while ((digitalRead(BTN1_PIN) == LOW || digitalRead(BTN2_PIN) == LOW) && (millis() - releaseTimeout < 2000)) {
    delay(10);
  }

  // 6. Настройка пробуждения от BTN2 (GPIO 17)
  rtc_gpio_init(GPIO_NUM_17);
  rtc_gpio_set_direction(GPIO_NUM_17, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pullup_en(GPIO_NUM_17);
  rtc_gpio_pulldown_dis(GPIO_NUM_17);

  esp_sleep_enable_ext0_wakeup(GPIO_NUM_17, 0); 

  Serial.println("Entering Deep Sleep now.");
  Serial.flush();

  // 7. Сон
  esp_deep_sleep_start();
}
// =========================================================================
// ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ И ОСТАЛЬНАЯ ЛОГИКА
// =========================================================================
struct BatPoint {
  float voltage;
  float percent;
};

const BatPoint BATTERY_LUT[] = {
  {4.15f, 100.0f}, {4.05f, 90.0f}, {3.95f, 78.0f}, {3.88f, 66.0f},
  {3.82f, 54.0f},  {3.76f, 42.0f}, {3.70f, 28.0f}, {3.62f, 16.0f},
  {3.50f, 6.0f},   {3.30f, 0.0f}
};
const int LUT_SIZE = sizeof(BATTERY_LUT) / sizeof(BATTERY_LUT[0]);

int getPercentFromLUTPolynomial(float v) {
  if (v >= BATTERY_LUT[0].voltage) return 100;
  if (v <= BATTERY_LUT[LUT_SIZE - 1].voltage) return 0;

  for (int i = 0; i < LUT_SIZE - 1; i++) {
    if (v <= BATTERY_LUT[i].voltage && v > BATTERY_LUT[i + 1].voltage) {
      float vUpper = BATTERY_LUT[i].voltage;
      float vLower = BATTERY_LUT[i + 1].voltage;
      float pUpper = BATTERY_LUT[i].percent;
      float pLower = BATTERY_LUT[i + 1].percent;

      float t = (v - vLower) / (vUpper - vLower);
      t = constrain(t, 0.0f, 1.0f);
      float tSmooth = t * t * (3.0f - 2.0f * t);
      float interpolatedPercent = pLower + tSmooth * (pUpper - pLower);
      return (int)round(interpolatedPercent);
    }
  }
  return 0;
}

void checkBatteryStatus() {
  if (digitalRead(CHG_DETECT_PIN) == HIGH) {
    lowBatWarningShown = false; 
    return;
  }

  uint32_t rawSum = 0;
  for (int i = 0; i < 32; i++) {
    rawSum += analogRead(BAT_ADC_PIN);
  }
  float instantVoltage = ((rawSum / 32.0) / 4095.0) * 3.43 * 2.0;

  static float filtV = -1.0;
  if (filtV < 0) {
    filtV = instantVoltage;
  } else {
    filtV = filtV * 0.95 + instantVoltage * 0.05;
  }

  currentBatteryPercent = constrain(getPercentFromLUTPolynomial(filtV), 0, 100);

  if (currentBatteryPercent == 0 && currentState != STATE_CRITICAL_SLEEP) {
    currentState = STATE_CRITICAL_SLEEP;
    triggerRedraw();
  } else if (currentBatteryPercent <= 5 && !lowBatWarningShown && 
             currentState != STATE_CRITICAL_SLEEP && currentState != STATE_LOW_BAT_WARNING) {
    lowBatWarningShown = true;
    currentState = STATE_LOW_BAT_WARNING;
    toneDelete();
    triggerRedraw();
  }
}

void handleLowBatWarning(bool b1_click, bool b2_click) {
  if (b1_click || b2_click) {
    toneClick();
    currentState = STATE_MENU;
    triggerRedraw();
    return;
  }

  if (redrawFlag) {
    redrawFlag = false;
    oled.clear();
    oled.rect(0, 0, 127, 63, OLED_STROKE);
    oled.setScale(1);
    oled.setCursor(20, 1);
    oled.print("WARNING: LOW BAT!");
    
    oled.setScale(2);
    oled.setCursor(30, 3);
    oled.print("BAT ");
    oled.print(currentBatteryPercent);
    oled.print("%");

    oled.setScale(1);
    oled.setCursor(10, 6);
    oled.print("Press ANY key...");
    oled.update();
  }
}

void handleCriticalSleep() {
  playTone(1000, 300);
  delay(100);
  playTone(800, 500);

  oled.clear();
  oled.rect(0, 0, 127, 63, OLED_STROKE);
  oled.setScale(1);
  oled.setCursor(18, 2);
  oled.print("CRITICAL POWER!");
  oled.setScale(2);
  oled.setCursor(20, 4);
  oled.print("BAT 0%");
  oled.update();

  uint32_t waitTimer = millis();
  while (millis() - waitTimer < 3000) {
    if (checkClick(btn1) || checkClick(btn2)) break;
    delay(10);
  }
  goToSleep();
}

void handleMenu(bool b1_click, bool b2_click, bool b2_hold) {
  if (b1_click) {
    toneClick();
    menuCursor++;
    if (menuCursor >= TOTAL_MENU_ITEMS) menuCursor = 0;
    triggerRedraw();
  }

  if (b2_hold) {
    if (menuCursor < maxPoints && points[menuCursor].isSet) {
      toneDelete();
      points[menuCursor].lat = 0.0;
      points[menuCursor].lng = 0.0;
      points[menuCursor].isSet = false;
      saveAllPoints();

      oled.clear();
      oled.setScale(1);
      oled.setCursor(25, 3);
      oled.print("Pt ");
      oled.print(menuCursor + 1);
      oled.print(" Deleted!");
      oled.update();
      delay(800);

      triggerRedraw();
      return;
    }
  }

  if (b2_click) {
    toneSelect();

    if (menuCursor < maxPoints) {
      targetPointIndex = menuCursor;
      currentState = points[targetPointIndex].isSet ? STATE_NAV : STATE_ADD;
    } 
    else if (menuCursor == ITEM_ADD_NEW) {
      targetPointIndex = -1;
      for (int i = 0; i < maxPoints; i++) {
        if (!points[i].isSet) {
          targetPointIndex = i;
          break;
        }
      }
      if (targetPointIndex == -1) targetPointIndex = 0; 
      currentState = STATE_ADD;
    } 
    else if (menuCursor == ITEM_CLOCK) {
      currentState = STATE_TIME;
    } 
    else if (menuCursor == ITEM_VOLUME) {
      currentState = STATE_VOLUME;
    }

    triggerRedraw();
    return;
  }

  static uint32_t batTimer = 0;
  if (millis() - batTimer >= 3000) {
    batTimer = millis();
    triggerRedraw(); 
  }

  if (redrawFlag) {
    redrawFlag = false;
    oled.clear();
    oled.setScale(1);
    
    drawBatteryAndSats(110, 0);
    oled.line(0, 9, 127, 9);

    int topIndex = 0;
    if (menuCursor > 3) {
      topIndex = menuCursor - 3;
    }

    int currentRow = 2;

    for (int i = topIndex; i < TOTAL_MENU_ITEMS && currentRow <= 5; i++) {
      oled.setCursor(0, currentRow);
      oled.print(menuCursor == i ? ">" : " ");
      
      if (i < maxPoints) {
        oled.print("P");
        oled.print(i + 1);
        oled.print(":");

        if (points[i].isSet) {
          oled.print(points[i].lat, 2);
          oled.print(",");
          oled.print(points[i].lng, 2);
        } else {
          oled.print(" [---]");
        }
      } 
      else if (i == ITEM_ADD_NEW) {
        oled.print("[+ Add New]");
      } 
      else if (i == ITEM_CLOCK) {
        oled.print("[ Clock / Time ]");
      } 
      else if (i == ITEM_VOLUME) {
        oled.print("[ Sound Volume ]");
      }

      currentRow++;
    }

    oled.line(0, 49, 127, 49);
    oled.setCursor(0, 7);
    
    if (menuCursor < maxPoints) {
      if (points[menuCursor].isSet) {
        oled.print("Hold B2: Del Pt ");
        oled.print(menuCursor + 1);
      } else {
        oled.print("Point not saved");
      }
    } else if (menuCursor == ITEM_ADD_NEW) {
      oled.print("Click to add point");
    } else if (menuCursor == ITEM_CLOCK) {
      oled.print("Open GPS Clock");
    } else if (menuCursor == ITEM_VOLUME) {
      oled.print("Set Sound Volume");
    }

    oled.update();
  }
}

void handleVolume(bool b1_click, bool b2_click) {
  if (b1_click) {
    uint8_t nextVol = (soundVolume >= 10) ? 0 : (soundVolume + 1);
    setVolumeRAM(nextVol);
    toneClick();
    triggerRedraw();
  }

  if (b2_click) {
    saveVolumeToNVS();
    toneSelect();
    currentState = STATE_MENU;
    triggerRedraw();
    return;
  }

  if (redrawFlag) {
    redrawFlag = false;

    oled.clear();
    oled.setScale(1);
    drawBatteryAndSats(110, 0);
    oled.line(0, 9, 127, 9);

    oled.setCursor(20, 2);
    oled.print("SOUND VOLUME");

    oled.setScale(2);
    oled.setCursor(35, 4);
    if (soundVolume == 0) {
      oled.print(" OFF ");
    } else {
      if (soundVolume < 10) oled.print(" ");
      oled.print(soundVolume);
      oled.print("/10");
    }

    oled.setScale(1);
    oled.setCursor(0, 7);
    oled.print("B1:Change | B2:Save");
    oled.update();
  }
}

void handleTime(bool b1_click) {
  if (b1_click) {
    toneClick();
    currentState = STATE_MENU;
    triggerRedraw();
    return;
  }

  oled.clear();
  oled.setScale(1);
  drawBatteryAndSats(110, 0);
  oled.line(0, 9, 127, 9);

  if (gps.time.isValid() && gps.date.isValid()) {
    int hour = gps.time.hour() + UTC_OFFSET;
    int minute = gps.time.minute();
    int second = gps.time.second();
    int day = gps.date.day();
    int month = gps.date.month();
    int year = gps.date.year();

    if (hour >= 24) {
      hour -= 24;
      day++;
    } else if (hour < 0) {
      hour += 24;
      day--;
    }

    oled.setScale(1);
    oled.setCursor(28, 2);
    if (day < 10) oled.print("0");
    oled.print(day); oled.print(".");
    if (month < 10) oled.print("0");
    oled.print(month); oled.print(".");
    oled.print(year);

    oled.setScale(2);
    oled.setCursor(16, 4);

    if (hour < 10) oled.print("0");
    oled.print(hour); oled.print(":");
    if (minute < 10) oled.print("0");
    oled.print(minute); oled.print(":");
    if (second < 10) oled.print("0");
    oled.print(second);

  } else {
    oled.setScale(1);
    oled.setCursor(12, 3);
    oled.print("WAITING GPS TIME");
    oled.setCursor(25, 5);
    oled.print("SEARCHING...");
  }

  oled.setScale(1);
  oled.setCursor(0, 7);
  oled.print("B1: Back to Menu");
  oled.update();
}

void handleAdding(bool b1_click, bool b2_click) {
  if (b1_click) {
    toneClick();
    currentState = STATE_MENU;
    triggerRedraw();
    return;
  }

  if (b2_click) {
    if (gps.location.isValid()) {
      toneSelect();
      points[targetPointIndex].lat = myLat;
      points[targetPointIndex].lng = myLng;
      points[targetPointIndex].isSet = true;
      saveAllPoints();
      currentState = STATE_MENU;
      triggerRedraw();
    } else {
      toneDelete();
      oled.clear();
      oled.setScale(1);
      oled.setCursor(10, 2);
      oled.print("NO GPS SIGNAL!");
      oled.setCursor(5, 4);
      oled.print("Cannot save point");
      oled.update();
      delay(1000);
      triggerRedraw();
    }
    return;
  }

  oled.clear();
  oled.setScale(1);
  drawBatteryAndSats(110, 0);
  oled.line(0, 9, 127, 9);

  oled.setCursor(0, 2);
  oled.print("SAVE TO: Pt "); oled.print(targetPointIndex + 1);
  
  oled.setCursor(0, 3);
  oled.print("Lat: "); 
  if (gps.location.isValid()) oled.print(myLat, 6);
  else oled.print("SEARCHING...");
  
  oled.setCursor(0, 4);
  oled.print("Lon: "); 
  if (gps.location.isValid()) oled.print(myLng, 6);
  else oled.print("SEARCHING...");

  oled.setCursor(0, 6);
  oled.print("B1:Cancel | B2:OK");
  oled.update();
}

void handleNavigation(bool b1_hold) {
  if (b1_hold) {
    toneClick();
    currentState = STATE_MENU;
    triggerRedraw();
    return;
  }

  static uint32_t navTimer = 0;
  if (millis() - navTimer >= 250 || redrawFlag) {
    navTimer = millis();
    redrawFlag = false;

    float rawSpeed = gps.speed.kmph();
    if (rawSpeed > 2.8 && gps.course.isValid()) {
      lastHeading = gps.course.deg();
    }

    oled.clear();
    oled.setScale(1);
    drawBatteryAndSats(110, 0);
    oled.line(0, 9, 127, 9);

    oled.setCursor(0, 2);
    oled.print("NAV: Pt "); oled.print(targetPointIndex + 1);

    if (gps.location.isValid()) {
      double distance = TinyGPSPlus::distanceBetween(
        myLat, myLng, 
        points[targetPointIndex].lat, points[targetPointIndex].lng
      );

      if (distance <= ARRIVED_THRESHOLD) {
        oled.setCursor(0, 4);
        oled.setScale(2);
        oled.print("ARRIVED!");
        oled.setScale(1);
        oled.setCursor(0, 6);
        oled.print("Dist: < "); oled.print((int)ARRIVED_THRESHOLD); oled.print("m");
      } 
      else {
        double targetCourse = TinyGPSPlus::courseTo(
          myLat, myLng, 
          points[targetPointIndex].lat, points[targetPointIndex].lng
        );

        float relativeAngle = targetCourse - lastHeading;
        if (relativeAngle < -180.0) relativeAngle += 360.0;
        if (relativeAngle > 180.0)  relativeAngle -= 360.0;

        oled.setCursor(0, 3);
        oled.print("Dist: ");
        if (distance > 1000) {
          oled.print(distance / 1000.0, 1); oled.print(" km");
        } else {
          oled.print((int)distance); oled.print(" m");
        }

        oled.setCursor(0, 4);
        oled.print("Tgt: "); oled.print((int)targetCourse); oled.print(" deg");
        
        oled.setCursor(0, 5);
        oled.print("Spd: "); 
        oled.print(rawSpeed < 2.5 ? 0 : (int)rawSpeed); 
        oled.print(" km/h");

        int centerX = 110; 
        int centerY = 38;  
        int r = 16;        

        oled.circle(centerX, centerY, r, OLED_STROKE);

        float rad = (relativeAngle - 90.0) * DEG_TO_RAD;

        int arrowX = centerX + r * cos(rad);
        int arrowY = centerY + r * sin(rad);

        oled.line(centerX, centerY, arrowX, arrowY);

        float barbAngle = 150.0 * DEG_TO_RAD; 
        int barbLength = 5;                  

        int barbX1 = arrowX + barbLength * cos(rad + barbAngle);
        int barbY1 = arrowY + barbLength * sin(rad + barbAngle);
        oled.line(arrowX, arrowY, barbX1, barbY1);

        int barbX2 = arrowX + barbLength * cos(rad - barbAngle);
        int barbY2 = arrowY + barbLength * sin(rad - barbAngle);
        oled.line(arrowX, arrowY, barbX2, barbY2);
      }
    } else {
      oled.setCursor(0, 4);
      oled.print("WAITING GPS...");
    }

    oled.setCursor(0, 7);
    oled.print("Hold B1 for Menu");
    oled.update();
  }
}

void updateGPS() {
  while (Serial1.available() > 0) {
    gps.encode(Serial1.read());
  }
  if (gps.location.isUpdated() && gps.location.isValid()) {
    myLat = gps.location.lat();
    myLng = gps.location.lng();
  }
}

const double DEFAULT_PT1_LAT = 51.8051; 
const double DEFAULT_PT1_LNG = 107.6498;

void loadAllPoints() {
  pref.begin("nav_point", false);
  
  for (int i = 0; i < maxPoints; i++) {
    char key[6];
    snprintf(key, sizeof(key), "pt%d", i);
    size_t bytesRead = pref.getBytes(key, &points[i], sizeof(GPSData));
    
    if (bytesRead != sizeof(GPSData)) {
      if (i == 0) {
        points[i].lat = DEFAULT_PT1_LAT;
        points[i].lng = DEFAULT_PT1_LNG;
        points[i].isSet = true;
        pref.putBytes(key, &points[i], sizeof(GPSData));
      } else {
        points[i].lat = 0.0;
        points[i].lng = 0.0;
        points[i].isSet = false;
      }
    }
  }
  pref.end(); 
}

void saveAllPoints() {
  pref.begin("nav_point", false);
  for (int i = 0; i < maxPoints; i++) {
    char key[6];
    snprintf(key, sizeof(key), "pt%d", i);
    pref.putBytes(key, &points[i], sizeof(GPSData)); 
  }
  pref.end(); 
}

void drawBatteryAndSats(int x, int yRow) {
  oled.setCursor(0, yRow);
  if (gps.satellites.isValid()) {
    oled.print("Sat:");
    oled.print(gps.satellites.value());
  } else {
    oled.print("Sat:0");
  }

  bool isCharging = (digitalRead(CHG_DETECT_PIN) == HIGH);

  oled.setCursor(x - 32, yRow);
  if (isCharging) {
    oled.print(" CHG"); 
  } else {
    if (currentBatteryPercent < 100) oled.print(" "); 
    if (currentBatteryPercent < 10)  oled.print(" ");
    oled.print(currentBatteryPercent);
    oled.print("%");
  }

  oled.rect(x, 0, x + 14, 8, OLED_STROKE);
  oled.rect(x + 15, 2, x + 16, 6, OLED_FILL);

  if (isCharging) {
    static uint8_t animStep = 0;
    static uint32_t animTimer = 0;
    
    if (millis() - animTimer > 250) {
      animTimer = millis();
      animStep = (animStep + 1) % 4;
    }

    int fillW = map(animStep, 0, 3, 2, 10);
    oled.rect(x + 2, 2, x + 2 + fillW, 6, OLED_FILL);
  } else {
    if (currentBatteryPercent > 0) {
      int fillW = map(currentBatteryPercent, 0, 100, 1, 10);
      oled.rect(x + 2, 2, x + 2 + fillW, 6, OLED_FILL);
    }
  }
}

void drawPawPrint(int cx, int cy) {
  oled.circle(cx, cy + 3, 5, OLED_FILL);
  oled.circle(cx - 6, cy - 4, 2, OLED_FILL); 
  oled.circle(cx - 2, cy - 7, 2, OLED_FILL); 
  oled.circle(cx + 2, cy - 7, 2, OLED_FILL); 
  oled.circle(cx + 6, cy - 4, 2, OLED_FILL); 
}

void showSplashScreen() {
  oled.clear();
  oled.rect(0, 0, 127, 63, OLED_STROKE);
  oled.rect(2, 2, 125, 61, OLED_STROKE);

  drawPawPrint(20, 22);

  oled.setScale(1);
  oled.setCursor(45, 1);
  oled.print("FOR LARISA"); 

  oled.setScale(2);
  oled.setCursor(48, 3);
  oled.print("UTAH"); 

  oled.line(10, 44, 117, 44);
  oled.update();

  toneBootup();

  for (int i = 10; i <= 117; i += 3) {
    oled.rect(10, 50, i, 54, OLED_FILL);
    oled.update();
    delay(20);
  }

  delay(800); 
}

void triggerRedraw() {
  redrawFlag = true;
}