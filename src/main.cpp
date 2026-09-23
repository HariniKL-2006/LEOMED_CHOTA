#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <XPT2046_Touchscreen.h>
#include <EEPROM.h>

#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>

// Image Headers
#include "logo.h"
#include "home.h"
#include "presvaset.h"
#include "presvaa.h"
#include "info.h"
#include "brightness.h"
#include "batlow.h"

// =======================================================================================
// !!! BENCH TEST SWITCH !!!
#define BENCH_TEST_NO_BATTERY  0
// =======================================================================================

// --- Pin Definitions ---
#define TFT_CS     10
#define TFT_RST    14
#define TFT_DC     9
#define TFT_LED    21
#define MOSI_PIN   11
#define SCK_PIN    12
#define MISO_PIN   13
#define TOUCH_CS   8

#define PRESSURE_DATA_PIN    4
#define PRESSURE_CLOCK_PIN   5
#define MOTOR_PIN_1          6
#define BUZZER               7
#define BATTERY_PIN          15
#define BATTERY_CHARGE       16

// --- EEPROM Mapping ---
#define EEPROM_SIZE    20
#define BRIGHT_ADDR    0
#define PRESSURE_ADDR  4
#define RUNSTATE_ADDR  8

// RGB565 colors
#define ILI9341_BLACK      0x0000
#define ILI9341_WHITE      0xFFFF
#define ILI9341_RED        0xF800
#define ILI9341_GREEN      0x07E0
#define ILI9341_YELLOW     0xFFE0
#define ILI9341_ORANGE     0xFD20
#define ILI9341_DARKGREEN  0x03E0
#define ILI9341_MAROON     0x7800
#define ILI9341_DARKGREY   0x7BEF

// --- Global Constants ---
float Kp = 0.5;
float Ki = 0.1;
#define MOTOR_PWM_OFF  255
const float deadband = 10.0;
const unsigned long statusMaxThresholdTime = 60000;

#define BAT_ADC_LOW       2774.0   
#define BAT_ADC_RECOVER   2960.0   
#define BAT_ADC_FULL      3699.0

// --- Hardware Objects ---
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
XPT2046_Touchscreen touch(TOUCH_CS);

#define MIN_BRIGHT  50
#define MAX_BRIGHT  255

enum Page { PAGE_LOGO, PAGE_HOME, PAGE_PRE_SET, PAGE_PRE_AA, PAGE_INFO, PAGE_BRIGHTNESS, PAGE_WARNING };

// --- State Variables ---
int currentBrightness = 255;
Page currentPage = PAGE_LOGO;

volatile float currentPressure = 0;
volatile float desiredPressure = 0;
volatile int p = 0;
volatile uint32_t valueToSend = 0;
volatile int motorflag = 0;
volatile bool fullspeed = false;
volatile int pressureDisplayIsGood = 0;
volatile int buzzeron = 0;
volatile bool buzzerSilenced = false;

volatile float globalBatteryPercent = 0;
volatile bool globalIsCharging = false;
volatile bool isBatteryLow = false;
float lastDisplayedBattery = -1;
bool lastDisplayedCharging = false;

unsigned long previousMillis = 0;
unsigned long statusPreviousMillis = 0;
float integral = 0;
bool isFingerDown = false;
bool needsRedraw = true;
int lastPrintedPressure = -999;
unsigned long lastRepeatTime = 0;
int lastTouchX = 0;
int lastTouchY = 0;

#define TS_MINX 220
#define TS_MAXX 3430
#define TS_MINY 530
#define TS_MAXY 3640

// =======================================================================================
//                                  BATTERY LOGIC (Core 0)
// =======================================================================================
void batteryTask(void* pvParameters) {
    float filteredADC = 0;
    float alpha = 0.1;
    for (;;) {
        globalIsCharging = (analogRead(BATTERY_CHARGE) > 3000);
        uint32_t sum = 0;
        for (int i = 0; i < 32; i++) { sum += analogRead(BATTERY_PIN); }
        float adc = sum / 32.0;
        if (filteredADC == 0) filteredADC = adc;
        filteredADC = (alpha * adc) + ((1.0 - alpha) * filteredADC);

#if BENCH_TEST_NO_BATTERY
        isBatteryLow = false;
#else
        if (filteredADC < BAT_ADC_LOW) {
            isBatteryLow = true;
        } else if (filteredADC > BAT_ADC_RECOVER || globalIsCharging) {
            isBatteryLow = false;
        }
#endif
        float mapped = (filteredADC - BAT_ADC_LOW) / (BAT_ADC_FULL - BAT_ADC_LOW) * 100.0;
        globalBatteryPercent = constrain(mapped, 0, 100);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// =======================================================================================
//                               PRESSURE & MOTOR LOGIC
// =======================================================================================
float readPressure() {
    unsigned long timeoutStart = millis();
    while (digitalRead(PRESSURE_DATA_PIN)) {
        if (millis() - timeoutStart > 500) return -1;
        yield();
    }
    long result = 0;
    for (int i = 0; i < 24; ++i) {
        digitalWrite(PRESSURE_CLOCK_PIN, HIGH);
        delayMicroseconds(1);
        digitalWrite(PRESSURE_CLOCK_PIN, LOW);
        result = (result << 1) | digitalRead(PRESSURE_DATA_PIN);
    }
    result ^= 0x800000;
    for (int i = 0; i < 3; ++i) {
        digitalWrite(PRESSURE_CLOCK_PIN, HIGH);
        delayMicroseconds(1);
        digitalWrite(PRESSURE_CLOCK_PIN, LOW);
    }
    const long rawMax = 8388607;
    const float calibrationFactor = (760.0 / 889.0) * (760.0 / rawMax);
    return result * calibrationFactor;
}

void controlMotor(float curP) {
    float error = desiredPressure - curP;
    if (curP >= desiredPressure) {
        if (abs(error) > deadband) {
            integral += error * 0.4;
            float controlSignal = Kp * error + Ki * integral;
            int motorSpeed;
            if (abs(error) <= 100) {
                motorSpeed = constrain(map(abs(controlSignal), 10, 0, 150, 255), 150, 255);
                fullspeed = false;
            } else {
                motorSpeed = constrain(map(abs(controlSignal), 10, 0, 0, 255), 0, 255);
                fullspeed = true;
            }
            pressureDisplayIsGood = ((abs(error) <= 150) || !fullspeed) ? 1 : 0;
            analogWrite(MOTOR_PIN_1, motorSpeed);
        } else {
            analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);
            pressureDisplayIsGood = 1;
            fullspeed = false;
        }
    } else {
        analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);
        pressureDisplayIsGood = 1;
        fullspeed = false;
    }
}

void MotorStart() {
    desiredPressure = (float)valueToSend;
    if (millis() - previousMillis >= 400) {
        previousMillis = millis();
        float p_read = readPressure();
        if (p_read != -1) {
            currentPressure = p_read;
            controlMotor(currentPressure);
        }
    }
}

void checkMillis() {
    if (motorflag == 1 && pressureDisplayIsGood == 0) {
        if (millis() - statusPreviousMillis >= statusMaxThresholdTime) {
            buzzeron = 1;
        }
    } else {
        statusPreviousMillis = millis();
        buzzeron = 0;
        buzzerSilenced = false;
    }
}

// =======================================================================================
//                                   UI HELPERS
// =======================================================================================
void refreshBackgroundPatch(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t* bitmap) {
    if (bitmap == NULL) return;
    for (int16_t row = 0; row < h; row++) {
        const uint16_t* linePtr = bitmap + ((y + row) * 320 + x);
        tft.drawRGBBitmap(x, y + row, linePtr, w, 1);
    }
}

const uint16_t* getCurrentBackground() {
    switch (currentPage) {
        case PAGE_HOME:       return (uint16_t*)home;
        case PAGE_PRE_SET:    return (uint16_t*)presvaset;
        case PAGE_PRE_AA:     return (uint16_t*)presvaa;
        case PAGE_INFO:       return (uint16_t*)info;
        case PAGE_BRIGHTNESS: return (uint16_t*)brightness;
        case PAGE_WARNING:    return (uint16_t*)batlow;
        default:              return (uint16_t*)logo;
    }
}

void drawBatteryIcon(float percent, bool charging) {
    int x = 285; int y = 9; int w = 22; int h = 12;
    const uint16_t* bg = getCurrentBackground();
    refreshBackgroundPatch(x - 18, y - 2, 45, 18, bg);
    tft.drawRect(x, y, w, h, ILI9341_WHITE);
    tft.fillRect(x + w, y + 3, 2, 6, ILI9341_WHITE);
    uint16_t color = (percent > 40) ? ILI9341_DARKGREEN : (percent > 20) ? ILI9341_ORANGE : ILI9341_RED;
    if (isBatteryLow) color = ILI9341_MAROON;
    int fillWidth = (int)((percent / 100.0) * (w - 2));
    if (fillWidth > 0) tft.fillRect(x + 1, y + 1, fillWidth, h - 2, color);
    if (charging) {
        int bx = x - 14; int by = y;
        tft.fillTriangle(bx+4, by, bx, by+6, bx+4, by+6, ILI9341_YELLOW);
        tft.fillTriangle(bx+2, by+5, bx+6, by+5, bx+2, by+11, ILI9341_YELLOW);
    }
}

void updateValueDisplay() {
    refreshBackgroundPatch(120, 70, 85, 50, (uint16_t*)presvaset);
    tft.setFont(&FreeSansBold18pt7b);
    tft.setTextColor(ILI9341_BLACK);
    tft.setCursor(130, 115);
    tft.printf("%02d", p);
}

// =======================================================================================
// UPDATED: Brightness UI (Thick Slider, No software icons, button-only logic)
// =======================================================================================
void updateSliderHandle() {
    // Refresh only the area between buttons
    refreshBackgroundPatch(80, 70, 170, 60, (uint16_t*)brightness);
    
    // Thick Slider Track (Background)
    tft.fillRoundRect(95, 92, 140, 12, 6, ILI9341_DARKGREY);
    tft.drawRoundRect(95, 92, 140, 12, 6, ILI9341_BLACK);
    
    // Calculate Handle position
    int handleX = map(currentBrightness, MIN_BRIGHT, MAX_BRIGHT, 95, 235);
    
    // Thick Progress Bar
    int progressW = handleX - 95;
    if(progressW > 0) {
        tft.fillRoundRect(95, 92, progressW, 12, 6, ILI9341_ORANGE);
    }

    // Thick Handle
    tft.fillRoundRect(handleX - 8, 80, 16, 36, 4, ILI9341_WHITE);
    tft.drawRoundRect(handleX - 8, 80, 16, 36, 4, ILI9341_BLACK);

    // Percentage Label
    int pct = map(currentBrightness, MIN_BRIGHT, MAX_BRIGHT, 0, 100);
    tft.setFont();
    tft.setTextColor(ILI9341_BLACK);
    //tft.setCursor(145, 75);
    //tft.printf("%d%%", pct);
}

void updateLiveDisplay(bool forceRedraw = false) {
    if (currentPage != PAGE_PRE_AA) return;
    int displayVal = (pressureDisplayIsGood == 1) ? p : 0;
    if (forceRedraw || displayVal != lastPrintedPressure) {
        refreshBackgroundPatch(180, 120, 80, 50, (uint16_t*)presvaa);
        tft.setFont(&FreeSansBold12pt7b);
        tft.setTextColor(ILI9341_GREEN);
        tft.setCursor(185, 155);
        tft.printf("%d", displayVal);
        lastPrintedPressure = displayVal;
    }
    static String lastStatus = "";
    String currentText = (pressureDisplayIsGood == 1) ? "GOOD" : (fullspeed ? "ON PROC" : "TEST");
    if (forceRedraw || currentText != lastStatus) {
        refreshBackgroundPatch(20, 200, 180, 35, (uint16_t*)presvaa);
        tft.setFont(&FreeSansBold12pt7b);
        tft.setTextColor(ILI9341_GREEN);
        tft.setCursor(25, 225);
        tft.print(currentText);
        lastStatus = currentText;
    }
}

// =======================================================================================
//                                   RTOS TASKS
// =======================================================================================
void controlTask(void* pvParameters) {
    for (;;) {
        if (motorflag == 1 && !isBatteryLow) {
            MotorStart();
            checkMillis();
        }
        else {
            analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);
            buzzeron = 0;
            integral = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void buzzerAndMuteTask(void* pvParameters) {
    for (;;) {
        digitalWrite(BUZZER, (buzzeron == 1 && !buzzerSilenced) ? HIGH : LOW);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// =======================================================================================
//                                   SETUP & LOOP
// =======================================================================================
void setup() {
    Serial.begin(115200);
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN);
    pinMode(PRESSURE_DATA_PIN, INPUT);
    pinMode(PRESSURE_CLOCK_PIN, OUTPUT);
    pinMode(MOTOR_PIN_1, OUTPUT);
    pinMode(BUZZER, OUTPUT);
    pinMode(TFT_LED, OUTPUT);
    pinMode(BATTERY_PIN, INPUT);
    pinMode(BATTERY_CHARGE, INPUT);
    analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);

    tft.init(240, 320);
    tft.invertDisplay(false);
    tft.setSPISpeed(40000000);
    tft.setRotation(1);
    
    touch.begin();
    touch.setRotation(3);
    
    EEPROM.begin(EEPROM_SIZE);
    currentBrightness = EEPROM.read(BRIGHT_ADDR);
    if (currentBrightness < MIN_BRIGHT) currentBrightness = MAX_BRIGHT;
    analogWrite(TFT_LED, currentBrightness);

    p = EEPROM.read(PRESSURE_ADDR);
    if (p < 0 || p > 250) p = 0;

    tft.drawRGBBitmap(0, 0, (uint16_t*)logo, 320, 240);
    delay(2000);

    if (EEPROM.read(RUNSTATE_ADDR) == 1) {
        valueToSend = map(p, 5, 250, 150, 5);
        motorflag = 1;
        currentPage = PAGE_PRE_AA;
    } else {
        currentPage = PAGE_HOME;
    }
    needsRedraw = true;

    xTaskCreatePinnedToCore(controlTask, "Control", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(buzzerAndMuteTask, "Buzzer", 2048, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(batteryTask, "Battery", 4096, NULL, 1, NULL, 0);
}

void loop() {
    if (isBatteryLow) {
        if (currentPage != PAGE_WARNING) {
            motorflag = 0;
            EEPROM.write(RUNSTATE_ADDR, 0);
            EEPROM.commit();
            isFingerDown = false;
            currentPage = PAGE_WARNING;
            needsRedraw = true;
        }
    } else if (currentPage == PAGE_WARNING) {
        currentPage = PAGE_HOME;
        needsRedraw = true;
    }

    if (needsRedraw) {
        lastPrintedPressure = -999;
        switch (currentPage) {
            case PAGE_HOME:    tft.drawRGBBitmap(0, 0, (uint16_t*)home, 320, 240); break;
            case PAGE_PRE_SET: tft.drawRGBBitmap(0, 0, (uint16_t*)presvaset, 320, 240); updateValueDisplay(); break;
            case PAGE_PRE_AA:
                tft.drawRGBBitmap(0, 0, (uint16_t*)presvaa, 320, 240);
                tft.setFont(&FreeSansBold12pt7b);
                tft.setTextColor(ILI9341_BLACK);
                tft.setCursor(50, 155);
                tft.printf("%d", p);
                updateLiveDisplay(true);
                break;
            case PAGE_INFO:
                tft.drawRGBBitmap(0, 0, (uint16_t*)info, 320, 240);
                tft.setFont(&FreeSansBold9pt7b);
                tft.setTextColor(ILI9341_WHITE);
                tft.setCursor(206, 65); tft.print("L26D0011");
                tft.setCursor(206, 90); tft.print("5/9/2026");
                tft.setCursor(206, 116); tft.print("250 mmHg");
                tft.setCursor(206, 140); tft.print("1 ml/s");
                tft.setCursor(206, 168); tft.print("SV.1");
                tft.setCursor(206, 190); tft.print("HV.1");
                tft.setFont();
                break;
            case PAGE_BRIGHTNESS:
                tft.drawRGBBitmap(0, 0, (uint16_t*)brightness, 320, 240);
                updateSliderHandle();
                break;
            case PAGE_WARNING:
                tft.drawRGBBitmap(0, 0, (uint16_t*)batlow, 320, 240);
                break;
        }
        drawBatteryIcon(globalBatteryPercent, globalIsCharging);
        needsRedraw = false;
    }

    if (!isBatteryLow && touch.touched()) {
        TS_Point pt = touch.getPoint();
        lastTouchX = constrain(map(pt.x, TS_MINX, TS_MAXX, 0, 320), 0, 319);
        lastTouchY = constrain(map(pt.y, TS_MINY, TS_MAXY, 0, 240), 0, 239);

        if (currentPage == PAGE_PRE_SET) {
            if (lastTouchX > 230 && lastTouchX < 310 && lastTouchY > 80 && lastTouchY < 135) {
                if (millis() - lastRepeatTime > 150) {
                    p += 5; if (p > 250) p = 250;
                    updateValueDisplay(); lastRepeatTime = millis();
                }
            }
            else if (lastTouchX > 15 && lastTouchX < 95 && lastTouchY > 80 && lastTouchY < 135) {
                if (millis() - lastRepeatTime > 150) {
                    p -= 5; if (p < 0) p = 0;
                    updateValueDisplay(); lastRepeatTime = millis();
                }
            }
        }
        else if (currentPage == PAGE_BRIGHTNESS) {
            // Plus Button (Zone: x252-292, y76-117)
            if (lastTouchX >= 245 && lastTouchX <= 300 && lastTouchY >= 70 && lastTouchY <= 125) {
                if (millis() - lastRepeatTime > 120) {
                    currentBrightness = constrain(currentBrightness + 5, MIN_BRIGHT, MAX_BRIGHT);
                    analogWrite(TFT_LED, currentBrightness);
                    updateSliderHandle();
                    lastRepeatTime = millis();
                }
            }
            // Minus Button (Zone: x40-81, y76-117)
            else if (lastTouchX >= 35 && lastTouchX <= 85 && lastTouchY >= 70 && lastTouchY <= 125) {
                if (millis() - lastRepeatTime > 120) {
                    currentBrightness = constrain(currentBrightness - 5, MIN_BRIGHT, MAX_BRIGHT);
                    analogWrite(TFT_LED, currentBrightness);
                    updateSliderHandle();
                    lastRepeatTime = millis();
                }
            }
            // Slider Touch is now DISABLED as requested (only buttons adjust it)
        }
        isFingerDown = true;
    }
    else {
        if (isFingerDown && !isBatteryLow) {
            int x = lastTouchX; int y = lastTouchY;
            if (currentPage == PAGE_HOME) {
                if (x > 70 && x < 250 && y > 55 && y < 105)       { currentPage = PAGE_PRE_SET;    needsRedraw = true; }
                else if (x > 70 && x < 250 && y > 114 && y < 162) { currentPage = PAGE_BRIGHTNESS; needsRedraw = true; }
                else if (x > 70 && x < 250 && y > 170 && y < 220) { currentPage = PAGE_INFO;       needsRedraw = true; }
            }
            else if (currentPage == PAGE_PRE_SET) {
                if (x > 90 && x < 220 && y > 165 && y < 210) {
                    valueToSend = map(p, 5, 250, 150, 5);
                    EEPROM.write(PRESSURE_ADDR, p); EEPROM.write(RUNSTATE_ADDR, 1); EEPROM.commit();
                    motorflag = 1; statusPreviousMillis = millis(); currentPage = PAGE_PRE_AA; needsRedraw = true;
                }
                else if (x > 260 && x < 310 && y > 170 && y < 220) { currentPage = PAGE_HOME; needsRedraw = true; }
            }
            else if (currentPage == PAGE_PRE_AA) {
                if (x > 200 && x < 300 && y > 190 && y < 225) {
                    EEPROM.write(RUNSTATE_ADDR, 0); EEPROM.commit();
                    motorflag = 0; currentPage = PAGE_HOME; needsRedraw = true;
                }
                else if (x > 15 && x < 55 && y > 10 && y < 50) { if (buzzeron == 1) buzzerSilenced = true; }
            }
            else if (currentPage == PAGE_INFO || currentPage == PAGE_BRIGHTNESS) {
                if (x > 260 && x < 320 && y > 181 && y < 240) {
                    if (currentPage == PAGE_BRIGHTNESS) { EEPROM.write(BRIGHT_ADDR, currentBrightness); EEPROM.commit(); }
                    currentPage = PAGE_HOME; needsRedraw = true;
                }
            }
            isFingerDown = false;
        }
    }

    static unsigned long lastBatCheck = 0;
    if (millis() - lastBatCheck > 3000) {
        if (abs(globalBatteryPercent - lastDisplayedBattery) > 2 || globalIsCharging != lastDisplayedCharging) {
            drawBatteryIcon(globalBatteryPercent, globalIsCharging);
            lastDisplayedBattery = globalBatteryPercent;
            lastDisplayedCharging = globalIsCharging;
        }
        lastBatCheck = millis();
    }
    if (currentPage == PAGE_PRE_AA) {
        static unsigned long lastUI = 0;
        if (millis() - lastUI > 300) { updateLiveDisplay(); lastUI = millis(); }
    }
}