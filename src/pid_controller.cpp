#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <XPT2046_Touchscreen.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <PID_v1.h>

// ============================================================
//  PID PARAMETERS  (Ziegler-Nichols PI tuning)
// ============================================================
static double Kp = 30.0;
static double Ki = 0.05;
static double Kd = 0.0;

static double pidSetpoint, pidInput, pidOutput;
PID myPID(&pidInput, &pidOutput, &pidSetpoint, Kp, Ki, Kd, DIRECT);

// ============================================================
//  PIN DEFINITIONS
// ============================================================
// DS18B20 temperature sensor
static const uint8_t ONE_WIRE_BUS = 13;

// BTS7960 H-bridge (Peltier)
// NOTE: R_EN/L_EN moved from 27/14 to 16/17 to avoid conflict
//       with XPT2046 TOUCH_IRQ (27) and TOUCH_CS (14)
static const uint8_t RPWM_PIN    = 25;   // forward → cools
static const uint8_t LPWM_PIN    = 26;   // reverse → heats
static const uint8_t R_EN_PIN    = 16;
static const uint8_t L_EN_PIN    = 17;
static const uint8_t  PWM_CH_R   = 0;
static const uint8_t  PWM_CH_L   = 1;
static const uint32_t PWM_FREQ   = 20000;
static const uint8_t  PWM_BITS   = 8;

// ILI9341 TFT  (VSPI: SCK=18, MISO=19, MOSI=23)
static const uint8_t TFT_SCK_PIN = 18;
static const uint8_t TFT_MISO_PIN = 19;
static const uint8_t TFT_MOSI_PIN = 23;
static const uint8_t TFT_CS_PIN  = 5;
static const uint8_t TFT_DC_PIN  = 2;
static const uint8_t TFT_RST_PIN = 4;

// XPT2046 touch  (shares VSPI)
static const uint8_t TOUCH_CS_PIN  = 14;
static const uint8_t TOUCH_IRQ_PIN = 27;

// Physical buttons (INPUT_PULLUP — press = LOW)
static const uint8_t BTN_MINUS_PIN = 21;   // Blue:  setpoint -0.5 °C
static const uint8_t BTN_PLUS_PIN  = 15;   // Red:   setpoint +0.5 °C
static const uint8_t BTN_START_PIN = 22;   // White: engage / disengage

// Touch calibration — landscape rotation=1 (from calibration wizard)
static const int16_t TOUCH_X_MIN     = 625;
static const int16_t TOUCH_X_MAX     = 3498;
static const int16_t TOUCH_Y_MIN     = 419;
static const int16_t TOUCH_Y_MAX     = 3564;
static const bool    TOUCH_SWAP_XY   = true;
static const bool    TOUCH_INVERT_X  = false;
static const bool    TOUCH_INVERT_Y  = true;
static const uint16_t TOUCH_Z_MIN    = 80;

// ============================================================
//  HARDWARE OBJECTS
// ============================================================
Adafruit_ILI9341    tft(TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN);
XPT2046_Touchscreen touch(TOUCH_CS_PIN, TOUCH_IRQ_PIN);
OneWire             oneWire(ONE_WIRE_BUS);
DallasTemperature   sensors(&oneWire);

// ============================================================
//  UI LAYOUT  (320 × 240 landscape)
// ============================================================
#define BTN_MINUS_X   10
#define BTN_MINUS_Y  185
#define BTN_MINUS_W   80
#define BTN_MINUS_H   50

#define BTN_PLUS_X   230
#define BTN_PLUS_Y   185
#define BTN_PLUS_W    80
#define BTN_PLUS_H    50

#define BTN_START_X  110
#define BTN_START_Y  185
#define BTN_START_W  100
#define BTN_START_H   50

// ============================================================
//  STATE
// ============================================================
static bool     active       = false;
static bool     touchWasDown = false;
static uint32_t lastControl  = 0;
static uint32_t startTime    = 0;

// Button debounce
static const uint32_t DEBOUNCE_MS  = 50;
static bool     btnMinusLast = HIGH;
static bool     btnPlusLast  = HIGH;
static bool     btnStartLast = HIGH;
static uint32_t btnMinusTime = 0;
static uint32_t btnPlusTime  = 0;
static uint32_t btnStartTime = 0;

// ============================================================
//  TOUCH HELPERS
// ============================================================
static uint16_t mapTouchX(int16_t rx, int16_t ry) {
    int16_t tx = TOUCH_SWAP_XY ? ry : rx;
    long m = map(tx, TOUCH_X_MIN, TOUCH_X_MAX, 0, tft.width() - 1);
    m = constrain(m, 0, tft.width() - 1);
    if (TOUCH_INVERT_X) m = (tft.width() - 1) - m;
    return (uint16_t)m;
}

static uint16_t mapTouchY(int16_t rx, int16_t ry) {
    int16_t ty = TOUCH_SWAP_XY ? rx : ry;
    long m = map(ty, TOUCH_Y_MIN, TOUCH_Y_MAX, 0, tft.height() - 1);
    m = constrain(m, 0, tft.height() - 1);
    if (TOUCH_INVERT_Y) m = (tft.height() - 1) - m;
    return (uint16_t)m;
}

static bool readTouch(uint16_t &sx, uint16_t &sy) {
    if (digitalRead(TOUCH_IRQ_PIN) == HIGH) return false;
    TS_Point p = touch.getPoint();
    if (p.z < TOUCH_Z_MIN) return false;
    sx = mapTouchX(p.x, p.y);
    sy = mapTouchY(p.x, p.y);
    return true;
}

static bool inButton(uint16_t sx, uint16_t sy,
                     int16_t bx, int16_t by, int16_t bw, int16_t bh) {
    return sx >= (uint16_t)bx && sx < (uint16_t)(bx + bw) &&
           sy >= (uint16_t)by && sy < (uint16_t)(by + bh);
}

// ============================================================
//  H-BRIDGE
// ============================================================
static void applyOutput(int16_t out) {
    out = constrain(out, -255, 255);
    if (out > 0) {
        ledcWrite(PWM_CH_R, 0);
        ledcWrite(PWM_CH_L, (uint8_t)out);
    } else if (out < 0) {
        ledcWrite(PWM_CH_L, 0);
        ledcWrite(PWM_CH_R, (uint8_t)(-out));
    } else {
        ledcWrite(PWM_CH_R, 0);
        ledcWrite(PWM_CH_L, 0);
    }
}

// ============================================================
//  DISPLAY
// ============================================================
static void drawStaticUI() {
    tft.fillScreen(ILI9341_BLACK);

    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    tft.setCursor(44, 8);
    tft.print("CONTROLADOR PID");

    tft.setTextSize(1);
    tft.setTextColor(ILI9341_LIGHTGREY);
    tft.setCursor(10, 46);
    tft.print("Temperatura Atual:");

    tft.setCursor(10, 106);
    tft.print("SetPoint:");

    // [-] button
    tft.fillRoundRect(BTN_MINUS_X, BTN_MINUS_Y, BTN_MINUS_W, BTN_MINUS_H, 6, ILI9341_NAVY);
    tft.setTextSize(3);
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(BTN_MINUS_X + 28, BTN_MINUS_Y + 12);
    tft.print("-");

    // [+] button
    tft.fillRoundRect(BTN_PLUS_X, BTN_PLUS_Y, BTN_PLUS_W, BTN_PLUS_H, 6, ILI9341_MAROON);
    tft.setCursor(BTN_PLUS_X + 25, BTN_PLUS_Y + 12);
    tft.print("+");
}

static void updateTemperature() {
    tft.fillRect(10, 58, 220, 36, ILI9341_BLACK);
    tft.setTextSize(3);
    tft.setTextColor(ILI9341_YELLOW);
    tft.setCursor(10, 62);
    char buf[16];
    snprintf(buf, sizeof(buf), "%.2f C", (float)pidInput);
    tft.print(buf);
}

static void updateSetpoint() {
    tft.fillRect(10, 118, 220, 36, ILI9341_BLACK);
    tft.setTextSize(3);
    tft.setTextColor(ILI9341_CYAN);
    tft.setCursor(10, 122);
    char buf[16];
    snprintf(buf, sizeof(buf), "%.1f C", (float)pidSetpoint);
    tft.print(buf);
}

static void updateStartButton() {
    if (active) {
        tft.fillRoundRect(BTN_START_X, BTN_START_Y, BTN_START_W, BTN_START_H, 6, ILI9341_RED);
        tft.setTextSize(2);
        tft.setTextColor(ILI9341_WHITE);
        tft.setCursor(BTN_START_X + 20, BTN_START_Y + 16);
        tft.print("PARAR");
    } else {
        tft.fillRoundRect(BTN_START_X, BTN_START_Y, BTN_START_W, BTN_START_H, 6, ILI9341_GREEN);
        tft.setTextSize(2);
        tft.setTextColor(ILI9341_BLACK);
        tft.setCursor(BTN_START_X + 8, BTN_START_Y + 16);
        tft.print("INICIAR");
    }
}

static void updateStatusLine() {
    tft.fillRect(10, 160, 300, 18, ILI9341_BLACK);
    tft.setTextSize(1);
    tft.setCursor(10, 162);

    if (!active) {
        tft.setTextColor(ILI9341_DARKGREY);
        tft.print("Sistema parado");
        return;
    }

    char buf[48];
    int  pwm  = (int)pidOutput;
    float v   = (fabsf((float)pidOutput) / 255.0f) * 12.0f;

    if (pwm > 0) {
        tft.setTextColor(ILI9341_RED);
        snprintf(buf, sizeof(buf), "AQUECENDO  %.1f V  PWM: %d", v, pwm);
    } else if (pwm < 0) {
        tft.setTextColor(ILI9341_BLUE);
        snprintf(buf, sizeof(buf), "ESFRIANDO  %.1f V  PWM: %d", v, pwm);
    } else {
        tft.setTextColor(ILI9341_WHITE);
        snprintf(buf, sizeof(buf), "EQUILIBRIO  0.0 V");
    }
    tft.print(buf);
}

// ============================================================
//  PHYSICAL BUTTONS
// ============================================================
static void handleButtons(uint32_t now) {
    bool minus = digitalRead(BTN_MINUS_PIN);
    bool plus  = digitalRead(BTN_PLUS_PIN);
    bool start = digitalRead(BTN_START_PIN);

    Serial.printf("[BTN] MINUS(21)=%s  PLUS(15)=%s  START(22)=%s\n",
                  minus ? "HIGH" : "LOW",
                  plus  ? "HIGH" : "LOW",
                  start ? "HIGH" : "LOW");

    if (minus == LOW && btnMinusLast == HIGH && now - btnMinusTime > DEBOUNCE_MS) {
        btnMinusTime = now;
        pidSetpoint -= 0.5;
        updateSetpoint();
    }
    if (plus == LOW && btnPlusLast == HIGH && now - btnPlusTime > DEBOUNCE_MS) {
        btnPlusTime = now;
        pidSetpoint += 0.5;
        updateSetpoint();
    }
    if (start == LOW && btnStartLast == HIGH && now - btnStartTime > DEBOUNCE_MS) {
        btnStartTime = now;
        active = !active;
        if (active) {
            myPID.SetMode(MANUAL);
            pidOutput = 0;
            myPID.SetMode(AUTOMATIC);
            startTime = now;
            Serial.println("--- NOVO TESTE INICIADO ---");
        } else {
            applyOutput(0);
        }
        updateStartButton();
        updateStatusLine();
    }

    btnMinusLast = minus;
    btnPlusLast  = plus;
    btnStartLast = start;
}

// ============================================================
//  SERIAL COMMAND HANDLER
// ============================================================
static void handleSerialCommand(uint32_t now) {
    if (!Serial.available()) return;

    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("start")) {
        if (!active) {
            active = true;
            myPID.SetMode(MANUAL);
            pidOutput = 0;
            myPID.SetMode(AUTOMATIC);
            startTime = now;
            updateStartButton();
            updateStatusLine();
            Serial.println("--- NOVO TESTE INICIADO ---");
        } else {
            Serial.println("já ativo");
        }
        return;
    }

    if (line.equalsIgnoreCase("stop")) {
        if (active) {
            active = false;
            applyOutput(0);
            updateStartButton();
            updateStatusLine();
            Serial.println("sistema parado");
        } else {
            Serial.println("já parado");
        }
        return;
    }

    // Try to parse as a setpoint value
    char *end = nullptr;
    float val = strtof(line.c_str(), &end);
    while (end && (*end == ' ' || *end == '\t')) end++;

    if (end == line.c_str() || (end && *end != '\0')) {
        Serial.printf("comando inválido: '%s'  (use: start | stop | <temperatura>)\n",
                      line.c_str());
        return;
    }

    pidSetpoint = (double)val;
    updateSetpoint();
    Serial.printf("setpoint -> %.1f C\n", val);
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== PID Thermal Controller (Peltier) ===");

    // Physical buttons
    pinMode(BTN_MINUS_PIN, INPUT_PULLUP);
    pinMode(BTN_PLUS_PIN,  INPUT_PULLUP);
    pinMode(BTN_START_PIN, INPUT_PULLUP);

    // H-bridge — keep enable LOW until PWM outputs are idle
    pinMode(R_EN_PIN, OUTPUT);
    pinMode(L_EN_PIN, OUTPUT);
    digitalWrite(R_EN_PIN, LOW);
    digitalWrite(L_EN_PIN, LOW);
    ledcSetup(PWM_CH_R, PWM_FREQ, PWM_BITS);
    ledcSetup(PWM_CH_L, PWM_FREQ, PWM_BITS);
    ledcAttachPin(RPWM_PIN, PWM_CH_R);
    ledcAttachPin(LPWM_PIN, PWM_CH_L);
    ledcWrite(PWM_CH_R, 0);
    ledcWrite(PWM_CH_L, 0);
    digitalWrite(R_EN_PIN, HIGH);
    digitalWrite(L_EN_PIN, HIGH);

    // Temperature sensor
    sensors.begin();
    sensors.setResolution(12);
    sensors.requestTemperatures();
    float t = sensors.getTempCByIndex(0);
    pidInput    = (t > -55.0f && t != 85.0f) ? (double)t : 25.0;
    pidSetpoint = 37.0;

    // PID
    myPID.SetMode(AUTOMATIC);
    myPID.SetOutputLimits(-255, 255);
    myPID.SetSampleTime(500);

    // TFT + touch (shared VSPI)
    SPI.begin(TFT_SCK_PIN, TFT_MISO_PIN, TFT_MOSI_PIN, TFT_CS_PIN);
    pinMode(TOUCH_IRQ_PIN, INPUT_PULLUP);
    tft.begin();
    tft.setRotation(1);   // 320×240 landscape
    touch.begin();
    touch.setRotation(1);

    drawStaticUI();
    updateTemperature();
    updateSetpoint();
    updateStartButton();
    updateStatusLine();

    Serial.println("Tempo_s,SetPoint,Temperatura,PWM,Tensao_V");
    Serial.println("Comandos: start | stop | <temperatura>  (ex: 30.5)");
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
    uint32_t now = millis();

    // --- Serial commands ---
    handleSerialCommand(now);

    // --- Physical buttons ---
    handleButtons(now);

    // --- Touch (edge-triggered on press) ---
    uint16_t sx = 0, sy = 0;
    bool down = readTouch(sx, sy);

    if (down && !touchWasDown) {
        touchWasDown = true;

        if (inButton(sx, sy, BTN_MINUS_X, BTN_MINUS_Y, BTN_MINUS_W, BTN_MINUS_H)) {
            pidSetpoint -= 0.5;
            updateSetpoint();

        } else if (inButton(sx, sy, BTN_PLUS_X, BTN_PLUS_Y, BTN_PLUS_W, BTN_PLUS_H)) {
            pidSetpoint += 0.5;
            updateSetpoint();

        } else if (inButton(sx, sy, BTN_START_X, BTN_START_Y, BTN_START_W, BTN_START_H)) {
            active = !active;
            if (active) {
                // Reset integrator before starting
                myPID.SetMode(MANUAL);
                pidOutput = 0;
                myPID.SetMode(AUTOMATIC);
                startTime = now;
                Serial.println("--- NOVO TESTE INICIADO ---");
            } else {
                applyOutput(0);
            }
            updateStartButton();
            updateStatusLine();
        }
    } else if (!down) {
        touchWasDown = false;
    }

    // --- Control loop (500 ms) ---
    if (now - lastControl >= 500) {
        lastControl = now;

        sensors.requestTemperatures();
        float t = sensors.getTempCByIndex(0);
        if (t > -55.0f && t != 85.0f) {
            pidInput = (double)t;
        }

        if (active) {
            myPID.Compute();
        } else {
            pidOutput = 0;
        }

        applyOutput((int16_t)pidOutput);
        updateTemperature();
        updateStatusLine();

        if (active) {
            float elapsed = (float)(now - startTime) / 1000.0f;
            float voltage = (fabsf((float)pidOutput) / 255.0f) * 12.0f;
            Serial.printf("%.2f,%.1f,%.2f,%d,%.2f\n",
                          elapsed, (float)pidSetpoint, (float)pidInput,
                          (int)pidOutput, voltage);
        }
    }
}
