#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <XPT2046_Touchscreen.h>

// ESP32 VSPI default pins
static const uint8_t TFT_SCK = 18;
static const uint8_t TFT_MISO = 19;
static const uint8_t TFT_MOSI = 23;

// Control pins (you can change if needed)
static const uint8_t TFT_CS = 5;
static const uint8_t TFT_DC = 2;
static const uint8_t TFT_RST = 4;

// Touch controller shares SPI with the display.
static const uint8_t TOUCH_CS = 14;
static const uint8_t TOUCH_IRQ = 27;

// Raw touch ranges. These are good starting points for many 2.4" ILI9341+XPT2046 modules.
// If touch points are offset, adjust these values after the first test.
static const int16_t TOUCH_X_MIN = 625;
static const int16_t TOUCH_X_MAX = 3498;
static const int16_t TOUCH_Y_MIN = 419;
static const int16_t TOUCH_Y_MAX = 3564;

// Coordinate transform (common for ILI9341 rotation=1 on XPT2046 modules).
static const bool TOUCH_SWAP_XY = true;
static const bool TOUCH_INVERT_X = false;
static const bool TOUCH_INVERT_Y = true;

// Pressure and jitter filters to reject ghost touches.
static const uint16_t TOUCH_Z_MIN = 80;
static const uint16_t TOUCH_FALLBACK_JITTER_MAX = 220;

// Uncomment to run the touch calibration wizard on boot.
// Touch all 4 crosshairs, then copy the printed constants from Serial
// into TOUCH_X_MIN/MAX and TOUCH_Y_MIN/MAX above, then comment this out again.
//#define RUN_CALIBRATION

Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
XPT2046_Touchscreen touch(TOUCH_CS, TOUCH_IRQ);

bool touchActive = false;
uint16_t lastTouchX = 0;
uint16_t lastTouchY = 0;

uint16_t mapTouchX(int16_t rawX, int16_t rawY);
uint16_t mapTouchY(int16_t rawX, int16_t rawY);
void updateStatusBanner(const char* message, uint16_t color);
void drawTouchMarker(uint16_t x, uint16_t y);
bool readStableTouch(TS_Point& point);
#ifdef RUN_CALIBRATION
void runCalibration();
#endif

void drawTestPattern() {
    tft.fillScreen(ILI9341_BLACK);

    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    tft.setCursor(10, 10);
    tft.println("ESP32 + ILI9341");

    tft.setTextSize(1);
    tft.setCursor(10, 32);
    tft.println("240x320 SPI TFT test");

    // RGB color bars
    tft.fillRect(10, 55, 95, 30, ILI9341_RED);
    tft.fillRect(115, 55, 95, 30, ILI9341_GREEN);
    tft.fillRect(220, 55, 90, 30, ILI9341_BLUE);

    // Basic shapes
    tft.drawRect(10, 100, 100, 60, ILI9341_YELLOW);
    tft.fillCircle(160, 130, 28, ILI9341_CYAN);
    tft.fillTriangle(220, 160, 280, 160, 250, 100, ILI9341_MAGENTA);

    tft.setTextColor(ILI9341_ORANGE);
    tft.setTextSize(2);
    tft.setCursor(10, 185);
    tft.println("If you see this,");
    tft.setCursor(10, 208);
    tft.println("display is OK");

    tft.setTextColor(ILI9341_LIGHTGREY);
    tft.setTextSize(1);
    tft.setCursor(10, 300);
    tft.println("Rotation: landscape (1)");

    tft.drawRoundRect(190, 185, 115, 40, 6, ILI9341_WHITE);
    tft.setCursor(198, 196);
    tft.println("Touch panel:");
    tft.setCursor(198, 208);
    tft.println("tap screen");
}

uint16_t mapTouchX(int16_t rawX, int16_t rawY) {
    int16_t tx = TOUCH_SWAP_XY ? rawY : rawX;
    long mapped = map(tx, TOUCH_X_MIN, TOUCH_X_MAX, 0, tft.width() - 1);
    mapped = constrain(mapped, 0, tft.width() - 1);
    if (TOUCH_INVERT_X) {
        mapped = (tft.width() - 1) - mapped;
    }
    return static_cast<uint16_t>(mapped);
}

uint16_t mapTouchY(int16_t rawX, int16_t rawY) {
    int16_t ty = TOUCH_SWAP_XY ? rawX : rawY;
    long mapped = map(ty, TOUCH_Y_MIN, TOUCH_Y_MAX, 0, tft.height() - 1);
    mapped = constrain(mapped, 0, tft.height() - 1);
    if (TOUCH_INVERT_Y) {
        mapped = (tft.height() - 1) - mapped;
    }
    return static_cast<uint16_t>(mapped);
}

void updateStatusBanner(const char* message, uint16_t color) {
    tft.fillRect(10, 270, 210, 20, ILI9341_BLACK);
    tft.setCursor(10, 270);
    tft.setTextSize(1);
    tft.setTextColor(color);
    tft.print(message);
}

void drawTouchMarker(uint16_t x, uint16_t y) {
    tft.fillCircle(x, y, 4, ILI9341_WHITE);
    tft.drawCircle(x, y, 8, ILI9341_YELLOW);
}

bool readStableTouch(TS_Point& point) {
    // IRQ is confirmed working (idle=1). Never read SPI unless IRQ is LOW.
    // This prevents all ghost touches caused by bus reads returning garbage Z~4095.
    if (digitalRead(TOUCH_IRQ) == HIGH) {
        return false;
    }

    point = touch.getPoint();
    return point.z >= TOUCH_Z_MIN;
}

// ---------------------------------------------------------------------------
// Calibration wizard
// ---------------------------------------------------------------------------
#ifdef RUN_CALIBRATION

static void drawCrosshair(uint16_t x, uint16_t y, uint16_t color) {
    tft.drawLine(x - 12, y,      x + 12, y,      color);
    tft.drawLine(x,      y - 12, x,      y + 12, color);
    tft.drawCircle(x, y, 6, color);
}

// Prompts the user to tap and hold a single crosshair target, collects
// SAMPLES averaged raw readings, then waits for release.
// Returns false on timeout.
static bool collectCalibPoint(uint16_t targetX, uint16_t targetY,
                               const char* label,
                               int16_t& avgRawX, int16_t& avgRawY) {
    tft.fillScreen(ILI9341_BLACK);
    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(1);
    tft.setCursor(10, 10);
    tft.print("Calibration: tap ");
    tft.println(label);
    tft.setCursor(10, 22);
    tft.println("Hold finger on the crosshair");
    drawCrosshair(targetX, targetY, ILI9341_RED);

    // Wait up to 15 s for first touch
    uint32_t deadline = millis() + 15000;
    while (digitalRead(TOUCH_IRQ) == HIGH) {
        if (millis() > deadline) return false;
        delay(10);
    }
    delay(40); // debounce

    const int SAMPLES = 20;
    long sumX = 0, sumY = 0;
    int count = 0;
    deadline = millis() + 4000;
    while (count < SAMPLES && millis() < deadline) {
        if (digitalRead(TOUCH_IRQ) == LOW) {
            TS_Point p = touch.getPoint();
            if (p.z >= TOUCH_Z_MIN) {
                sumX += p.x;
                sumY += p.y;
                count++;
            }
        }
        delay(20);
    }
    if (count == 0) return false;

    avgRawX = static_cast<int16_t>(sumX / count);
    avgRawY = static_cast<int16_t>(sumY / count);

    drawCrosshair(targetX, targetY, ILI9341_GREEN); // confirm
    while (digitalRead(TOUCH_IRQ) == LOW) { delay(10); } // wait for release
    delay(300);
    return true;
}

void runCalibration() {
    const uint16_t M = 15; // margin from screen edge
    const uint16_t W = tft.width();
    const uint16_t H = tft.height();

    // Four corners: TL, TR, BR, BL
    uint16_t px[4] = { M,     W - M, W - M, M     };
    uint16_t py[4] = { M,     M,     H - M, H - M };
    const char* labels[4] = { "TOP-LEFT", "TOP-RIGHT", "BOTTOM-RIGHT", "BOTTOM-LEFT" };

    int16_t rx[4], ry[4];
    for (int i = 0; i < 4; i++) {
        if (!collectCalibPoint(px[i], py[i], labels[i], rx[i], ry[i])) {
            tft.fillScreen(ILI9341_BLACK);
            tft.setTextColor(ILI9341_RED);
            tft.setCursor(10, 10);
            tft.println("Calibration timed out.");
            Serial.println("Calibration timed out.");
            delay(3000);
            return;
        }
        Serial.printf("  %s: raw X=%d  Y=%d\n", labels[i], rx[i], ry[i]);
    }

    // The mapping functions feed a different raw axis into each screen axis
    // depending on TOUCH_SWAP_XY, so derive the ranges accordingly.
    // axisX[i] = the raw value that mapTouchX will consume for corner i
    // axisY[i] = the raw value that mapTouchY will consume for corner i
    int16_t axX[4], axY[4];
    for (int i = 0; i < 4; i++) {
        axX[i] = TOUCH_SWAP_XY ? ry[i] : rx[i];
        axY[i] = TOUCH_SWAP_XY ? rx[i] : ry[i];
    }

    int16_t xMin = axX[0], xMax = axX[0];
    int16_t yMin = axY[0], yMax = axY[0];
    for (int i = 1; i < 4; i++) {
        if (axX[i] < xMin) xMin = axX[i];
        if (axX[i] > xMax) xMax = axX[i];
        if (axY[i] < yMin) yMin = axY[i];
        if (axY[i] > yMax) yMax = axY[i];
    }

    // Show result
    tft.fillScreen(ILI9341_BLACK);
    tft.setTextColor(ILI9341_GREEN);
    tft.setTextSize(1);
    tft.setCursor(10, 10);
    tft.println("Calibration done!");
    tft.setTextColor(ILI9341_WHITE);
    tft.setCursor(10, 28);
    tft.printf("X_MIN=%-5d X_MAX=%-5d", xMin, xMax);
    tft.setCursor(10, 40);
    tft.printf("Y_MIN=%-5d Y_MAX=%-5d", yMin, yMax);
    tft.setCursor(10, 58);
    tft.setTextColor(ILI9341_YELLOW);
    tft.println("Copy constants from Serial.");

    Serial.println("\n=== CALIBRATION RESULT — copy into source ===");
    Serial.printf("static const int16_t TOUCH_X_MIN = %d;\n", xMin);
    Serial.printf("static const int16_t TOUCH_X_MAX = %d;\n", xMax);
    Serial.printf("static const int16_t TOUCH_Y_MIN = %d;\n", yMin);
    Serial.printf("static const int16_t TOUCH_Y_MAX = %d;\n", yMax);
    Serial.println("Then comment out #define RUN_CALIBRATION and reflash.");
    Serial.println("=====================================================\n");

    delay(4000);
}
#endif // RUN_CALIBRATION
// ---------------------------------------------------------------------------

void setup() {
    Serial.begin(115200);
    delay(300);

    Serial.println();
    Serial.println("TFT + touch SPI test (ILI9341 + XPT2046)");
    Serial.printf("TFT  SCK=%u MISO=%u MOSI=%u CS=%u DC=%u RST=%u\n",
                  TFT_SCK,
                  TFT_MISO,
                  TFT_MOSI,
                  TFT_CS,
                  TFT_DC,
                  TFT_RST);
    Serial.printf("TOUCH CS=%u IRQ=%u\n", TOUCH_CS, TOUCH_IRQ);

    SPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI, TFT_CS);
    pinMode(TOUCH_IRQ, INPUT_PULLUP);

    tft.begin();
    tft.setRotation(1); // 320x240 landscape

    drawTestPattern();
    updateStatusBanner("Initializing touch...", ILI9341_ORANGE);

    touch.begin();
    touch.setRotation(1);

    Serial.printf("IRQ idle level now: %d (expected 1 when untouched)\n", digitalRead(TOUCH_IRQ));

#ifdef RUN_CALIBRATION
    runCalibration();
    drawTestPattern();
#endif

    updateStatusBanner("Touch ready. Tap the screen.", ILI9341_GREEN);
}

void loop() {
    static uint32_t lastMs = 0;
    static uint32_t seconds = 0;

    TS_Point point;
    if (readStableTouch(point)) {

        uint16_t screenX = mapTouchX(point.x, point.y);
        uint16_t screenY = mapTouchY(point.x, point.y);

        if (!touchActive || abs(static_cast<int>(screenX) - static_cast<int>(lastTouchX)) > 4 ||
            abs(static_cast<int>(screenY) - static_cast<int>(lastTouchY)) > 4) {
            drawTouchMarker(screenX, screenY);
            tft.fillRect(190, 225, 120, 14, ILI9341_BLACK);
            tft.setCursor(190, 225);
            tft.setTextSize(1);
            tft.setTextColor(ILI9341_CYAN);
            tft.printf("X:%3u Y:%3u", screenX, screenY);

            Serial.printf("Touch raw X=%4d Y=%4d Z=%4d -> screen X=%3u Y=%3u\n",
                          point.x,
                          point.y,
                          point.z,
                          screenX,
                          screenY);

            lastTouchX = screenX;
            lastTouchY = screenY;
            touchActive = true;
        }
    } else if (touchActive) {
        updateStatusBanner("Touch released. Tap again.", ILI9341_YELLOW);
        touchActive = false;
    }

    if (millis() - lastMs >= 1000) {
        lastMs = millis();
        seconds++;

        // Update a small area with uptime so we confirm refreshes work.
        tft.fillRect(235, 10, 80, 20, ILI9341_BLACK);
        tft.setCursor(235, 10);
        tft.setTextSize(2);
        tft.setTextColor(ILI9341_WHITE);
        tft.print(seconds);
        tft.print("s");

        if ((seconds % 5) == 0) {
            Serial.printf("Display running: %lus\n", static_cast<unsigned long>(seconds));
        }
    }
}
