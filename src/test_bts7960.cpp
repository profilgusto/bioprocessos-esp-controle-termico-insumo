#include <Arduino.h>
#include <stdlib.h>

// -------------------------------------------------------------------------
// BTS7960 (IBT-2) H-bridge – Peltier module control
//
// Pinout (module side → ESP32 DevKit V1):
//   RPWM  → GPIO 25   PWM forward  (Peltier heats)
//   LPWM  → GPIO 26   PWM reverse  (Peltier cools)
//   R_EN  → GPIO 27   Enable right half-bridge (HIGH = enabled)
//   L_EN  → GPIO 14   Enable left  half-bridge (HIGH = enabled)
//   VCC   → 5 V pin (VIN on DevKit)
//   GND   → GND
//   B+/B- → external 12 V supply  (do NOT connect 12 V to ESP32)
// -------------------------------------------------------------------------

static const uint8_t RPWM_PIN = 25;
static const uint8_t LPWM_PIN = 26;
static const uint8_t R_EN_PIN = 27;
static const uint8_t L_EN_PIN = 14;

// 20 kHz keeps the Peltier driver switching above audible range
static const uint32_t PWM_FREQ_HZ  = 20000;
static const uint8_t  PWM_RES_BITS = 8;
static const uint8_t  PWM_CH_R     = 0;   // RPWM channel
static const uint8_t  PWM_CH_L     = 1;   // LPWM channel
static const uint8_t  MAX_DUTY     = 255;
static const float    MAX_CMD_VOLT = 12.0f;
static const uint16_t POLARITY_DEADTIME_MS = 60;

float currentCommandVolt = 0.0f;
int16_t currentAppliedSpeed = 0;

// Immediately stop both half-bridges (safe state)
void emergencyStop() {
    ledcWrite(PWM_CH_R, 0);
    ledcWrite(PWM_CH_L, 0);
    digitalWrite(R_EN_PIN, LOW);
    digitalWrite(L_EN_PIN, LOW);
}

// speed: +1..+255 = forward (heat), -1..-255 = reverse (cool), 0 = stop
// IMPORTANT: never drive RPWM and LPWM simultaneously — shoot-through
void setPeltier(int16_t speed) {
    speed = constrain(speed, -MAX_DUTY, MAX_DUTY);

    if (speed > 0) {
        ledcWrite(PWM_CH_L, 0);          // ensure reverse is off first
        ledcWrite(PWM_CH_R, (uint8_t)speed);
    } else if (speed < 0) {
        ledcWrite(PWM_CH_R, 0);          // ensure forward is off first
        ledcWrite(PWM_CH_L, (uint8_t)(-speed));
    } else {
        ledcWrite(PWM_CH_R, 0);
        ledcWrite(PWM_CH_L, 0);
    }
}

int16_t commandVoltToSpeed(float commandVolt) {
    float clamped = constrain(commandVolt, -MAX_CMD_VOLT, MAX_CMD_VOLT);
    return (int16_t)roundf((clamped / MAX_CMD_VOLT) * (float)MAX_DUTY);
}

bool parseVoltageCommand(float &outVolt) {
    if (!Serial.available()) {
        return false;
    }

    String line = Serial.readStringUntil('\n');
    line.trim();

    if (line.length() == 0) {
        return false;
    }

    if (line.equalsIgnoreCase("stop")) {
        outVolt = 0.0f;
        return true;
    }

    char *endPtr = nullptr;
    float value = strtof(line.c_str(), &endPtr);
    while (endPtr && (*endPtr == ' ' || *endPtr == '\t')) {
        endPtr++;
    }

    if (endPtr == line.c_str() || (endPtr && *endPtr != '\0')) {
        Serial.printf("Invalid input: '%s' (use number from -12 to 12)\n", line.c_str());
        return false;
    }

    if (value < -MAX_CMD_VOLT || value > MAX_CMD_VOLT) {
        Serial.printf("Out of range: %.2f (valid range is -12 to 12)\n", value);
        return false;
    }

    outVolt = value;
    return true;
}

void applyVoltageCommand(float commandVolt) {
    currentCommandVolt = constrain(commandVolt, -MAX_CMD_VOLT, MAX_CMD_VOLT);
    int16_t speed = commandVoltToSpeed(currentCommandVolt);

    // Strict 0V-first protection when crossing polarity.
    bool crossingPolarity =
        (currentAppliedSpeed > 0 && speed < 0) ||
        (currentAppliedSpeed < 0 && speed > 0);

    if (crossingPolarity) {
        setPeltier(0);
        delay(POLARITY_DEADTIME_MS);
    }

    setPeltier(speed);
    currentAppliedSpeed = speed;

    const char *mode = "stop";
    if (speed > 0) {
        mode = "heating";
    } else if (speed < 0) {
        mode = "cooling";
    }

    if (crossingPolarity) {
        Serial.printf("Polarity change: 0V dead-time %u ms applied.\n", POLARITY_DEADTIME_MS);
    }

    Serial.printf("Applied %.2f V -> PWM %d/%u (%s)\n",
                  currentCommandVolt,
                  abs(speed),
                  MAX_DUTY,
                  mode);
}

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println();
    Serial.println("BTS7960 (IBT-2) Peltier test on ESP32");
    Serial.printf("Pins: RPWM=GPIO%u  LPWM=GPIO%u  R_EN=GPIO%u  L_EN=GPIO%u\n",
                  RPWM_PIN, LPWM_PIN, R_EN_PIN, L_EN_PIN);

    // Configure enable pins – drive LOW (safe) before enabling PWM
    pinMode(R_EN_PIN, OUTPUT);
    pinMode(L_EN_PIN, OUTPUT);
    digitalWrite(R_EN_PIN, LOW);
    digitalWrite(L_EN_PIN, LOW);

    // Configure PWM channels
    ledcSetup(PWM_CH_R, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(PWM_CH_L, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(RPWM_PIN, PWM_CH_R);
    ledcAttachPin(LPWM_PIN, PWM_CH_L);
    ledcWrite(PWM_CH_R, 0);
    ledcWrite(PWM_CH_L, 0);

    // Enable half-bridges only after PWM outputs are at 0
    digitalWrite(R_EN_PIN, HIGH);
    digitalWrite(L_EN_PIN, HIGH);

    applyVoltageCommand(0.0f);
    Serial.println("Init complete. Half-bridges enabled.");
    Serial.println("Send a voltage command in Serial Monitor: -12 to 12 (example: 6.5, -4, 0).");
    Serial.println("Type 'stop' to force 0 V at output.");
}

void loop() {
    float commandVolt = 0.0f;
    if (parseVoltageCommand(commandVolt)) {
        applyVoltageCommand(commandVolt);
    }
}
