#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MLX90614.h>

// Wiring currently in use (detected from runtime scan): SDA=22, SCL=21
static const uint8_t I2C_SDA_PIN = 22;
static const uint8_t I2C_SCL_PIN = 21;
static const uint32_t I2C_CLOCK_HZ = 10000;

Adafruit_MLX90614 mlx = Adafruit_MLX90614();
uint8_t activeSda = I2C_SDA_PIN;
uint8_t activeScl = I2C_SCL_PIN;
uint8_t activeAddress = 0x5A;
uint32_t lastRecoverMs = 0;

bool i2cDevicePresent(uint8_t address);

float celsiusToFahrenheit(float tempC) {
	return (tempC * 9.0f / 5.0f) + 32.0f;
}

bool isValidRead(float ambientC, float objectC) {
	if (isnan(ambientC) || isnan(objectC)) {
		return false;
	}

	// Datasheet limits (approx): ambient -40..125 C, object -70..380 C
	return ambientC >= -40.0f && ambientC <= 125.0f && objectC >= -70.0f && objectC <= 380.0f;
}

bool recoverI2CAndSensor() {
	Serial.println("Recovering I2C bus and MLX90614...");
	Wire.end();
	delay(30);
	Wire.begin(activeSda, activeScl);
	Wire.setClock(I2C_CLOCK_HZ);
	delay(30);

	if (!i2cDevicePresent(activeAddress)) {
		Serial.println("Recovery failed: sensor did not ACK address.");
		return false;
	}

	bool ok = mlx.begin(activeAddress, &Wire);
	Serial.println(ok ? "Recovery success." : "Recovery failed: mlx.begin() failed.");
	return ok;
}

bool i2cDevicePresent(uint8_t address) {
	Wire.beginTransmission(address);
	return Wire.endTransmission() == 0;
}

uint8_t scanI2C() {
	uint8_t foundCount = 0;
	Serial.println("Scanning I2C bus...");

	for (uint8_t address = 1; address < 127; address++) {
		Wire.beginTransmission(address);
		uint8_t error = Wire.endTransmission();
		if (error == 0) {
			Serial.printf("  Device found at 0x%02X\n", address);
			foundCount++;
		}
	}

	if (foundCount == 0) {
		Serial.println("  No I2C devices found.");
	}

	return foundCount;
}

bool tryInitOnPins(uint8_t sda, uint8_t scl) {
	activeSda = sda;
	activeScl = scl;

	Wire.begin(sda, scl);
	Wire.setClock(I2C_CLOCK_HZ);

	Serial.printf("\nTrying I2C pins: SDA=%u, SCL=%u\n", sda, scl);
	scanI2C();

	if (i2cDevicePresent(0x5A) && mlx.begin(0x5A, &Wire)) {
		activeAddress = 0x5A;
		Serial.println("MLX90614 found at 0x5A.");
		return true;
	}

	if (i2cDevicePresent(0x5B) && mlx.begin(0x5B, &Wire)) {
		activeAddress = 0x5B;
		Serial.println("MLX90614 found at 0x5B.");
		return true;
	}

	return false;
}

void setup() {
	Serial.begin(115200);
	delay(500);

	Serial.println();
	Serial.println("MLX90614 test on ESP32");
	Serial.printf("Configured pins: SDA GPIO %u | SCL GPIO %u\n", I2C_SDA_PIN, I2C_SCL_PIN);

	// Weak internal pull-ups can help when breakout pull-ups are absent/weak.
	pinMode(I2C_SDA_PIN, INPUT_PULLUP);
	pinMode(I2C_SCL_PIN, INPUT_PULLUP);

	bool ok = tryInitOnPins(I2C_SDA_PIN, I2C_SCL_PIN);
	if (!ok) {
		// Common field issue: SDA/SCL swapped in wiring.
		ok = tryInitOnPins(I2C_SCL_PIN, I2C_SDA_PIN);
	}

	if (!ok) {
		Serial.println("Error: MLX90614 not found on I2C bus.");
		Serial.println("Check wiring, pull-ups, sensor power, and I2C address (usually 0x5A).");
		Serial.println("Tip: if scan prints no devices, SDA/SCL or GND is usually the issue.");
		while (true) {
			delay(1000);
		}
	}

	Serial.printf("MLX90614 initialized successfully on SDA=%u, SCL=%u, ADDR=0x%02X, I2C=%lu Hz.\n",
				  activeSda,
				  activeScl,
				  activeAddress,
				  static_cast<unsigned long>(I2C_CLOCK_HZ));
}

void loop() {
	float ambientC = mlx.readAmbientTempC();
	delay(20);
	float objectC = mlx.readObjectTempC();
	float ambientF = celsiusToFahrenheit(ambientC);
	float objectF = celsiusToFahrenheit(objectC);

	if (!isValidRead(ambientC, objectC)) {
		Serial.println("Read error: invalid temperature data.");

		// Avoid bus flapping: attempt recovery at most every 2 seconds.
		uint32_t now = millis();
		if (now - lastRecoverMs >= 2000) {
			lastRecoverMs = now;
			recoverI2CAndSensor();
		}
	} else {
		Serial.printf("Ambient: %.2f C (%.2f F) | Object: %.2f C (%.2f F)\n",
					  ambientC,
					  ambientF,
					  objectC,
					  objectF);
	}

	delay(1200);
}
