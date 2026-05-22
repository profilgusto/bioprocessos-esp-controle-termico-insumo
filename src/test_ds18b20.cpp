#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>

#define ONE_WIRE_BUS 13

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println();
    Serial.println("DS18B20 test on ESP32");
    Serial.printf("Using GPIO %d\n", ONE_WIRE_BUS);

    sensors.begin();
    uint8_t count = sensors.getDeviceCount();
    Serial.printf("Sensors found: %u\n", count);

    DeviceAddress addr;
    for (uint8_t i = 0; i < count; i++) {
        if (sensors.getAddress(addr, i)) {
            Serial.printf("Sensor %u address: ", i);
            for (uint8_t b = 0; b < 8; b++) {
                if (addr[b] < 16) Serial.print('0');
                Serial.print(addr[b], HEX);
            }
            Serial.println();
        }
    }
}

void loop() {
    Serial.print("Requesting temperatures...   ");

    sensors.requestTemperatures();
    float tempC = sensors.getTempCByIndex(0);

    if (tempC == DEVICE_DISCONNECTED_C) {
        Serial.println("Error: sensor not connected");
    } else {
        Serial.printf("Temperature: %.2f C\n", tempC);
    }

    delay(1500);
}
