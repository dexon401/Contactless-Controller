#include <Adafruit_VL53L0X.h>
#include <Wire.h>

#define SDA_PIN 0
#define SCL_PIN 1
#define BUZZER_PIN 15

#define NUM_SENSORS 4

#define RANGE_PERIOD_MS 35
#define PRINT_INTERVAL_MS 50

const int xshut[NUM_SENSORS] = {2, 3, 4, 5};
const int addr[NUM_SENSORS] = {0x30, 0x31, 0x32, 0x33};

Adafruit_VL53L0X sensors[NUM_SENSORS];

uint16_t distances[NUM_SENSORS] = {0};
bool valid[NUM_SENSORS] = {false};

unsigned long lastPrint = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Init start...");

    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(400000);

    // инициализация сенсоров
    for (int i = 0; i < NUM_SENSORS; i++) {
        pinMode(xshut[i], OUTPUT);
        digitalWrite(xshut[i], LOW);
    }
    delay(10);

    for (int i = 0; i < NUM_SENSORS; i++) {
        digitalWrite(xshut[i], HIGH);
        delay(10);

        if (!sensors[i].begin(VL53L0X_I2C_ADDR, false, &Wire)) {
            Serial.print("Err U");
            Serial.println(i + 1);
            while (1) {
                delay(100);
            }
        }

        sensors[i].setAddress(addr[i]);

        Serial.print("Done U");
        Serial.print(i + 1);
        Serial.print(" address: 0x");
        Serial.println(addr[i], HEX);
    }

    for (int i = 0; i < NUM_SENSORS; i++) {
        sensors[i].startRangeContinuous(RANGE_PERIOD_MS);
    }
}

void loop() {
    bool anyUpdated = false;

    for (int i = 0; i < NUM_SENSORS; i++) {
        if (sensors[i].isRangeComplete()) {
            uint16_t dist = sensors[i].readRangeResult();
            uint8_t status = sensors[i].readRangeStatus();

            if (status != 4 && dist < 8190) {
                distances[i] = dist;
                valid[i] = true;
            } else {
                valid[i] = false;
            }
            anyUpdated = true;
        }
    }

    unsigned long now = millis();
    if (now - lastPrint >= PRINT_INTERVAL_MS) {
        lastPrint = now;

        for (int i = 0; i < NUM_SENSORS; i++) {
            Serial.print("U");
            Serial.print(i + 1);
            Serial.print(": ");

            if (valid[i]) {
                Serial.print(distances[i]);
                Serial.print(" mm");
            } else {
                Serial.print("---");
            }

            if (i < NUM_SENSORS - 1) {
                Serial.print(" | ");
            }
        }
        Serial.println();
    }
}