#include <Adafruit_VL53L0X.h>
#include <Wire.h>
#include <cmath>

#define SDA_PIN 0
#define SCL_PIN 1
#define BUZZER_PIN 15

#define NUM_SENSORS 4

#define RANGE_PERIOD_MS 35
#define PRINT_INTERVAL_MS 50

// Рабочая зона по высоте руки (ось Z), мм
constexpr uint16_t MIN_DIST_MM = 50;
constexpr uint16_t MAX_DIST_MM = 200;

// Маппинг индексов: 0=U1(TR), 1=U2(BR), 2=U3(TL), 3=U4(BL)
constexpr int IDX_U1_TR = 0;
constexpr int IDX_U2_BR = 1;
constexpr int IDX_U3_TL = 2;
constexpr int IDX_U4_BL = 3;

const int xshut[NUM_SENSORS] = {2, 3, 4, 5};
const int addr[NUM_SENSORS] = {0x30, 0x31, 0x32, 0x33};

Adafruit_VL53L0X sensors[NUM_SENSORS];

uint16_t distances[NUM_SENSORS] = {0};
bool valid[NUM_SENSORS] = {false};

// Расчётные параметры положения руки (NAN — нет валидных данных)
float dx = NAN;        // right_avg - left_avg, мм
float dy = NAN;        // top_avg - bottom_avg, мм
float mean_pos = NAN;  // средняя высота руки в рабочей зоне, мм

unsigned long lastPrint = 0;

bool inWorkingZone(int idx) {
    return valid[idx] && distances[idx] >= MIN_DIST_MM && distances[idx] <= MAX_DIST_MM;
}

float avgPair(int idxA, int idxB) {
    float sum = 0.0f;
    int count = 0;

    if (inWorkingZone(idxA)) {
        sum += distances[idxA];
        count++;
    }
    if (inWorkingZone(idxB)) {
        sum += distances[idxB];
        count++;
    }

    return (count > 0) ? (sum / count) : NAN;
}

void updateHandPosition() {
    float rightAvg = avgPair(IDX_U1_TR, IDX_U2_BR);
    float leftAvg = avgPair(IDX_U3_TL, IDX_U4_BL);
    float topAvg = avgPair(IDX_U3_TL, IDX_U1_TR);
    float bottomAvg = avgPair(IDX_U4_BL, IDX_U2_BR);

    dx = (!isnan(rightAvg) && !isnan(leftAvg)) ? (rightAvg - leftAvg) : NAN;
    dy = (!isnan(topAvg) && !isnan(bottomAvg)) ? (topAvg - bottomAvg) : NAN;

    float sumAll = 0.0f;
    int countAll = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (inWorkingZone(i)) {
            sumAll += distances[i];
            countAll++;
        }
    }
    mean_pos = (countAll > 0) ? (sumAll / countAll) : NAN;
}

void printFloatOrDash(const char* label, float value) {
    Serial.print(label);
    if (!isnan(value)) {
        Serial.print(value, 1);
    } else {
        Serial.print("---");
    }
}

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

    if (anyUpdated) {
        updateHandPosition();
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

        Serial.print(" || ");
        printFloatOrDash("dx: ", dx);
        Serial.print(" | ");
        printFloatOrDash("dy: ", dy);
        Serial.print(" | ");
        printFloatOrDash("Z: ", mean_pos);
        Serial.println();
    }
}