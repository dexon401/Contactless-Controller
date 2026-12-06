#include <Adafruit_VL53L0X.h>
#include <Wire.h>

#define SDA_PIN 0
#define SCL_PIN 1

#define NUM_SENSORS 4


#define RANGE_PERIOD_MS 35   // Интервал замеров каждого датчика (~28 Гц)
#define PRINT_INTERVAL_MS 50 // Частота вывода в Serial (~20 Гц)

// Рука считается перед решёткой, если средняя дистанция меньше этого порога, мм
#define HAND_PRESENCE_MM 200

// Нижняя граница дистанции при расчёте весов центра масс, мм (защита от деления на ~0)
#define WEIGHT_MIN_MM 20.0f

// Раскладка решётки 2x2 (вид спереди):
//   U3 (topLeft)       U1 (topRight)
//   U4 (bottomLeft)    U2 (bottomRight)
// Индексы в массиве sensors[]: U1=0, U2=1, U3=2, U4=3

const int xshut[NUM_SENSORS] = {2, 3, 4, 5};
const int addr[NUM_SENSORS] = {0x30, 0x31, 0x32, 0x33};

Adafruit_VL53L0X sensors[NUM_SENSORS];

uint16_t distances[NUM_SENSORS] = {0};
bool valid[NUM_SENSORS] = {false};

// ---- Состояние отслеживания руки ----
bool handDetected = false;      // Есть ли рука перед решёткой (meanDistance < HAND_PRESENCE_MM)
float meanDistance = 0.0f;      // Средняя дистанция по валидным датчикам, мм
int nearestSensor = -1;         // Индекс ближайшего датчика (-1 = нет данных)
uint16_t nearestDistance = 0;   // Дистанция ближайшего датчика, мм

// Центр масс руки в плоскости решётки, мм (0,0 — центр решётки)
float centerX = 0.0f;           // Отрицательный = левее центра
float centerY = 0.0f;           // Отрицательный = ниже центра

// Наклоны руки относительно плоскости решётки, градусы.
// Считаются как градиент поверхности «решётка-рука», поэтому знак отражает,
// где рука ближе к датчикам.
float tiltPitch = 0.0f;         // Верх/низ: отрицательный = рука ближе к верхнему ряду
float tiltRoll = 0.0f;          // Лево/право: отрицательный = рука ближе к правому столбцу

unsigned long lastPrint = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Init start...");

    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(400000);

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