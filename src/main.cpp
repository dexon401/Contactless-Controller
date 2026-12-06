#include <Adafruit_VL53L0X.h>
#include <Keyboard.h>
#include <Wire.h>
#include <tusb-hid.h>
#include <cmath>

#define DEBUG_SERIAL 1  // 1 — вывод в Serial, 0 — отключить

#define SDA_PIN 0
#define SCL_PIN 1
#define BUZZER_PIN 15

#define NUM_SENSORS 4

#define RANGE_PERIOD_MS 35
#define PRINT_INTERVAL_MS 100

// Рабочая зона по высоте руки (ось Z), мм
constexpr uint16_t MIN_DIST_MM = 50;
constexpr uint16_t MAX_DIST_MM = 400;
constexpr uint16_t COVER_DIST_MM = 45;  // Порог «накрыть датчик» для Mute (ниже рабочей зоны)

// Маппинг индексов: 0=U1(TR), 1=U2(BR), 2=U3(TL), 3=U4(BL)
constexpr int IDX_U1_TR = 0;
constexpr int IDX_U2_BR = 1;
constexpr int IDX_U3_TL = 2;
constexpr int IDX_U4_BL = 3;

// Стандартные USB HID Consumer Usage IDs
constexpr uint16_t HID_NEXT_TRACK = 0x00B5;
constexpr uint16_t HID_PREV_TRACK = 0x00B6;
constexpr uint16_t HID_PLAY_PAUSE = 0x00CD;
constexpr uint16_t HID_MUTE = 0x00E2;
constexpr uint16_t HID_VOL_UP = 0x00E9;
constexpr uint16_t HID_VOL_DOWN = 0x00EA;

// Тайминги и пороги жестов
constexpr unsigned long HAND_LOST_MS = 100;    // Задержка потери руки (антидребезг)
constexpr unsigned long SWIPE_MAX_MS = 500;    // Макс. длительность свайпа
constexpr long SWIPE_SCORE_MIN_MS = 45;        // Суммарный порог (> 2 периодов опроса)
constexpr unsigned long TAP_MIN_MS = 70;       // Мин. длительность воздушного клика
constexpr unsigned long TAP_MAX_MS = 650;      // Макс. длительность клика (до входа в громкость)
constexpr unsigned long VOLUME_HOLD_MS = 700;  // Удержание для входа в режим громкости
constexpr unsigned long VOLUME_EXIT_MS = 180;  // Потеря руки для выхода из громкости
constexpr float VOL_STEP_MM = 14.0f;           // Сдвиг по Z для 1 шага громкости
constexpr float VOL_MAX_JUMP_MM = 35.0f;       // Отсечка резкого скачка при убирании руки
constexpr uint8_t VOL_STEPS_PER_TICK = 3;      // Сколько команд громкости слать за 1 шаг (2–3)
constexpr unsigned long VOL_STEP_INTERVAL_MS = 110;  // Мин. пауза между сериями команд громкости
constexpr unsigned long COVER_HOLD_MS = 350;         // Удержание вплотную для Mute
constexpr unsigned long GESTURE_COOLDOWN_MS = 300;   // Пауза после жеста
constexpr unsigned long HID_KEY_HOLD_MS = 15;        // Длительность нажатия HID-кнопки
constexpr unsigned long HID_KEY_GAP_MS = 15;         // Пауза между повторами в серии

const int xshut[NUM_SENSORS] = {2, 3, 4, 5};
const int addr[NUM_SENSORS] = {0x30, 0x31, 0x32, 0x33};

Adafruit_VL53L0X sensors[NUM_SENSORS];

uint16_t distances[NUM_SENSORS] = {0};
bool valid[NUM_SENSORS] = {false};

// Расчётные параметры положения руки (NAN — нет валидных данных)
float dx = NAN;        // right_avg - left_avg, мм
float dy = NAN;        // top_avg - bottom_avg, мм
float mean_pos = NAN;  // средняя высота руки в рабочей зоне, мм
int activeCount = 0;   // кол-во датчиков, видящих руку в рабочей зоне

// Состояния конечного автомата жестов
enum GestureState { STATE_IDLE, STATE_TRACKING, STATE_VOLUME, STATE_WAIT_RELEASE };

GestureState state = STATE_IDLE;

unsigned long trackStartMs = 0;
unsigned long lastHandSeenMs = 0;
unsigned long leftFirstMs = 0;
unsigned long leftLastMs = 0;
unsigned long rightFirstMs = 0;
unsigned long rightLastMs = 0;
unsigned long coverStartMs = 0;
unsigned long releaseClearMs = 0;

// Переменные режима громкости
float filteredZ = NAN;
float volAnchorZ = NAN;
unsigned long lastVolStepMs = 0;

// Неблокирующая очередь USB-HID и буззер
bool hidKeyActive = false;
uint16_t hidPendingUsage = 0;
uint8_t hidRepeatsLeft = 0;
unsigned long hidNextActionAt = 0;

bool buzzerActive = false;
unsigned long buzzerStopAt = 0;

unsigned long lastPrint = 0;

void logEvent(const char* msg) {
#if DEBUG_SERIAL
    Serial.print("[GESTURE] ");
    Serial.println(msg);
#else
    (void)msg;
#endif
}

void beep(unsigned int freq, unsigned long durationMs) {
    tone(BUZZER_PIN, freq);
    buzzerActive = true;
    buzzerStopAt = millis() + durationMs;
}

void updateBuzzer(unsigned long now) {
    if (buzzerActive && (long)(now - buzzerStopAt) >= 0) {
        noTone(BUZZER_PIN);
        buzzerActive = false;
    }
}

void sendConsumerKey(uint16_t usage, uint8_t count = 1) {
    if (count == 0) return;

    if (hidKeyActive) {
        Keyboard.consumerRelease();
    }

    Keyboard.consumerPress(usage);
    hidKeyActive = true;
    hidPendingUsage = usage;
    hidRepeatsLeft = count - 1;
    hidNextActionAt = millis() + HID_KEY_HOLD_MS;
}

void updateHid(unsigned long now) {
    if (hidKeyActive) {
        if ((long)(now - hidNextActionAt) >= 0) {
            Keyboard.consumerRelease();
            hidKeyActive = false;
            if (hidRepeatsLeft > 0) {
                hidNextActionAt = now + HID_KEY_GAP_MS;
            }
        }
    } else if (hidRepeatsLeft > 0) {
        if ((long)(now - hidNextActionAt) >= 0) {
            Keyboard.consumerPress(hidPendingUsage);
            hidKeyActive = true;
            hidRepeatsLeft--;
            hidNextActionAt = now + HID_KEY_HOLD_MS;
        }
    }
}

bool inWorkingZone(int idx) {
    return valid[idx] && distances[idx] >= MIN_DIST_MM && distances[idx] <= MAX_DIST_MM;
}

bool isCovered() {
    int closeCount = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (valid[i] && distances[i] < COVER_DIST_MM) {
            closeCount++;
        }
    }
    return closeCount >= 2;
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
    activeCount = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
        if (inWorkingZone(i)) {
            sumAll += distances[i];
            activeCount++;
        }
    }
    mean_pos = (activeCount > 0) ? (sumAll / activeCount) : NAN;
}

void enterWaitRelease(unsigned long now) {
    state = STATE_WAIT_RELEASE;
    releaseClearMs = 0;
    coverStartMs = 0;
    (void)now;
}

void updateGestures(unsigned long now) {
    bool leftSeen = inWorkingZone(IDX_U3_TL) || inWorkingZone(IDX_U4_BL);
    bool rightSeen = inWorkingZone(IDX_U1_TR) || inWorkingZone(IDX_U2_BR);
    bool handPresent = leftSeen || rightSeen;
    bool covered = isCovered();

    // Проверка жеста «накрыть датчик» (Mute) в IDLE и TRACKING
    if (state == STATE_IDLE || state == STATE_TRACKING) {
        if (covered) {
            if (coverStartMs == 0) {
                coverStartMs = now;
            } else if (now - coverStartMs >= COVER_HOLD_MS) {
                sendConsumerKey(HID_MUTE);
                beep(600, 120);
                logEvent("MUTE (cover)");
                enterWaitRelease(now);
                return;
            }
        } else {
            coverStartMs = 0;
        }
    }

    switch (state) {
        case STATE_IDLE:
            if (handPresent && !covered) {
                state = STATE_TRACKING;
                trackStartMs = now;
                lastHandSeenMs = now;
                leftFirstMs = leftSeen ? now : 0;
                leftLastMs = leftSeen ? now : 0;
                rightFirstMs = rightSeen ? now : 0;
                rightLastMs = rightSeen ? now : 0;
            }
            break;

        case STATE_TRACKING:
            if (handPresent) {
                lastHandSeenMs = now;
                if (leftSeen) {
                    if (leftFirstMs == 0) leftFirstMs = now;
                    leftLastMs = now;
                }
                if (rightSeen) {
                    if (rightFirstMs == 0) rightFirstMs = now;
                    rightLastMs = now;
                }

                // Удержание руки в рабочей зоне -> вход в режим громкости
                if (!covered && activeCount >= 2 && !isnan(mean_pos) &&
                    (now - trackStartMs >= VOLUME_HOLD_MS)) {
                    state = STATE_VOLUME;
                    filteredZ = mean_pos;
                    volAnchorZ = mean_pos;
                    lastVolStepMs = now;
                    beep(1200, 50);
                    logEvent("VOLUME MODE ENTER");
                }
            } else if (!covered && (now - lastHandSeenMs >= HAND_LOST_MS)) {
                unsigned long duration = lastHandSeenMs - trackStartMs;
                bool bothSides = (leftFirstMs > 0) && (rightFirstMs > 0);
                bool triggered = false;

                // 1. Проверка свайпа влево/вправо
                if (bothSides && duration <= SWIPE_MAX_MS) {
                    long enterDelta = (long)(rightFirstMs - leftFirstMs);
                    long exitDelta = (long)(rightLastMs - leftLastMs);
                    long score = enterDelta + exitDelta;

#if DEBUG_SERIAL
                    Serial.print("[SWIPE DBG] dur=");
                    Serial.print(duration);
                    Serial.print(" enter=");
                    Serial.print(enterDelta);
                    Serial.print(" exit=");
                    Serial.print(exitDelta);
                    Serial.print(" score=");
                    Serial.println(score);
#endif

                    bool swipeRight =
                        (enterDelta >= 0) && (exitDelta >= 0) && (score >= SWIPE_SCORE_MIN_MS);
                    bool swipeLeft =
                        (enterDelta <= 0) && (exitDelta <= 0) && (score <= -SWIPE_SCORE_MIN_MS);

                    if (swipeRight) {
                        sendConsumerKey(HID_NEXT_TRACK);
                        beep(1600, 45);
                        logEvent("SWIPE RIGHT -> NEXT TRACK");
                        triggered = true;
                    } else if (swipeLeft) {
                        sendConsumerKey(HID_PREV_TRACK);
                        beep(1000, 45);
                        logEvent("SWIPE LEFT -> PREV TRACK");
                        triggered = true;
                    }
                }

                // 2. Если не свайп -> воздушный клик (Play/Pause)
                if (!triggered && duration >= TAP_MIN_MS && duration <= TAP_MAX_MS) {
                    sendConsumerKey(HID_PLAY_PAUSE);
                    beep(1350, 60);
                    logEvent("TAP -> PLAY/PAUSE");
                    triggered = true;
                }

                if (triggered) {
                    enterWaitRelease(now);
                } else {
                    state = STATE_IDLE;
                }
            }
            break;

        case STATE_VOLUME:
            if (activeCount >= 2 && !isnan(mean_pos)) {
                lastHandSeenMs = now;
                float rawJump = fabsf(mean_pos - filteredZ);

                if (rawJump < VOL_MAX_JUMP_MM) {
                    filteredZ = filteredZ * 0.65f + mean_pos * 0.35f;
                    float delta = filteredZ - volAnchorZ;

                    if (fabsf(delta) >= VOL_STEP_MM &&
                        (now - lastVolStepMs >= VOL_STEP_INTERVAL_MS)) {
                        if (delta > 0.0f) {
                            sendConsumerKey(HID_VOL_UP, VOL_STEPS_PER_TICK);
                            beep(1500, 20);
                            logEvent("VOL +");
                        } else {
                            sendConsumerKey(HID_VOL_DOWN, VOL_STEPS_PER_TICK);
                            beep(900, 20);
                            logEvent("VOL -");
                        }
                        volAnchorZ = filteredZ;
                        lastVolStepMs = now;
                    }
                }
            } else if (now - lastHandSeenMs >= VOLUME_EXIT_MS) {
                beep(800, 35);
                logEvent("VOLUME MODE EXIT");
                enterWaitRelease(now);
            }
            break;

        case STATE_WAIT_RELEASE:
            if (!handPresent && !covered) {
                if (releaseClearMs == 0) {
                    releaseClearMs = now;
                } else if (now - releaseClearMs >= GESTURE_COOLDOWN_MS) {
                    state = STATE_IDLE;
                }
            } else {
                releaseClearMs = 0;
            }
            break;
    }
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
    pinMode(BUZZER_PIN, OUTPUT);
    Keyboard.begin();

#if DEBUG_SERIAL
    Serial.begin(115200);
    delay(1000);
    Serial.println("Init start...");
#endif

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
#if DEBUG_SERIAL
            Serial.print("Err U");
            Serial.println(i + 1);
#endif
            while (1) {
                delay(100);
            }
        }

        sensors[i].setAddress(addr[i]);

#if DEBUG_SERIAL
        Serial.print("Done U");
        Serial.print(i + 1);
        Serial.print(" address: 0x");
        Serial.println(addr[i], HEX);
#endif
    }

    for (int i = 0; i < NUM_SENSORS; i++) {
        sensors[i].startRangeContinuous(RANGE_PERIOD_MS);
    }

    beep(1400, 80);
}

void loop() {
    unsigned long now = millis();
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

    updateGestures(now);
    updateHid(now);
    updateBuzzer(now);

#if DEBUG_SERIAL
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
#endif
}