#pragma once
#include <Arduino.h>
#include <ESP32Servo.h>
#include "config.h"

// ============================================================
//  catapult.h — Çift Servo Atış Mekanizması
//
//  Pi kodundan dönüşüm:
//  servo1.value = -1 → 0°  (hazırlık)
//  servo1.value =  0 → 90° (atış)
//  servo2.value =  0 → 90° (hazırlık)
//  servo2.value = -1 → 0°  (atış — ters yön)
// ============================================================

#define SERVO1_PIN     19
#define SERVO2_PIN     20
#define SERVO_MIN_US   500
#define SERVO_MAX_US  2500
#define SERVO1_READY    0    // 0°  hazırlık
#define SERVO2_READY   90    // 90° hazırlık
#define SERVO1_FIRE    90    // 90° atış
#define SERVO2_FIRE     0    // 0°  atış

class Catapult {
public:
    bool  isFiring = false;
    Servo _servo1, _servo2;   // Public — main.cpp'den direkt erişim için

    void begin() {
        ESP32PWM::allocateTimer(0);
        ESP32PWM::allocateTimer(1);
        _servo1.setPeriodHertz(50);
        _servo2.setPeriodHertz(50);
        _servo1.attach(SERVO1_PIN, SERVO_MIN_US, SERVO_MAX_US);
        _servo2.attach(SERVO2_PIN, SERVO_MIN_US, SERVO_MAX_US);
        _toReady();
        Serial.println("[CAT] Servoler hazir");
    }

    void fireAsync() {
        if (isFiring) return;
        isFiring    = true;
        _phase      = PHASE_FIRE;
        _phaseStart = millis();
        _servo1.write(SERVO1_FIRE);
        _servo2.write(SERVO2_FIRE);
        Serial.println("[CAT] Ates!");
    }

    void tick() {
        if (!isFiring) return;
        unsigned long now = millis();
        if (_phase == PHASE_FIRE && now - _phaseStart >= 500) {
            _toReady();
            _phase      = PHASE_RELOAD;
            _phaseStart = now;
        } else if (_phase == PHASE_RELOAD && now - _phaseStart >= 800) {
            isFiring = false;
            _phase   = PHASE_IDLE;
            Serial.println("[CAT] Hazir");
        }
    }

    bool isReady() { return !isFiring; }

private:
    enum Phase { PHASE_IDLE, PHASE_FIRE, PHASE_RELOAD } _phase = PHASE_IDLE;
    unsigned long _phaseStart = 0;

    void _toReady() {
        _servo1.write(SERVO1_READY);
        _servo2.write(SERVO2_READY);
    }
};