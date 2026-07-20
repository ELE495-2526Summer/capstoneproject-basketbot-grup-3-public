#pragma once
#include <Arduino.h>
#include "config.h"

// ============================================================
//  tcrt5000.h — TCRT5000 5 Kanallı Kenar/Çizgi Sensörü
//  Zemin var → LOW | Kenar/boşluk → HIGH
// ============================================================

class TCRT5000 {
public:
    void begin() {
        pinMode(TCRT_1, INPUT); pinMode(TCRT_2, INPUT);
        pinMode(TCRT_3, INPUT); pinMode(TCRT_4, INPUT);
        pinMode(TCRT_5, INPUT);
    }

    bool isEdge() {
        return digitalRead(TCRT_1) || digitalRead(TCRT_2) ||
               digitalRead(TCRT_3) || digitalRead(TCRT_4) ||
               digitalRead(TCRT_5);
    }

    bool isLeftEdge()  { return digitalRead(TCRT_1) || digitalRead(TCRT_2); }
    bool isRightEdge() { return digitalRead(TCRT_4) || digitalRead(TCRT_5); }

    void printPattern() {
        uint8_t pins[5] = {TCRT_1, TCRT_2, TCRT_3, TCRT_4, TCRT_5};
        Serial.print("TCRT:[");
        for (uint8_t i = 0; i < 5; i++)
            Serial.print(digitalRead(pins[i]) ? "X" : ".");
        Serial.println("]");
    }
};
