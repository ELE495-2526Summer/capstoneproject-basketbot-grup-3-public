#pragma once
#include <Arduino.h>
#include "config.h"

// ============================================================
//  tcrt5000.h — TCRT5000 5 Kanalli Kenar/Cizgi Sensoru
//  Zemin var = LOW | Kenar/bosluk = HIGH
//  NOT: GPIO 0 (TCRT_3) ESP32-S3 strapping pin — atlanir
// ============================================================

#define EDGE_DEBOUNCE_COUNT  3   // Art arda kac okuma gerekli

class TCRT5000 {
public:
    void begin() {
        // INPUT_PULLDOWN: kablo kopuk/gevşek olursa pin LOW okur (guvenli)
        pinMode(TCRT_1, INPUT_PULLDOWN);
        pinMode(TCRT_2, INPUT_PULLDOWN);
        // TCRT_3 = GPIO 0 -> strapping pin, atla
        pinMode(TCRT_4, INPUT_PULLDOWN);
        pinMode(TCRT_5, INPUT_PULLDOWN);
    }

    // Debounce: art arda EDGE_DEBOUNCE_COUNT kez kenar okunursa true
    bool isEdge() {
        bool raw = _readRaw();
        if (raw) {
            _edgeCount++;
            if (_edgeCount >= EDGE_DEBOUNCE_COUNT) {
                return true;
            }
        } else {
            _edgeCount = 0;
        }
        return false;
    }

    bool isLeftEdge()  { return digitalRead(TCRT_1) || digitalRead(TCRT_2); }
    bool isRightEdge() { return digitalRead(TCRT_4) || digitalRead(TCRT_5); }

    void printPattern() {
        uint8_t pins[4] = {TCRT_1, TCRT_2, TCRT_4, TCRT_5};
        Serial.print("TCRT:[");
        for (uint8_t i = 0; i < 4; i++)
            Serial.print(digitalRead(pins[i]) ? "X" : ".");
        Serial.println("]");
    }

private:
    uint8_t _edgeCount = 0;

    bool _readRaw() {
        return digitalRead(TCRT_1) || digitalRead(TCRT_2) ||
               digitalRead(TCRT_4) || digitalRead(TCRT_5);
    }
};
