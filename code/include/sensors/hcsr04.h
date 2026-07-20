#pragma once
#include <Arduino.h>
#include "config.h"

// ============================================================
//  hcsr04.h — HC-SR04 Ultrasonik Mesafe Sensörü (x3)
// ============================================================

class HCSR04 {
public:
    HCSR04(uint8_t trig, uint8_t echo) : _trig(trig), _echo(echo) {}

    void begin() {
        pinMode(_trig, OUTPUT);
        pinMode(_echo, INPUT);
        digitalWrite(_trig, LOW);
    }

    // Tek okuma — cm cinsinden, geçersizse -1
    float read() {
        digitalWrite(_trig, LOW);
        delayMicroseconds(2);
        digitalWrite(_trig, HIGH);
        delayMicroseconds(10);
        digitalWrite(_trig, LOW);

        long duration = pulseIn(_echo, HIGH, 30000);
        if (duration == 0) return -1.0f;
        return duration * 0.03432f / 2.0f;
    }

    // Ortalama okuma (gürültü azaltma)
    float readAvg(uint8_t n = 3) {
    float readings[5];
    uint8_t valid = 0;
    for (uint8_t i = 0; i < n && i < 5; i++) {
        float d = read();
        if (d > 3 && d < 200) {  // 3cm-200cm arası geçerli
            readings[valid++] = d;
        }
        delay(15);
    }
    if (valid == 0) return -1.0f;
    if (valid == 1) return readings[0];
    // Ortanca değeri al (median)
    // Basit sıralama
    for (uint8_t i = 0; i < valid-1; i++)
        for (uint8_t j = i+1; j < valid; j++)
            if (readings[i] > readings[j]) {
                float tmp = readings[i];
                readings[i] = readings[j];
                readings[j] = tmp;
            }
    return readings[valid/2];
}

private:
    uint8_t _trig, _echo;
};

// ── 3 sensörü bir arada yöneten yapı ─────────────────────────
struct USSensors {
    HCSR04 back  { US_BACK_TRIG,  US_BACK_ECHO  };
    HCSR04 left  { US_LEFT_TRIG,  US_LEFT_ECHO  };
    HCSR04 right { US_RIGHT_TRIG, US_RIGHT_ECHO };

    void begin() { back.begin(); left.begin(); right.begin(); }

    // Sol - Sağ farkı → pozitif: sola kaymış, negatif: sağa kaymış
    float alignError() {
    float l = left.readAvg(2);
    float r = right.readAvg(2);
    
    // İkisi de -1 ise duvar yok
    if (l < 0 && r < 0) return 0;
    
    // Sadece biri geçerliyse o tarafa dön
    if (l < 0) return -20;  // Sol duvar yok → sola dön
    if (r < 0) return  20;  // Sağ duvar yok → sağa dön
    
    return l - r;
}
};