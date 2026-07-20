#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "config.h"

// ============================================================
//  tcs3200.h — TCS3200 Renk Sensörü
//  Zone sırası (uzaktan yakına):
//  ZONE_5 → Yeşil  (5 puan, en uzak)
//  ZONE_3 → Mavi   (3 puan, orta)
//  ZONE_2 → Kırmızı (2 puan, en yakın)
// ============================================================

enum Zone { ZONE_UNKNOWN = 0, ZONE_START, ZONE_5, ZONE_3, ZONE_2 };

struct RGB { int r, g, b; };

struct ColorRef {
    int r, g, b;
    Zone zone;
    const char* name;
};

class TCS3200 {
public:
    ColorRef refs[4] = {
        {200, 150, 130, ZONE_START, "mukavva-baslangic"},
        { 50, 180,  80, ZONE_5,    "yesil-5puan"},
        { 50,  80, 220, ZONE_3,    "mavi-3puan"},
        {220,  50,  50, ZONE_2,    "kirmizi-2puan"}
    };

    void begin(uint8_t s0=TCS_S0, uint8_t s1=TCS_S1,
               uint8_t s2=TCS_S2, uint8_t s3=TCS_S3, uint8_t out=TCS_OUT,
               const char* nsKey="tcs") {
        _s0=s0; _s1=s1; _s2=s2; _s3=s3; _out=out; _nsKey=nsKey;
        pinMode(_s0,  OUTPUT);
        pinMode(_s1,  OUTPUT);
        pinMode(_s2,  OUTPUT);
        pinMode(_s3,  OUTPUT);
        pinMode(_out, INPUT);
        digitalWrite(_s0, HIGH);
        digitalWrite(_s1, LOW);
        _loadCalibration();
    }

    RGB readRGB() {
        return {
            _readChannel(LOW,  LOW),
            _readChannel(HIGH, HIGH),
            _readChannel(LOW,  HIGH)
        };
    }

    Zone detectZone() { return _classify(readRGB()); }

    void setRef(uint8_t i, int r, int g, int b) {
        if (i > 3) return;
        refs[i].r = r; refs[i].g = g; refs[i].b = b;
        _saveCalibration(i);
        Serial.printf("[TCS] Ref[%d] kaydedildi: R:%d G:%d B:%d\n", i, r, g, b);
    }

    void clearCalibration() {
        Preferences prefs;
        prefs.begin(_nsKey, false);
        prefs.clear();
        prefs.end();
        Serial.println("[TCS] Kalibrasyon silindi");
    }

    bool isCalibrated() { return _calibrated; }

    const char* zoneName(Zone z) {
        switch(z) {
            case ZONE_START: return "mukavva-baslangic";
            case ZONE_5:     return "yesil-5puan";
            case ZONE_3:     return "mavi-3puan";
            case ZONE_2:     return "kirmizi-2puan";
            default:         return "bilinmiyor";
        }
    }

    int zoneScore(Zone z) {
        switch(z) {
            case ZONE_5: return 3;   // Yeşil 3p
            case ZONE_3: return 2;   // Mavi 2p
            case ZONE_2: return 0;   // Kırmızı 0p
            default:     return 0;
        }
    }

private:
    bool    _calibrated = false;
    uint8_t _s0=TCS_S0, _s1=TCS_S1, _s2=TCS_S2, _s3=TCS_S3, _out=TCS_OUT;
    const char* _nsKey = "tcs";

    void _saveCalibration(uint8_t i) {
        Preferences prefs;
        prefs.begin(_nsKey, false);
        char key[8];
        snprintf(key, 8, "r%d", i); prefs.putInt(key, refs[i].r);
        snprintf(key, 8, "g%d", i); prefs.putInt(key, refs[i].g);
        snprintf(key, 8, "b%d", i); prefs.putInt(key, refs[i].b);
        prefs.putBool("cal", true);
        prefs.end();
    }

    void _loadCalibration() {
        Preferences prefs;
        prefs.begin(_nsKey, true);
        _calibrated = prefs.getBool("cal", false);
        if (_calibrated) {
            char key[8];
            for (uint8_t i = 0; i < 4; i++) {
                snprintf(key, 8, "r%d", i); refs[i].r = prefs.getInt(key, refs[i].r);
                snprintf(key, 8, "g%d", i); refs[i].g = prefs.getInt(key, refs[i].g);
                snprintf(key, 8, "b%d", i); refs[i].b = prefs.getInt(key, refs[i].b);
            }
            Serial.println("[TCS] Kalibrasyon flash'tan yuklendi");
            for (uint8_t i = 0; i < 4; i++) {
                Serial.printf("  Ref[%d] %s: R:%d G:%d B:%d\n",
                    i, refs[i].name, refs[i].r, refs[i].g, refs[i].b);
            }
        } else {
            Serial.println("[TCS] Kalibrasyon yok — varsayilan degerler kullaniliyor");
        }
        prefs.end();
    }

    int _readChannel(uint8_t s2val, uint8_t s3val) {
        digitalWrite(_s2, s2val);
        digitalWrite(_s3, s3val);
        delay(10);
        long p = pulseIn(_out, LOW, 50000);
        if (p == 0) return 255;
        return (int)constrain(map(p, 200, 4000, 255, 0), 0, 255);
    }

    Zone _classify(RGB rgb) {
        int minDist = INT_MAX;
        Zone best = ZONE_UNKNOWN;
        for (auto& ref : refs) {
            int d = sq(rgb.r-ref.r) + sq(rgb.g-ref.g) + sq(rgb.b-ref.b);
            if (d < minDist) { minDist = d; best = ref.zone; }
        }
        return minDist < 6400 ? best : ZONE_UNKNOWN;
    }
};