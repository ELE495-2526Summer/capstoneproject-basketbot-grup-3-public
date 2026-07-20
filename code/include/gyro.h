#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>

// ============================================================
//  gyro.h — MPU6050 Gyro Wrapper
//  SDA = GPIO 11, SCL = GPIO 12
// ============================================================

#define GYRO_SDA  11
#define GYRO_SCL  12

class Gyro {
public:
    float angle = 0;

    bool begin() {
        Wire.begin(GYRO_SDA, GYRO_SCL);
        _mpu.initialize();
        if (!_mpu.testConnection()) {
            Serial.println("[GYRO] MPU6050 bulunamadi!");
            return false;
        }
        _mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
        calibrate();
        Serial.println("[GYRO] Hazir");
        return true;
    }


    void calibrate(uint16_t samples = 500) {
        Serial.println("[GYRO] Kalibre ediliyor...");
        long sumX = 0, sumY = 0, sumZ = 0;
        for (int i = 0; i < samples; i++) {
            int16_t gx, gy, gz;
            _mpu.getRotation(&gx, &gy, &gz);
            sumX += gx; sumY += gy; sumZ += gz;
            vTaskDelay(4 / portTICK_PERIOD_MS);
        }
        _offsetX = sumX / samples;
        _offsetY = sumY / samples;
        _offsetZ = sumZ / samples;
        _lastTime    = micros();  // İlk update() çağrısında dev dt olmasını önler
        _filteredDps = 0;
        angle        = 0;
        Serial.printf("[GYRO] Offset X:%ld Y:%ld Z:%ld\n", _offsetX, _offsetY, _offsetZ);
    }

    void update() {
        unsigned long now = micros();
        float dt = (now - _lastTime) / 1e6f;
        _lastTime = now;

        // Taşma veya ilk çağrı koruması
        if (dt > 0.5f || dt <= 0.0f) return;

        int16_t gx, gy, gz;
        _mpu.getRotation(&gx, &gy, &gz);

        float dps = (gz - _offsetZ) / 131.0f;

        // Dead zone — motor titreşiminden gelen sahte okumalari filtrele
        if (dps > -1.2f && dps < 1.2f) dps = 0;

        // Low-pass filtre — kalan gürültüyü yumuşat
        _filteredDps = _alpha * dps + (1.0f - _alpha) * _filteredDps;

        angle += _filteredDps * dt;
    }

    void resetAngle() {
        angle        = 0;
        _filteredDps = 0;
        _lastTime    = micros();
    }

private:
    MPU6050       _mpu;
    long          _offsetX = 0, _offsetY = 0, _offsetZ = 0;
    unsigned long _lastTime    = 0;
    float         _filteredDps = 0;
    const float _alpha = 0.6f;  // LPF katsayisi (0=agir filtre, 1=filtre yok)
};