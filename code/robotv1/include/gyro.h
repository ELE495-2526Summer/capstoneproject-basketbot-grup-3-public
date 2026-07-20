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
        vTaskDelay(4 / portTICK_PERIOD_MS);  // ← delay yerine
    }
    _offsetX = sumX / samples;
    _offsetY = sumY / samples;
    _offsetZ = sumZ / samples;
    Serial.printf("[GYRO] Offset X:%ld Y:%ld Z:%ld\n", _offsetX, _offsetY, _offsetZ);
    }

    void update() {
    unsigned long now = micros();
    float dt = (now - _lastTime) / 1e6f;
    _lastTime = now;

    int16_t gx, gy, gz;
    _mpu.getRotation(&gx, &gy, &gz);

    float dps = (gz - _offsetZ) / 131.0f;
    if (abs(dps) < 0.2f) dps = 0;
    angle += dps * dt;
    }

    void resetAngle() { angle = 0; }

private:
    MPU6050       _mpu;
    long          _offsetX = 0, _offsetY = 0, _offsetZ = 0;
    unsigned long _lastTime = 0;
};