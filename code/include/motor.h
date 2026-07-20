#pragma once
#include <Arduino.h>
#include "config.h"

// ============================================================
//  motor.h — L298N ile Diferansiyel Sürüş
//  Sol: 2 motor paralel (Motor A)
//  Sağ: 2 motor paralel (Motor B)
// ============================================================

class MotorController {
public:
    void begin() {
        // LEDC PWM
        ledcSetup(CH_LEFT,  PWM_FREQ, PWM_RESOLUTION);
        ledcSetup(CH_RIGHT, PWM_FREQ, PWM_RESOLUTION);
        ledcAttachPin(LEFT_ENA,  CH_LEFT);
        ledcAttachPin(RIGHT_ENB, CH_RIGHT);

        // Yön pinleri
        pinMode(LEFT_IN1,  OUTPUT);
        pinMode(LEFT_IN2,  OUTPUT);
        pinMode(RIGHT_IN3, OUTPUT);
        pinMode(RIGHT_IN4, OUTPUT);

        stop();
    }

    void forward(uint8_t speed = MOTOR_SPEED_NORMAL) {
        _left(speed, true);
        _right(speed, true);
    }

    void backward(uint8_t speed = MOTOR_SPEED_NORMAL) {
        _left(speed, false);
        _right(speed, false);
    }

    // Yerinde sağa dön: sol ileri, sağ geri
    void turnRight(uint8_t speed = MOTOR_SPEED_TURN) {
        _left(speed, true);
        _right(speed, false);
    }

    // Yerinde sola dön: sol geri, sağ ileri
    void turnLeft(uint8_t speed = MOTOR_SPEED_TURN) {
        _left(speed, false);
        _right(speed, true);
    }

    void stop() {
        ledcWrite(CH_LEFT, 0);
        ledcWrite(CH_RIGHT, 0);
        digitalWrite(LEFT_IN1,  LOW);
        digitalWrite(LEFT_IN2,  LOW);
        digitalWrite(RIGHT_IN3, LOW);
        digitalWrite(RIGHT_IN4, LOW);
    }

    // Küçük açısal düzeltme — robot arkasını panele hizalıyor
    // Geri giderken dönme yönü normal ileri gidişe göre ters
    void nudge(int8_t delta) {
        if (abs(delta) < ALIGN_TOLERANCE_CM) return;
        if (delta > 0) turnLeft(MOTOR_SPEED_SLOW);   // Sola kaymış → sola dön
        else           turnRight(MOTOR_SPEED_SLOW);  // Sağa kaymış → sağa dön
        delay(80);
        stop();
    }

    void forwardMs(uint16_t ms, uint8_t speed = MOTOR_SPEED_NORMAL) {
        forward(speed); delay(ms); stop();
    }

    void backwardMs(uint16_t ms, uint8_t speed = MOTOR_SPEED_NORMAL) {
        backward(speed); delay(ms); stop();
    }

    void turnRightMs(uint16_t ms, uint8_t speed = MOTOR_SPEED_TURN) {
        turnRight(speed); delay(ms); stop();
    }

    void turnLeftMs(uint16_t ms, uint8_t speed = MOTOR_SPEED_TURN) {
        turnLeft(speed); delay(ms); stop();
    }

    void driveRaw(uint8_t leftSpeed, bool leftFwd, uint8_t rightSpeed, bool rightFwd) {
        _left(leftSpeed, leftFwd);
        _right(rightSpeed, rightFwd);
    }

private:
    void _left(uint8_t speed, bool fwd) {
        digitalWrite(LEFT_IN1, fwd ? HIGH : LOW);
        digitalWrite(LEFT_IN2, fwd ? LOW  : HIGH);
        ledcWrite(CH_LEFT, speed);
    }

    void _right(uint8_t speed, bool fwd) {
        digitalWrite(RIGHT_IN3, fwd ? HIGH : LOW);
        digitalWrite(RIGHT_IN4, fwd ? LOW  : HIGH);
        ledcWrite(CH_RIGHT, speed);
    }
};