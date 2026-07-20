#pragma once
#include <Arduino.h>
#include <functional>
#include "config.h"
#include "motor.h"
#include "catapult.h"
#include "gyro.h"
#include "sensors/tcs3200.h"

// ============================================================
//  Rota:
//  [Navigasyon - tek sefer]
//  1. Yan sensör mavi görene kadar ileri (pulse)
//  2. Sola 90° dön (gyro)
//  3. Ön sensör mukavva görene kadar ileri (pulse)
//  4. Sağa 90° dön (gyro) → potaya bakıyor
//  5. Ön sensör kırmızı görene kadar ileri (pulse)
//
//  [Atış döngüsü - sonsuz]
//  6. 5sn bekle → ateş → 5sn bekle → ateş  (kırmızı, 2 atış)
//  7. Ön sensör yeşil görene kadar geri git (pulse)
//  8. 5sn bekle → ateş → 5sn bekle → ateş  (yeşil, 2 atış)
//  9. Ön sensör kırmızı görene kadar ileri (pulse)
//  → 6'ya dön
// ============================================================

#define PULSE_ON_MS       20
#define PULSE_SPEED      200
#define BACK_SPEED       200
#define TURN_SPEED       200
#define WAIT_FIRE_MS    5000   // Atış öncesi ve arası bekleme
#define SHOTS_PER_POS      2   // Her pozisyonda atış sayısı

#define TURN_TARGET     90.0f
#define TURN_TOLERANCE   1.0f
#define TURN_TIMEOUT   15000

enum RobotState {
    STATE_IDLE,

    // Navigasyon (tek sefer)
    STATE_NAV_FIND_BLUE,        // Yan sensör mavi görene kadar ileri
    STATE_NAV_TURN_LEFT,        // Sola 90°
    STATE_NAV_FIND_CARDBOARD,   // Ön sensör mukavva görene kadar ileri
    STATE_NAV_TURN_RIGHT,       // Sağa 90°
    STATE_NAV_FIND_RED,         // Ön sensör kırmızı görene kadar ileri

    // Kırmızı atış
    STATE_WAIT_RED_1,           // 5sn
    STATE_FIRE_RED_1,           // 1. atış
    STATE_WAIT_RED_2,           // 5sn
    STATE_FIRE_RED_2,           // 2. atış

    // Geri → yeşil
    STATE_FIND_GREEN_BACK,      // Ön sensör yeşil görene kadar geri

    // Yeşil atış
    STATE_WAIT_GREEN_1,         // 5sn
    STATE_FIRE_GREEN_1,         // 1. atış
    STATE_WAIT_GREEN_2,         // 5sn
    STATE_FIRE_GREEN_2,         // 2. atış

    // İleri → kırmızı (döngü)
    STATE_FIND_RED_LOOP,        // Ön sensör kırmızı görene kadar ileri

    STATE_DONE,
    STATE_EMERGENCY_STOP
};

class StateMachine {
public:
    RobotState state = STATE_IDLE;
    int        score = 0;

    MotorController* motors  = nullptr;
    Catapult*        catapult = nullptr;
    TCS3200*         side    = nullptr;   // Yan sensör — zone tespiti
    TCS3200*         front   = nullptr;   // Ön sensör — hizalama
    Gyro*            gyro    = nullptr;

    std::function<void(const String&)> onLog   = nullptr;
    std::function<void(int)>           onScore = nullptr;

    void begin(MotorController* m, Catapult* c,
               TCS3200* sideS, TCS3200* frontS, Gyro* g) {
        motors = m; catapult = c;
        side = sideS; front = frontS; gyro = g;
    }

    void start() {
        if (state != STATE_IDLE) return;
        score = 0;
        _log("Gorev basladi");
        _setState(STATE_NAV_FIND_BLUE);
    }

    void stop() {
        motors->stop();
        _setState(STATE_IDLE);
        _log("Durduruldu");
    }

    void tick() {
        if (state == STATE_IDLE || state == STATE_DONE ||
            state == STATE_EMERGENCY_STOP) return;

        if (gyro) gyro->update();
        catapult->tick();

        switch (state) {
            // Navigasyon
            case STATE_NAV_FIND_BLUE:
                _tickPulse(side, ZONE_3, STATE_NAV_TURN_LEFT, false); break;
            case STATE_NAV_TURN_LEFT:
                _tickTurn(STATE_NAV_FIND_CARDBOARD, true); break;
            case STATE_NAV_FIND_CARDBOARD:
                _tickPulse(front, ZONE_START, STATE_NAV_TURN_RIGHT, false); break;
            case STATE_NAV_TURN_RIGHT:
                _tickTurn(STATE_NAV_FIND_RED, false); break;
            case STATE_NAV_FIND_RED:
                _tickPulse(front, ZONE_2, STATE_WAIT_RED_1, false); break;

            // Kırmızı atış döngüsü
            case STATE_WAIT_RED_1:   _tickWait(STATE_FIRE_RED_1,   WAIT_FIRE_MS); break;
            case STATE_FIRE_RED_1:   _tickFire(STATE_WAIT_RED_2);                 break;
            case STATE_WAIT_RED_2:   _tickWait(STATE_FIRE_RED_2,   WAIT_FIRE_MS); break;
            case STATE_FIRE_RED_2:   _tickFire(STATE_FIND_GREEN_BACK);            break;

            // Geri → yeşil
            case STATE_FIND_GREEN_BACK:
                _tickPulse(front, ZONE_5, STATE_WAIT_GREEN_1, true); break;

            // Yeşil atış döngüsü
            case STATE_WAIT_GREEN_1: _tickWait(STATE_FIRE_GREEN_1, WAIT_FIRE_MS); break;
            case STATE_FIRE_GREEN_1: _tickFire(STATE_WAIT_GREEN_2);               break;
            case STATE_WAIT_GREEN_2: _tickWait(STATE_FIRE_GREEN_2, WAIT_FIRE_MS); break;
            case STATE_FIRE_GREEN_2: _tickFire(STATE_FIND_RED_LOOP);              break;

            // İleri → kırmızı (döngü)
            case STATE_FIND_RED_LOOP:
                _tickPulse(front, ZONE_2, STATE_WAIT_RED_1, false); break;

            default: break;
        }
    }

    const char* stateName() {
        switch (state) {
            case STATE_IDLE:               return "Bekliyor";
            case STATE_NAV_FIND_BLUE:      return "Mavi aranıyor";
            case STATE_NAV_TURN_LEFT:      return "Sola dönüyor";
            case STATE_NAV_FIND_CARDBOARD: return "Mukavva aranıyor";
            case STATE_NAV_TURN_RIGHT:     return "Sağa dönüyor";
            case STATE_NAV_FIND_RED:       return "Kırmızı aranıyor";
            case STATE_WAIT_RED_1:         return "Bekle - Kırmızı 1";
            case STATE_FIRE_RED_1:         return "Ateş - Kırmızı 1";
            case STATE_WAIT_RED_2:         return "Bekle - Kırmızı 2";
            case STATE_FIRE_RED_2:         return "Ateş - Kırmızı 2";
            case STATE_FIND_GREEN_BACK:    return "Yeşile gidiyor";
            case STATE_WAIT_GREEN_1:       return "Bekle - Yeşil 1";
            case STATE_FIRE_GREEN_1:       return "Ateş - Yeşil 1";
            case STATE_WAIT_GREEN_2:       return "Bekle - Yeşil 2";
            case STATE_FIRE_GREEN_2:       return "Ateş - Yeşil 2";
            case STATE_FIND_RED_LOOP:      return "Kırmızıya gidiyor";
            case STATE_DONE:               return "Tamamlandı";
            default:                       return "?";
        }
    }

private:
    unsigned long _stateStart      = 0;
    unsigned long _stopStart       = 0;
    unsigned long _pulseStart      = 0;
    bool          _fired           = false;
    bool          _stopping        = false;
    bool          _pulsing         = false;
    bool          _pauseAfterPulse = false;

    void _setState(RobotState next) {
        state          = next;
        _stateStart    = millis();
        _fired         = false;
        _stopping      = false;
        _pulsing       = false;
        _pauseAfterPulse = false;
        if (gyro && (next == STATE_NAV_TURN_LEFT || next == STATE_NAV_TURN_RIGHT)) {
            gyro->resetAngle();
        }
        Serial.printf("[SM] -> %s\n", stateName());
        if (onLog) onLog(stateName());
        if (state == STATE_DONE) { motors->stop(); }
    }

    bool _stopAndWait() {
        motors->stop();
        if (!_stopping) {
            _stopping  = true;
            _stopStart = millis();
            return false;
        }
        if (millis() - _stopStart >= 200) {
            _stopping = false;
            return true;
        }
        return false;
    }

    // Belirtilen sensör ile zone bul — pulse hareket
    void _tickPulse(TCS3200* sensor, Zone target, RobotState nextState, bool backward) {
        if (_pulsing) {
            if (millis() - _pulseStart >= PULSE_ON_MS) {
                motors->stop();
                _pulsing         = false;
                _pauseAfterPulse = true;
                _pulseStart      = millis();
            }
            return;
        }

        if (_pauseAfterPulse) {
            if (millis() - _pulseStart < 40) return;
            _pauseAfterPulse = false;
        }

        Zone z = sensor->detectZone();
        if (z == target) {
            motors->stop();
            Serial.printf("[SM] Zone bulundu: %d\n", target);
            _log(stateName() + String(" - bulundu"));
            _setState(nextState);
            return;
        }

        if (millis() - _stateStart > 30000) {
            motors->stop();
            _log("Timeout");
            _setState(STATE_EMERGENCY_STOP);
            return;
        }

        if (backward) motors->forward(BACK_SPEED);
        else          motors->backward(PULSE_SPEED);
        _pulseStart = millis();
        _pulsing    = true;
    }

    // Gyro tabanlı dönüş
    void _tickTurn(RobotState next, bool leftTurn) {
        if (!gyro) {
            if (millis() - _stateStart < 1400) {
                if (leftTurn) motors->turnLeft(TURN_SPEED);
                else          motors->turnRight(TURN_SPEED);
            } else {
                if (_stopAndWait()) _setState(next);
            }
            return;
        }

        float current = abs(gyro->angle);
        Serial.printf("[GYRO] %.1f / %.1f\n", current, TURN_TARGET);

        if (millis() - _stateStart > TURN_TIMEOUT) {
            _log("Don timeout: " + String(current, 1));
            if (_stopAndWait()) _setState(next);
            return;
        }

        if (current >= TURN_TARGET - TURN_TOLERANCE) {
            _log("Don tamam: " + String(current, 1));
            if (_stopAndWait()) _setState(next);
            return;
        }

        if (millis() - _stateStart < 150) {
            if (leftTurn) motors->turnLeft(255);
            else          motors->turnRight(255);
            return;
        }

        float remaining = TURN_TARGET - current;
        uint8_t spd = (remaining > 30) ? TURN_SPEED : (remaining > 15) ? 190 : 180;
        if (leftTurn) motors->turnLeft(spd);
        else          motors->turnRight(spd);
    }

    // Bekle
    void _tickWait(RobotState next, unsigned long duration) {
        motors->stop();
        unsigned long elapsed   = millis() - _stateStart;
        unsigned long remaining = (elapsed < duration) ? (duration - elapsed) / 1000 : 0;

        static unsigned long lastLog = 0;
        if (millis() - lastLog > 1000) {
            lastLog = millis();
            if (onLog) onLog("Bekleniyor: " + String(remaining + 1) + "s");
        }

        if (elapsed >= duration) _setState(next);
    }

    // Ateş et — non-blocking
    void _tickFire(RobotState next) {
        if (!_fired) {
            motors->stop();
            catapult->fireAsync();
            _fired = true;
            _log("Ates!");
            return;
        }
        if (catapult->isReady()) {
            int pts = 0;
            // Kırmızıda mıyız yoksa yeşilde mi?
            if (state == STATE_FIRE_GREEN_1 || state == STATE_FIRE_GREEN_2) pts = 3;
            if (state == STATE_FIRE_RED_1 || state == STATE_FIRE_RED_2)     pts = 0;
            if (pts > 0) {
                score += pts;
                if (onScore) onScore(score);
                _log("Skor: " + String(score));
            }
            _setState(next);
        }
    }

    void _log(const String& msg) {
        Serial.println("[SM] " + msg);
        if (onLog) onLog(msg);
    }
};